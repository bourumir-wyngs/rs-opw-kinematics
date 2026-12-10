//! Six-axis OPW inverse kinematics in fixed shoulder, elbow, and wrist branch order.
//!
//! Each branch owns one result slot. At a singularity several slots can describe
//! the same family of joint configurations. Each keeps its branch label, its
//! chosen representative (if one was found), and the labels of the related slots.

use super::*;
use crate::ik_result::{Branch, GeometryStatus, IKResult, Recovery, SingularitySet};

impl ArmRecovery {
    /// Collects the free joints and workspace boundaries for arm index `0..4`.
    /// Both elbow roots for a shoulder share its free-J2 and elbow-boundary
    /// flags. Both wrist slots inherit these arm singularities.
    fn singularities(&self, arm: usize) -> SingularitySet {
        let mut singularities = SingularitySet::empty();
        if self.free_j1 {
            singularities.insert(Singularity::FreeJ1);
        }
        if self.free_j2[arm / 2] {
            singularities.insert(Singularity::FreeJ2);
        }
        if self.shoulder_boundary {
            singularities.insert(Singularity::ShoulderCylinderBoundary);
        }
        if let Some(boundary) = self.elbow_boundary[arm / 2] {
            singularities.insert(boundary);
        }
        singularities
    }
}

impl OPWKinematics {
    /// Solves the target TCP `pose` and returns all eight slots in [`Branch::index`] order.
    /// The optional `reference` is in user joint radians and guides whole turns
    /// and the choice among representatives of the same branch. Its default is
    /// the joint-limit centers, or zero for an unconstrained robot.
    ///
    /// Each slot records its geometry status, including when a root is absent
    /// or a singular family has no representative. A finite representative
    /// retains its joint-limit diagnostics even when it violates a limit.
    pub(super) fn ordered_ik(&self, pose: &Pose, reference: Option<&Joints>) -> IKResults {
        // 1. Check that the model has six axes, the target pose is valid, and
        // the selected reference contains six finite joint angles.
        if self.parameters.dof != 6 {
            return IKResult::empty_slots(GeometryStatus::Unsupported);
        }
        let reference = reference.unwrap_or_else(|| self.constraint_centers());
        if !pose.is_valid() || !reference.iter().all(|angle| angle.is_finite()) {
            return IKResult::empty_slots(GeometryStatus::InvalidInput);
        }

        // 2. Solve for the four shoulder/elbow roots. A real arm root opens two
        // wrist slots, principal at `index` and flipped at `index + 4`.
        let mut results = IKResult::empty_slots(GeometryStatus::NoRealRoot);
        let recovery = self.arm_branches(pose);
        for (index, arm) in recovery.branches.iter().enumerate() {
            // At a fully folded equal-length arm the ordinary q2 equation
            // divides by zero. The free-J2 search still has a real arm family.
            if arm.is_finite() || recovery.free_j2[index / 2] {
                for slot in [index, index + 4] {
                    results[slot].meta.geometry = GeometryStatus::NoRepresentativeFound;
                    results[slot].meta.singularities = recovery.singularities(index);
                }
            }
        }

        // 3. Validate each arm/wrist pair once, then compare it with the
        // current representative in each of the slots it can fill.
        let mut wrist_families = [false; 4];
        let mut selected_phase = [None; 8];
        let generator = CandidateGenerator::new(self, pose, reference, CandidateMode::Ordered);
        generator.visit(&recovery, |indices, searched, raw| {
            let wrist_offset = 4 * raw.choice.wrist as usize;
            let phase = raw.choice.phase_pole();
            let confirmed_pole = phase.filter(|_| raw.choice.resolved_pole);
            let start = indices.start + wrist_offset;
            let candidate =
                self.ordered_candidate(pose, reference, raw, searched, results[start].meta.branch);
            for index in indices.start..indices.end {
                let slot = &mut results[index + wrist_offset];
                if slot.meta.geometry == GeometryStatus::NoRealRoot {
                    continue;
                }
                // The family can visit a pole at a different free-arm
                // angle from the representative ultimately stored here.
                if let Some(pole) = confirmed_pole {
                    wrist_families[index] = true;
                    if !slot.joints[0].is_finite() {
                        slot.meta.singularities.insert(pole);
                    }
                }
                let Some(mut candidate) = candidate else {
                    continue;
                };
                candidate.meta.singularities = recovery.singularities(index);
                if let Some(pole) = confirmed_pole {
                    candidate.meta.singularities.insert(pole);
                }
                if searched && recovery.free_j1 {
                    candidate.meta.recovery.insert(Recovery::FreeJ1Search);
                }
                if searched && recovery.free_j2[index / 2] {
                    candidate.meta.recovery.insert(Recovery::FreeJ2Search);
                }
                // A phase split fixes J4 ± J6 with J5 exactly at the pole.
                // Both wrist labels can use either split, including the one
                // nearest the reference when approaching on the flipped side.
                let mut consider = |slot_index: usize| {
                    let slot = &mut results[slot_index];
                    candidate.meta.branch = slot.meta.branch;
                    if prefer(&candidate, slot, reference) {
                        *slot = candidate;
                        selected_phase[slot_index] = phase;
                    }
                };
                if phase.is_some() {
                    consider(index);
                    consider(index + 4);
                } else {
                    consider(index + wrist_offset);
                }
            }
        });

        // 4. A phase fallback also puts the stored wrist at a pole. Record it
        // only after ranking so a discarded trial cannot join two resolvable
        // roots or outrank their regular solutions in prefer().
        for (index, phase) in selected_phase.into_iter().enumerate() {
            if let Some(pole) = phase {
                results[index].meta.singularities.insert(pole);
                wrist_families[index % 4] = true;
            }
        }
        assign_families(&mut results, wrist_families);
        results
    }

    /// Check the generated joint angles for `branch` after normalizing periodic
    /// joints near `reference`. The caller assigns each shared arm its own label.
    /// For an arm found by a free-joint search (`searched`), a periodic angle
    /// just outside its allowed range can be nudged inside before verification.
    ///
    /// Returns a finite representative with its forward check against `pose`
    /// and its joint-limit diagnostics. Returns `None` if the angles are
    /// non-finite or a recovered wrist choice cannot be realized.
    fn ordered_candidate(
        &self,
        pose: &Pose,
        reference: &Joints,
        raw: Candidate,
        searched: bool,
        branch: Branch,
    ) -> Option<IKResult> {
        let mut joints = match raw.joints {
            Some(joints) => joints,
            None if !raw.choice.recovered => {
                // A physical turn may be unrepresentable at extreme absolute
                // limits. Retain the finite root and diagnose its limits.
                self.user_joints(raw.arm, raw.choice.angles)
            }
            None => return None,
        };
        for (i, joint) in joints.iter_mut().enumerate() {
            if !self.has_absolute_limit(i) && (*joint - reference[i]).abs() > PI {
                normalize_near(joint, reference[i]);
            }
        }
        if !joints.iter().all(|angle| angle.is_finite()) {
            return None;
        }
        if searched && let Some(limits) = self.constraints.as_ref() {
            self.snap_singular_limits(&mut joints, limits, None);
        }
        let mut candidate = IKResult::empty(branch, GeometryStatus::FailedPoseCheck);
        candidate.joints = joints;
        if self.try_forward(&joints).is_ok_and(|actual| {
            (actual.translation - pose.translation).length() <= self.distance_tolerance
                && actual.angular_distance(*pose) <= ANGULAR_TOLERANCE
        }) {
            candidate.meta.geometry = GeometryStatus::Verified;
        }
        candidate.check_limits(self.constraints.as_ref(), &joints);
        if raw.choice.recovered {
            candidate.meta.recovery.insert(Recovery::WristPhase);
        }
        Some(candidate)
    }
}

/// Returns whether `candidate` should replace `current` in the same branch slot.
/// An empty slot accepts the first candidate. Otherwise the priorities, in
/// order, are a verified forward pose, no joint-limit violations, and an
/// ordinary wrist solution or confirmed pole over an unconfirmed phase recovery.
/// Ties go to the smaller sum of absolute joint differences from `reference`
/// in user radians. An equal distance keeps the current representative.
fn prefer(candidate: &IKResult, current: &IKResult, reference: &Joints) -> bool {
    if !current.joints[0].is_finite() {
        return true;
    }
    let rank = |slot: &IKResult| {
        (
            slot.meta.geometry == GeometryStatus::Verified,
            slot.meta.limits.violated().is_empty(),
            !slot.meta.recovery.contains(Recovery::WristPhase)
                || slot.meta.singularities.contains(Singularity::WristZero)
                || slot.meta.singularities.contains(Singularity::WristPi),
        )
    };
    match rank(candidate).cmp(&rank(current)) {
        std::cmp::Ordering::Equal => {
            calculate_distance(&candidate.joints, reference)
                < calculate_distance(&current.joints, reference)
        }
        ordering => ordering.is_gt(),
    }
}

/// Writes the set of related branch labels into each existing root in `results`.
/// For each of the four arm indices, `wrist_families` records whether any
/// visited arm configuration encountered a wrist pole.
///
/// When roots meet, their shoulder, elbow, or wrist labels are joined. These
/// links are transitive at simultaneous singularities. A root with no links
/// forms a singleton family, and a missing root keeps its empty family.
fn assign_families(results: &mut IKResults, wrist_families: [bool; 4]) {
    let mut group = Branch::ALL.map(Branch::index);
    for slot in results.iter() {
        if slot.meta.geometry == GeometryStatus::NoRealRoot {
            continue;
        }
        let index = slot.meta.branch.index();
        let conditions = slot.meta.singularities;
        // The three independent choices occupy the shoulder, elbow and wrist
        // bits in Branch::index(). Toggling a bit selects its paired branch.
        for (bit, joined) in [
            (
                2,
                conditions.contains(Singularity::FreeJ1)
                    || conditions.contains(Singularity::ShoulderCylinderBoundary),
            ),
            (
                1,
                conditions.contains(Singularity::FoldedElbow)
                    || conditions.contains(Singularity::ExtendedElbow)
                    || conditions.contains(Singularity::FreeJ2),
            ),
            (4, wrist_families[index % 4]),
        ] {
            let other = index ^ bit;
            if joined && results[other].meta.geometry != GeometryStatus::NoRealRoot {
                let (keep, merge) = (group[index], group[other]);
                for label in &mut group {
                    if *label == merge {
                        *label = keep;
                    }
                }
            }
        }
    }
    for slot in results.iter_mut() {
        if slot.meta.geometry != GeometryStatus::NoRealRoot {
            slot.meta.family = Branch::ALL
                .into_iter()
                .filter(|other| group[other.index()] == group[slot.meta.branch.index()])
                .collect();
        }
    }
}
