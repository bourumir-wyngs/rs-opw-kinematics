//! Six-axis OPW inverse kinematics in fixed shoulder, elbow, and wrist branch order.
//!
//! Each branch owns one result slot. At a singularity several slots can describe
//! the same family of joint configurations. Each keeps its branch label, its
//! chosen representative (if one was found), and the labels of the related slots.

use super::*;
use crate::ik_result::{Branch, GeometryStatus, IKResult, Recovery, SingularitySet};

/// One way to realize a wrist branch for a given J1–J3 arm configuration.
///
/// Near a wrist pole, the solver can try both the ordinary wrist equations and
/// a solution for the coupled J4/J6 phase for the same branch. In model
/// coordinates the phase is `J4 + J6` at `J5 = 0` and `J4 - J6` at `J5 = ±π`.
pub(super) struct WristChoice {
    /// J4, J5, and J6 in model-space radians, before joint offsets, axis signs,
    /// and the selection of whole turns in the robot's joint coordinates.
    pub(super) angles: WristBranch,
    /// Principal or flipped wrist label. At a pole both labels still have a slot.
    pub(super) wrist: Wrist,
    /// True when the coupled phase supplied J4 and J6. This method also runs
    /// in the overlap where a small nonzero J5 bend can still be resolved.
    pub(super) recovered: bool,
    /// True when the wrist equations yielded only the coupled-phase solution.
    /// In the overlap, the arm position equations can confirm a pole separately.
    pub(super) resolved_pole: bool,
}

impl WristChoice {
    /// Identifies a confirmed J5 pole as zero or a half-turn in either direction.
    /// `confirmed_by_pose` records confirmation from the arm position equations
    /// when the wrist equations alone also admit a regular solution. Returns
    /// `None` while neither calculation establishes a pole.
    fn pole(&self, confirmed_by_pose: bool) -> Option<Singularity> {
        (self.resolved_pole || confirmed_by_pose).then_some(if self.angles.q5 == 0.0 {
            Singularity::WristZero
        } else {
            Singularity::WristPi
        })
    }
}

impl ArmBranch {
    /// Returns whether all three model-space arm angles (J1–J3) are finite.
    fn is_finite(&self) -> bool {
        self.q1.is_finite() && self.q2.is_finite() && self.q3.is_finite()
    }

    /// Tests whether the arm reconstructed from the pole geometry (`exact`)
    /// agrees with this analytical root in all three angles, modulo whole turns.
    /// The tolerance allows for the loss of precision where two roots meet.
    fn matches(self, exact: ArmBranch) -> bool {
        // At a double root the arm-angle error grows as sqrt(roundoff).
        let tolerance = ARM_ROUNDOFF.sqrt();
        [
            (self.q1, exact.q1),
            (self.q2, exact.q2),
            (self.q3, exact.q3),
        ]
        .into_iter()
        .all(|(actual, target)| wrapped_angle(actual - target).abs() <= tolerance)
    }
}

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

        // 3. Use the same wrist evaluation for analytical arms and arms found by
        // a free-joint search. A searched arm can represent several arm indices.
        let matrix = RotationMatrix::from_quat(pose.rotation);
        let near = J4J6Near::from_joints(reference, &self.parameters);
        let mut wrist_families = [false; 4];
        // `indices` lists the arm slots represented by `arm`. `searched` records
        // how the arm was obtained, independently of how its wrist is solved.
        let mut visit = |indices: Range<usize>, mut arm: ArmBranch, searched: bool| {
            let mut choices = Self::wrist_choices(&matrix, arm, &near).peekable();
            let mut confirmed_pole = false;
            // The overlap yields its coupled-phase candidate first. Test the
            // pole hypothesis against the position equations independently of
            // the chosen wrist phase or reference.
            if let Some(first) = choices.peek()
                && first.recovered
                && !first.resolved_pole
                && let Some(refined) = self.arm_at_wrist_pole(pose, arm, first.angles.q5)
            {
                arm = refined;
                confirmed_pole = true;
                choices = Self::wrist_choices(&matrix, arm, &near).peekable();
            }
            for choice in choices {
                if confirmed_pole && !choice.recovered {
                    continue;
                }
                let start = indices.start + 4 * choice.wrist as usize;
                let pole = choice.pole(confirmed_pole);
                // Check FK and limits once for this arm/wrist pair, then compare
                // it with the current representative in each affected slot.
                let candidate = self.ordered_candidate(
                    pose,
                    reference,
                    arm,
                    &choice,
                    searched,
                    results[start].meta.branch,
                );
                for index in indices.start..indices.end {
                    let slot = &mut results[index + 4 * choice.wrist as usize];
                    if slot.meta.geometry == GeometryStatus::NoRealRoot {
                        continue;
                    }
                    // The family can visit a pole at a different free-arm
                    // angle from the representative ultimately stored here.
                    if let Some(pole) = pole {
                        wrist_families[index] = true;
                        if !slot.joints[0].is_finite() {
                            slot.meta.singularities.insert(pole);
                        }
                    }
                    let Some(mut candidate) = candidate else {
                        continue;
                    };
                    candidate.meta.branch = slot.meta.branch;
                    candidate.meta.singularities = recovery.singularities(index);
                    if let Some(pole) = pole {
                        candidate.meta.singularities.insert(pole);
                    }
                    if searched && recovery.free_j1 {
                        candidate.meta.recovery.insert(Recovery::FreeJ1Search);
                    }
                    if searched && recovery.free_j2[index / 2] {
                        candidate.meta.recovery.insert(Recovery::FreeJ2Search);
                    }
                    if prefer(&candidate, slot, reference) {
                        *slot = candidate;
                    }
                }
            }
        };

        // 4. Visit the free-joint families first, then each finite analytical
        // arm root. Both paths compete for the same fixed branch slots.
        self.visit_singular_arms(pose, &recovery, reference, None, |indices, arm| {
            visit(indices, arm, true)
        });
        for (index, arm) in recovery.branches.into_iter().enumerate() {
            if arm.is_finite() {
                visit(index..index + 1, arm, false);
            }
        }

        // 5. Link all slots that share a singular family, including wrist poles
        // encountered at a different arm angle from the stored representative.
        assign_families(&mut results, wrist_families);
        results
    }

    /// Builds a candidate for `branch` from the model-space `arm` and wrist `choice`.
    /// Converts them to user joint angles, choosing turns near `reference`.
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
        arm: ArmBranch,
        choice: &WristChoice,
        searched: bool,
        branch: Branch,
    ) -> Option<IKResult> {
        let mut joints = match self.wrist_to_joints(arm, choice.angles, reference, None) {
            Some(joints) => joints,
            None if !choice.recovered => {
                // A physical turn may be unrepresentable at extreme absolute
                // limits. Retain the finite root and diagnose its limits.
                self.user_joints(arm, choice.angles)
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
        if choice.recovered {
            candidate.meta.recovery.insert(Recovery::WristPhase);
        }
        Some(candidate)
    }

    /// Tests whether the target `pose` is consistent with this `arm` at the
    /// proposed model-space J5 pole (`pole_q5` equal to zero or a half-turn).
    /// The tool axis determines J2 + J3 in the arm plane. A vertical axis
    /// leaves J1 free, so the calculation can retain the analytical arm's J1.
    ///
    /// Returns the reconstructed arm if the wrist center satisfies the shoulder
    /// offset and upper-arm length to roundoff and the angles match the supplied
    /// root. This check avoids relying on an ill-conditioned elbow arccosine.
    fn arm_at_wrist_pole(&self, pose: &Pose, arm: ArmBranch, pole_q5: f64) -> Option<ArmBranch> {
        let p = &self.parameters;
        let tool_axis = pose.rotation * DVec3::Z;
        let wrist = pose.translation - p.c4 * tool_axis;
        let axis = if pole_q5 == 0.0 {
            tool_axis
        } else {
            -tool_axis
        };

        // A vertical axis leaves J1 undetermined. Keep the analytical J1
        // whenever its radial plane already contains the axis to roundoff.
        let (s1, c1) = arm.q1.sin_cos();
        let q1 = if (axis.y * c1 - axis.x * s1).abs() <= WRIST_ROUNDOFF_THR {
            arm.q1
        } else {
            let azimuth = axis.y.atan2(axis.x);
            if (azimuth - arm.q1).cos() >= 0.0 {
                azimuth
            } else {
                azimuth + PI
            }
        };
        let (s1, c1) = q1.sin_cos();
        let q23 = (axis.x * c1 + axis.y * s1).atan2(axis.z);
        let (s23, c23) = q23.sin_cos();
        // Subtract the model-space forearm from the wrist center. What
        // remains must be c2 * (sin(q2), cos(q2)) in the radial plane.
        let x = wrist.x * c1 + wrist.y * s1 - p.a1 - (p.c3 * s23 + p.a2 * c23);
        let z = wrist.z - p.c1 - (p.c3 * c23 - p.a2 * s23);
        let tolerance = ARM_ROUNDOFF * self.distance_tolerance / RELATIVE_DISTANCE_TOLERANCE;
        if (wrist.y * c1 - wrist.x * s1 - p.b).abs() > tolerance
            || (x.hypot(z) - p.c2.abs()).abs() > tolerance
        {
            return None;
        }
        let q2 = (x * p.c2.signum()).atan2(z * p.c2.signum());
        let refined = ArmBranch {
            q1,
            q2,
            q3: q23 - q2,
        };
        arm.matches(refined).then_some(refined)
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
