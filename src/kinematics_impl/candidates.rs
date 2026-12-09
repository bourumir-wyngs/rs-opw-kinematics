//! Enumerate the analytical and free-arm candidates for both inverse APIs.
//! A single arm can supply multiple branch slots, and a single slot can receive
//! several wrist choices. The caller decides which representatives to keep.

use super::*;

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
    /// True when the wrist equations or an independent arm-position check
    /// establish a pole. A phase trial alone is insufficient in the overlap.
    pub(super) resolved_pole: bool,
}

impl WristChoice {
    /// The model-space pole used by this phase solution. In the overlap a
    /// regular bend can still win, so only `resolved_pole` confirms the target
    /// itself is at the pole.
    pub(super) fn phase_pole(&self) -> Option<Singularity> {
        self.recovered.then_some(if self.angles.q5 == 0.0 {
            Singularity::WristZero
        } else {
            Singularity::WristPi
        })
    }
}

impl ArmBranch {
    /// Returns whether all three model-space arm angles (J1–J3) are finite.
    pub(super) fn is_finite(&self) -> bool {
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

/// Which wrist alternatives the caller needs in the overlap near a pole.
#[derive(Clone, Copy)]
pub(super) enum CandidateMode {
    /// Preserve all alternatives for the vector APIs, including fixed-J6 solves.
    Legacy { fixed_j6: Option<f64> },
    /// Refine a confirmed pole before choosing one representative per slot.
    Ordered,
}

/// One arm/wrist pair before the caller normalizes, validates or ranks it.
pub(super) struct Candidate {
    /// J1–J3 in model coordinates, including any refinement at a wrist pole.
    pub(super) arm: ArmBranch,
    /// Starts a new arm sample, even when two samples have equal joint angles.
    /// The vector solver deduplicates each sample's wrist choices separately.
    pub(super) first_for_arm: bool,
    /// Wrist root, model angles, and how the J4/J6 pair was obtained.
    pub(super) choice: WristChoice,
    /// User joint angles after turn selection. A failed conversion still
    /// identifies a wrist family for the ordered API.
    pub(super) joints: Option<Joints>,
}

/// Target orientation and joint reference shared by every arm of one solve.
pub(super) struct CandidateGenerator<'a> {
    /// Robot geometry, axis conventions, and joint limits.
    robot: &'a OPWKinematics,
    /// Target used to confirm possible wrist poles and search free arm angles.
    pose: &'a Pose,
    /// User joint angles for choosing whole turns and free angles.
    reference: &'a Joints,
    /// Which wrist choices and fixed-J6 convention to use.
    mode: CandidateMode,
    /// Target rotation in the form used by the analytical wrist equations.
    matrix: RotationMatrix,
    /// Reference J4 and J6 in model coordinates.
    near: J4J6Near,
}

impl<'a> CandidateGenerator<'a> {
    /// Prepare the target and reference once for all wrist evaluations.
    pub(super) fn new(
        robot: &'a OPWKinematics,
        pose: &'a Pose,
        reference: &'a Joints,
        mode: CandidateMode,
    ) -> Self {
        Self {
            robot,
            pose,
            reference,
            mode,
            matrix: RotationMatrix::from_quat(pose.rotation),
            near: J4J6Near::from_joints(reference, &robot.parameters),
        }
    }

    /// The sixth joint is fixed only for a five-axis vector solve.
    fn fixed_j6(&self) -> Option<f64> {
        match self.mode {
            CandidateMode::Legacy { fixed_j6 } => fixed_j6,
            CandidateMode::Ordered => None,
        }
    }

    /// Emit each candidate once with the range of arm labels it represents
    /// and whether a free-joint search supplied the arm. Searched arms come
    /// first so ordered slots keep them on exact ties. The vector APIs defer
    /// their ranked search results until after the discrete solutions.
    pub(super) fn visit(
        &self,
        recovery: &ArmRecovery,
        mut emit: impl FnMut(&Range<usize>, bool, Candidate),
    ) {
        let mut visit_arm = |indices: Range<usize>, arm: ArmBranch, searched| {
            for candidate in self.for_arm(arm) {
                emit(&indices, searched, candidate);
            }
        };
        self.robot.visit_singular_arms(
            self.pose,
            recovery,
            self.reference,
            self.fixed_j6(),
            |indices, arm| visit_arm(indices, arm, true),
        );
        for (index, arm) in recovery.branches.into_iter().enumerate() {
            if arm.is_finite() {
                visit_arm(index..index + 1, arm, false);
            }
        }
    }

    /// Solve the wrist and convert each choice to user joints for one arm.
    /// Free-arm searches can also probe one arm here without starting another search.
    pub(super) fn for_arm(&self, mut arm: ArmBranch) -> impl Iterator<Item = Candidate> {
        let mut choices = OPWKinematics::wrist_choices(&self.matrix, arm, &self.near).peekable();
        let mut confirmed_pole = false;
        // The phase trial comes first in the overlap. Ordered IK needs to
        // distinguish a true pole from a small, resolvable bend. The vector
        // APIs historically evaluate both alternatives against the target.
        if matches!(self.mode, CandidateMode::Ordered)
            && let Some(first) = choices.peek()
            && first.recovered
            && !first.resolved_pole
            && let Some(refined) = self
                .robot
                .arm_at_wrist_pole(self.pose, arm, first.angles.q5)
        {
            arm = refined;
            confirmed_pole = true;
            choices = OPWKinematics::wrist_choices(&self.matrix, arm, &self.near).peekable();
        }
        choices.enumerate().filter_map(move |(index, mut wrist)| {
            if confirmed_pole && !wrist.recovered {
                return None;
            }
            wrist.resolved_pole |= confirmed_pole;
            let joints =
                self.robot
                    .wrist_to_joints(arm, wrist.angles, self.reference, self.fixed_j6());
            Some(Candidate {
                arm,
                first_for_arm: index == 0,
                choice: wrist,
                joints,
            })
        })
    }
}

impl OPWKinematics {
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
