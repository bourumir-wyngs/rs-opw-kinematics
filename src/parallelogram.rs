//! Support for parallelogram mechanism some robots have. Like Tool and Base, Parallelogram
//! both wraps arround some instance of Kinematics and implements Kinematics itself.

use crate::constraints::Constraints;
use crate::ik_result::{Branch, GeometryStatus, IKResult, IKResults};
use crate::kinematic_traits::{Joints, Kinematics, Pose, Solutions};
use crate::kinematics_impl::ANGULAR_TOLERANCE;
use std::sync::Arc;

/// Parallelogram Mechanism:
/// The parallelogram mechanism introduces a geometric dependency between two specific joints,
/// typically to maintain the orientation of the end-effector as the robot arm moves.
/// This is useful in tasks that require a constant tool orientation, such as welding
/// or handling objects, ensuring that the tool or end-effector remains level.
///
/// The mechanism links two joints, referred to as `joints[driven]` and `joints[coupled]`. The movement
/// of the driven joint influences the coupled joint, maintaining the orientation of the end-effector
/// during motion. The scaling factor determines the proportional influence of the driven joint on the
/// coupled joint.
///
/// - **Forward Kinematics**: The coupled joint (`joints[coupled]`) is adjusted based on the driven joint:
///   `joints[coupled]' = joints[coupled] - scaling * joints[driven]`. This adjustment maintains the correct
///   alignment of the end-effector.
/// - **Inverse Kinematics**: The dependency is reversed, adding the influence of the driven joint to the
///   coupled joint: `joints[coupled]' = joints[coupled] + scaling * joints[driven]`. This ensures accurate
///   calculation of joint angles to achieve the desired pose and orientation.
///
/// The `Parallelogram` structure automatically adjusts `joints[coupled]` based on `joints[driven]` using
/// a scaling factor to account for the parallelogram mechanism.
///
/// # Fields:
/// - `robot`: The underlying robot's kinematics model used to compute forward and inverse kinematics.
/// - `scaling`: The factor that determines how much influence `joints[driven]` has on `joints[coupled]`.
/// - `driven`: The index of the driven joint in the parallelogram mechanism (typically the primary joint).
/// - `coupled`: The index of the coupled joint in the parallelogram mechanism (the secondary joint influenced by the driven joint).
///
/// # Example:
/// ```rust
/// use std::sync::Arc;
/// // As J1 = 0, J2 = 1 and J3 = 2, so it is more clear with J-constants:
/// use rs_opw_kinematics::kinematic_traits::{J2, J3};
///
/// use rs_opw_kinematics::kinematics_impl::OPWKinematics;
/// use rs_opw_kinematics::parallelogram::Parallelogram;
/// use rs_opw_kinematics::parameters::opw_kinematics::Parameters;
///
/// // Assuming a robot that implements the Kinematics trait
/// let robot_kinematics = Arc::new(OPWKinematics::new(Parameters::irb2400_10()));
///
/// // Create the Parallelogram structure with a scaling factor of 0.5,
/// // where joints[1] is the driven joint and joints[2] is the coupled joint.
/// let parallelogram = Parallelogram {
///     robot: robot_kinematics,
///     scaling: 1.0, // typically there is 1-to-1 influence between driven and coupled joints
///     driven: J2,   // Joint 2 is most often the driven joint.
///     coupled: J3,  // Joint 3 is most often the coupled joint
/// };
/// ```
/// As Parallelogram accepts and itself implements Kinematics, it is possible to chain multiple
/// parallelograms if the robot has more than one.
///
#[derive(Clone)]
pub struct Parallelogram {
    /// The underlying robot's kinematics used for forward and inverse kinematics calculations.
    pub robot: Arc<dyn Kinematics>,

    /// The scaling factor that determines the proportional influence of `joints[driven]` on `joints[coupled]`.
    pub scaling: f64,

    /// The index of the driven joint in the parallelogram mechanism (`joints[driven]`).
    pub driven: usize,

    /// The index of the coupled joint in the parallelogram mechanism (`joints[coupled]`).
    pub coupled: usize,
}

impl Parallelogram {
    fn valid_coupling(&self) -> bool {
        self.driven < 6
            && self.coupled < 6
            && self.driven != self.coupled
            && self.scaling.is_finite()
    }

    /// Undo this coupling only. A nested wrapper handles its own joint coordinates.
    fn wrapped_joints(&self, joints: &Joints) -> Joints {
        let mut joints = *joints;
        joints[self.coupled] -= self.scaling * joints[self.driven];
        joints
    }

    fn wrapped_reference(&self, previous: &Joints) -> Joints {
        // Preserve CONSTRAINT_CENTERED and let the wrapped solver handle invalid input.
        if previous.iter().all(|joint| joint.is_finite()) {
            self.wrapped_joints(previous)
        } else {
            *previous
        }
    }
}

impl Kinematics for Parallelogram {
    fn branch(&self, joints: &Joints) -> Option<Branch> {
        if !self.valid_coupling() {
            return None;
        }
        self.robot.branch(&self.wrapped_joints(joints))
    }

    /// Converts the reference and each representative between coupled and wrapped joints.
    /// A linkage that loses a representative's joint rotations to rounding cannot verify
    /// that branch in public coordinates. Its finite joints carry `FailedPoseCheck`.
    fn ik(&self, tcp: &Pose, reference: Option<&Joints>) -> IKResults {
        if !self.valid_coupling() {
            return IKResult::empty_slots(GeometryStatus::InvalidInput);
        }
        let reference = reference.map(|joints| self.wrapped_reference(joints));
        let mut results = self.robot.ik(tcp, reference.as_ref());
        for slot in &mut results {
            let wrapped = slot.joints;
            let original = wrapped[self.coupled];
            if !original.is_finite() {
                continue;
            }
            let offset = self.scaling * slot.joints[self.driven];
            slot.joints[self.coupled] += offset;
            let restored = slot.joints[self.coupled] - offset;
            if !restored.is_finite() {
                *slot = IKResult::empty(slot.meta.branch, GeometryStatus::InvalidInput);
                continue;
            }
            if restored != original {
                // A nested linkage can propagate rounding to more than one physical joint.
                let before = self.robot.to_constraint_joints(&wrapped);
                let after = self.to_constraint_joints(&slot.joints);
                if !after.iter().all(|angle| angle.is_finite()) {
                    *slot = IKResult::empty(slot.meta.branch, GeometryStatus::InvalidInput);
                    continue;
                }
                slot.check_limits(self.constraints().as_ref(), &after);
                if before.into_iter().zip(after).any(|(a, b)| {
                    (a - b).abs() > ANGULAR_TOLERANCE
                        && glam::DQuat::from_rotation_z(a)
                            .angle_between(glam::DQuat::from_rotation_z(b))
                            > ANGULAR_TOLERANCE
                }) {
                    slot.meta.geometry = GeometryStatus::FailedPoseCheck;
                }
            }
        }
        results
    }

    fn inverse(&self, tcp: &Pose) -> Solutions {
        let mut solutions = self.robot.inverse(tcp);

        // Reversing the influence of driven joint in inverse kinematics
        solutions
            .iter_mut()
            .for_each(|x| x[self.coupled] += self.scaling * x[self.driven]);
        solutions
    }

    fn inverse_5dof(&self, tcp: &Pose, j6: f64) -> Solutions {
        let mut solutions = self.robot.inverse_5dof(tcp, j6);

        // Reversing the influence of driven joint in inverse kinematics
        solutions
            .iter_mut()
            .for_each(|x| x[self.coupled] += self.scaling * x[self.driven]);
        solutions
    }

    fn inverse_continuing_5dof(&self, tcp: &Pose, previous: &Joints) -> Solutions {
        let mut solutions = self
            .robot
            .inverse_continuing_5dof(tcp, &self.wrapped_reference(previous));

        // Reversing the influence of driven joint in inverse kinematics
        solutions
            .iter_mut()
            .for_each(|x| x[self.coupled] += self.scaling * x[self.driven]);
        solutions
    }

    fn inverse_continuing(&self, tcp: &Pose, previous: &Joints) -> Solutions {
        let mut solutions = self
            .robot
            .inverse_continuing(tcp, &self.wrapped_reference(previous));

        // Reversing the influence of driven joint in inverse kinematics
        solutions
            .iter_mut()
            .for_each(|x| x[self.coupled] += self.scaling * x[self.driven]);
        solutions
    }

    fn forward(&self, qs: &Joints) -> Pose {
        self.robot.forward(&self.wrapped_joints(qs))
    }

    fn forward_with_joint_poses(&self, joints: &Joints) -> [Pose; 6] {
        self.robot
            .forward_with_joint_poses(&self.wrapped_joints(joints))
    }

    fn constraints(&self) -> &Option<Constraints> {
        self.robot.constraints()
    }

    fn to_constraint_joints(&self, joints: &Joints) -> Joints {
        self.robot
            .to_constraint_joints(&self.wrapped_joints(joints))
    }

    fn from_constraint_joints(&self, joints: &Joints) -> Joints {
        let mut joints = self.robot.from_constraint_joints(joints);
        joints[self.coupled] += self.scaling * joints[self.driven];
        joints
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematic_traits::{J2, J3};
    use crate::kinematics_impl::OPWKinematics;
    use crate::parameters::opw_kinematics::Parameters;

    #[test]
    fn branch_rejects_invalid_couplings_and_joint_overflow() {
        let robot = Arc::new(OPWKinematics::new(Parameters::irb2400_10()));
        let joints = [0.0, 2.0, 0.3, 0.4, 0.5, 0.6];
        for (driven, coupled, scaling) in [
            (6, J3, 1.0),
            (J2, 6, 1.0),
            (J2, J2, 1.0),
            (J2, J3, f64::NAN),
            (J2, J3, f64::MAX),
        ] {
            let linkage = Parallelogram {
                robot: robot.clone(),
                driven,
                coupled,
                scaling,
            };
            assert_eq!(linkage.branch(&joints), None);
        }
    }

    #[test]
    fn ordered_ik_detects_a_coupled_angle_lost_to_roundoff() {
        let robot = Arc::new(OPWKinematics::new(Parameters::irb2400_10()));
        let target = robot.forward(&[0.1, 0.3, -0.4, 0.5, 0.6, -0.7]);
        let coupling = Parallelogram {
            robot,
            scaling: 1e30,
            driven: J2,
            coupled: J3,
        };
        let results = coupling.ik(&target, None);
        assert!(
            results
                .iter()
                .any(|slot| slot.meta.geometry == GeometryStatus::FailedPoseCheck)
        );
        for slot in results
            .iter()
            .filter(|slot| slot.meta.geometry == GeometryStatus::Verified)
        {
            assert!(coupling.forward(&slot.joints).angular_distance(target) <= ANGULAR_TOLERANCE);
        }
    }
}
