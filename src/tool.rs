//! Provides tool and base for the robot.
//! Both Tool and Base take arbitrary implementation of Kinematics and are such
//! implementations themselves. Hence, they can be cascaded, like base, having the robot,
//! that robot having a tool:
//!
//! ```
//! use std::sync::Arc;
//! use rs_opw_kinematics::glam::DVec3;
//! use rs_opw_kinematics::kinematic_traits::{Joints, Kinematics, Pose};
//! use rs_opw_kinematics::kinematics_impl::OPWKinematics;
//! use rs_opw_kinematics::parameters::opw_kinematics::Parameters;
//! let robot_alone = OPWKinematics::new(Parameters::staubli_tx2_160l());
//!
//! // Half meter high pedestal
//! let pedestal = 0.5;
//! let base_translation = Pose::from_translation(DVec3::new(0.0, 0.0, pedestal));
//!
//! let robot_with_base = rs_opw_kinematics::tool::Base {
//!   robot: Arc::new(robot_alone),
//!   base: base_translation,
//! };
//!
//! // Tool extends 1 meter in the Z direction, envisioning something like sword
//! let sword = 1.0;
//! let tool_translation = Pose::from_translation(DVec3::new(0.0, 0.0, sword));
//!
//! // Create the Tool instance with the transformation
//! let robot_complete = rs_opw_kinematics::tool::Tool {
//!   robot: Arc::new(robot_with_base),
//!   tool: tool_translation,
//! };
//!
//! let joints: Joints = [0.0, 0.1, 0.2, 0.3, 0.0, 0.5]; // Joints are alias of [f64; 6]
//! let tcp_pose: Pose = robot_complete.forward(&joints);
//! println!("The sword tip is at: {:?}", tcp_pose);
//! ```

use std::sync::Arc;

use glam::DVec3;

use crate::constraints::Constraints;
use crate::ik_result::{Branch, GeometryStatus, IKResult, IKResults};
use crate::kinematic_traits::{Joints, Kinematics, Pose, Solutions};

/// Defines the fixed tool that can be attached to the last joint (joint 6) of robot.
/// The tool moves with the robot, providing additional translation and, if needed,
/// rotation. The tool itself fully implements the Kinematics,
/// providing both inverse and forward kinematics for the robot with a tool (with
/// "pose" being assumed as the position and rotation of the tip of the tool (tool center point).
#[derive(Clone)]
pub struct Tool {
    pub robot: Arc<dyn Kinematics>, // The robot

    /// Transformation from the robot's tip joint to the tool's TCP.    
    pub tool: Pose,
}

/// Defines the fixed base that can hold the robot.
/// The base moves the robot to its installed location, providing also rotation if
/// required (physical robots work well and may be installed upside down, or at some
/// angle like 45 degrees). Base itself fully implements the Kinematics,
/// providing both inverse and forward kinematics for the robot on a base.
#[derive(Clone)]
pub struct Base {
    pub robot: Arc<dyn Kinematics>, // The robot

    /// Transformation from the world origin to the robots base.
    pub base: Pose,
}

impl Kinematics for Tool {
    fn branch(&self, joints: &Joints) -> Option<Branch> {
        self.robot.branch(joints)
    }

    fn ik(&self, tcp: &Pose, reference: Option<&Joints>) -> IKResults {
        if !tcp.is_valid() || !self.tool.is_valid() {
            return IKResult::empty_slots(GeometryStatus::InvalidInput);
        }
        // TCP = flange * tool. Compute the flange origin directly.
        let rotation = tcp.rotation * self.tool.rotation.inverse();
        let Ok(flange) =
            Pose::try_from_parts(tcp.translation - rotation * self.tool.translation, rotation)
        else {
            return IKResult::empty_slots(GeometryStatus::InvalidInput);
        };
        self.robot.ik(&flange, reference)
    }

    fn inverse(&self, tcp: &Pose) -> Solutions {
        self.robot.inverse(&(*tcp * self.tool.inverse()))
    }

    fn inverse_5dof(&self, tcp: &Pose, j6: f64) -> Solutions {
        self.robot.inverse_5dof(&(*tcp * self.tool.inverse()), j6)
    }

    fn inverse_continuing_5dof(&self, tcp: &Pose, previous: &Joints) -> Solutions {
        self.robot
            .inverse_continuing_5dof(&(*tcp * self.tool.inverse()), previous)
    }

    fn inverse_continuing(&self, tcp: &Pose, previous: &Joints) -> Solutions {
        self.robot
            .inverse_continuing(&(*tcp * self.tool.inverse()), previous)
    }

    fn forward(&self, qs: &Joints) -> Pose {
        // Calculate the pose of the tip joint using the robot's kinematics
        let tip_joint = self.robot.forward(qs);

        tip_joint * self.tool
    }

    /// Tool does not add transform to any joints. J6 stays where it was,
    /// and it is also the base transform for the tool. Tool's tip is
    /// the "robot pose", but this point does not have the object to render or
    /// check for collisions. Hence the pose of J6 is not longer TCP on inverse kinematics.
    fn forward_with_joint_poses(&self, joints: &Joints) -> [Pose; 6] {
        self.robot.forward_with_joint_poses(joints)
    }

    fn constraints(&self) -> &Option<Constraints> {
        self.robot.constraints()
    }

    fn to_constraint_joints(&self, joints: &Joints) -> Joints {
        self.robot.to_constraint_joints(joints)
    }

    fn from_constraint_joints(&self, joints: &Joints) -> Joints {
        self.robot.from_constraint_joints(joints)
    }
}

impl Kinematics for Base {
    fn branch(&self, joints: &Joints) -> Option<Branch> {
        self.robot.branch(joints)
    }

    fn ik(&self, tcp: &Pose, reference: Option<&Joints>) -> IKResults {
        let Some(local) = tcp.checked_relative_to(self.base) else {
            return IKResult::empty_slots(GeometryStatus::InvalidInput);
        };
        self.robot.ik(&local, reference)
    }

    fn inverse(&self, tcp: &Pose) -> Solutions {
        self.robot.inverse(&(self.base.inverse() * *tcp))
    }

    fn inverse_continuing(&self, tcp: &Pose, previous: &Joints) -> Solutions {
        self.robot
            .inverse_continuing(&(self.base.inverse() * *tcp), previous)
    }

    fn inverse_5dof(&self, tcp: &Pose, j6: f64) -> Solutions {
        self.robot.inverse_5dof(&(self.base.inverse() * *tcp), j6)
    }

    fn inverse_continuing_5dof(&self, tcp: &Pose, previous: &Joints) -> Solutions {
        self.robot
            .inverse_continuing_5dof(&(self.base.inverse() * *tcp), previous)
    }

    fn forward(&self, joints: &Joints) -> Pose {
        self.base * self.robot.forward(joints)
    }

    fn forward_with_joint_poses(&self, joints: &Joints) -> [Pose; 6] {
        // Compute the forward kinematics for the robot itself
        let mut poses = self.robot.forward_with_joint_poses(joints);

        // Apply the base transformation to each pose
        for pose in poses.iter_mut() {
            *pose = self.base * *pose;
        }

        poses
    }

    fn constraints(&self) -> &Option<Constraints> {
        self.robot.constraints()
    }

    fn to_constraint_joints(&self, joints: &Joints) -> Joints {
        self.robot.to_constraint_joints(joints)
    }

    fn from_constraint_joints(&self, joints: &Joints) -> Joints {
        self.robot.from_constraint_joints(joints)
    }
}

// Define the Cart (linear axis, prismatic joint) structure that can hold the robot.
// The cart is moving in parallel to Cartesian axis (x, y, z) and provides the forward kinematics.
// Same as joint positions for the robot, cart prismatic joints are not stored
// in this structure. The linear axis can be itself placed on the base.
#[derive(Clone)]
pub struct LinearAxis {
    robot: Arc<dyn Kinematics>,
    axis: u32,
    /// The base of the axis (not the robot on the axis)
    pub base: Pose,
}

/// A platform for a robot that can ride in x, y and z directions. This way it is less
/// restricted than LinearAxis but tasks focusing with moving in one dimension only
/// may prefer abstracting which dimension it is.
#[derive(Clone)]
pub struct Gantry {
    robot: Arc<dyn Kinematics>,
    /// The base of the gantry crane (not the robot on the gantry crane)
    pub base: Pose,
}

/// A platform for a robot that can ride in one of the x, y and z directions.
/// (a more focused version of the Gantry, intended for algorithms that focus with the single
/// direction variable.)
impl LinearAxis {
    // Compute the forward transformation including the cart's offset and the robot's kinematics
    pub fn forward(&self, distance: f64, joint_angles: &[f64; 6]) -> Pose {
        let cart_translation = match self.axis {
            0 => Pose::from_translation(DVec3::new(distance, 0.0, 0.0)),
            1 => Pose::from_translation(DVec3::new(0.0, distance, 0.0)),
            2 => Pose::from_translation(DVec3::new(0.0, 0.0, distance)),
            _ => panic!("Invalid axis index; must be 0 (x), 1 (y), or 2 (z)"),
        };
        let robot_pose = self.robot.forward(joint_angles);
        self.base * cart_translation * robot_pose
    }
}

impl Gantry {
    // Compute the forward transformation including the cart's offset and the robot's kinematics
    pub fn forward(&self, translation: &DVec3, joint_angles: &[f64; 6]) -> Pose {
        let robot_pose = self.robot.forward(joint_angles);
        self.base * Pose::from_translation(*translation) * robot_pose
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics_impl::OPWKinematics;
    use crate::parameters::opw_kinematics::Parameters;
    use std::f64::consts::PI;

    struct DelegationRobot;

    impl Kinematics for DelegationRobot {
        fn inverse(&self, _pose: &Pose) -> Solutions {
            panic!("not used")
        }

        fn inverse_continuing(&self, _pose: &Pose, _previous: &Joints) -> Solutions {
            panic!("Tool::inverse_continuing_5dof must not call inverse_continuing")
        }

        fn forward(&self, _qs: &Joints) -> Pose {
            panic!("not used")
        }

        fn inverse_5dof(&self, _pose: &Pose, _j6: f64) -> Solutions {
            panic!("not used")
        }

        fn inverse_continuing_5dof(&self, pose: &Pose, previous: &Joints) -> Solutions {
            assert_eq!(*previous, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
            assert_diff(
                &pose.translation,
                &DVec3::new(2.0, 2.0, 3.0),
                [0.0, 0.0, 0.0],
                1.0e-12,
            );
            vec![[6.0, 5.0, 4.0, 3.0, 2.0, 1.0]]
        }

        fn constraints(&self) -> &Option<Constraints> {
            &None
        }

        fn forward_with_joint_poses(&self, _joints: &Joints) -> [Pose; 6] {
            panic!("not used")
        }
    }

    pub(crate) fn assert_diff(a: &DVec3, b: &DVec3, expected_diff: [f64; 3], epsilon: f64) {
        let actual_diff = *a - *b;

        assert!(
            (actual_diff.x - expected_diff[0]).abs() <= epsilon,
            "X difference is not as expected: actual difference = {}, expected difference = {}",
            actual_diff.x,
            expected_diff[0]
        );
        assert!(
            (actual_diff.y - expected_diff[1]).abs() <= epsilon,
            "Y difference is not as expected: actual difference = {}, expected difference = {}",
            actual_diff.y,
            expected_diff[1]
        );
        assert!(
            (actual_diff.z - expected_diff[2]).abs() <= epsilon,
            "Z difference is not as expected: actual difference = {}, expected difference = {}",
            actual_diff.z,
            expected_diff[2]
        );
    }

    fn diff(
        robot_without: &dyn Kinematics,
        robot_with: &dyn Kinematics,
        joints: &[f64; 6],
    ) -> (Pose, Pose) {
        let tcp_without_tool = robot_without.forward(joints);
        let tcp_with_tool = robot_with.forward(joints);
        (tcp_without_tool, tcp_with_tool)
    }

    #[test]
    fn ordered_ik_rejects_malformed_targets_and_transform_overflow() {
        use crate::frame::{Frame, FrameTransform};

        let robot = Arc::new(DelegationRobot);
        let offset = Pose::from_translation(DVec3::new(-f64::MAX, 0.0, 0.0));
        let tool = Tool {
            robot: robot.clone(),
            tool: offset,
        };
        let base = Base {
            robot: robot.clone(),
            base: offset,
        };
        let frame = Frame {
            robot,
            frame: FrameTransform::from_pose(offset),
        };
        let malformed = Pose {
            translation: DVec3::ZERO,
            rotation: glam::DQuat::from_xyzw(0.0, 0.0, 0.0, 2.0),
        };
        let too_far = Pose::from_translation(DVec3::new(f64::MAX, 0.0, 0.0));
        for wrapper in [&tool as &dyn Kinematics, &base, &frame] {
            for target in [malformed, too_far] {
                assert!(
                    wrapper
                        .ik(&target, None)
                        .iter()
                        .all(|slot| slot.meta.geometry == GeometryStatus::InvalidInput)
                );
            }
        }
    }

    #[test]
    fn test_tool() {
        // Parameters for Staubli TX40 robot are assumed to be correctly set in OPWKinematics::new
        let robot_without_tool = OPWKinematics::new(Parameters::staubli_tx2_160l());

        // Tool extends 1 meter in the Z direction
        let tool_translation = Pose::from_translation(DVec3::new(0.0, 0.0, 1.0));

        // Create the Tool instance with the transformation
        let robot_with_tool = Tool {
            robot: Arc::new(robot_without_tool),
            tool: tool_translation,
        };

        // Joints are all at zero position
        let joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];

        let (tcp_without_tool, tcp_with_tool) =
            diff(&robot_without_tool, &robot_with_tool, &joints);
        assert_diff(
            &tcp_with_tool.translation,
            &tcp_without_tool.translation,
            [0., 0., 1.],
            1E-6,
        );

        // Rotating J6 by any angle should not change anything.
        // Joints are all at zero position
        let joints = [0.0, 0.0, 0.0, 0.0, 0.0, PI / 6.0];
        let (tcp_without_tool, tcp_with_tool) =
            diff(&robot_without_tool, &robot_with_tool, &joints);
        assert_diff(
            &tcp_with_tool.translation,
            &tcp_without_tool.translation,
            [0., 0., 1.],
            1E-6,
        );

        // Rotating J5 by 90 degrees result in offset
        let joints = [0.0, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let (tcp_without_tool, tcp_with_tool) =
            diff(&robot_without_tool, &robot_with_tool, &joints);
        assert_diff(
            &tcp_with_tool.translation,
            &tcp_without_tool.translation,
            [1.0, 0.0, 0.],
            1E-6,
        );

        // Rotate base joint around, sign must change.
        let joints = [PI, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let (tcp_without_tool, tcp_with_tool) =
            diff(&robot_without_tool, &robot_with_tool, &joints);
        assert_diff(
            &tcp_with_tool.translation,
            &tcp_without_tool.translation,
            [-1.0, 0.0, 0.],
            1E-6,
        );

        // Rotate base joint 90 degrees, must become Y
        let joints = [PI / 2.0, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let (tcp_without_tool, tcp_with_tool) =
            diff(&robot_without_tool, &robot_with_tool, &joints);
        assert_diff(
            &tcp_with_tool.translation,
            &tcp_without_tool.translation,
            [0.0, 1.0, 0.],
            1E-6,
        );

        // Rotate base joint 45 degrees, must divide between X and Y
        let joints = [PI / 4.0, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let catet = 45.0_f64.to_radians().sin();
        let (tcp_without_tool, tcp_with_tool) =
            diff(&robot_without_tool, &robot_with_tool, &joints);
        assert_diff(
            &tcp_with_tool.translation,
            &tcp_without_tool.translation,
            [catet, catet, 0.],
            1E-6,
        );

        // Rotate base joint 45 degrees, must divide between X and Y, and also raise 45 deg up
        let joints = [PI / 4.0, 0.0, 0.0, 0.0, PI / 4.0, 0.0];
        let (tcp_without_tool, tcp_with_tool) =
            diff(&robot_without_tool, &robot_with_tool, &joints);
        assert_diff(
            &tcp_with_tool.translation,
            &tcp_without_tool.translation,
            [0.5, 0.5, 2.0_f64.sqrt() / 2.0],
            1E-6,
        );
    }

    #[test]
    fn tool_inverse_continuing_5dof_delegates_to_wrapped_5dof_solver() {
        let robot_with_tool = Tool {
            robot: Arc::new(DelegationRobot),
            tool: Pose::from_translation(DVec3::new(1.0, 0.0, 0.0)),
        };
        let tcp = Pose::from_translation(DVec3::new(3.0, 2.0, 3.0));
        let previous = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];

        let solutions = robot_with_tool.inverse_continuing_5dof(&tcp, &previous);

        assert_eq!(solutions, vec![[6.0, 5.0, 4.0, 3.0, 2.0, 1.0]]);
    }

    #[test]
    fn test_base() {
        // Parameters for Staubli TX40 robot are assumed to be correctly set in OPWKinematics::new
        let robot_without_base = OPWKinematics::new(Parameters::staubli_tx2_160l());

        // 1 meter high pedestal
        let base_translation = Pose::from_translation(DVec3::new(0.0, 0.0, 1.0));

        let robot_with_base = Base {
            robot: Arc::new(robot_without_base),
            base: base_translation,
        };

        // Joints are all at zero position
        let joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];

        let (tcp_without_base, tcp_with_base) =
            diff(&robot_without_base, &robot_with_base, &joints);
        assert_diff(
            &tcp_with_base.translation,
            &tcp_without_base.translation,
            [0., 0., 1.],
            1E-6,
        );

        // Rotate base joint around, sign must not change.
        let joints = [PI / 3.0, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let (tcp_without_base, tcp_with_base) =
            diff(&robot_without_base, &robot_with_base, &joints);
        assert_diff(
            &tcp_with_base.translation,
            &tcp_without_base.translation,
            [0.0, 0.0, 1.0],
            1E-6,
        );
    }

    #[test]
    fn test_linear_axis_forward() {
        let robot_without_base = OPWKinematics::new(Parameters::staubli_tx2_160l());
        let base_translation = Pose::from_translation(DVec3::new(0.1, 0.2, 0.3));

        let cart = LinearAxis {
            robot: Arc::new(robot_without_base),
            axis: 1,
            base: base_translation,
        };

        let joint_angles = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let result = cart.forward(7.0, &joint_angles);

        assert_eq!(
            result.translation.y,
            robot_without_base.forward(&joint_angles).translation.y + 7.0 + 0.2
        );
    }

    #[test]
    fn test_gantry_forward() {
        let robot_without_base = OPWKinematics::new(Parameters::staubli_tx2_160l());

        let base_translation = Pose::from_translation(DVec3::new(0.1, 0.2, 0.3));

        let gantry = Gantry {
            robot: Arc::new(robot_without_base),
            base: base_translation,
        };

        let joint_angles = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let r = gantry
            .forward(&DVec3::new(7.0, 8.0, 9.0), &joint_angles)
            .translation;

        let alone = robot_without_base.forward(&joint_angles).translation;

        // Gantry riding plus gantry base.
        assert_eq!(r.x, alone.x + 7.1);
        assert_eq!(r.y, alone.y + 8.2);
        assert_eq!(r.z, alone.z + 9.3);
    }

    /// Complete test that includes robot on linear axis, standing on the base and equipped
    /// witht he tool.
    #[test]
    fn test_complete_robot() {
        fn diff(
            alone: &dyn Kinematics,
            riding: &LinearAxis,
            axis: f64,
            joints: &[f64; 6],
        ) -> (Pose, Pose) {
            let tcp_alone = alone.forward(joints);
            let tcp = riding.forward(axis, joints);
            (tcp_alone, tcp)
        }

        let robot_alone = OPWKinematics::new(Parameters::staubli_tx2_160l());

        // Half meter high pedestal
        let pedestal = 0.5;
        let base_translation = Pose::from_translation(DVec3::new(0.0, 0.0, pedestal));

        let robot_with_base = Base {
            robot: Arc::new(robot_alone),
            base: base_translation,
        };

        // Tool extends 1 meter in the Z direction, envisioning something like sword
        let sword = 1.0;
        let tool_translation = Pose::from_translation(DVec3::new(0.0, 0.0, sword));

        // Create the Tool instance with the transformation
        let robot_complete = Tool {
            robot: Arc::new(robot_with_base),
            tool: tool_translation,
        };

        // Gantry is based with 0.75 horizontal offset along y
        let gantry_base = 0.75;
        let gantry_translation = Pose::from_translation(DVec3::new(0.0, gantry_base, 0.0));

        let riding_robot = LinearAxis {
            robot: Arc::new(robot_complete),
            axis: 0,
            base: gantry_translation,
        };

        // Joints are all at zero position
        let joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let axis = 0.0;

        let (tcp_alone, tcp) = diff(&robot_alone, &riding_robot, axis, &joints);
        assert_diff(
            &tcp.translation,
            &tcp_alone.translation,
            [0., gantry_base, pedestal + sword],
            1E-6,
        );

        // Rotating J6 by any angle should not change anything.
        // Joints are all at zero position
        let joints = [0.0, 0.0, 0.0, 0.0, 0.0, PI / 6.0];
        let (tcp_alone, tcp) = diff(&robot_alone, &riding_robot, axis, &joints);
        assert_diff(
            &tcp.translation,
            &tcp_alone.translation,
            [0., gantry_base, pedestal + sword],
            1E-6,
        );

        // Rotating J5 by 90 degrees result in offset horizontally for the sword.
        let joints = [0.0, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let (tcp_alone, tcp) = diff(&robot_alone, &riding_robot, axis, &joints);
        assert_diff(
            &tcp.translation,
            &tcp_alone.translation,
            [sword, gantry_base, pedestal],
            1E-6,
        );

        // Rotate base joint around, sign for the sword must change.
        let joints = [PI, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let (tcp_alone, tcp) = diff(&robot_alone, &riding_robot, axis, &joints);
        assert_diff(
            &tcp.translation,
            &tcp_alone.translation,
            [-sword, gantry_base, pedestal],
            1E-6,
        );

        // Rotate base joint 90 degrees, swords contributes to Y now
        let joints = [PI / 2.0, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let (tcp_alone, tcp) = diff(&robot_alone, &riding_robot, axis, &joints);
        assert_diff(
            &tcp.translation,
            &tcp_alone.translation,
            [0.0, gantry_base + sword, pedestal],
            1E-6,
        );

        // Rotate base joint 45 degrees, the effect of sword must divide between X and Y
        let joints = [PI / 4.0, 0.0, 0.0, 0.0, PI / 2.0, 0.0];
        let catet = 45.0_f64.to_radians().sin();
        let (tcp_alone, tcp) = diff(&robot_alone, &riding_robot, axis, &joints);
        assert_diff(
            &tcp.translation,
            &tcp_alone.translation,
            [catet, catet + gantry_base, pedestal],
            1E-6,
        );

        // Rotate base joint 45 degrees, must divide between X and Y, and also raise 45 deg up
        let joints = [PI / 4.0, 0.0, 0.0, 0.0, PI / 4.0, 0.0];
        let (tcp_alone, tcp) = diff(&robot_alone, &riding_robot, axis, &joints);
        assert_diff(
            &tcp.translation,
            &tcp_alone.translation,
            [
                sword * 0.5,
                sword * 0.5 + gantry_base,
                sword * 2.0_f64.sqrt() / 2.0 + pedestal,
            ],
            1E-6,
        );

        // Ride the gantry 10 meters along x.
        let ride = 10.0;
        let tcp_translation = riding_robot.forward(ride, &joints).translation;
        assert_diff(
            &tcp_translation,
            &tcp_alone.translation,
            [
                sword * 0.5 + ride,
                sword * 0.5 + gantry_base,
                sword * 2.0_f64.sqrt() / 2.0 + pedestal,
            ],
            1E-6,
        );
    }
}
