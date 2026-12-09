//! Defines a structure that combines the kinematic model of a robot with its geometrical shape.
//! This struct provides both the kinematic functionality for computing joint positions and
//! the physical structure used for collision detection and other geometric calculations.

use crate::collisions::{BaseBody, CheckMode, CollisionBody, RobotBody, SafetyDistances};
use crate::constraints::Constraints;
use crate::ik_result::{Branch, IKResults};
use crate::kinematic_traits::{J6, Joints, Kinematics, Pose, Solutions};
use crate::kinematics_impl::OPWKinematics;
use crate::parameters::opw_kinematics::Parameters;
use crate::pose::Pose32;
use crate::tool::{Base, Tool};
use parry3d::shape::TriMesh;
use std::sync::Arc;

/// Struct that combines the kinematic model of a robot with its geometrical shape.
/// This struct provides both the kinematic functionality for computing joint positions and
/// the physical structure used for collision detection and other geometric calculations.
pub struct KinematicsWithShape {
    /// The kinematic model of the robot, typically used to compute forward and inverse kinematics.
    /// This is an abstract trait (`Kinematics`), allowing for different implementations of kinematic models.
    pub kinematics: Arc<dyn Kinematics>,

    /// The physical structure of the robot, represented by its joint geometries.
    /// This `RobotBody` contains information about the geometrical shapes of the joints
    /// and provides functionality for collision detection.
    pub body: RobotBody,
}

impl KinematicsWithShape {
    /// Constructs a new `KinematicsWithShape` instance for a 6DOF robot.
    /// This method consumes all parameters, moving them inside the robot.
    /// This is important for meshes that are bulky.
    ///
    /// # Parameters
    ///
    /// * `opw_parameters` - OPW parameters defining this robot
    ///
    /// * `constraints`: joint constraint limits
    ///
    /// * `joint_meshes` - An array of [`TriMesh; 6`] representing the meshes for each joint's body.
    ///
    /// * `base_mesh` - The mesh of the robot base.
    /// * `base_transform` - The transform to apply to the base mesh. This transform brings
    ///   the robot into its intended location inside the robotic cell.
    ///
    /// * `tool_mesh` - The mesh of the robot's tool, which will also be checked for collisions.
    /// * `tool_transform` - The transform to apply to the tool mesh. It defines the location
    ///   of the "action point" of the robot whose location and rotation (pose) is the pose
    ///   for direct and inverse kinematics calls.
    ///
    /// * `collision_environment` - A vector of collision objects represented by `CollisionBody`,
    ///   where each object includes a mesh and its transform.
    ///
    /// * `first_pose_only` - As collision check may be expensive, check if we need multiple
    ///   checked solutions if inverse kinematics, or the first (best) is enough
    ///
    /// # Returns
    ///
    /// A `KinematicsWithShape` instance with defined kinematic structure and shapes for collision detection.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        opw_parameters: Parameters,
        constraints: Constraints,
        joint_meshes: [TriMesh; 6],
        base_mesh: TriMesh,
        base_transform: Pose,
        tool_mesh: TriMesh,
        tool_transform: Pose,
        collision_environment: Vec<CollisionBody>,
        first_collision_only: bool,
    ) -> Self {
        KinematicsWithShape {
            kinematics: Arc::new(Self::create_robot_with_base_and_tool(
                base_transform,
                tool_transform,
                opw_parameters,
                constraints,
            )),
            body: RobotBody {
                joint_meshes,
                base: Some(BaseBody {
                    mesh: base_mesh,
                    base_pose: base_transform.to_f32(),
                }),
                tool: Some(tool_mesh),
                collision_environment,
                safety: SafetyDistances::standard(if first_collision_only {
                    CheckMode::FirstCollisionOnly
                } else {
                    CheckMode::AllCollsions
                }),
            },
        }
    }

    /// Constructs a new `KinematicsWithShape` instance for a 6DOF robot.
    /// This method consumes all parameters, moving them inside the robot.
    /// This is important for meshes that are bulky.
    ///
    /// # Parameters
    ///
    /// * `opw_parameters` - OPW parameters defining this robot
    ///
    /// * `constraints`: joint constraint limits
    ///
    /// * `joint_meshes` - An array of [`TriMesh; 6`] representing the meshes for each joint's body.
    ///
    /// * `base_mesh` - The mesh of the robot base.
    /// * `base_transform` - The transform to apply to the base mesh. This transform brings
    ///   the robot into its intended location inside the robotic cell.
    ///
    /// * `tool_mesh` - The mesh of the robot's tool, which will also be checked for collisions.
    /// * `tool_transform` - The transform to apply to the tool mesh. It defines the location
    ///   of the "action point" of the robot whose location and rotation (pose) is the pose
    ///   for direct and inverse kinematics calls.
    ///
    /// * `collision_environment` - A vector of collision objects represented by `CollisionBody`,
    ///   where each object includes a mesh and its transform.
    ///
    /// * `safety` - defines the minimal allowed distances between collision objects
    ///   and specifies other details on how collisions are checked. In practice
    ///   robot must stay at some safe distance from collision objects rather than touching them.
    ///
    /// # Returns
    ///
    /// A `KinematicsWithShape` instance with defined kinematic structure and shapes for collision detection.
    #[allow(clippy::too_many_arguments)]
    pub fn with_safety(
        opw_parameters: Parameters,
        constraints: Constraints,
        joint_meshes: [TriMesh; 6],
        base_mesh: TriMesh,
        base_transform: Pose,
        tool_mesh: TriMesh,
        tool_transform: Pose,
        collision_environment: Vec<CollisionBody>,
        safety: SafetyDistances,
    ) -> Self {
        KinematicsWithShape {
            kinematics: Arc::new(Self::create_robot_with_base_and_tool(
                base_transform,
                tool_transform,
                opw_parameters,
                constraints,
            )),
            body: RobotBody {
                joint_meshes,
                base: Some(BaseBody {
                    mesh: base_mesh,
                    base_pose: base_transform.to_f32(),
                }),
                tool: Some(tool_mesh),
                collision_environment,
                safety,
            },
        }
    }

    fn create_robot_with_base_and_tool(
        base_transform: Pose,
        tool_transform: Pose,
        opw_parameters: Parameters,
        constraints: Constraints,
    ) -> Tool {
        let plain_robot = OPWKinematics::new_with_constraints(opw_parameters, constraints);

        let robot_with_base = Base {
            robot: Arc::new(plain_robot),
            base: base_transform,
        };

        Tool {
            robot: Arc::new(robot_with_base),
            tool: tool_transform,
        }
    }
}

/// Struct representing a robot with positioned joints.
/// It contains a vector of references to `PositionedJoint`, where each joint has its precomputed global transform.
///
/// This struct is useful when performing operations that require knowing the precomputed positions and orientations
/// of all the joints in the robot, such as forward kinematics, inverse kinematics, and collision detection.
pub struct PositionedRobot<'a> {
    /// A vector of references to `PositionedJoint`, representing the joints and their precomputed transforms.
    pub joints: Vec<PositionedJoint<'a>>,
    pub tool: Option<PositionedJoint<'a>>,
    pub environment: Vec<&'a CollisionBody>,
}

/// Struct representing a positioned joint, which consists of a reference to a `JointBody`
/// and its precomputed combined transform. This is the global transform of the joint combined with
/// the local transforms of the collision shapes within the joint.
///
/// This struct simplifies access to the final world-space transform of the joint's shapes.
pub struct PositionedJoint<'a> {
    /// A reference to the associated `JointBody` that defines the shapes and collision behavior of the joint.
    pub joint_body: &'a TriMesh,

    /// The combined rigid transform representing the precomputed global position
    /// and orientation of the joint in the world space.
    pub transform: Pose32,
}

impl KinematicsWithShape {
    /// Method to compute and return a `PositionedRobot` from the current `RobotBody` and a set of joint positions.
    ///
    /// This method uses the forward kinematics to compute the global transforms of each joint
    /// and then creates the corresponding `PositionedJoint` instances, which are collected into a `PositionedRobot`.
    ///
    /// # Arguments
    ///
    /// * `joint_positions` - A reference to the joint values (angles/positions) to compute the forward kinematics.
    ///
    /// # Returns
    ///
    /// * A new instance of `PositionedRobot` containing the positioned joints with precomputed transforms.
    pub fn positioned_robot(&self, joint_positions: &Joints) -> PositionedRobot<'_> {
        // Compute the global transforms for each joint using forward kinematics
        let global_transforms: [Pose32; 6] = self
            .kinematics
            .forward_with_joint_poses(joint_positions)
            .map(|pose| pose.to_f32());

        // Create a vector of PositionedJoints without mut
        let positioned_joints: Vec<PositionedJoint> = self
            .body
            .joint_meshes
            .iter()
            .enumerate()
            .map(|(i, joint_body)| PositionedJoint {
                joint_body,
                transform: global_transforms[i],
            })
            .collect();

        // Return the PositionedRobot with all the positioned joints
        let positioned_tool = self.body.tool.as_ref().map(|tool| PositionedJoint {
            joint_body: tool,
            transform: global_transforms[J6], // TCP pose
        });

        // Convert to vector of references
        let referenced_environment = self.body.collision_environment.iter().collect();

        PositionedRobot {
            joints: positioned_joints,
            tool: positioned_tool,
            environment: referenced_environment,
        }
    }
}

impl KinematicsWithShape {
    /// Remove solutions that are reported as result the robot colliding with self or
    /// environment. Only retain non-colliding solutions. If safety distances are specified
    /// with the distance, also discards solutions where robot comes too close to
    /// collision rather than collides.
    pub(crate) fn remove_collisions(&self, solutions: Solutions) -> Solutions {
        let mut filtered_solutions = Vec::with_capacity(solutions.len());
        for solution in solutions {
            if !self.body.collides(&solution, self.kinematics.as_ref()) {
                filtered_solutions.push(solution);
            }
        }
        filtered_solutions
    }

    /// Check for collisions for the given joint position. Both self-collisions and collisions
    /// with environment are checked. This method simply returns true (if collides) or false (if not)
    // If safety distances are specified, also returns true for solutions where robot comes
    // too close to collision rather than collides.
    pub fn collides(&self, joints: &Joints) -> bool {
        self.body.collides(joints, self.kinematics.as_ref())
    }

    /// Return non colliding offsets, tweaking each joint plus minus either side, either into
    /// 'to' or into 'from'. This is required for planning algorithms like A*. We can do
    ///  less collision checks as we only need to check the joint branch of the robot we moved.
    // If safety distances are specified, also discards solutions where robot comes
    // too close to collision rather than collides.
    pub fn non_colliding_offsets(&self, joints: &Joints, from: &Joints, to: &Joints) -> Solutions {
        self.body
            .non_colliding_offsets(joints, from, to, self.kinematics.as_ref())
    }

    /// Provide details about he collision, who with whom collides or comes too near.
    /// Depending on if the RobotBody has been configured for complete check,
    /// either all collisions or only the first found colliding pair
    /// is returned.
    pub fn collision_details(&self, joints: &Joints) -> Vec<(usize, usize)> {
        self.body
            .collision_details(joints, self.kinematics.as_ref())
    }

    /// Allows overriding collision check with the custom instance of safety distance.
    /// This is needed when the safety configuration is adaptive/dynamic rather than fixed.    
    pub fn near(&self, joints: &Joints, safety: &SafetyDistances) -> Vec<(usize, usize)> {
        self.body.near(joints, self.kinematics.as_ref(), safety)
    }
}

impl Kinematics for KinematicsWithShape {
    fn branch(&self, joints: &Joints) -> Option<Branch> {
        self.kinematics.branch(joints)
    }

    /// Returns all analytical branches, including configurations that may collide.
    /// Call [`Self::collides`] on a verified slot to check its scene clearance.
    fn ik(&self, pose: &Pose, reference: Option<&Joints>) -> IKResults {
        self.kinematics.ik(pose, reference)
    }

    /// Delegates call to underlying Kinematics, but will filter away colliding poses
    fn inverse(&self, pose: &Pose) -> Solutions {
        let solutions = self.kinematics.inverse(pose);
        self.remove_collisions(solutions)
    }

    /// Delegates call to underlying Kinematics, but will filter away colliding poses
    fn inverse_continuing(&self, pose: &Pose, previous: &Joints) -> Solutions {
        let solutions = self.kinematics.inverse_continuing(pose, previous);
        self.remove_collisions(solutions)
    }

    fn forward(&self, qs: &Joints) -> Pose {
        self.kinematics.forward(qs)
    }

    /// Delegates call to underlying Kinematics, but will filter away colliding poses
    fn inverse_5dof(&self, pose: &Pose, j6: f64) -> Solutions {
        let solutions = self.kinematics.inverse_5dof(pose, j6);
        self.remove_collisions(solutions)
    }

    /// Delegates call to underlying Kinematics, but will filter away colliding poses
    fn inverse_continuing_5dof(&self, pose: &Pose, prev: &Joints) -> Solutions {
        let solutions = self.kinematics.inverse_continuing_5dof(pose, prev);
        self.remove_collisions(solutions)
    }

    fn constraints(&self) -> &Option<Constraints> {
        self.kinematics.constraints()
    }

    fn to_constraint_joints(&self, joints: &Joints) -> Joints {
        self.kinematics.to_constraint_joints(joints)
    }

    fn from_constraint_joints(&self, joints: &Joints) -> Joints {
        self.kinematics.from_constraint_joints(joints)
    }

    fn forward_with_joint_poses(&self, joints: &Joints) -> [Pose; 6] {
        self.kinematics.forward_with_joint_poses(joints)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ik_result::GeometryStatus;
    use glam::{DQuat, DVec3};
    use parry3d::math::Vector;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn ordered_ik_preserves_branches_whose_flange_hits_an_obstacle() {
        let robot = Arc::new(OPWKinematics::new(Parameters::irb2400_10()));
        let target = robot.forward(&[0.2, 0.3, -0.4, 0.5, 0.6, -0.7]);
        // The obstacle crosses the flange triangle at its center for every solution.
        let mesh = TriMesh::new(
            vec![
                Vector::new(-0.1, -0.1, 0.0),
                Vector::new(0.1, -0.1, 0.0),
                Vector::new(0.0, 0.1, 0.0),
            ],
            vec![[0, 1, 2]],
        )
        .unwrap();
        let obstacle = target * Pose::from_parts(DVec3::ZERO, DQuat::from_rotation_x(FRAC_PI_2));
        let shaped = KinematicsWithShape {
            kinematics: robot,
            body: RobotBody {
                joint_meshes: std::array::from_fn(|_| mesh.clone()),
                base: None,
                tool: None,
                collision_environment: vec![CollisionBody {
                    mesh,
                    pose: obstacle.to_f32(),
                }],
                safety: SafetyDistances::standard(CheckMode::FirstCollisionOnly),
            },
        };
        let slots = shaped.ik(&target, None);
        let verified: Vec<_> = slots
            .iter()
            .filter(|slot| slot.meta.geometry == GeometryStatus::Verified)
            .collect();
        assert!(!verified.is_empty());
        for slot in verified {
            assert!(shaped.collides(&slot.joints));
            assert_eq!(shaped.branch(&slot.joints), Some(slot.meta.branch));
        }
        assert!(shaped.inverse(&target).is_empty());
    }
}
