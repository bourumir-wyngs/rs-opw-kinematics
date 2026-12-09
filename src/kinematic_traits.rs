//! Defines traits for direct and inverse kinematics.

use crate::constraints::Constraints;
use crate::ik_result::{Branch, GeometryStatus, IKResult, IKResults};

/// Pose of the robot TCP. It contains a Cartesian position and a unit rotation quaternion.
///
/// The fields are public for direct access. Constructors normalize the rotation; if you mutate the
/// rotation field directly, keep it as a finite, normalized quaternion.
/// ```
/// use rs_opw_kinematics::glam::{DQuat, DVec3};
/// use rs_opw_kinematics::kinematic_traits::Pose;
///
/// let translation = DVec3::new(1.0, 0.0, 0.0);
/// let rotation = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2);
/// let transform = Pose::from_parts(translation, rotation);
/// ```
pub use crate::pose::Pose;

/// Six rotary joints of the robot with angles in radians.
pub type Joints = [f64; 6];

// Define indices for easier reading (numbering in array starts from 0 and this one-off is
// contra - intuitive)
pub const J1: usize = 0;
pub const J2: usize = 1;
pub const J3: usize = 2;
pub const J4: usize = 3;
pub const J5: usize = 4;
pub const J6: usize = 5;

/// The number for the robot tool in collision report
pub const J_TOOL: usize = 100;

/// The robot base joint
pub const J_BASE: usize = 101;

/// Starting index for collision_environment entries in collision pairs
pub const ENV_START_IDX: usize = 1000;

/// For providing singularity - proof solution when the previous value is not known.
/// Joints that take arbitrary angles will take angles as close to 0 as possible:
/// let solutions = kinematics.inverse_continuing(&pose, &JOINTS_AT_ZERO);
pub const JOINTS_AT_ZERO: Joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];

/// Special value that can be used with inverse_continuing, indicating that there
/// are not previous joint value, but returned joints must be sorted to be as
/// close as possible to the centers of the constraints. If no constrains are set,
/// zeroes are assumed.
pub const CONSTRAINT_CENTERED: Joints = [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0];

/// For providing solutions. As invalid solutions are discarded,
/// this is a variable length vector (may be empty if robot cannot reach the
/// given point).
pub type Solutions = Vec<Joints>;

/// Builds a kinematics solver from a robot's parameters.
///
/// ```
/// use rs_opw_kinematics::constraints::{BY_PREV, Constraints};
/// use rs_opw_kinematics::kinematic_traits::{Kinematics, RobotBuilder};
/// use rs_opw_kinematics::parameters::opw_kinematics::Parameters;
///
/// let parameters = Parameters::igus_rebel();
/// assert!(parameters.build_ik(None).constraints().is_none());
///
/// let limits = Constraints::new([-1.0; 6], [1.0; 6], BY_PREV);
/// let robot = parameters.build_ik(Some(limits));
/// let constraints = robot.constraints().as_ref().unwrap();
/// assert!(constraints.compliant(&[0.0; 6]));
/// assert!(!constraints.compliant(&[2.0; 6]));
/// ```
pub trait RobotBuilder {
    /// The solver produced by this builder.
    type Engine: Kinematics;

    /// Builds a solver with optional joint constraints.
    fn build_ik(&self, constraints: Option<Constraints>) -> Self::Engine;
}

/// Defines agreed functionality of direct and inverse kinematics.
pub trait Kinematics: Send + Sync {
    /// Identifies the shoulder, elbow and wrist branch of the supplied joint angles.
    /// Six-axis OPW robots classify the angles directly in model coordinates.
    /// Joint limits and the collision scene do not affect the branch.
    ///
    /// Where two roots coincide to numerical precision, the corresponding component
    /// is `First` for the shoulder, `Positive` for the elbow, or `Principal` for the wrist.
    /// Returns `None` for non-finite joints or when the model cannot classify them.
    /// The default implementation and five-axis OPW models return `None`.
    ///
    /// ```
    /// use rs_opw_kinematics::ik_result::{Branch, Elbow, Shoulder, Wrist};
    /// use rs_opw_kinematics::kinematic_traits::Kinematics;
    /// use rs_opw_kinematics::kinematics_impl::OPWKinematics;
    /// use rs_opw_kinematics::parameters::opw_kinematics::Parameters;
    ///
    /// let robot = OPWKinematics::new(Parameters::irb2400_10());
    /// let joints = [0.2, 0.1, -0.4, 0.3, -0.7, -0.2];
    /// let branch = robot.branch(&joints).unwrap();
    /// assert_eq!(branch, Branch::new(Shoulder::First, Elbow::Positive, Wrist::Flipped));
    /// ```
    fn branch(&self, _joints: &Joints) -> Option<Branch> {
        None
    }

    /// Solves a six-axis pose and returns all eight OPW branches in fixed order.
    /// Use `results[branch.index()]` to read the same shoulder, elbow and wrist
    /// choice across calls. Missing roots and joint-limit violations keep their slots.
    ///
    /// Pass `None` to choose representatives using the joint-limit centers (zero
    /// for unconstrained joints). With `Some(&previous)`, the solver can select
    /// whole turns and resolve free angles near those joints. Both calls return
    /// the same branch order. A supplied reference must contain six finite angles.
    ///
    /// A slot with [`GeometryStatus::Verified`] reproduces the target pose.
    /// Inspect its limit diagnostics to decide whether the joints are usable.
    /// Collision checks are separate. Five-axis OPW models and implementations
    /// that use this method's default return [`GeometryStatus::Unsupported`] in
    /// every slot.
    ///
    /// ```
    /// use rs_opw_kinematics::ik_result::{Branch, Elbow, GeometryStatus, Shoulder, Wrist};
    /// use rs_opw_kinematics::kinematic_traits::Kinematics;
    /// use rs_opw_kinematics::kinematics_impl::OPWKinematics;
    /// use rs_opw_kinematics::parameters::opw_kinematics::Parameters;
    ///
    /// let robot = OPWKinematics::new(Parameters::irb2400_10());
    /// let previous = [0.2, 0.1, -0.4, 0.3, 0.7, -0.2];
    /// let pose = robot.forward(&previous);
    /// let branch = Branch::new(Shoulder::First, Elbow::Positive, Wrist::Principal);
    /// let results = robot.ik(&pose, Some(&previous));
    /// let slot = &results[branch.index()];
    /// assert_eq!(slot.meta.geometry, GeometryStatus::Verified);
    /// assert!(slot.meta.limits.violated().is_empty());
    /// ```
    fn ik(&self, _pose: &Pose, _reference: Option<&Joints>) -> IKResults {
        IKResult::empty_slots(GeometryStatus::Unsupported)
    }

    /// Find inverse kinematics (joint position) for this glam-backed f64 pose.
    /// At wrist singularities, OPWKinematics prefers J4/J6 values near the
    /// constraint centers, or zeros when no constraints are set.
    /// For a joint with absolute travel limits, it selects an equivalent turn
    /// inside the interval, nearest its midpoint.
    /// All returned solutions are cross-checked with forward kinematics and
    /// valid.
    fn inverse(&self, pose: &Pose) -> Solutions;

    /// Find inverse kinematics (joint position) for this glam-backed f64 pose.
    /// At wrist singularities, choose J4/J6 values near the previous joints
    /// while preserving the requested pose.
    /// Use CONSTRAINT_CENTERED as previous if there is no previous position but we prefer
    /// to be as close to the center of constraints (or zeroes if not set) as
    /// possible. "Previous" can be in a wide range, say 90000 degrees.
    /// When a joint has absolute travel limits, OPWKinematics selects its
    /// nearest equivalent turn within those stops.
    /// OPWKinematics rejects non-finite references after resolving the sentinel
    /// and validates the final angles after restoring their turns. Extremely
    /// large finite references may yield no solutions if f64 precision is
    /// insufficient to preserve the requested pose.
    fn inverse_continuing(&self, pose: &Pose, previous: &Joints) -> Solutions;

    /// Find forward kinematics (glam-backed f64 pose from joint positions).
    /// For 5 DOF robot, the rotation of the joint 6 should normally be 0.0
    /// but some other value can be given, meaning the tool is mounted with
    /// fixed rotation offset.
    ///
    /// # Panics
    ///
    /// [`OPWKinematics`](crate::kinematics_impl::OPWKinematics) panics if the
    /// computed pose is invalid, including when finite joint angles overflow
    /// intermediate calculations. Use
    /// [`OPWKinematics::try_forward`](crate::kinematics_impl::OPWKinematics::try_forward)
    /// to receive a [`PoseError`](crate::pose::PoseError) instead.
    fn forward(&self, qs: &Joints) -> Pose;

    /// Calculates the inverse kinematics for a robot while ignoring the rotation
    /// around joint 6. The position of the tool center point remains precise,
    /// but the rotation is approximate (rotation around the tool axis is ignored).
    /// The return value for joint 6 is set according to the provided parameter.
    /// OPWKinematics rejects a non-finite fixed joint 6 value.
    /// This method is significantly faster
    fn inverse_5dof(&self, pose: &Pose, j6: f64) -> Solutions;

    /// Calculates the inverse kinematics for a robot while ignoring the rotation
    /// around joint 6. The position of the tool center point remains precise,
    /// but the rotation is approximate (rotation around the tool axis is ignored).
    /// The return value for joint 6 is set based on the previous joint values.
    /// OPWKinematics applies the same reference checks as `inverse_continuing`
    /// and validates the final tool position and direction, allowing tool roll.
    /// This method is significantly faster
    fn inverse_continuing_5dof(&self, pose: &Pose, prev: &Joints) -> Solutions;

    /// Returns constraints under what the solver is operating.
    /// These limits apply to [`Self::to_constraint_joints`], which can differ
    /// from the public joint coordinates when joints are coupled. Convert samples
    /// from these limits with [`Self::from_constraint_joints`] before using them.
    fn constraints(&self) -> &Option<Constraints>;

    /// Converts public joint coordinates to the coordinates used by [`Self::constraints`].
    /// The default is identity. Wrappers with coupled joints must override both
    /// conversion methods; wrappers that only transform poses must forward them.
    /// The conversions must be mutually inverse affine maps without angle
    /// normalization, so straight segments and requested turns are preserved.
    fn to_constraint_joints(&self, joints: &Joints) -> Joints {
        *joints
    }

    /// Converts constraint coordinates back to public joint coordinates.
    /// See [`Self::to_constraint_joints`] for the conversion contract.
    #[allow(clippy::wrong_self_convention)]
    fn from_constraint_joints(&self, joints: &Joints) -> Joints {
        *joints
    }

    /// Computes the forward kinematics for a 6-DOF robotic arm and returns an array of poses
    /// representing the position and orientation of each joint, including the final end-effector.
    ///
    /// The function calculates the transformation for each joint in the robotic arm using the joint
    /// angles (in radians) and the kinematic parameters of the robot (link lengths and offsets).
    /// It returns an array of 6 poses: one for each joint and the end-effector.
    ///
    /// # Parameters
    /// - `self`: A reference to the kinematics model containing the geometric and joint-specific parameters.
    /// - `joints`: A reference to an array of joint angles (in radians) for the 6 joints of the robot.
    ///
    /// # Returns
    /// - An array of 6 `Pose` structures:
    ///   - Pose 1: The position and orientation of the base link.
    ///   - Pose 2: The position and orientation of link 1 (first joint).
    ///   - Pose 3: The position and orientation of link 2 (second joint).
    ///   - Pose 4: The position and orientation of link 3 (third joint).
    ///   - Pose 5: The position and orientation of link 4 (fourth joint), before applying any wrist offset.
    ///   - Pose 6: The position and orientation of the end-effector, including the wrist offset (`c4`).
    ///
    /// # Example
    /// ```
    /// use rs_opw_kinematics::kinematic_traits::Kinematics;
    /// use rs_opw_kinematics::kinematics_impl::OPWKinematics;
    /// use rs_opw_kinematics::parameters::opw_kinematics::Parameters;
    /// let parameters = Parameters {
    ///     a1: 0.150,
    ///     a2: 0.000,
    ///     b: 0.000,
    ///     c1: 0.550,
    ///     c2: 0.550,
    ///     c3: 0.600,
    ///     c4: 0.110,
    ///     offsets: [0.0; 6],  // No joint offsets
    ///     ..Parameters::new()
    /// };
    ///
    /// let joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];  // All joints straight up
    /// let kinematics = OPWKinematics::new(parameters);
    ///
    /// let poses = kinematics.forward_with_joint_poses(&joints);
    ///
    /// assert_eq!(poses.len(), 6);  // Should return 6 poses
    /// ```
    ///
    /// # Notes
    /// - The function applies the geometric parameters (like link lengths and joint offsets) and computes
    ///   each joint's position and orientation relative to the base frame.
    /// - The final pose (Pose 6) includes the `c4` offset, which accounts for the wrist length.    
    fn forward_with_joint_poses(&self, joints: &Joints) -> [Pose; 6];
}
