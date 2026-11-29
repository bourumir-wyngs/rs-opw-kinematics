use super::{
    UrdfAngle, bounded_solver_limits,
    chain_xml::{joint_path, read_path, robot_root},
    geometry::extract_geometry,
};
use crate::constraints::Constraints;
use crate::kinematic_traits::Pose;
use crate::kinematics_impl::OPWKinematics;
use crate::parameter_error::ParameterError;
use crate::parameters::opw_kinematics::Parameters;
use crate::tool::{Base, Tool};
use glam::DVec3;
use std::sync::Arc;
use sxd_document::{dom::Element, parser};

/// Position limits in URDF joint coordinates, in radians.
///
/// Matches in downstream crates must include a wildcard arm for future limit kinds.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UrdfJointLimit {
    /// A revolute joint with neither a lower nor an upper position bound.
    Unspecified,
    /// A continuous joint with a missing endpoint, equal endpoints, or a one-turn span.
    Continuous,
    /// Declared lower and upper position limits, in radians.
    Bounded { lower: f64, upper: f64 },
}

/// OPW geometry, joint limits and frames for a selected URDF chain.
#[non_exhaustive]
#[derive(Clone, Copy, Debug)]
pub struct UrdfChain {
    /// OPW geometry, including signs and offsets for the URDF joint coordinates.
    pub parameters: Parameters,
    /// Pose of the OPW base in the requested base link.
    pub base: Pose,
    /// Pose of the requested tip link in the OPW flange frame.
    pub tool: Pose,
    /// Position limits in base-to-tip joint order.
    pub limits: [UrdfJointLimit; 6],
    // An exact turn in Xacro degrees can become slightly wider or narrower in radians.
    xacro_bounds: [Option<(UrdfAngle, UrdfAngle)>; 6],
}

/// Imports a six-axis arm from an expanded URDF 1.0 document.
///
/// `xml` supplies the document. `base_link` and `tip_link` are exact link names,
/// with the base an ancestor of the tip. Fixed joints may appear anywhere on
/// that path. The result uses the six rotary joints in path order.
///
/// J2 and J3 must be parallel, with J1 perpendicular to J2 and J4
/// perpendicular to J3. The three wrist axes must have a common center,
/// with J5 perpendicular to both J4 and J6. The arm and wrist may be bent at
/// joint zero. Mount and tool transforms can have arbitrary orientations.
///
/// # Errors
///
/// Returns a [`ParameterError`] for invalid XML, an ambiguous or incomplete
/// path, unsupported joints, or geometry outside this layout.
///
/// ```
/// use rs_opw_kinematics::constraints::BY_PREV;
/// use rs_opw_kinematics::kinematic_traits::Kinematics;
/// use rs_opw_kinematics::urdf::from_urdf_chain;
///
/// let xml = include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/src/tests/data/abb/irb120_3_58.urdf"));
/// let chain = from_urdf_chain(xml, "base_link", "tool0").unwrap();
/// assert_eq!(chain.parameters.c1, 0.29);
/// let tip_at_home = chain.to_robot(BY_PREV).unwrap().forward(&[0.0; 6]);
/// assert!((tip_at_home.translation.x - 0.374).abs() < 1e-10);
/// ```
pub fn from_urdf_chain(
    xml: &str,
    base_link: &str,
    tip_link: &str,
) -> Result<UrdfChain, ParameterError> {
    let package =
        parser::parse(xml).map_err(|e| ParameterError::XmlProcessingError(e.to_string()))?;
    let root = robot_root(package.as_document())?;
    from_path(
        joint_path(root, base_link, tip_link)?,
        ChainSource::Expanded,
    )
}

#[derive(Clone, Copy)]
pub(super) enum ChainSource {
    Expanded,
    Named { dof: usize },
}

// Both public readers hand their selected path to this importer.
pub(super) fn from_path(
    path: Vec<Element<'_>>,
    source: ChainSource,
) -> Result<UrdfChain, ParameterError> {
    let dof = match source {
        ChainSource::Expanded => 6,
        ChainSource::Named { dof } => dof,
    };
    let mut chain = read_path(path, dof, source)?;
    if dof == 5 {
        // The five-axis convention fixes J6 at zero. A virtual J6 on the J4
        // line completes the spherical wrist for the same geometry extraction.
        chain.axes[5] = chain.axes[3];
        chain.origins[5] = chain.origins[3];
    }
    let (mut parameters, base, mut tool) = extract_geometry(
        &chain.origins,
        &chain.axes,
        chain.tip,
        matches!(source, ChainSource::Named { .. }),
    )?;
    if dof == 5 {
        // Put the flange at the wrist center (c4 = 0), retaining the tip pose.
        tool = Pose::from_translation(DVec3::Z * parameters.c4) * tool;
        parameters.c4 = 0.0;
        parameters.dof = 5;
        parameters.sign_corrections[5] = 0;
    }
    Ok(UrdfChain {
        parameters,
        base,
        tool,
        limits: chain.limits,
        xacro_bounds: chain.xacro_bounds,
    })
}

impl UrdfChain {
    /// Infers the base from the first named joint's parent and the tip from the
    /// last named joint's child. Intermediate joints are followed by connectivity.
    /// Without explicit names, the legacy name normalization selects J1 and J6.
    /// A custom array matches the two endpoint names exactly. Ambiguous names are
    /// rejected. An unambiguous five-joint model without J6 uses the zero-`c4`
    /// convention. Only a five-joint fragment with no link references needs all
    /// five names to establish its serial order.
    ///
    /// A self-contained Xacro macro may supply the joints and use
    /// `${radians(...)}` position bounds. General Xacro expansion is external.
    pub fn from_joint_names(
        xml: &str,
        joint_names: Option<[&str; 6]>,
    ) -> Result<Self, ParameterError> {
        let mut chain = super::named::read_named_chain(xml, &joint_names)?;
        // Historical parameter exports measure c1 from the selected base. A
        // translation along J1 can move between the base and c1 without changing FK.
        let z = chain.base.rotation * DVec3::Z;
        let height = chain.base.translation.dot(z);
        chain.parameters.c1 += height;
        chain.base.translation -= z * height;
        Ok(chain)
    }

    /// Builds a solver whose forward and inverse poses use the requested base and tip.
    /// Intermediate joint poses use the solver's OPW frames. URDF link meshes
    /// can have different local origins and orientations.
    ///
    /// `sorting_weight` has the meaning used by [`Constraints::new`].
    /// [`UrdfJointLimit::Unspecified`] and [`UrdfJointLimit::Continuous`] permit any turn.
    /// Bounded ranges shorter than one turn repeat every turn. At one turn or
    /// wider, they have absolute stops. For an exact one-turn range the reader
    /// widens one solver endpoint just enough for [`Constraints`] to select absolute limits.
    /// The imported limits are available in [`Self::limits`].
    /// Equal endpoints denote unrestricted rotation in [`Constraints`].
    ///
    /// # Errors
    ///
    /// Returns an error if a bounded URDF joint has equal lower and upper limits.
    ///
    /// # Panics
    ///
    /// Manually changing `parameters.offsets` to values outside ±2π or to
    /// non-finite values causes [`OPWKinematics::new_with_constraints`] to panic.
    pub fn to_robot(&self, sorting_weight: f64) -> Result<Tool, ParameterError> {
        let robot =
            OPWKinematics::new_with_constraints(self.parameters, self.constraints(sorting_weight)?);
        if self.parameters.dof == 5 {
            // Five-axis IK must validate the selected tip position and pointing
            // direction while allowing free roll. Keep the tool inside the solver.
            return Ok(Tool {
                robot: Arc::new(robot.with_urdf_frames(self.base, self.tool)),
                tool: Pose::IDENTITY,
            });
        }
        let mounted = Base {
            robot: Arc::new(robot),
            base: self.base,
        };
        Ok(Tool {
            robot: Arc::new(mounted),
            tool: self.tool,
        })
    }

    /// Builds solver limits in URDF joint coordinates. Returns an error for an
    /// invalid or locked bounded joint, as in [`Self::to_robot`].
    pub fn constraints(&self, sorting_weight: f64) -> Result<Constraints, ParameterError> {
        let mut from = [0.0; 6];
        let mut to = [0.0; 6];
        for (index, limit) in self.limits.iter().enumerate() {
            if let UrdfJointLimit::Bounded { lower, upper } = *limit {
                if !lower.is_finite() || !upper.is_finite() || lower > upper {
                    return Err(ParameterError::KinematicsConfigurationError(format!(
                        "J{} has invalid position limits [{lower}, {upper}]",
                        index + 1
                    )));
                }
                if lower == upper {
                    return Err(ParameterError::KinematicsConfigurationError(format!(
                        "J{} is bounded to [{lower}, {upper}], which Constraints treats as unrestricted",
                        index + 1
                    )));
                }
                let (lower, upper) = self.xacro_bounds[index]
                    .filter(|(a, b)| (a.radians(), b.radians()) == (lower, upper))
                    .unwrap_or((UrdfAngle::Radians(lower), UrdfAngle::Radians(upper)));
                (from[index], to[index]) = bounded_solver_limits(lower, upper);
            }
        }
        Ok(Constraints::new(from, to, sorting_weight))
    }
}
