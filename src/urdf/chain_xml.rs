use super::{
    UrdfAngle, UrdfJointLimit, chain::ChainSource, continuous_position_limits, get_limits,
    has_position_bounds, parse_finite_xml_number,
};
use crate::kinematic_traits::Pose;
use crate::parameter_error::ParameterError::{self, XmlProcessingError};
use glam::{DQuat, DVec3, EulerRot};
use std::collections::{HashMap, HashSet};
use sxd_document::{
    QName,
    dom::{Document, Element},
};

pub(super) struct ChainData {
    pub(super) origins: [Pose; 6],
    pub(super) axes: [DVec3; 6],
    pub(super) tip: Pose,
    pub(super) limits: [UrdfJointLimit; 6],
}

pub(super) fn robot_root(document: Document<'_>) -> Result<Element<'_>, ParameterError> {
    let root = document
        .root()
        .children()
        .into_iter()
        .find_map(|node| node.element())
        .filter(|root| root.name() == QName::new("robot"))
        .ok_or_else(|| XmlProcessingError("expected a URDF robot element".into()))?;
    if let Some(version) = root.attribute_value("version")
        && version != "1.0"
    {
        return Err(XmlProcessingError(format!(
            "unsupported URDF version {version:?}; expected 1.0"
        )));
    }
    Ok(root)
}

pub(super) fn read_path(
    path: Vec<Element<'_>>,
    expected_count: usize,
    source: ChainSource,
) -> Result<ChainData, ParameterError> {
    let mut data = ChainData {
        origins: [Pose::IDENTITY; 6],
        axes: [DVec3::ZERO; 6],
        limits: [UrdfJointLimit::Unspecified; 6],
        tip: Pose::IDENTITY,
    };
    let mut count = 0;
    let mut names = HashSet::new();
    for joint in path {
        let name = joint
            .attribute_value("name")
            .filter(|name| !name.is_empty())
            .ok_or_else(|| XmlProcessingError("joint on selected chain has no name".into()))?;
        if !names.insert(name) {
            return Err(XmlProcessingError(format!(
                "duplicate joint name {name:?} on selected chain"
            )));
        }
        data.add_joint(joint, &mut count, source)
            .map_err(|error| XmlProcessingError(format!("joint {name:?}: {error}")))?;
    }
    if count != expected_count {
        return Err(XmlProcessingError(format!(
            "selected chain has {count} rotary joints; expected {expected_count}"
        )));
    }
    Ok(data)
}

pub(super) fn child<'d>(element: Element<'d>, tag: &str) -> Option<Element<'d>> {
    element
        .children()
        .into_iter()
        .filter_map(|node| node.element())
        .find(|child| child.name() == QName::new(tag))
}

// Index only physical joint definitions, then walk towards the base. XML order and
// references inside transmission, ros2_control and other extensions are immaterial.
pub(super) fn joint_path<'d>(
    robot: Element<'d>,
    base: &str,
    tip: &str,
) -> Result<Vec<Element<'d>>, ParameterError> {
    let mut incoming: HashMap<_, Vec<_>> = HashMap::new();
    for joint in robot
        .children()
        .into_iter()
        .filter_map(|node| node.element())
        .filter(|node| node.name() == QName::new("joint"))
    {
        if let Some(link) = child(joint, "child").and_then(|e| e.attribute_value("link")) {
            // Multiple incoming joints matter only if this link is on our path.
            incoming.entry(link).or_default().push(joint);
        }
    }
    let mut path = Vec::new();
    let mut visited = HashSet::new();
    let mut link = tip;
    let mut reached_base = false;
    // Continue through the base to catch a loop that closes via a mounting link.
    loop {
        if !visited.insert(link) {
            return Err(XmlProcessingError(format!(
                "cycle at link {link:?} in ancestry of {tip:?}"
            )));
        }
        reached_base |= link == base;
        let Some(parents) = incoming.get(link) else {
            if reached_base {
                break;
            }
            return Err(XmlProcessingError(format!(
                "no path from {base:?} to {tip:?}: no parent joint for link {link:?}"
            )));
        };
        let &[joint] = parents.as_slice() else {
            return Err(XmlProcessingError(format!(
                "multiple parent joints for link {link:?}"
            )));
        };
        if !reached_base {
            path.push(joint);
        }
        link = child(joint, "parent")
            .and_then(|e| e.attribute_value("link"))
            .ok_or_else(|| XmlProcessingError(format!("missing parent link for child {link:?}")))?;
    }
    path.reverse();
    Ok(path)
}

impl ChainData {
    fn add_joint(
        &mut self,
        joint: Element<'_>,
        count: &mut usize,
        source: ChainSource,
    ) -> Result<(), String> {
        if let Some(origin) = child(joint, "origin") {
            if origin.attribute_value("quat_xyzw").is_some() {
                return Err("quat_xyzw is unsupported in URDF 1.0; use rpy".into());
            }
            let xyz = vector(origin.attribute_value("xyz").unwrap_or("0 0 0"), "xyz")?;
            let rpy = vector(origin.attribute_value("rpy").unwrap_or("0 0 0"), "rpy")?;
            // URDF specifies fixed-axis roll, pitch, yaw.
            let rotation = DQuat::from_euler(EulerRot::ZYX, rpy.z, rpy.y, rpy.x);
            self.tip =
                Pose::try_from_parts(self.tip.transform_point(xyz), self.tip.rotation * rotation)
                    .map_err(|e| e.to_string())?;
        }
        let kind = joint.attribute_value("type").ok_or("missing joint type")?;
        match kind {
            "fixed" => return Ok(()),
            "revolute" | "continuous" => {}
            other => return Err(format!("unsupported joint type {other:?}")),
        }
        if child(joint, "mimic").is_some() {
            return Err("mimic joints cannot be used as independent rotary axes".into());
        }
        if *count >= self.axes.len() {
            return Err("selected chain has more than six rotary joints".into());
        }
        let axis = match child(joint, "axis") {
            None => DVec3::X,
            Some(e) => vector(e.attribute_value("xyz").ok_or("missing axis xyz")?, "axis")?,
        };
        let length = axis.length();
        if (length - 1.0).abs() > 1e-6 {
            return Err(format!("expected a unit axis, found length {length}"));
        }
        self.axes[*count] = self.tip.transform_vector(axis / length);
        self.origins[*count] = self.tip;
        let mut limits = joint
            .children()
            .into_iter()
            .filter_map(|node| node.element())
            .filter(|element| element.name() == QName::new("limit"));
        let limit = limits.next();
        self.limits[*count] = match (source, limit) {
            (ChainSource::Named { .. }, Some(limit)) => {
                // The legacy parameter record exposes effective solver bounds.
                // Use its Xacro-aware conversion once, in the original angle units.
                let (lower, upper) = get_limits(limit, Some(kind)).map_err(|e| e.to_string())?;
                UrdfJointLimit::Bounded { lower, upper }
            }
            (ChainSource::Expanded { strict_limits: true }, _) => {
                if limits.next().is_some() {
                    return Err("multiple limit elements".into());
                }
                checked_position_limits(kind, limit)?
            }
            _ => position_limits(kind, limit)?,
        };
        *count += 1;
        Ok(())
    }
}

fn vector(value: &str, field: &str) -> Result<DVec3, String> {
    let mut numbers = value.split_whitespace();
    let mut xyz = [0.0; 3];
    for component in &mut xyz {
        let number = numbers
            .next()
            .ok_or_else(|| format!("{field} expects three numbers"))?;
        *component = parse_finite_xml_number(number, field)
            .map_err(|e| format!("invalid {field} component {number:?}: {e}"))?;
    }
    if numbers.next().is_some() {
        return Err(format!("{field} expects three numbers"));
    }
    Ok(DVec3::from_array(xyz))
}

// Check the source attributes before a missing revolute endpoint becomes
// zero or a one-sided continuous limit becomes unrestricted.
fn checked_position_limits(
    kind: &str,
    limit: Option<Element<'_>>,
) -> Result<UrdfJointLimit, String> {
    let lower = limit.and_then(|e| e.attribute_value("lower"));
    let upper = limit.and_then(|e| e.attribute_value("upper"));
    if kind == "continuous" && lower.is_none() && upper.is_none() {
        return Ok(UrdfJointLimit::Continuous);
    }
    if lower.is_none() || upper.is_none() {
        return Err(format!(
            "{kind} joint requires both lower and upper position limits"
        ));
    }
    let bounds = position_limits(kind, limit)?;
    if let UrdfJointLimit::Bounded { lower, upper } = bounds
        && (lower == upper || !(upper - lower).is_finite())
    {
        return Err(format!("invalid travel range [{lower}, {upper}]"));
    }
    Ok(bounds)
}

fn position_limits(kind: &str, limit: Option<Element<'_>>) -> Result<UrdfJointLimit, String> {
    let parse_bound = |name: &str, value: &str| {
        parse_finite_xml_number(value, name)
            .map_err(|e| format!("invalid {name} position limit {value:?}: {e}"))
    };
    if kind == "continuous" {
        let bounds = continuous_position_limits(limit, |name, value| {
            parse_bound(name, value).map(UrdfAngle::Radians)
        })?;
        return Ok(match bounds {
            Some((lower, upper)) => UrdfJointLimit::Bounded {
                lower: lower.radians(),
                upper: upper.radians(),
            },
            None => UrdfJointLimit::Continuous,
        });
    }
    let Some(limit) = limit.filter(has_position_bounds) else {
        return Ok(UrdfJointLimit::Unspecified);
    };
    // If only one position bound is supplied, the other defaults to zero in URDF 1.0.
    let lower = parse_bound("lower", limit.attribute_value("lower").unwrap_or("0"))?;
    let upper = parse_bound("upper", limit.attribute_value("upper").unwrap_or("0"))?;
    if lower > upper {
        return Err(format!(
            "lower position limit {lower} exceeds upper limit {upper}"
        ));
    }
    Ok(UrdfJointLimit::Bounded { lower, upper })
}
