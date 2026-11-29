//! Endpoint inference for the historical joint-name API. The chain reader owns the geometry.
use super::chain::{ChainSource, from_path};
use super::chain_xml::{ChainData, child, joint_path, robot_root};
use super::{URDFParameters, UrdfJointLimit};
use crate::parameter_error::ParameterError::{self, XmlProcessingError};
use crate::simplify_joint_name::preprocess_joint_name;
use glam::DVec3;
use sxd_document::{QName, dom::Element, parser};

/// Extracts OPW dimensions, joint signs, and limits from `xml` for the legacy reader.
///
/// For a six-axis arm, `Some(names)` selects the first and last rotary joints
/// by their exact names in `names[0]` and `names[5]`. With `None`, the reader normalizes
/// names and looks for `joint1` and `joint6`. It passes the path from the first
/// joint's parent link to the last joint's child link to the chain reader,
/// including any fixed joints between them.
///
/// If the model has exactly five joint definitions and no matching J6, J5 is
/// the endpoint and `c4` is zero. If all five omit parent and child links,
/// their names establish the joint order.
///
/// # Errors
/// Returns an error for invalid XML, missing or ambiguous endpoints, or a
/// selected path that the chain reader cannot import.
pub(super) fn read_named_chain(
    xml: &str,
    joint_names: &Option<[&str; 6]>,
) -> Result<URDFParameters, ParameterError> {
    let package = parser::parse(xml).map_err(|e| XmlProcessingError(e.to_string()))?;
    let root = robot_root(package.as_document())?;
    let names = joint_names.unwrap_or(["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]);

    // Some older ROS-Industrial files put the complete arm inside a Xacro macro.
    // Treat each definition as its own scope. Never merge separate macros or
    // descend into non-physical joint references inside transmissions and controls.
    let macros = root
        .children()
        .into_iter()
        .filter_map(|node| node.element())
        .filter(|e| {
            let name = e.name();
            name.local_part() == "macro"
                && matches!(
                    name.namespace_uri(),
                    Some("http://wiki.ros.org/xacro" | "http://www.ros.org/wiki/xacro")
                )
        });
    let mut selected = None;
    let mut total_joints = 0;
    for scope in std::iter::once(root).chain(macros) {
        let mut joints = Vec::new();
        for joint in scope
            .children()
            .into_iter()
            .filter_map(|node| node.element())
            .filter(|e| e.name() == QName::new("joint"))
        {
            total_joints += 1;
            if matches!(
                joint.attribute_value("type"),
                Some("revolute" | "continuous")
            ) {
                let name = joint.attribute_value("name").unwrap_or("");
                let name = if joint_names.is_some() {
                    name.to_owned()
                } else {
                    preprocess_joint_name(name)
                };
                joints.push((joint, name));
            }
        }
        if let Some(first) = find_unique(&joints, names[0])? {
            if selected.is_some() {
                return Err(XmlProcessingError(format!(
                    "ambiguous first joint {:?}",
                    names[0]
                )));
            }
            selected = Some((scope, joints, first));
        }
    }
    let (scope, joints, first) = selected.ok_or_else(|| {
        XmlProcessingError(format!("first rotary joint {:?} not found", names[0]))
    })?;
    let (last, dof) = match find_unique(&joints, names[5])? {
        Some(last) => (last, 6),
        None if total_joints == 5 => (require_joint(&joints, names[4])?, 5),
        None => {
            return Err(XmlProcessingError(format!(
                "last rotary joint {:?} not found",
                names[5]
            )));
        }
    };

    let path = if dof == 5
        && joints
            .iter()
            .all(|(joint, _)| child(*joint, "parent").is_none() && child(*joint, "child").is_none())
    {
        // Historical five-axis fragments can omit every link reference. All five
        // names are required in this one case because they alone define the order.
        names[..5]
            .iter()
            .map(|name| require_joint(&joints, name))
            .collect::<Result<_, _>>()?
    } else {
        let base = endpoint_link(first, "parent")?;
        let tip = endpoint_link(last, "child")?;
        let path = joint_path(scope, base, tip)?;
        if path.first() != Some(&first) || path.last() != Some(&last) {
            return Err(XmlProcessingError(format!(
                "joints {:?} and {:?} do not delimit the same arm",
                names[0],
                names[dof - 1],
            )));
        }
        path
    };
    let chain = from_path(path, ChainSource::Named { dof })?;
    let mut p = chain.parameters;
    if dof == 5 {
        p.dof = 5;
        p.c4 = 0.0;
        p.sign_corrections[5] = 0;
    }
    // Legacy exports measure shoulder height from the selected base link.
    let height = chain
        .base
        .translation
        .dot(chain.base.transform_vector(DVec3::Z));
    let (mut from, mut to) = ([0.0; 6], [0.0; 6]);
    for (i, limit) in chain.limits.iter().enumerate() {
        if let UrdfJointLimit::Bounded { lower, upper } = *limit {
            (from[i], to[i]) = (lower, upper);
        }
    }
    Ok(URDFParameters {
        a1: p.a1,
        a2: p.a2,
        b: p.b,
        c1: p.c1 + height,
        c2: p.c2,
        c3: p.c3,
        c4: p.c4,
        sign_corrections: p.sign_corrections,
        from,
        to,
        dof: p.dof,
    })
}

// A horizontal upper arm does not determine the orientation of the OPW base
// axis. KUKA's published parameter convention uses J1's local +Z in that case.
pub(super) fn horizontal_base_axis(chain: &ChainData) -> Option<DVec3> {
    let upper_arm = chain.origins[2].translation - chain.origins[1].translation;
    (chain.axes[0].dot(upper_arm).abs() <= 8.0 * f64::EPSILON * upper_arm.length())
        .then(|| chain.origins[0].transform_vector(DVec3::Z))
}

type NamedJoint<'d> = (Element<'d>, String);

fn find_unique<'d>(
    joints: &[NamedJoint<'d>],
    name: &str,
) -> Result<Option<Element<'d>>, ParameterError> {
    let mut matches = joints.iter().filter(|(_, n)| n == name);
    let joint = matches.next().map(|(element, _)| *element);
    if matches.next().is_some() {
        return Err(XmlProcessingError(format!(
            "ambiguous joint name {name:?}; supply exact joint names or use from_urdf_chain with explicit links"
        )));
    }
    Ok(joint)
}

fn require_joint<'d>(joints: &[NamedJoint<'d>], name: &str) -> Result<Element<'d>, ParameterError> {
    find_unique(joints, name)?
        .ok_or_else(|| XmlProcessingError(format!("rotary joint {name:?} not found")))
}

fn endpoint_link<'d>(joint: Element<'d>, tag: &str) -> Result<&'d str, ParameterError> {
    child(joint, tag)
        .and_then(|e| e.attribute_value("link"))
        .filter(|s| !s.is_empty())
        .ok_or_else(|| {
            XmlProcessingError(format!(
                "joint {:?} has no {tag} link",
                joint.attribute_value("name").unwrap_or("")
            ))
        })
}
