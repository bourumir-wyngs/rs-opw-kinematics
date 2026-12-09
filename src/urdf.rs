//! Supports extracting OPW parameters from URDF (optional)

extern crate sxd_document;

mod chain;
mod chain_xml;
mod geometry;
mod named;

pub use chain::{UrdfChain, UrdfJointLimit, from_urdf_chain};

use crate::constraints::{BY_PREV, Constraints};
use crate::kinematic_traits::{JOINTS_AT_ZERO, Joints};
use crate::kinematics_impl::OPWKinematics;
use crate::parameter_error::ParameterError;
use crate::parameters::opw_kinematics::Parameters;
use crate::simplify_joint_name::preprocess_joint_name;
use regex::Regex;
use std::cmp::Ordering;
use std::collections::HashMap;
use std::error::Error;
use std::fs::read_to_string;
use std::io;
use std::path::Path;
use sxd_document::{QName, dom, parser};

/// Reads OPW parameters and constraints from a URDF or supported Xacro file.
/// This scans only the supplied file. For full expansion of includes and
/// macro calls, enable the `xacro` feature and use `import_xacro`.
/// The resulting solver uses zero joint offsets and sorts by the previous joint
/// position ([`BY_PREV`]). See [`from_urdf`] for endpoint selection.
///
/// # Parameters
/// - `path`: the location of URDF or XACRO file to load from.
///
/// # Returns
/// - Returns `Ok(OPWKinematics)` with kinematic parameters extracted from the specified
///   URDF file, including constraints as defined there.
///
/// # Example
/// ```
/// let kinematics = rs_opw_kinematics::urdf::from_urdf_file("src/tests/data/fanuc/m6ib_macro.xacro");
/// println!("{:?}", kinematics.unwrap());
/// ```
///
/// # Errors
/// - Returns an error if the file cannot be found, is not accessible, or is incorrectly
///   formatted as URDF/XACRO.
pub fn from_urdf_file<P: AsRef<Path>>(path: P) -> Result<OPWKinematics, ParameterError> {
    let xml_content = read_to_string(path).map_err(|e| {
        ParameterError::IoError(io::Error::other(format!(
            "Failed to read xacro/urdf file: {e}"
        )))
    })?;

    let opw_parameters = from_urdf(xml_content, &None)?;

    Ok(opw_parameters.to_robot(BY_PREV, &JOINTS_AT_ZERO))
}

/// Runs the full Xacro processor on `path` and imports a six-axis chain.
///
/// [`from_urdf_file`] scans a single file and can read joints inside an
/// unexpanded macro definition. This function follows includes, evaluates
/// expressions and expands macro calls. Pass the main file that instantiates
/// the robot. Relative includes resolve from the file containing each include.
///
/// `base_link` and `tip_link` are exact link names **after** expansion,
/// including any prefix. The expanded XML goes directly to the same parser
/// as [`from_urdf_chain`]. The result contains the geometry, frames and joint
/// limits for that path.
///
/// `packages` maps each `$(find name)` to an absolute UTF-8 package directory.
/// Use `&[]` if no packages are needed. The last mapping for a name wins.
/// No ROS installation or environment variables are consulted.
///
/// # Trusted input and hardware use
///
/// Only import trusted files. Includes and YAML loads can read files outside
/// the supplied package directories, even with the environment disabled.
///
/// Joints that omit both position bounds permit unrestricted rotation.
/// If supplied, revolute bounds must be finite and strictly increasing.
/// Supply both endpoints or neither. Verify the dimensions,
/// joint order, signs, offsets, base and tool frames, and absolute travel
/// against the calibrated robot and controller before commanding motion.
/// Solver ranges shorter than one turn repeat. Check commanded angles against
/// the physical stops independently of the solver.
///
/// # Errors
///
/// Returns a [`ParameterError`] if a mapping is invalid, expansion fails or
/// the selected chain has invalid geometry or one-sided, ambiguous or invalid
/// position limits.
///
/// # Example
///
/// ```
/// use rs_opw_kinematics::urdf::import_xacro;
/// use std::path::Path;
///
/// let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/data/fanuc");
/// let resources = dir.join("fanuc_resources");
/// let chain = import_xacro(
///     dir.join("m6ib.xacro"),
///     "arm_base_link",
///     "arm_tool0",
///     &[("fanuc_resources", &resources)],
/// )?;
/// # Ok::<(), rs_opw_kinematics::parameter_error::ParameterError>(())
/// ```
#[cfg(feature = "xacro")]
pub fn import_xacro(
    path: impl AsRef<Path>,
    base_link: &str,
    tip_link: &str,
    packages: &[(&str, &Path)],
) -> Result<UrdfChain, ParameterError> {
    let mut options = xacro::XacroOptions::without_environment();
    for &(name, directory) in packages {
        options
            .insert_package(name, directory)
            .map_err(|e| ParameterError::XmlProcessingError(format!("Xacro package {name}: {e}")))?;
    }

    let expanded = xacro::process_file(path, &options)
        .map_err(|e| ParameterError::XmlProcessingError(format!("Xacro {e}: {}", e.error)))?;
    chain::parse_expanded(expanded.xml(), base_link, tip_link, true)
}

/// Extracts OPW parameters and constraints using the chain reader. The first
/// and last rotary joint names select the base and tip links. Fixed adapters
/// on that path contribute to the geometry. For inferred joint offsets and
/// poses expressed in the selected link frames, use [`from_urdf_chain`].
///
/// # Parameters
/// - `xml_content`: A `String` containing the XML data of the URDF file.
/// - `joint_names`: An optional array containing joint names. This may be required if
///   names do not follow typical naming convention, or there are multiple
///   robots defined in URDF.
///   A robot containing exactly five joint definitions is treated as 5-DOF when no
///   matching sixth joint exists, with `c4` assumed to be zero.
///
/// # Returns
/// - Returns a `Result<URDFParameters, ParameterError>`. On success, it contains the OPW kinematics
///   configuration for the robot. On failure, it returns a detailed error.
///   Ust to_robot method to convert OpwParameters directly to the robot instance.
///
/// # Example showing full control over how the inverse kinematics solver is constructed:
/// ```
/// use std::f64::consts::PI;
/// use rs_opw_kinematics::constraints::BY_PREV;
/// use rs_opw_kinematics::kinematic_traits::{Joints, JOINTS_AT_ZERO, Kinematics};
/// use rs_opw_kinematics::kinematics_impl::OPWKinematics;
/// use rs_opw_kinematics::urdf::from_urdf;
/// // Exactly this string would fail. Working URDF fragment would be too long for this example.
/// let xml_data = String::from("<robot><joint ...></joint></robot>");
///
/// // Let's assume the joint names have prefix and the joints are zero base numbered.
/// let joints = ["lf_joint_0", "lf_joint_1", "lf_joint_2", "lf_joint_3", "lf_joint_4", "lf_joint_5"];
/// let offsets = [ 0., PI, 0., 0.,0.,0.];
/// let opw_params = from_urdf(xml_data, &Some(joints));
/// match opw_params {
///     Ok(opw_params) => {
///         println!("Building the IK solver {:?}", opw_params);
///         let parameters = opw_params.parameters(&JOINTS_AT_ZERO); // Zero joint offsets
///         let constraints =opw_params.constraints(BY_PREV);
///         let robot = OPWKinematics::new_with_constraints(parameters, constraints);
///         // let joints = robot.inverse( ... )
///
///     }
///     Err(e) => println!("Error processing URDF: {}", e),
/// }
/// ```
pub fn from_urdf(
    xml_content: String,
    joint_names: &Option<[&str; 6]>,
) -> Result<URDFParameters, ParameterError> {
    named::read_named_chain(&xml_content, joint_names)
}

// Original name-based extractor, retained for reference.
#[allow(dead_code)]
fn from_urdf_legacy(
    xml_content: String,
    joint_names: &Option<[&str; 6]>,
) -> Result<URDFParameters, ParameterError> {
    let joint_data = process_joints(&xml_content, joint_names).map_err(|e| {
        ParameterError::XmlProcessingError(format!("Failed to process XML joints: {}", e))
    })?;

    let opw_parameters = populate_opw_parameters(joint_data, joint_names).map_err(|e| {
        ParameterError::ParameterPopulationError(format!("Failed to interpret robot model: {}", e))
    })?;

    Ok(opw_parameters)
}

#[derive(Debug, Default, PartialEq)]
struct Vector3 {
    x: f64,
    y: f64,
    z: f64,
}

impl Vector3 {
    pub fn non_zero(&self) -> Result<f64, String> {
        let mut non_zero_values = vec![];

        if self.x != 0.0 {
            non_zero_values.push(self.x);
        }
        if self.y != 0.0 {
            non_zero_values.push(self.y);
        }
        if self.z != 0.0 {
            non_zero_values.push(self.z);
        }

        match non_zero_values.len() {
            0 => Ok(0.0),
            1 => Ok(non_zero_values[0]),
            _ => Err(format!("More than one non-zero value in URDF offset {:?}", self).to_string()),
        }
    }
}

/// Helper that returns the non-zero value from a pair of numbers if exactly one
/// of them is non-zero. If both are zero, `Ok(0.0)` is returned. Returns an
/// error when both values are non-zero.
fn non_zero_pair(a: f64, b: f64) -> Result<f64, String> {
    match (a, b) {
        (0.0, 0.0) => Ok(0.0),
        (0.0, b) => Ok(b),
        (a, 0.0) => Ok(a),
        (_, _) => Err(String::from("Both potential values are non-zero")),
    }
}

#[derive(Debug, PartialEq)]
struct JointData {
    name: String,
    vector: Vector3,
    sign_correction: i32,
    from: f64,
    to: f64,
}

fn process_joints(
    xml: &str,
    joint_names: &Option<[&str; 6]>,
) -> Result<HashMap<String, JointData>, Box<dyn Error>> {
    let package = parser::parse(xml)?;
    let document = package.as_document();

    // Access the root element
    let root_element = document
        .root()
        .children()
        .into_iter()
        .find_map(|e| e.element())
        .ok_or("No root element found")?;

    // Collect all joint data
    let mut joints = Vec::new();
    collect_joints(root_element, &mut joints, joint_names)?;

    convert_to_map(joints)
}

// Recursive function to collect joint data
fn collect_joints(
    element: dom::Element,
    joints: &mut Vec<JointData>,
    joint_names: &Option<[&str; 6]>,
) -> Result<(), Box<dyn Error>> {
    let origin_tag = QName::new("origin");
    let joint_tag = QName::new("joint");
    let axis_tag = QName::new("axis");
    let limit_tag = QName::new("limit");

    for child in element.children().into_iter().filter_map(|e| e.element()) {
        if child.name() == joint_tag {
            let urdf_name = &child
                .attribute("name")
                .map(|attr| attr.value().to_string())
                .unwrap_or_else(|| "Unnamed".to_string());
            let name = if joint_names.is_some() {
                // If joint names are explicitly given, they are expected to be as they are.
                urdf_name.clone()
            } else {
                // Otherwise effort is done to "simplify" the names into joint1 to joint6
                preprocess_joint_name(urdf_name)
            };
            let axis_element = child
                .children()
                .into_iter()
                .find_map(|e| e.element().filter(|el| el.name() == axis_tag));
            let origin_element = child
                .children()
                .into_iter()
                .find_map(|e| e.element().filter(|el| el.name() == origin_tag));
            let limit_element = child
                .children()
                .into_iter()
                .find_map(|e| e.element().filter(|el| el.name() == limit_tag));

            let mut joint_data = JointData {
                name,
                vector: origin_element
                    .map_or_else(|| Ok(Vector3::default()), get_xyz_from_origin)?,
                sign_correction: axis_element.map_or(Ok(1), get_axis_sign)?,
                from: 0.,
                to: 0., // 0 to 0 in our notation is 'full circle'
            };

            if let Some(limit_element) = limit_element {
                let (from, to) =
                    get_limits(limit_element, child.attribute_value("type")).map_err(|error| {
                        io::Error::new(
                            io::ErrorKind::InvalidData,
                            format!("Invalid limits for joint {}: {error}", joint_data.name),
                        )
                    })?;
                joint_data.from = from;
                joint_data.to = to;
            }

            joints.push(joint_data);
        }

        collect_joints(child, joints, joint_names)?;
    }

    Ok(())
}

fn get_xyz_from_origin(element: dom::Element) -> Result<Vector3, Box<dyn Error>> {
    let xyz_attr = element.attribute("xyz").ok_or("xyz attribute not found")?;
    let coords: Vec<f64> = xyz_attr
        .value()
        .split_whitespace()
        .map(|value| parse_finite_xml_number(value, "origin coordinate"))
        .collect::<Result<_, _>>()?;

    if coords.len() != 3 {
        return Err("XYZ attribute does not contain exactly three values".into());
    }

    Ok(Vector3 {
        x: coords[0],
        y: coords[1],
        z: coords[2],
    })
}

fn get_axis_sign(axis_element: dom::Element) -> Result<i32, Box<dyn Error>> {
    let axis_attr = axis_element
        .attribute("xyz")
        .ok_or("'xyz' attribute not found in element supposed to represent the axis")?;

    let axis_values: Vec<f64> = axis_attr
        .value()
        .split_whitespace()
        .map(|value| parse_finite_xml_number(value, "axis coordinate"))
        .collect::<Result<_, _>>()?;

    if axis_values.len() != 3 {
        return Err("Axis vector must contain exactly three values".into());
    }

    let x = axis_values[0];
    let y = axis_values[1];
    let z = axis_values[2];

    match (x, y, z) {
        (1.0, 0.0, 0.0) | (0.0, 1.0, 0.0) | (0.0, 0.0, 1.0) => Ok(1),
        (-1.0, 0.0, 0.0) | (0.0, -1.0, 0.0) | (0.0, 0.0, -1.0) => Ok(-1),
        _ => Err("Axis vector must be exactly one signed unit axis (±1 with two zeros)".into()),
    }
}

fn parse_finite_xml_number(value: &str, field: &str) -> Result<f64, Box<dyn Error>> {
    let parsed = value.parse::<f64>()?;
    if !parsed.is_finite() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("URDF {field} must be finite, got {value}"),
        )
        .into());
    }
    Ok(parsed)
}

#[derive(Clone, Copy)]
enum UrdfAngle {
    Radians(f64),
    Degrees(f64),
}

impl UrdfAngle {
    fn radians(self) -> f64 {
        match self {
            Self::Radians(value) => value,
            Self::Degrees(value) => value.to_radians(),
        }
    }

    fn span_cmp_one_turn(self, upper: Self) -> Ordering {
        // Compare Xacro degree literals before conversion: 60°..420° would
        // otherwise round slightly wider than one turn in radians.
        let (a, b, turn) = match (self, upper) {
            (Self::Degrees(a), Self::Degrees(b)) => (a, b, 360.0),
            _ => (self.radians(), upper.radians(), std::f64::consts::TAU),
        };
        let span = b - a;
        if span != turn {
            return span.partial_cmp(&turn).unwrap();
        }
        // Subtraction can round a span just above or below one turn to exactly
        // one turn. Recover the remainder using the larger-magnitude endpoint.
        if b.abs() >= a.abs() {
            (b - turn).partial_cmp(&a).unwrap()
        } else {
            b.partial_cmp(&(a + turn)).unwrap()
        }
    }
}

// Constraints selects absolute stops when the rounded half-width exceeds π.
// Adjust the endpoint farther from zero so a declared stop at zero stays exact.
fn bounded_solver_limits(lower: UrdfAngle, upper: UrdfAngle) -> (f64, f64) {
    let (a, b) = (lower.radians(), upper.radians());
    let absolute = lower.span_cmp_one_turn(upper) != Ordering::Less;
    if (b.midpoint(-a) > std::f64::consts::PI) == absolute {
        return (a, b);
    }
    // Reflect negative ranges so increasing the selected endpoint always widens the span.
    let adjust_upper = b.abs() >= a.abs();
    let (mut endpoint, opposite) = if adjust_upper { (b, -a) } else { (-a, b) };
    while (endpoint.midpoint(opposite) > std::f64::consts::PI) != absolute {
        endpoint = if absolute {
            endpoint.next_up()
        } else {
            endpoint.next_down()
        };
    }
    if adjust_upper {
        (a, endpoint)
    } else {
        (-endpoint, b)
    }
}

fn parse_angle(attr_value: &str) -> Result<UrdfAngle, ParameterError> {
    // Regular expression to match the ${radians(<number>)} format that is common in xacro
    let re = Regex::new(r"^\$\{radians\((-?\d+(\.\d+)?)\)\}$")
        .map_err(|_| ParameterError::ParseError("Invalid regex pattern".to_string()))?;

    // Check if the input matches the special format
    let angle = if let Some(caps) = re.captures(attr_value) {
        let degrees_str = caps
            .get(1)
            .ok_or(ParameterError::WrongAngle(
                format!("Bad representation: {}", attr_value).to_string(),
            ))?
            .as_str();
        let degrees: f64 = degrees_str
            .parse()
            .map_err(|_| ParameterError::WrongAngle(attr_value.to_string()))?;
        UrdfAngle::Degrees(degrees)
    } else {
        // Try to parse the input as a plain number in that case it is in radians
        UrdfAngle::Radians(
            attr_value
                .parse()
                .map_err(|_| ParameterError::WrongAngle(attr_value.to_string()))?,
        )
    };

    if !angle.radians().is_finite() {
        return Err(ParameterError::WrongAngle(format!(
            "{attr_value} (must be finite)"
        )));
    }

    Ok(angle)
}

// The name-based reader accepts Xacro angles. The chain reader requires numbers in radians.
fn continuous_position_limits(
    limit: Option<dom::Element<'_>>,
    parse_bound: impl Fn(&str, &str) -> Result<UrdfAngle, String>,
) -> Result<Option<(UrdfAngle, UrdfAngle)>, String> {
    let bound = |name: &str| {
        limit
            .and_then(|element| element.attribute_value(name))
            .map(|value| parse_bound(name, value))
            .transpose()
    };
    let (Some(lower), Some(upper)) = (bound("lower")?, bound("upper")?) else {
        return Ok(None);
    };
    let (start, end) = (lower.radians(), upper.radians());
    if start > end {
        return Err(format!(
            "lower position limit {start} exceeds upper limit {end}"
        ));
    }
    if start == end || lower.span_cmp_one_turn(upper) == Ordering::Equal {
        Ok(None)
    } else {
        Ok(Some((lower, upper)))
    }
}

fn has_position_bounds(limit: &dom::Element<'_>) -> bool {
    limit.attribute_value("lower").is_some() || limit.attribute_value("upper").is_some()
}

fn get_limits(element: dom::Element, kind: Option<&str>) -> Result<(f64, f64), ParameterError> {
    if kind == Some("revolute") && !has_position_bounds(&element) {
        return Ok((0.0, 0.0));
    }
    if kind == Some("continuous") {
        let limits = continuous_position_limits(Some(element), |name, value| {
            parse_angle(value).map_err(|e| format!("invalid {name} position limit {value:?}: {e}"))
        })
        .map_err(ParameterError::XmlProcessingError)?;
        return Ok(limits.map_or((0.0, 0.0), |(lower, upper)| {
            bounded_solver_limits(lower, upper)
        }));
    }
    let lower_attr = element
        .attribute("lower")
        .ok_or_else(|| ParameterError::MissingField("lower limit not found".into()))?
        .value();
    let lower_limit = parse_angle(lower_attr)?;

    let upper_attr = element
        .attribute("upper")
        .ok_or_else(|| ParameterError::MissingField("upper limit not found".into()))?
        .value();
    let upper_limit = parse_angle(upper_attr)?;

    if kind == Some("revolute") {
        Ok(bounded_solver_limits(lower_limit, upper_limit))
    } else {
        Ok((lower_limit.radians(), upper_limit.radians()))
    }
}

fn convert_to_map(joints: Vec<JointData>) -> Result<HashMap<String, JointData>, Box<dyn Error>> {
    let mut map: HashMap<String, JointData> = HashMap::new();

    for joint in joints {
        if let Some(existing) = map.get(&joint.name) {
            // Check if the existing entry is different from the new one
            if existing != &joint {
                return Err(Box::new(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    format!(
                        "Duplicate joint name with different data found: {}",
                        joint.name
                    ),
                )));
            }
        } else {
            map.insert(joint.name.clone(), joint);
        }
    }

    Ok(map)
}

/// OPW parameters as extrancted from URDF file, including constraints
/// (joint offsets are not directly defined in URDF). This structure
/// can provide robot parameters, constraints and sign corrections,
/// or alterntively can be converted to the robot directly.
#[derive(Default, Debug, Clone, Copy)]
pub struct URDFParameters {
    pub a1: f64,
    pub a2: f64,
    pub b: f64,
    pub c1: f64,
    pub c2: f64,
    pub c3: f64,
    pub c4: f64,
    pub sign_corrections: [i8; 6],
    pub from: Joints, // Array to store the lower limits
    pub to: Joints,   // Array to store the upper limits
    pub dof: i8,
}

impl URDFParameters {
    /// Construct a solver using the extracted geometry and supplied joint offsets.
    ///
    /// # Panics
    /// Panics if any joint offset is non-finite or outside ±8π radians (±1440°).
    pub fn to_robot(self, sorting_weight: f64, offsets: &Joints) -> OPWKinematics {
        OPWKinematics::new_with_constraints(
            Parameters {
                a1: self.a1,
                a2: self.a2,
                b: self.b,
                c1: self.c1,
                c2: self.c2,
                c3: self.c3,
                c4: self.c4,
                sign_corrections: self.sign_corrections,
                offsets: *offsets,
                dof: self.dof,
            },
            Constraints::new(self.from, self.to, sorting_weight),
        )
    }

    /// Return extracted constraints.
    pub fn constraints(self, sorting_weight: f64) -> Constraints {
        Constraints::new(self.from, self.to, sorting_weight)
    }

    /// Return extracted parameters
    pub fn parameters(self, offsets: &Joints) -> Parameters {
        Parameters {
            a1: self.a1,
            a2: self.a2,
            b: self.b,
            c1: self.c1,
            c2: self.c2,
            c3: self.c3,
            c4: self.c4,
            sign_corrections: self.sign_corrections,
            offsets: *offsets,
            dof: self.dof,
        }
    }
}

fn populate_opw_parameters(
    joint_map: HashMap<String, JointData>,
    joint_names: &Option<[&str; 6]>,
) -> Result<URDFParameters, String> {
    let mut opw_parameters = URDFParameters::default();

    let names =
        joint_names.unwrap_or_else(|| ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]);

    let joint_count = if joint_map.contains_key(names[5]) {
        6
    } else if joint_map.len() == 5 {
        5
    } else {
        return Err(format!("Joint 5 not found: {}", names[5]));
    };
    opw_parameters.c4 = 0.0; // Without a sixth joint or TCP transform, zero is the optimistic fallback.

    for (j, name) in names.iter().take(joint_count).enumerate() {
        let joint = joint_map
            .get(*name)
            .ok_or_else(|| format!("Joint {} not found: {}", j, name))?;

        opw_parameters.sign_corrections[j] = joint.sign_correction as i8;
        opw_parameters.from[j] = joint.from;
        opw_parameters.to[j] = joint.to;

        match j + 1 {
            // Joint number 1 to 6 inclusive
            1 => {
                opw_parameters.c1 = joint.vector.non_zero()?;
            }
            2 => {
                opw_parameters.a1 = joint.vector.non_zero()?;
            }
            3 => {
                // There is more divergence here.
                match joint.vector.non_zero() {
                    Ok(value) => {
                        // If there is only one value, it is value for c2. Most of the
                        // modern robots we tested do follow this design.
                        opw_parameters.c2 = value;
                        opw_parameters.b = 0.0;
                    }
                    Err(_err) => {
                        // If there are multiple values, we assume b is given here as y.
                        // c2 is given either in z or in x, other being 0.
                        opw_parameters.c2 = non_zero_pair(joint.vector.x, joint.vector.z)?;
                        opw_parameters.b = joint.vector.y;
                    }
                }
            }
            4 => {
                match joint.vector.non_zero() {
                    Ok(value) => {
                        opw_parameters.a2 = -value;
                    }
                    Err(_err) => {
                        // If there are multiple values, we assume a2 is given here as z.
                        // c3 is given either in y or in x, other being 0.
                        opw_parameters.a2 = -joint.vector.z;
                        if opw_parameters.c3 != 0.0 {
                            return Err(String::from("C3 seems defined twice (J4)"));
                        }
                        opw_parameters.c3 = non_zero_pair(joint.vector.x, joint.vector.y)?;
                    }
                }
            }
            5 => {
                let candidate = joint.vector.non_zero()?;
                if candidate != 0.0 {
                    if opw_parameters.c3 != 0.0 {
                        return Err(String::from("C3 seems defined twice (J5)"));
                    } else {
                        opw_parameters.c3 = candidate;
                    }
                }
            }
            6 => {
                opw_parameters.c4 = joint.vector.non_zero()?;
            }
            _ => {
                // Other joints not in use
            }
        }
    }

    if joint_count == 6 {
        opw_parameters.dof = 6
    } else {
        opw_parameters.dof = 5;

        // Set reasonable values for non-existing joint 6.
        // Constraint checker will still be checking this range.
        opw_parameters.sign_corrections[5] = 0; // Always suppress
        // With from=to, constraint is suppressed.
        opw_parameters.from[5] = 0.0;
        opw_parameters.to[5] = 0.0;
    }

    Ok(opw_parameters)
}

#[allow(dead_code)]
// This function is not in use and exists for references only (old version)
fn populate_opw_parameters_explicit(
    joint_map: HashMap<String, JointData>,
    joint_names: &Option<[&str; 6]>,
) -> Result<URDFParameters, String> {
    let mut opw_parameters = URDFParameters {
        b: 0.0, // We only support robots with b = 0 so far.
        ..Default::default()
    };

    let names =
        joint_names.unwrap_or_else(|| ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]);

    for (j, name) in names.iter().enumerate() {
        let joint = joint_map
            .get(*name)
            .ok_or_else(|| format!("Joint {} not found: {}", j, name))?;

        opw_parameters.sign_corrections[j] = joint.sign_correction as i8;
        opw_parameters.from[j] = joint.from;
        opw_parameters.to[j] = joint.to;

        match j + 1 {
            // Joint number 1 to 6 inclusive
            1 => {
                opw_parameters.c1 = joint.vector.z;
            }
            2 => {
                opw_parameters.a1 = joint.vector.x;
            }
            3 => {
                opw_parameters.c2 = joint.vector.z;
                opw_parameters.b = joint.vector.y;
                //opw_parameters.c2 = joint.vector.x; // Kuka
            }
            4 => {
                opw_parameters.a2 = -joint.vector.z;
            }
            5 => {
                opw_parameters.c3 = joint.vector.x;
                opw_parameters.c3 = joint.vector.z; // TX40                
            }
            6 => {
                opw_parameters.c4 = joint.vector.x;
                opw_parameters.c4 = joint.vector.z; // TX40                
            }
            _ => {
                // Other joints not in use
            }
        }
    }

    Ok(opw_parameters)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(feature = "xacro")]
    #[test]
    fn xacro_checks_position_limits_before_applying_urdf_defaults() {
        let xml = include_str!("tests/data/abb/irb120_3_58.urdf")
            .replace(r#"type="revolute""#, r#"type="continuous""#);
        let parse = |kind: &str, limits: &str| {
            let xml = xml.replacen(
                r#"type="continuous">"#,
                &format!(r#"type="{kind}">{limits}"#),
                1,
            );
            chain::parse_expanded(&xml, "base_link", "tool0", true)
        };
        assert_eq!(
            parse("continuous", "").unwrap().limits[0],
            UrdfJointLimit::Continuous
        );
        for limits in ["", r#"<limit effort="20" velocity="3"/>"#] {
            assert_eq!(
                parse("revolute", limits).unwrap().limits[0],
                UrdfJointLimit::Unspecified
            );
        }
        for (kind, limits) in [
            ("revolute", r#"<limit lower="-1"/>"#),
            ("revolute", r#"<limit upper="1"/>"#),
            ("continuous", r#"<limit lower="-1"/>"#),
            ("revolute", r#"<limit lower="0" upper="0"/>"#),
            ("revolute", r#"<limit lower="2" upper="1"/>"#),
            ("revolute", r#"<limit lower="NaN" upper="1"/>"#),
            ("revolute", r#"<limit lower="-1e308" upper="1e308"/>"#),
            ("revolute", r#"<limit lower="-1" upper="1"/><limit/>"#),
        ] {
            let err = parse(kind, limits).unwrap_err();
            assert!(err.to_string().contains("joint_1"), "{kind} {limits}: {err}");
        }
    }

    #[test]
    fn rejects_overflow_in_solver_geometry_scale() {
        // Both the lateral displacement and the flange offset are finite,
        // but their sum would make the solver's distance tolerance infinite.
        let xml = include_str!("tests/data/abb/irb120_3_58.urdf")
            .replace("0 0 0.29", "0 1e308 0.29")
            .replace("0.072 0 0", "1e308 0 0");
        let err = from_urdf_chain(&xml, "base_link", "tool0").unwrap_err();
        assert!(matches!(err, ParameterError::ParameterPopulationError(_)));
    }

    #[test]
    fn named_reader_imports_explicit_continuous_joint_ranges() {
        let fixture = include_str!("tests/data/abb/irb120_3_58.urdf");
        let joint = r#"name="joint_1" type="revolute">"#;
        let below_one_turn = std::f64::consts::TAU.next_down();
        let nearly_full = format!(r#"lower="0" upper="{below_one_turn}""#);
        for (attributes, bounds) in [
            (r#"effort="2" velocity="1""#, (0.0, 0.0)),
            (r#"upper="${radians(540)}""#, (0.0, 0.0)),
            (r#"lower="1" upper="1""#, (0.0, 0.0)),
            (r#"lower="0" upper="5e-324""#, (0.0, f64::from_bits(1))),
            (r#"lower="1" upper="2""#, (1.0, 2.0)),
            (
                r#"lower="${radians(360)}" upper="${radians(370)}""#,
                (360.0_f64.to_radians(), 370.0_f64.to_radians()),
            ),
            (nearly_full.as_str(), (0.0, below_one_turn)),
            // The converted radian endpoints alone would select absolute stops.
            (
                r#"lower="${radians(-593)}" upper="${radians(-233.00000000000003)}""#,
                (
                    (-593.0_f64).to_radians().next_up(),
                    (-233.00000000000003_f64).to_radians(),
                ),
            ),
            (r#"lower="0" upper="${radians(360)}""#, (0.0, 0.0)),
            (
                r#"lower="${radians(60)}" upper="${radians(420)}""#,
                (0.0, 0.0),
            ),
            (
                r#"lower="${radians(-540)}" upper="${radians(540)}""#,
                ((-540.0_f64).to_radians(), 540.0_f64.to_radians()),
            ),
        ] {
            let xml = fixture.replace(
                joint,
                &format!(r#"name="joint_1" type="continuous"><limit {attributes}/>"#),
            );
            let parameters = from_urdf(xml, &None).unwrap();
            assert_eq!(
                (parameters.from[0], parameters.to[0]),
                bounds,
                "{attributes}"
            );
        }
    }

    #[test]
    fn named_reader_revolute_full_turn_has_absolute_stops_in_radians_and_xacro_degrees() {
        use crate::constraints::BY_PREV;
        use std::f64::consts::TAU;

        let fixture = include_str!("tests/data/abb/irb120_3_58.urdf");
        let joint = r#"name="joint_1" type="revolute">"#;
        for (lower_xml, upper_xml, lower, upper) in [
            ("0", "6.283185307179586", 0.0, TAU),
            (
                "${radians(60)}",
                "${radians(420)}",
                60.0_f64.to_radians(),
                420.0_f64.to_radians(),
            ),
            (
                "${radians(102)}",
                "${radians(462)}",
                102.0_f64.to_radians(),
                462.0_f64.to_radians(),
            ),
        ] {
            let xml = fixture.replace(
                joint,
                &format!(r#"{joint}<limit lower="{lower_xml}" upper="{upper_xml}"/>"#),
            );
            let limits = from_urdf(xml, &None).unwrap().constraints(BY_PREV);
            let joints = |j1| [j1, 0.0, 0.0, 0.0, 0.0, 0.0];
            assert!(limits.compliant(&joints(lower)));
            assert!(limits.compliant(&joints(upper)));
            assert!(
                !limits.compliant(&joints(lower - TAU)),
                "{lower_xml}..{upper_xml}"
            );
            assert!(
                !limits.compliant(&joints(upper + TAU)),
                "{lower_xml}..{upper_xml}"
            );
            assert!(limits.from[0] >= lower.next_down().next_down());
            assert!(limits.to[0] <= upper.next_up().next_up());
        }
    }

    #[test]
    #[allow(clippy::approx_constant)]
    fn test_process_joints() {
        let xml = r#"
            <robot>
                <joint name="${prefix}JOint_2!">
                    <origin xyz="4.0 5.0 6.0"></origin>
                    <axis xyz="0 0 1"/>
                    <limit lower="-3.15" upper="4.62" effort="0" velocity="3.67"/>
                </joint>            
                <joint name="joint1">
                    <origin xyz="1.0 2.0 3.0"></origin>
                    <axis xyz="0 -1 0"/>
                    <limit lower="-3.14" upper="4.61" effort="0" velocity="3.67"/>
                </joint>
            </robot>
        "#;

        let joint_data = process_joints(xml, &None).expect("Failed to process XML joints");

        assert_eq!(joint_data.len(), 2, "Should have extracted two joints");

        let j1 = &joint_data["joint1"];
        let j2 = &joint_data["joint2"];

        // Tests for joint1
        assert_eq!(j1.name, "joint1", "Joint1 name incorrect");
        assert_eq!(j1.vector.x, 1.0, "Joint1 X incorrect");
        assert_eq!(j1.vector.y, 2.0, "Joint1 Y incorrect");
        assert_eq!(j1.vector.z, 3.0, "Joint1 Z incorrect");
        assert_eq!(j1.sign_correction, -1, "Joint1 sign correction incorrect");
        assert_eq!(j1.from, -3.14, "Joint1 lower limit incorrect");
        assert_eq!(j1.to, 4.61, "Joint1 upper limit incorrect");

        // Tests for joint2
        assert_eq!(j2.name, "joint2", "Joint2 name incorrect");
        assert_eq!(j2.vector.x, 4.0, "Joint2 X incorrect");
        assert_eq!(j2.vector.y, 5.0, "Joint2 Y incorrect");
        assert_eq!(j2.vector.z, 6.0, "Joint2 Z incorrect");
        assert_eq!(j2.sign_correction, 1, "Joint2 sign correction incorrect");
        assert_eq!(j2.from, -3.15, "Joint2 lower limit incorrect");
        assert_eq!(j2.to, 4.62, "Joint2 upper limit incorrect");
    }

    #[test]
    fn test_populate_named_joints() {
        // Let's say they are zero-base numbered and have the side prefix in front.
        // Also, there are joints for another robot with different prefix (multiple robots in URDF).
        // This test shows that multiple robots are supported (if URDF defines a multi-robot cell)
        let xml = r#"
            <robot>
                <joint name="right_joint_0" type="revolute"> <!-- must be ignored -->
                  <origin xyz="0 0 0.950" rpy="0 0 0"/>
                  <parent link="right_base_link"/>
                  <child link="right_link_1"/>
                  <axis xyz="0 0 1"/>
                  <limit lower="-2.9670" upper="2.9670" effort="0" velocity="2.6179"/>
                </joint>            
                <joint name="left_joint_0" type="revolute"> <!-- numbered from 0 -->
                  <origin xyz="0 0 0.450" rpy="0 0 0"/>
                  <parent link="left_base_link"/>
                  <child link="left_link_1"/>
                  <axis xyz="0 0 1"/>
                  <limit lower="-2.9670" upper="2.9670" effort="0" velocity="2.6179"/>
                </joint>
                <joint name="left_joint_1" type="revolute">
                  <origin xyz="0.150 0 0" rpy="0 0 0"/>
                  <parent link="left_link_1"/>
                  <child link="left_link_2"/>
                  <axis xyz="0 1 0"/>
                  <limit lower="-1.5707" upper="2.7925" effort="0" velocity="2.7925"/>
                </joint>
                <joint name="left_joint_2" type="revolute">
                  <origin xyz="0 0 0.600" rpy="0 0 0"/>
                  <parent link="left_link_2"/>
                  <child link="left_link_3"/>
                  <axis xyz="0 -1 0"/>
                  <limit lower="-2.9670" upper="2.9670" effort="0" velocity="2.9670"/>
                </joint>
                <joint name="left_joint_3" type="revolute">
                  <origin xyz="0 0 0.100" rpy="0 0 0"/>
                  <parent link="left_link_3"/>
                  <child link="left_link_4"/>
                  <axis xyz="-1 0 0"/>
                  <limit lower="-3.3161" upper="3.3161" effort="0" velocity="6.9813"/>
                </joint>
                <joint name="left_joint_4" type="revolute">
                  <origin xyz="0.615 0 0" rpy="0 0 0"/>
                  <parent link="left_link_4"/>
                  <child link="left_link_5"/>
                  <axis xyz="0 -1 0"/>
                  <limit lower="-2.4434" upper="2.4434" effort="0" velocity="6.9813"/>
                </joint>
                <joint name="left_joint_5" type="revolute">
                  <origin xyz="0.100 0 0" rpy="0 0 0"/>
                  <parent link="left_link_5"/>
                  <child link="left_link_6"/>
                  <axis xyz="-1 0 0"/>
                  <limit lower="-6.2831" upper="6.2831" effort="0" velocity="9.0757"/>
                </joint>                               
            </robot>
        "#;

        let joints = [
            "left_joint_0",
            "left_joint_1",
            "left_joint_2",
            "left_joint_3",
            "left_joint_4",
            "left_joint_5",
        ];

        let opw_parameters =
            from_urdf(xml.to_string(), &Some(joints)).expect("Failed to parse parameters");

        assert_eq!(opw_parameters.a1, 0.15, "a1 parameter mismatch");
        assert!((opw_parameters.a2 + 0.10).abs() < 1e-12);
        assert_eq!(opw_parameters.b, 0.0, "b parameter mismatch");
        assert_eq!(opw_parameters.c1, 0.45, "c1 parameter mismatch");
        assert!((opw_parameters.c2 - 0.6).abs() < 1e-12);
        assert_eq!(opw_parameters.c3, 0.615, "c3 parameter mismatch");
        assert!((opw_parameters.c4 - 0.10).abs() < 1e-12);
    }

    #[test]
    fn test_process_joints_rejects_multi_axis_definition() {
        let xml = r#"
            <robot>
                <joint name="joint1">
                    <origin xyz="1.0 2.0 3.0"></origin>
                    <axis xyz="1 1 0"/>
                </joint>
            </robot>
        "#;

        let result = process_joints(xml, &None);
        assert!(
            result.is_err(),
            "Malformed multi-axis definition must be rejected"
        );
    }

    #[test]
    fn test_process_joints_rejects_non_unit_axis_definition() {
        let xml = r#"
            <robot>
                <joint name="joint1">
                    <origin xyz="1.0 2.0 3.0"></origin>
                    <axis xyz="0 0 0.5"/>
                </joint>
            </robot>
        "#;

        let result = process_joints(xml, &None);
        assert!(result.is_err(), "Non-unit axis definition must be rejected");
    }
}
