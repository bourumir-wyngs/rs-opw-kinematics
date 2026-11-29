#![allow(clippy::approx_constant)]

use super::robot_presets::{assert_pose_matches_urdf, urdf_forward};
use crate::kinematic_traits::Joints;
use crate::parameters::opw_kinematics::Parameters;
use crate::urdf;
use crate::urdf::URDFParameters;
use std::fs::read_to_string;

fn read_urdf(path: &str) -> URDFParameters {
    let opw_parameters = urdf::from_urdf(
        read_to_string(path).expect("Failed to read test data file"),
        &None,
    )
    .expect("Faile to interpret URDF");
    // Output the results or further process
    println!("{:?}", opw_parameters);
    opw_parameters
}

#[test]
fn test_non_finite_urdf_values_are_rejected() {
    let source = include_str!("data/fanuc/m10ia_macro.xacro");
    let inputs = [
        source.replacen(r#"upper="3.14""#, r#"upper="-inf""#, 1),
        source.replacen(r#"xyz="0 0 0.450""#, r#"xyz="0 0 NaN""#, 1),
    ];

    for xml in inputs {
        let error = urdf::from_urdf(xml, &None)
            .expect_err("non-finite URDF values must be rejected before robot construction");
        assert!(
            error.to_string().to_lowercase().contains("finite"),
            "unexpected error: {error}"
        );
    }
}

#[test]
fn test_extraction_with_only_five_joints() {
    let xml = r#"
        <robot name="five_dof">
            <joint name="joint1" type="revolute">
                <origin xyz="0 0 0.45"/>
                <axis xyz="0 0 1"/>
                <limit lower="-1.0" upper="1.0"/>
            </joint>
            <joint name="joint2" type="revolute">
                <origin xyz="0.15 0 0"/>
                <axis xyz="0 1 0"/>
                <limit lower="-1.1" upper="1.1"/>
            </joint>
            <joint name="joint3" type="revolute">
                <origin xyz="0 0 0.6"/>
                <axis xyz="0 -1 0"/>
                <limit lower="-1.2" upper="1.2"/>
            </joint>
            <joint name="joint4" type="revolute">
                <origin xyz="0 0 0.1"/>
                <axis xyz="-1 0 0"/>
                <limit lower="-1.3" upper="1.3"/>
            </joint>
            <joint name="joint5" type="revolute">
                <origin xyz="0.615 0 0"/>
                <axis xyz="0 -1 0"/>
                <limit lower="-1.4" upper="1.4"/>
            </joint>
        </robot>
    "#;

    let parameters = urdf::from_urdf(xml.to_string(), &None)
        .expect("a five-joint URDF should be extracted as a 5-DOF robot");

    assert_dimensions(
        &parameters,
        [0.15, -0.1, 0.0, 0.45, 0.6, 0.615, 0.0],
        "five_dof",
    );
    assert_eq!(parameters.dof, 5);
    assert_eq!(parameters.sign_corrections, [1, 1, -1, -1, -1, 0]);
    assert_eq!(parameters.from, [-1.0, -1.1, -1.2, -1.3, -1.4, 0.0]);
    assert_eq!(parameters.to, [1.0, 1.1, 1.2, 1.3, 1.4, 0.0]);

    let ambiguous = xml.replacen(
        "</robot>",
        r#"<joint name="tool" type="fixed"/></robot>"#,
        1,
    );
    assert!(
        urdf::from_urdf(ambiguous, &None).is_err(),
        "a larger model without a recognizable joint6 must not be inferred as 5-DOF"
    );
}

#[test]
fn test_extraction_m10ia() {
    let opw_parameters = read_urdf("src/tests/data/fanuc/m10ia_macro.xacro");
    assert_eq!(opw_parameters.dof, 6);

    // opw_kinematics_geometric_parameters:
    //   a1: 0.15
    //   a2: -0.20
    //   b: 0.0
    //   c1: 0.45
    //   c2: 0.60
    //   c3: 0.64
    //   c4: 0.10
    // opw_kinematics_joint_offsets: [0.0, 0.0, deg(-90.0), 0.0, 0.0, deg(180.0)]
    // opw_kinematics_joint_sign_corrections: [1, 1, -1, -1, -1, -1]

    assert_dimensions(
        &opw_parameters,
        [0.15, -0.2, 0.0, 0.45, 0.6, 0.64, 0.1],
        "M-10iA",
    );

    let expected_sign_corrections: [i32; 6] = [1, 1, -1, -1, -1, -1];
    let expected_from: Joints = [-3.14, -1.57, -3.14, -3.31, -3.31, -6.28];
    let expected_to: Joints = [3.14, 2.79, 4.61, 3.31, 3.31, 6.28];

    for (i, &val) in expected_sign_corrections.iter().enumerate() {
        assert_eq!(
            opw_parameters.sign_corrections[i], val as i8,
            "Mismatch in sign_corrections at index {}",
            i
        );
    }

    for (i, &val) in expected_from.iter().enumerate() {
        assert_eq!(
            opw_parameters.from[i], val,
            "Mismatch in from at index {}",
            i
        );
    }

    for (i, &val) in expected_to.iter().enumerate() {
        assert_eq!(opw_parameters.to[i], val, "Mismatch in to at index {}", i);
    }
}

#[test]
fn test_extraction_lrmate200ib() {
    let opw_parameters = read_urdf("src/tests/data/fanuc/lrmate200ib_macro.xacro");

    // opw_kinematics_geometric_parameters:
    //   a1: 0.15
    //   a2: -0.075
    //   b: 0.0
    //   c1: 0.35
    //   c2: 0.25
    //   c3: 0.290
    //   c4: 0.08
    // opw_kinematics_joint_offsets: [0.0, 0.0, deg(-90.0), 0.0, 0.0, deg(180.0)]
    // opw_kinematics_joint_sign_corrections: [1, 1, -1, -1, -1, -1]

    assert_dimensions(
        &opw_parameters,
        [0.15, -0.075, 0.0, 0.35, 0.25, 0.29, 0.08],
        "LR Mate 200iB",
    );

    let expected_sign_corrections: [i32; 6] = [1, 1, -1, -1, -1, -1];
    let expected_from: Joints = [-2.7925, -0.5759, -2.6145, -3.3161, -2.0943, -6.2831];
    let expected_to: Joints = [2.7925, 2.6529, 2.8797, 3.3161, 2.0943, 6.2831];

    for (i, &val) in expected_sign_corrections.iter().enumerate() {
        assert_eq!(
            opw_parameters.sign_corrections[i], val as i8,
            "Mismatch in sign_corrections at index {}",
            i
        );
    }

    for (i, &val) in expected_from.iter().enumerate() {
        assert_eq!(
            opw_parameters.from[i], val,
            "Mismatch in constraints from at index {}",
            i
        );
    }

    for (i, &val) in expected_to.iter().enumerate() {
        assert_eq!(
            opw_parameters.to[i], val,
            "Mismatch in constraints to at index {}",
            i
        );
    }
}

#[test]
fn test_rx160() {
    let opw_parameters = Parameters::staubli_rx160();

    // opw_kinematics_geometric_parameters:
    //   a1: 0.15
    //   a2: 0.0
    //   b: 0.0
    //   c1: 0.55
    //   c2: 0.825
    //   c3: 0.625
    //   c4: 0.11
    // opw_kinematics_joint_offsets: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    // opw_kinematics_joint_sign_corrections: [1, 1, 1, 1, 1, 1]

    assert_eq!(opw_parameters.a1, 0.15, "a1 parameter mismatch");
    assert_eq!(opw_parameters.a2, 0.0, "a2 parameter mismatch");
    assert_eq!(opw_parameters.b, 0.0, "b parameter mismatch");
    assert_eq!(opw_parameters.c1, 0.55, "c1 parameter mismatch");
    assert_eq!(opw_parameters.c2, 0.825, "c2 parameter mismatch");
    assert_eq!(opw_parameters.c3, 0.625, "c3 parameter mismatch");
    assert_eq!(opw_parameters.c4, 0.11, "c4 parameter mismatch");

    let expected_sign_corrections: [i32; 6] = [1, 1, 1, 1, 1, 1];

    for (i, &val) in expected_sign_corrections.iter().enumerate() {
        assert_eq!(
            opw_parameters.sign_corrections[i], val as i8,
            "Mismatch in sign_corrections at index {}",
            i
        );
    }
}

#[test]
fn test_extraction_m6ib() {
    let opw_parameters = read_urdf("src/tests/data/fanuc/m6ib_macro.xacro");

    // opw_kinematics_geometric_parameters:
    //  a1: 0.15
    //  a2: -0.10
    //  b: 0.0
    //  c1: 0.45
    //  c2: 0.600
    //  c3: 0.615
    //  c4: 0.10

    assert_dimensions(
        &opw_parameters,
        [0.15, -0.1, 0.0, 0.45, 0.6, 0.615, 0.1],
        "M-6iB",
    );
}

fn assert_dimensions(actual: &URDFParameters, expected: [f64; 7], model: &str) {
    // Deriving lengths from composed transforms adds floating-point roundoff.
    let dimensions = [
        actual.a1, actual.a2, actual.b, actual.c1, actual.c2, actual.c3, actual.c4,
    ];
    for ((name, value), expected) in ["a1", "a2", "b", "c1", "c2", "c3", "c4"]
        .into_iter()
        .zip(dimensions)
        .zip(expected)
    {
        assert!(
            (value - expected).abs() < 1e-12,
            "{model} {name}: got {value}, expected {expected}"
        );
    }
}

fn assert_parameter_extraction(yaml: Parameters, urdf: URDFParameters, robot: &str) {
    assert_dimensions(
        &urdf,
        [yaml.a1, yaml.a2, yaml.b, yaml.c1, yaml.c2, yaml.c3, yaml.c4],
        robot,
    );
}

#[test]
fn test_extraction_kr6r700sixx() {
    let urdf = read_urdf("src/tests/data/kuka/kr6r700sixx_macro.xacro");

    let params = Parameters::kuka_kr6_r700_sixx();
    assert_parameter_extraction(params, urdf, "_kr6r700sixx");
}

#[test]
fn test_extraction_kr150() {
    let yaml = Parameters::from_yaml_file(
        "\
    src/tests/data/kuka/opw_parameters_kr150r3100_2.yaml",
    )
    .expect("Failed to read or parse URDF");
    let urdf = read_urdf("src/tests/data/kuka/kr150r3100_2_macro.xacro");

    assert_parameter_extraction(yaml, urdf, "kr150r3100_2");
}

#[test]
fn test_extraction_kr10r1420() {
    let yaml = Parameters::from_yaml_file(
        "\
    src/tests/data/kuka/opw_parameters_kr10r1420.yaml",
    )
    .expect("Failed to read or parse URDF");
    let urdf = read_urdf("src/tests/data/kuka/kr10r1420_macro.xacro");

    assert_parameter_extraction(yaml, urdf, "kr10r1420");
}

#[test]
fn test_extraction_kr5_arc() {
    let yaml = Parameters::from_yaml_file(
        "\
    src/tests/data/kuka/opw_parameters_kr6r900_2.yaml",
    )
    .expect("Failed to read or parse URDF");
    let urdf = read_urdf("src/tests/data/kuka/kr6r900_2_macro.xacro");

    assert_parameter_extraction(yaml, urdf, "kr6r900_2");
}

#[test]
fn test_extraction_m20ia() {
    let yaml = Parameters::from_yaml_file(
        "\
    src/tests/data/fanuc/opw_parameters_m20ia.yaml",
    )
    .expect("Failed to read or parse URDF");
    let urdf = read_urdf("src/tests/data/fanuc/m20ia_macro.xacro");

    assert_parameter_extraction(yaml, urdf, "m20ia");
}

const ABB_CHAIN: &str = include_str!("data/abb/irb120_3_58.urdf");

fn read_file_robot(xml: &str, name: &str) -> crate::kinematics_impl::OPWKinematics {
    use std::io::Write;

    let path = std::env::temp_dir().join(format!("rs-opw-{name}-{}.urdf", std::process::id()));
    std::fs::File::create_new(&path)
        .unwrap()
        .write_all(xml.as_bytes())
        .unwrap();
    let result = urdf::from_urdf_file(&path);
    std::fs::remove_file(path).unwrap();
    result.unwrap()
}

#[test]
fn file_reader_matches_explicit_chain_with_fixed_adapter() {
    use crate::constraints::BY_PREV;
    use crate::kinematic_traits::Kinematics;
    use crate::utils::assert_pose_eq;

    // J1's origin exercises the base frame; link_6 is rotated relative to the OPW flange.
    // The fixed adapter is listed after J6 but lies between the renamed J2 and J3.
    let xml = ABB_CHAIN
        .replacen(
            r#"rpy="0 0 0" xyz="0 0 0""#,
            r#"rpy="0.2 -0.1 0.4" xyz="0.1 0.2 -0.3""#,
            1,
        )
        .replace("joint_2", "shoulder_pitch")
        .replace("joint_3", "elbow")
        .replace(
            r#"<parent link="link_2" />"#,
            r#"<parent link="adapter" />"#,
        )
        .replace(
            "</robot>",
            r#"
          <joint name="elbow_adapter" type="fixed">
            <parent link="link_2"/><child link="adapter"/>
            <origin xyz="0.03 0 0.05" rpy="0 0.3 0"/>
          </joint></robot>"#,
        );
    let expected = urdf::from_urdf_chain(&xml, "base_link", "link_6")
        .unwrap()
        .to_robot(BY_PREV)
        .unwrap();

    let robot = read_file_robot(&xml, "six-axis-adapter");

    for joints in [[0.0; 6], [0.3, -0.4, 0.5, -0.2, 0.7, 0.8]] {
        let target = expected.forward(&joints);
        assert_pose_matches_urdf(
            target,
            urdf_forward(&xml, "base_link", "link_6", &joints),
            &joints,
        );
        assert_pose_eq(&robot.forward(&joints), &target, 1e-10, 1e-7);
        assert_pose_eq(&robot.try_forward(&joints).unwrap(), &target, 1e-10, 1e-7);
        for (actual, reference) in robot
            .forward_with_joint_poses(&joints)
            .into_iter()
            .zip(expected.forward_with_joint_poses(&joints))
        {
            assert_pose_eq(&actual, &reference, 1e-10, 1e-7);
        }
        for solutions in [
            robot.inverse(&target),
            robot.inverse_continuing(&target, &joints),
        ] {
            assert!(!solutions.is_empty());
            for solution in solutions {
                assert_pose_eq(&expected.forward(&solution), &target, 1e-7, 1e-7);
            }
        }
    }
}

#[test]
fn five_axis_file_and_named_chain_reach_the_selected_tip() {
    use crate::constraints::BY_PREV;
    use crate::kinematic_traits::{Kinematics, Pose};
    use glam::{DQuat, DVec3};

    // The J5 child is the tip. Its frame is tilted relative to the canonical flange.
    // Displacing its origin along J5 preserves the wrist axes but moves the tip off-axis.
    let (first_five, _) = ABB_CHAIN
        .split_once(r#"<joint name="joint_6" type="revolute">"#)
        .unwrap();
    for lateral_offset in ["0", "0.08"] {
        let xml = format!("{first_five}</robot>").replace(
            r#"rpy="0 0 0" xyz="0.302 0 0""#,
            &format!(r#"rpy="0 0.4 0" xyz="0.302 {lateral_offset} 0""#),
        );
        let model = urdf::UrdfChain::from_joint_names(&xml, None).unwrap();
        assert_eq!(model.parameters.dof, 5);
        let file_robot = read_file_robot(&xml, "five-axis-tip");
        let chain_robot = model.to_robot(BY_PREV).unwrap();
        let reference = [0.3, -0.4, 0.5, -0.2, 0.7, 0.0];
        let expected = urdf_forward(&xml, "base_link", "link_5", &reference[..5]);
        let target = Pose::from_parts(
            expected.transform_point3(DVec3::ZERO),
            DQuat::from_mat4(&expected),
        );
        for robot in [&file_robot as &dyn Kinematics, &chain_robot] {
            for (check_direction, solutions) in [
                (false, robot.inverse_5dof(&target, reference[5])),
                (true, robot.inverse_continuing_5dof(&target, &reference)),
            ] {
                assert!(
                    !solutions.is_empty(),
                    "lost a reachable tip, offset {lateral_offset}"
                );
                for solution in solutions {
                    let actual = robot.forward(&solution);
                    assert_pose_matches_urdf(
                        actual,
                        urdf_forward(&xml, "base_link", "link_5", &solution[..5]),
                        &solution,
                    );
                    assert!(
                        actual.translation.distance(target.translation) < 1e-6,
                        "missed tip: {solution:?}"
                    );
                    if check_direction {
                        assert!(
                            (actual.rotation * DVec3::Z).distance(target.rotation * DVec3::Z)
                                < 1e-6,
                            "wrong tip direction: {solution:?}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn named_reader_uses_only_the_first_and_last_joint_names() {
    let names = ["waist", "unused2", "unused3", "unused4", "unused5", "roll"];
    let xml = ABB_CHAIN
        .replace("joint_1", "waist")
        .replace("joint_6", "roll")
        .replace(
            "</robot>",
            r#"
          <transmission name="drive"><joint name="waist"/></transmission>
          <ros2_control name="hardware"><joint name="roll"/></ros2_control>
          </robot>"#,
        );
    let named = urdf::from_urdf(xml.clone(), &Some(names)).unwrap();
    let explicit = urdf::from_urdf_chain(&xml, "base_link", "link_6").unwrap();
    assert_parameter_extraction(explicit.parameters, named, "ABB IRB120");

    let ambiguous = xml.replace(
        "</robot>",
        r#"<joint name="waist" type="revolute">
          <parent link="other_base"/><child link="other_arm"/></joint></robot>"#,
    );
    let error = urdf::from_urdf(ambiguous, &Some(names)).unwrap_err();
    assert!(error.to_string().contains("waist"), "{error}");

    let disconnected = xml.replace(
        r#"<parent link="link_5" />"#,
        r#"<parent link="other_arm" />"#,
    );
    assert!(urdf::from_urdf(disconnected, &Some(names)).is_err());

    // The same base can hold another robot. Its J1 must not select our six-axis chain.
    let sibling = xml.replace(
        "</robot>",
        r#"<joint name="second_waist" type="revolute">
        <parent link="base_link"/><child link="other_arm"/></joint></robot>"#,
    );
    let mut wrong_arm = names;
    wrong_arm[0] = "second_waist";
    assert!(urdf::from_urdf(sibling, &Some(wrong_arm)).is_err());
}

#[test]
fn named_xacro_limits_preserve_a_subturn_that_rounds_to_one_turn() {
    use crate::constraints::BY_PREV;
    use std::f64::consts::TAU;

    for kind in ["continuous", "revolute"] {
        // The interval is just short of 360° in degrees, but equals TAU in radians.
        let xml = ABB_CHAIN.replace(
            r#"name="joint_2" type="revolute">"#,
            &format!(
                r#"name="joint_2" type="{kind}">
              <limit lower="${{radians(-719)}}" upper="${{radians(-359.00000000000006)}}"/>"#
            ),
        );
        let chain = urdf::UrdfChain::from_joint_names(&xml, None).unwrap();
        assert_eq!(
            chain.limits[1],
            urdf::UrdfJointLimit::Bounded {
                lower: (-719.0_f64).to_radians(),
                upper: (-359.00000000000006_f64).to_radians(),
            }
        );
        let limits = urdf::from_urdf(xml, &None).unwrap().constraints(BY_PREV);
        assert!(
            limits.compliant(&[0.0, 0.1 + 4.0 * TAU, 0.0, 0.0, 0.0, 0.0]),
            "{kind}"
        );
        assert_ne!((limits.from[1], limits.to[1]), (0.0, 0.0), "{kind}");
    }
}

#[test]
fn chain_selects_physical_joints_by_link() {
    let xml = ABB_CHAIN.replace("joint_2", "shoulder_pitch").replace(
        "</robot>",
        r#"<transmission name="drive"><joint name="shoulder_pitch"/></transmission>
           <ros2_control name="control"><joint name="shoulder_pitch"/></ros2_control>
           <joint name="gripper" type="prismatic">
             <parent link="tool0"/><child link="finger"/><origin xyz="unused"/>
           </joint></robot>"#,
    );
    let chain = urdf::from_urdf_chain(&xml, "base_link", "tool0").unwrap();
    assert_eq!(chain.parameters.c1, 0.29);
    assert!(urdf::from_urdf_chain(&xml, "base_link", "finger").is_err());
    assert!(urdf::from_urdf_chain(&xml, "base_link", "unknown").is_err());
}

#[test]
fn chain_rejects_multiple_parents_and_cycles_through_mount() {
    for (extra, expected) in [
        (
            r#"<joint><parent link="base_link"/><child link="link_3"/></joint>"#,
            "multiple parent",
        ),
        (
            r#"<joint><parent link="tool0"/><child link="mount"/></joint>
            <joint><parent link="mount"/><child link="base_link"/></joint>"#,
            "cycle",
        ),
    ] {
        let xml = ABB_CHAIN.replace("</robot>", &format!("{extra}</robot>"));
        let error = urdf::from_urdf_chain(&xml, "base_link", "tool0").unwrap_err();
        assert!(error.to_string().contains(expected), "{error}");
    }
}

#[test]
fn rotary_joints_without_position_bounds_allow_free_rotation_in_both_readers() {
    use crate::constraints::BY_PREV;
    use crate::kinematic_traits::Kinematics;
    use std::f64::consts::TAU;
    use urdf::UrdfJointLimit::{Continuous, Unspecified};

    for (kind, expected) in [("revolute", Unspecified), ("continuous", Continuous)] {
        for limit in ["", r#"<limit effort="20" velocity="3"/>"#] {
            let xml = ABB_CHAIN.replace(
                r#"name="joint_2" type="revolute">"#,
                &format!(r#"name="joint_2" type="{kind}">{limit}"#),
            );
            let chain = urdf::from_urdf_chain(&xml, "base_link", "tool0").unwrap();
            assert_eq!(chain.limits[1], expected, "{kind} {limit}");
            let chain_robot = chain.to_robot(BY_PREV).unwrap();
            let named_robot = urdf::from_urdf(xml, &None)
                .unwrap()
                .to_robot(BY_PREV, &[0.0; 6]);
            for constraints in [chain_robot.constraints(), named_robot.constraints()] {
                let constraints = constraints.as_ref().unwrap();
                for angle in [-4.0 * TAU - 0.3, 5.0 * TAU + 0.7] {
                    assert!(
                        constraints.compliant(&[0.0, angle, 0.0, 0.0, 0.0, 0.0]),
                        "{kind} {limit}"
                    );
                }
            }
        }
    }
}

#[test]
fn chain_import_preserves_joint_limits() {
    use crate::constraints::BY_PREV;
    use crate::kinematic_traits::Kinematics;
    use urdf::UrdfJointLimit::{Bounded, Continuous, Unspecified};

    let xml = ABB_CHAIN
        .replace(
            r#"name="joint_1" type="revolute">"#,
            r#"name="joint_1" type="continuous"><limit effort="20" velocity="3"/>"#,
        )
        .replace(
            r#"name="joint_2" type="revolute">"#,
            r#"name="joint_2" type="revolute"><limit upper="0.5"/>"#,
        )
        .replace(
            r#"name="joint_6" type="revolute">"#,
            r#"name="joint_6" type="revolute"><limit lower="-9" upper="8"/>"#,
        );
    let chain = urdf::from_urdf_chain(&xml, "base_link", "tool0").unwrap();
    assert_eq!(
        chain.limits,
        [
            Continuous,
            Bounded {
                lower: 0.0,
                upper: 0.5
            },
            Unspecified,
            Unspecified,
            Unspecified,
            Bounded {
                lower: -9.0,
                upper: 8.0
            },
        ]
    );
    let robot = chain.to_robot(BY_PREV).unwrap();
    let limits = robot.constraints().as_ref().unwrap();
    assert!(limits.compliant(&[20.0, 0.4, 0.0, 0.0, 0.0, 8.0]));
    assert!(!limits.compliant(&[20.0, 0.4, 0.0, 0.0, 0.0, 8.1]));

    let locked = xml.replace(r#"upper="0.5""#, r#"upper="0""#);
    let chain = urdf::from_urdf_chain(&locked, "base_link", "tool0").unwrap();
    assert!(
        chain
            .to_robot(BY_PREV)
            .err()
            .unwrap()
            .to_string()
            .contains("J2")
    );
}

fn chain_with_j2_limit(kind: &str, bounds: Option<(f64, f64)>) -> urdf::UrdfChain {
    let limit = bounds.map_or_else(String::new, |(lower, upper)| {
        format!(r#"<limit lower="{lower}" upper="{upper}" effort="20" velocity="3"/>"#)
    });
    let xml = ABB_CHAIN.replace(
        r#"name="joint_2" type="revolute">"#,
        &format!(r#"name="joint_2" type="{kind}">{limit}"#),
    );
    urdf::from_urdf_chain(&xml, "base_link", "tool0").unwrap()
}

fn robot_with_j2_limit(kind: &str, bounds: Option<(f64, f64)>) -> crate::tool::Tool {
    chain_with_j2_limit(kind, bounds)
        .to_robot(crate::constraints::BY_PREV)
        .unwrap()
}

#[test]
fn chain_subturn_limits_repeat_for_both_joint_types() {
    use crate::kinematic_traits::Kinematics;

    let bounds = (360.0_f64.to_radians(), 370.0_f64.to_radians());
    let joints = |degrees: f64| [0.2, degrees.to_radians(), 0.3, 0.5, -0.4, 0.3];
    for kind in ["continuous", "revolute"] {
        let robot = robot_with_j2_limit(kind, Some(bounds));
        let limits = robot.constraints().as_ref().unwrap();
        assert_eq!((limits.from[1], limits.to[1]), bounds);
        for degrees in [5.0, 365.0, 725.0] {
            assert!(limits.compliant(&joints(degrees)), "{kind} at {degrees}°");
        }
        assert!(!limits.compliant(&joints(15.0)), "{kind} at 15°");

        let target = robot.forward(&joints(5.0));
        assert!(
            robot
                .inverse(&target)
                .iter()
                .any(|q| (q[1] - joints(5.0)[1]).abs() < 1e-10)
        );
        let previous = joints(725.0);
        let solutions = robot.inverse_continuing(&target, &previous);
        assert!((solutions.first().unwrap()[1] - previous[1]).abs() < 1e-10);
    }
}

#[test]
fn chain_continuous_joints_allow_all_turns_for_absent_zero_or_full_turn_spans() {
    use crate::kinematic_traits::Kinematics;
    use std::f64::consts::{PI, TAU};

    let previous = [0.2, 3.0 * TAU + 0.45, 0.3, 0.5, -0.4, 0.3];
    for bounds in [None, Some((1.0, 1.0)), Some((0.0, TAU)), Some((-PI, PI))] {
        let robot = robot_with_j2_limit("continuous", bounds);
        let limits = robot.constraints().as_ref().unwrap();
        assert_eq!((limits.from[1], limits.to[1]), (0.0, 0.0));
        assert!(limits.compliant(&previous), "{bounds:?}");
        let solutions = robot.inverse_continuing(&robot.forward(&previous), &previous);
        assert!((solutions.first().unwrap()[1] - previous[1]).abs() < 1e-10);
    }
}

#[test]
fn chain_revolute_full_turn_preserves_input_bounds_and_enforces_stops() {
    use crate::constraints::BY_PREV;
    use crate::kinematic_traits::Kinematics;
    use std::f64::consts::{PI, TAU};

    let joints = |j2| [0.2, j2, 0.3, 0.5, -0.4, 0.3];
    for (lower, upper) in [(0.0, TAU), (-PI, PI), (-TAU, 0.0)] {
        let chain = chain_with_j2_limit("revolute", Some((lower, upper)));
        assert_eq!(
            chain.limits[1],
            urdf::UrdfJointLimit::Bounded { lower, upper }
        );
        let robot = chain.to_robot(BY_PREV).unwrap();
        let limits = robot.constraints().as_ref().unwrap();
        assert!(limits.compliant(&joints(lower)));
        assert!(limits.compliant(&joints(upper)));
        assert!(!limits.compliant(&joints(lower - TAU)));
        assert!(!limits.compliant(&joints(upper + TAU)));
        assert!(limits.from[1] >= lower.next_down().next_down());
        assert!(limits.to[1] <= upper.next_up().next_up());
        if lower == 0.0 {
            assert_eq!((limits.from[1], limits.to[1]), (0.0, TAU.next_up()));
        } else if upper == 0.0 {
            assert_eq!((limits.from[1], limits.to[1]), ((-TAU).next_down(), 0.0));
        }
    }

    let upper = TAU.next_down();
    let robot = robot_with_j2_limit("revolute", Some((0.0, upper)));
    let limits = robot.constraints().as_ref().unwrap();
    assert_eq!((limits.from[1], limits.to[1]), (0.0, upper));
    assert!(limits.compliant(&joints(0.5 + TAU)));
}

#[test]
fn continuous_limits_either_side_of_a_rounded_full_turn() {
    use crate::constraints::BY_PREV;
    use crate::kinematic_traits::Kinematics;
    use std::f64::consts::{PI, TAU};

    for (upper, periodic) in [(PI.next_down(), true), (PI.next_up(), false)] {
        let lower = -PI;
        assert_eq!(upper - lower, TAU);
        let chain = chain_with_j2_limit("continuous", Some((lower, upper)));
        assert_eq!(
            chain.limits[1],
            urdf::UrdfJointLimit::Bounded { lower, upper }
        );
        let robot = chain.to_robot(BY_PREV).unwrap();
        let limits = robot.constraints().as_ref().unwrap();
        assert_eq!(limits.compliant(&[0.2, TAU, 0.3, 0.5, -0.4, 0.3]), periodic);
    }
}

#[test]
fn chain_explicit_multiturn_ranges_have_absolute_stops_for_both_joint_types() {
    use crate::kinematic_traits::Kinematics;
    use std::f64::consts::TAU;

    let joints = |j2| [0.2, j2, 0.3, 0.5, -0.4, 0.3];
    for kind in ["continuous", "revolute"] {
        for (lower, upper, angle) in [(0.0, TAU.next_up(), 0.6), (TAU, 2.0 * TAU + 0.2, TAU + 0.6)]
        {
            let robot = robot_with_j2_limit(kind, Some((lower, upper)));
            let limits = robot.constraints().as_ref().unwrap();
            assert_eq!((limits.from[1], limits.to[1]), (lower, upper));
            assert!(limits.compliant(&joints(lower)));
            assert!(limits.compliant(&joints(upper)));
            assert!(!limits.compliant(&joints(lower.next_down())));
            assert!(!limits.compliant(&joints(upper.next_up())));

            let target = robot.forward(&joints(angle));
            for solutions in [
                robot.inverse(&target),
                robot.inverse_continuing(&target, &joints(angle + TAU)),
            ] {
                assert!(
                    solutions.iter().any(|q| (q[1] - angle).abs() < 1e-10),
                    "{kind}"
                );
                assert!(
                    solutions.iter().all(|q| (lower..=upper).contains(&q[1])),
                    "{kind}"
                );
            }
        }
    }
}
