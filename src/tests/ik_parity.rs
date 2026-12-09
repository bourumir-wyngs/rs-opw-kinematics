use crate::ik_result::{GeometryStatus, IKResults};
use crate::kinematic_traits::{Joints, Kinematics, Pose};
use crate::kinematics_impl::OPWKinematics;
use crate::parameters::opw_kinematics::Parameters;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::f64::consts::{PI, TAU};

fn same_joints(a: &Joints, b: &Joints, absolute_joints: &[usize]) -> bool {
    (0..6).all(|j| {
        let delta = a[j] - b[j];
        let error = if absolute_joints.contains(&j) {
            delta
        } else {
            (delta + PI).rem_euclid(TAU) - PI
        };
        error.abs() < 1e-7
    })
}

/// Compares the two inverse APIs for a regular pose on `robot`. A `reference`
/// selects continuation for both. Angles on `absolute_joints` must agree on the
/// physical turn. Returns every ordered slot so callers can check diagnostics.
pub(super) fn assert_regular_parity(
    robot: &dyn Kinematics,
    target: &Pose,
    reference: Option<&Joints>,
    absolute_joints: &[usize],
) -> IKResults {
    let mut unmatched = match reference {
        Some(previous) => robot.inverse_continuing(target, previous),
        None => robot.inverse(target),
    };
    let slots = robot.ik(target, reference);
    for (index, slot) in slots.iter().enumerate() {
        assert_eq!(slot.meta.branch.index(), index);
        if slot.meta.geometry != GeometryStatus::Verified {
            continue;
        }
        assert_eq!(
            robot.branch(&slot.joints),
            Some(slot.meta.branch),
            "direct branch disagrees with slot {index} at {:?}, reference {reference:?}",
            slot.joints
        );
        let pose = robot.forward(&slot.joints);
        assert!(
            pose.translation.distance(target.translation) < 1e-7
                && pose.angular_distance(*target) < 1e-7,
            "slot {index} fails FK: {slot:?}, target {target:?}, reference {reference:?}"
        );
        if slot.meta.limits.violated().is_empty() {
            let matched = unmatched
                .iter()
                .position(|joints| same_joints(joints, &slot.joints, absolute_joints))
                .unwrap_or_else(|| {
                    panic!("extra usable slot {index}: {slot:?}, remaining legacy {unmatched:?}, target {target:?}, reference {reference:?}")
                });
            unmatched.swap_remove(matched);
        }
    }
    assert!(
        unmatched.is_empty(),
        "missing legacy solutions {unmatched:?}, target {target:?}, reference {reference:?}, slots {slots:?}"
    );
    slots
}

#[test]
fn inverse_keeps_both_wrist_choices_together_for_each_arm() {
    let robot = OPWKinematics::new(Parameters::irb2400_10());
    let target = robot.forward(&[0.35, 0.4, 0.8, 0.2, 0.6, -0.7]);
    let legacy = robot.inverse(&target);
    let slots = robot.ik(&target, None);

    // Plain inverse visits both wrists per arm. Ordered IK groups slots by wrist.
    assert_eq!(legacy.len(), slots.len());
    for (joints, index) in legacy.iter().zip([0, 4, 1, 5, 2, 6, 3, 7]) {
        let slot = &slots[index];
        assert_eq!(slot.meta.geometry, GeometryStatus::Verified);
        assert!(slot.meta.singularities.is_empty());
        assert!(
            same_joints(joints, &slot.joints, &[]),
            "expected slot {index}"
        );
    }
}

#[test]
fn both_inverse_apis_recover_generated_forward_poses() {
    let mut rng = StdRng::seed_from_u64(0x4f5057);
    for (name, parameters) in [
        ("ABB IRB2400-10", Parameters::irb2400_10()),
        ("KUKA KR6 R700 sixx", Parameters::kuka_kr6_r700_sixx()),
        ("Stäubli TX40", Parameters::staubli_tx40()),
        ("igus ReBeL", Parameters::igus_rebel()),
    ] {
        let robot = OPWKinematics::new(parameters);
        for case in 0..256 {
            let seed: Joints = std::array::from_fn(|_| rng.random_range(-PI..PI));
            let target = robot.forward(&seed);
            let previous = std::array::from_fn(|_| rng.random_range(-2.0 * TAU..2.0 * TAU));
            for reference in [None, Some(&previous)] {
                let slots = assert_regular_parity(&robot, &target, reference, &[]);
                let original = slots
                    .iter()
                    .find(|slot| {
                        slot.meta.geometry == GeometryStatus::Verified
                            && same_joints(&seed, &slot.joints, &[])
                    })
                    .unwrap_or_else(|| {
                        panic!("{name} case {case} lost FK input {seed:?}, reference {reference:?}")
                    });
                assert_eq!(
                    robot.branch(&seed),
                    Some(original.meta.branch),
                    "{name} case {case} misclassified input {seed:?}"
                );
                for slot in slots {
                    assert!(slot.meta.limits.checked().is_empty());
                    match slot.meta.geometry {
                        GeometryStatus::Verified => {
                            assert!(
                                slot.meta.singularities.is_empty(),
                                "{name} case {case} expected a regular pose: {slot:?}"
                            );
                            if let Some(reference) = reference {
                                assert!(
                                    slot.joints
                                        .iter()
                                        .zip(reference)
                                        .all(|(q, r)| (q - r).abs() <= PI + 1e-7),
                                    "{name} case {case} used a distant turn: {slot:?}, reference {reference:?}"
                                );
                            }
                        }
                        GeometryStatus::NoRealRoot => {
                            assert!(slot.joints.iter().all(|q| q.is_nan()))
                        }
                        other => panic!("{name} case {case} unexpected {other:?}: {slot:?}"),
                    }
                }
            }
        }
    }
}
