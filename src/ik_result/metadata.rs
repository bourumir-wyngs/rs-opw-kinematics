use enumset::{EnumSet, EnumSetType};
use std::fmt;

use super::{Branch, GeometryStatus, JointSet};
use crate::kinematic_traits::J6;

/// A singularity in OPW model coordinates. Several can occur at the same pose.
///
/// The orange dot marks the wrist center and the purple arrow shows the tool's
/// positive Z direction. When [`FreeJ1`](Self::FreeJ1) and [`FreeJ2`](Self::FreeJ2)
/// coincide, both joints can turn with J3 folded. For the upward-pointing tool
/// shown, hold J4 at 0°. J6 counter-rotates J1 to preserve roll, and J5
/// counter-rotates J2 to keep the tool upright.
///
#[doc = include_str!("../../documentation/opw-singularities.svg")]
#[repr(u8)]
#[derive(Debug, EnumSetType, Hash)]
#[enumset(repr = "u8")]
pub enum Singularity {
    /// The wrist center lies on the base axis. J1 can turn with J2 and J3 fixed,
    /// and J4–J6 adjust as needed to preserve the tool orientation.
    FreeJ1,
    /// The folded arm places the wrist center on the shoulder axis. J2 can turn
    /// with J1 and J3 fixed while the wrist preserves the tool orientation.
    FreeJ2,
    /// The effective arm links are parallel at the outer reach boundary.
    ExtendedElbow,
    /// The effective arm links are antiparallel at the inner reach boundary.
    /// With unequal link lengths, the two elbow branches meet at one J2/J3 pair.
    FoldedElbow,
    /// The two shoulder branches meet at the shoulder cylinder with J1 still determined.
    ShoulderCylinderBoundary,
    /// Wrist pole at J5 = 0, where the target fixes J4 + J6. With J1–J3 fixed,
    /// J4 and J6 can turn by equal angles in opposite directions.
    WristZero,
    /// Wrist pole at J5 = ±π, where the target fixes J4 - J6. With J1–J3 fixed,
    /// J4 and J6 can turn by equal angles in the same direction.
    WristPi,
}

/// A recovery method used to obtain the joint values stored in a branch slot.
#[repr(u8)]
#[derive(Debug, EnumSetType, Hash)]
#[enumset(repr = "u8")]
pub enum Recovery {
    /// A free-arm search selected the base angle J1.
    FreeJ1Search,
    /// A free-arm search selected the shoulder angle J2.
    FreeJ2Search,
    /// The solver chose J4 and J6 together using the wrist-pole equations.
    ///
    /// At a wrist pole with J1–J3 fixed, the target orientation determines
    /// one combination of J4 and J6, called the *wrist phase*. The following
    /// angles are in OPW model coordinates.
    ///
    /// - At `J5 = 0`, the target fixes `J4 + J6`. Increasing J4 by 10° and
    ///   decreasing J6 by 10° preserves the tool orientation.
    /// - At `J5 = ±π`, the target fixes `J4 - J6`. Increasing both J4 and
    ///   J6 by 10° preserves the tool orientation.
    ///
    /// The phase is defined modulo a full turn. The solver uses the reference
    /// angles and any J4/J6 limits to choose which pair to store. It can also
    /// use this recovery near a pole, where solving for J4 and J6 separately
    /// is numerically unstable. If the solver selects this approximation,
    /// [`Singularity::WristZero`] or [`Singularity::WristPi`] describes the
    /// stored wrist, even when the requested pose had a tiny nonzero bend.
    WristPhase,
}

/// Singularities present in a branch, in [`Singularity`] declaration order.
pub type SingularitySet = EnumSet<Singularity>;

/// Recovery methods used by a representative, in [`Recovery`] declaration order.
pub type RecoverySet = EnumSet<Recovery>;

/// Analytical branches in the order of [`Branch::index`].
#[repr(transparent)]
#[derive(Default, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BranchSet(u8);

impl BranchSet {
    /// An empty set.
    pub const fn empty() -> Self {
        Self(0)
    }

    /// Returns whether the set has no branches.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Returns whether the given branch belongs to the set.
    pub const fn contains(self, branch: Branch) -> bool {
        self.0 & (1 << branch.index()) != 0
    }

    /// Adds a branch to the set.
    pub fn insert(&mut self, branch: Branch) {
        self.0 |= 1 << branch.index();
    }

    /// Removes a branch if present.
    pub fn remove(&mut self, branch: Branch) {
        self.0 &= !(1 << branch.index());
    }

    /// Yields the branches present in ascending result-array index order.
    pub fn iter(self) -> impl Iterator<Item = Branch> {
        Branch::ALL
            .into_iter()
            .filter(move |&branch| self.contains(branch))
    }
}

impl FromIterator<Branch> for BranchSet {
    fn from_iter<I: IntoIterator<Item = Branch>>(branches: I) -> Self {
        let mut set = Self::empty();
        for branch in branches {
            set.insert(branch);
        }
        set
    }
}

impl fmt::Debug for BranchSet {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.debug_set().entries(self.iter()).finish()
    }
}

/// The outcome of checking one joint's configured angular range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointLimitStatus {
    /// No effective limit was checked for this joint.
    Unchecked,
    /// The angle lies in the allowed range, including its boundaries.
    WithinLimits,
    /// The angle lies outside the allowed range.
    Violated,
    /// The supplied index is outside the six-element joint array.
    InvalidJoint,
}

/// Per-joint limit outcomes. All six joints start unchecked with [`Default::default`].
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct JointLimitChecks {
    checked: JointSet,
    violated: JointSet,
}

impl JointLimitChecks {
    /// Returns the outcome for a zero-based joint index, or
    /// [`InvalidJoint`](JointLimitStatus::InvalidJoint) for an index outside `J1..=J6`.
    pub const fn status(self, joint: usize) -> JointLimitStatus {
        if joint > J6 {
            return JointLimitStatus::InvalidJoint;
        }
        if self.violated.contains(joint) {
            JointLimitStatus::Violated
        } else if self.checked.contains(joint) {
            JointLimitStatus::WithinLimits
        } else {
            JointLimitStatus::Unchecked
        }
    }

    /// Records the outcome for a zero-based joint index. An out-of-range index or
    /// the query-only [`InvalidJoint`](JointLimitStatus::InvalidJoint) leaves the checks unchanged.
    pub fn set(&mut self, joint: usize, status: JointLimitStatus) {
        match status {
            JointLimitStatus::Unchecked => {
                self.checked.remove(joint);
                self.violated.remove(joint);
            }
            JointLimitStatus::WithinLimits => {
                self.checked.insert(joint);
                self.violated.remove(joint);
            }
            JointLimitStatus::Violated => {
                self.checked.insert(joint);
                self.violated.insert(joint);
            }
            JointLimitStatus::InvalidJoint => {}
        }
    }

    /// All joints for which a limit was checked, including violations.
    pub const fn checked(self) -> JointSet {
        self.checked
    }

    /// The checked joints whose angles were outside their allowed ranges.
    pub const fn violated(self) -> JointSet {
        self.violated
    }
}

/// Branch identity, singularities, recovery and joint-limit diagnostics for one slot.
///
/// # Examples
///
/// Given an [`IKResults`](super::IKResults) array, read a branch's diagnostics
/// with `let meta = &results[branch.index()].meta;`.
///
/// In this example, the two wrist branches meet at J5 = 0. Wrist-phase recovery
/// provided a representative whose forward pose verifies. J4 is within its limit,
/// while J3 is outside its allowed range.
///
/// ```
/// use rs_opw_kinematics::ik_result::{
///     Branch, Elbow, GeometryStatus, IKMetadata, JointLimitStatus, Recovery, Shoulder, Singularity,
///     Wrist,
/// };
/// use rs_opw_kinematics::kinematic_traits::{J3, J4, J6, J_TOOL};
///
/// let principal = Branch::new(Shoulder::Second, Elbow::Positive, Wrist::Principal);
/// let flipped = Branch::new(Shoulder::Second, Elbow::Positive, Wrist::Flipped);
/// let mut meta = IKMetadata::new(principal, GeometryStatus::Verified);
/// meta.singularities = Singularity::WristZero.into();
/// meta.recovery = Recovery::WristPhase.into();
/// meta.family = [principal, flipped].into_iter().collect();
/// meta.limits.set(J3, JointLimitStatus::Violated);
/// meta.limits.set(J4, JointLimitStatus::WithinLimits);
/// meta.set_limiting_joint(Some(J3));
///
/// // Identify the singularity and how the joint angles were recovered.
/// assert!(meta.singularities.contains(Singularity::WristZero));
/// assert!(meta.recovery.contains(Recovery::WristPhase));
///
/// // Iterate the branches in the same family, in IKResults array order.
/// let slots: Vec<_> = meta.family.iter().map(Branch::index).collect();
/// assert_eq!(slots, [2, 6]);
///
/// // Inspect one joint, list all violations, or read the joint with the smallest margin.
/// assert_eq!(meta.limits.status(J4), JointLimitStatus::WithinLimits);
/// assert_eq!(meta.limits.status(J6), JointLimitStatus::Unchecked);
/// assert_eq!(meta.limits.status(J3), JointLimitStatus::Violated);
/// assert_eq!(meta.limits.violated().iter().collect::<Vec<_>>(), [J3]);
/// assert_eq!(meta.limiting_joint(), Some(J3));
/// assert_eq!(meta.limits.status(J_TOOL), JointLimitStatus::InvalidJoint);
/// ```
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct IKMetadata {
    /// Analytical branch assigned before filtering or ranking candidates.
    pub branch: Branch,
    /// Geometric outcome for this slot. A verified pose can still violate joint limits.
    pub geometry: GeometryStatus,
    /// Singularities identified for the branch in OPW model coordinates.
    pub singularities: SingularitySet,
    /// Recovery methods that contributed to the stored joint values.
    pub recovery: RecoverySet,
    /// Branches in the same geometric family, including this branch. An ordinary
    /// solution has a singleton family. Branches that meet at a wrist pole can
    /// have different representatives. An empty set means no family was identified.
    pub family: BranchSet,
    /// Limit outcomes for the stored joint angles.
    pub limits: JointLimitChecks,
    // A joint-array index or u8::MAX for None.
    limiting_joint: u8,
}

impl IKMetadata {
    /// Creates metadata for `branch` with the given `geometry` outcome.
    /// The sets are empty, all joint limits are unchecked, and the limiting joint is `None`.
    pub fn new(branch: Branch, geometry: GeometryStatus) -> Self {
        Self {
            branch,
            geometry,
            singularities: SingularitySet::empty(),
            recovery: RecoverySet::empty(),
            family: BranchSet::empty(),
            limits: JointLimitChecks::default(),
            limiting_joint: u8::MAX,
        }
    }

    /// Returns the zero-based joint index with the smallest signed limit margin,
    /// or `None` when no joint has a measured margin. Ties select the lowest index.
    /// The returned index can be used directly in a [`Joints`](crate::kinematic_traits::Joints) array.
    pub const fn limiting_joint(&self) -> Option<usize> {
        if self.limiting_joint == u8::MAX {
            None
        } else {
            Some(self.limiting_joint as usize)
        }
    }

    /// Records a limiting joint in `J1..=J6`. Passing `None` clears it.
    /// Passing an out-of-range index preserves the previously recorded value.
    pub fn set_limiting_joint(&mut self, joint: Option<usize>) {
        match joint {
            None => self.limiting_joint = u8::MAX,
            Some(index) if index <= J6 => self.limiting_joint = index as u8,
            Some(_) => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ik_result::{Elbow, Shoulder, Wrist};
    use crate::kinematic_traits::{J_BASE, J_TOOL, J1, J4, J6};

    const INVALID_INDICES: [usize; 7] =
        [J6 + 1, J_TOOL, J_BASE, 0xff, 256 + J4, 256 + J6, usize::MAX];

    #[test]
    fn family_and_singularities_retain_distinct_members_in_order() {
        let principal = Branch::new(Shoulder::Second, Elbow::Positive, Wrist::Principal);
        let flipped = Branch::new(Shoulder::Second, Elbow::Positive, Wrist::Flipped);
        let mut family: BranchSet = [flipped, principal, flipped].into_iter().collect();
        assert_eq!(family.iter().map(Branch::index).collect::<Vec<_>>(), [2, 6]);
        family.remove(principal);
        assert_eq!(family.iter().collect::<Vec<_>>(), [flipped]);

        let mut singularities = SingularitySet::empty();
        singularities.insert(Singularity::WristZero);
        singularities.insert(Singularity::FreeJ1);
        assert_eq!(
            singularities.iter().collect::<Vec<_>>(),
            [Singularity::FreeJ1, Singularity::WristZero]
        );
        assert!(!singularities.contains(Singularity::WristPi));

        let mut recovery: RecoverySet = [Recovery::FreeJ1Search, Recovery::WristPhase]
            .into_iter()
            .collect();
        recovery.remove(Recovery::FreeJ1Search);
        assert_eq!(recovery.iter().collect::<Vec<_>>(), [Recovery::WristPhase]);
    }

    #[test]
    fn joint_limit_outcomes_are_independent_and_replaceable() {
        use JointLimitStatus::{Unchecked, Violated, WithinLimits};

        let mut limits = JointLimitChecks::default();
        assert_eq!(limits.status(J4), Unchecked);
        limits.set(J6, WithinLimits);
        limits.set(J4, Violated);
        assert_eq!(limits.status(J4), Violated);
        assert_eq!(limits.checked().iter().collect::<Vec<_>>(), [J4, J6]);
        assert_eq!(limits.violated().iter().collect::<Vec<_>>(), [J4]);

        limits.set(J4, WithinLimits);
        assert_eq!(limits.status(J4), WithinLimits);
        assert!(limits.violated().is_empty());
        limits.set(J4, Violated);
        limits.set(J4, Unchecked);
        assert_eq!(limits.status(J4), Unchecked);
        assert!(limits.violated().is_empty());
        assert_eq!(limits.checked().iter().collect::<Vec<_>>(), [J6]);
    }

    #[test]
    fn joint_sets_ignore_indices_outside_the_six_axes() {
        let mut joints: JointSet = [J4, J1, J4].into_iter().chain(INVALID_INDICES).collect();
        assert_eq!(joints.iter().collect::<Vec<_>>(), [J1, J4]);
        for index in INVALID_INDICES {
            assert!(!joints.contains(index));
            assert!(!joints.insert(index));
            assert!(!joints.remove(index));
        }
        assert_eq!(joints.iter().collect::<Vec<_>>(), [J1, J4]);
        assert!(joints.insert(J6));
        assert!(!joints.insert(J6));
        assert!(joints.remove(J6));
        assert!(!joints.remove(J6));
    }

    #[test]
    fn invalid_limit_queries_and_updates_preserve_recorded_outcomes() {
        use JointLimitStatus::{InvalidJoint, Unchecked, Violated, WithinLimits};

        let mut limits = JointLimitChecks::default();
        limits.set(J4, Violated);
        limits.set(J6, WithinLimits);
        let expected = limits;
        for index in INVALID_INDICES {
            assert_eq!(limits.status(index), InvalidJoint);
            for status in [Unchecked, WithinLimits, Violated, InvalidJoint] {
                limits.set(index, status);
                assert_eq!(limits, expected);
            }
        }
        for joint in J1..=J6 {
            limits.set(joint, InvalidJoint);
            assert_eq!(limits, expected);
        }
    }

    #[test]
    fn limiting_joint_round_trips_valid_indices_and_only_none_clears_it() {
        let mut meta = IKMetadata::new(Branch::ALL[0], GeometryStatus::Verified);
        assert_eq!(meta.limiting_joint(), None);
        for joint in J1..=J6 {
            meta.set_limiting_joint(Some(joint));
            assert_eq!(meta.limiting_joint(), Some(joint));
            for index in INVALID_INDICES {
                meta.set_limiting_joint(Some(index));
                assert_eq!(meta.limiting_joint(), Some(joint));
            }
        }
        meta.set_limiting_joint(None);
        assert_eq!(meta.limiting_joint(), None);
    }
}
