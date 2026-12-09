use crate::kinematic_traits::J6;
use std::fmt;

/// A set of rotary joint indices from [`J1`](crate::kinematic_traits::J1) through [`J6`].
/// Iteration yields indices in ascending order. Indices outside this range are ignored.
#[repr(transparent)]
#[derive(Default, Clone, Copy, PartialEq, Eq, Hash)]
pub struct JointSet(u8);

impl JointSet {
    /// A set containing no joints.
    pub const fn empty() -> Self {
        Self(0)
    }

    /// A set containing all six rotary joints.
    pub const fn all() -> Self {
        Self((1 << (J6 + 1)) - 1)
    }

    /// Returns the number of joints in the set.
    pub const fn len(self) -> usize {
        self.0.count_ones() as usize
    }

    /// Returns whether the set has no members.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    const fn bit(joint: usize) -> u8 {
        if joint <= J6 { 1 << joint } else { 0 }
    }

    /// Returns whether the set contains this joint. An out-of-range index returns `false`.
    pub const fn contains(self, joint: usize) -> bool {
        self.0 & Self::bit(joint) != 0
    }

    /// Inserts the joint and returns whether the set changed.
    pub fn insert(&mut self, joint: usize) -> bool {
        let before = self.0;
        self.0 |= Self::bit(joint);
        self.0 != before
    }

    /// Removes the joint and returns whether the set changed.
    pub fn remove(&mut self, joint: usize) -> bool {
        let before = self.0;
        self.0 &= !Self::bit(joint);
        self.0 != before
    }

    /// Yields the joint indices in ascending order.
    pub const fn iter(self) -> JointSetIter {
        JointSetIter(self.0)
    }
}

impl FromIterator<usize> for JointSet {
    fn from_iter<I: IntoIterator<Item = usize>>(joints: I) -> Self {
        let mut set = Self::empty();
        for joint in joints {
            set.insert(joint);
        }
        set
    }
}

impl IntoIterator for JointSet {
    type Item = usize;
    type IntoIter = JointSetIter;

    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

impl fmt::Debug for JointSet {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.debug_set().entries(*self).finish()
    }
}

/// Iterates over the indices in a [`JointSet`] from the base to the flange.
#[derive(Debug, Clone)]
pub struct JointSetIter(u8);

impl Iterator for JointSetIter {
    type Item = usize;

    fn next(&mut self) -> Option<usize> {
        if self.0 == 0 {
            return None;
        }
        let joint = self.0.trailing_zeros() as usize;
        self.0 &= !(1 << joint);
        Some(joint)
    }
}
