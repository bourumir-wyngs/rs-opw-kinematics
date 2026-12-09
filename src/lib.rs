//! Rust implementation of inverse and forward kinematic solutions for six-axis industrial robots
//! with a parallel base and spherical wrist
//!
//! This work builds upon the 2014 paper titled _An Analytical Solution of the Inverse Kinematics Problem of Industrial
//! Serial Manipulators with an Ortho-parallel Basis and a Spherical Wrist_, authored by Mathias Brandstötter, Arthur
//! Angerer, and Michael Hofbaur. The paper is available on [ResearchGate](https://www.researchgate.net/profile/Mathias-Brandstoetter/publication/264212870_An_Analytical_Solution_of_the_Inverse_Kinematics_Problem_of_Industrial_Serial_Manipulators_with_an_Ortho-parallel_Basis_and_a_Spherical_Wrist/links/53d2417e0cf2a7fbb2e98b09/An-Analytical-Solution-of-the-Inverse-Kinematics-Problem-of-Industrial-Serial-Manipulators-with-an-Ortho-parallel-Basis-and-a-Spherical-Wrist.pdf).
//! Additionally, it draws inspiration from a similar C++ project,
//! [Jmeyer1292/opw_kinematics](https://github.com/Jmeyer1292/opw_kinematics), which served as a reference
//! implementation for generating data for the test suite. This documentation also incorporates the robot diagram
//! from that project.
//!
//! # Features
//!
//! - [`Kinematics::ik`](kinematic_traits::Kinematics::ik) returns a fixed slot for each of the
//!   eight six-axis OPW branches, including missing roots and joint-limit violations.
//!   A joint reference guides the choice of turns and singular representatives within each slot.
//! - [`inverse`](kinematic_traits::Kinematics::inverse) returns verified, constraint-compliant
//!   solutions. [`inverse_continuing`](kinematic_traits::Kinematics::inverse_continuing) also
//!   orders them by proximity to the previous joints and the configured constraint centers.
//! - For kinematic singularity at J5 = 0° or J5 = ±180° positions, this solver provides reasonable J4 and J6
//!   values close to the previous positions of these joints (and not arbitrary ones that may result in a large jerk
//!   of the real robot).
//! - Jacobian, torques, and velocities
//! - The robot can be equipped with the tool and placed on the base, planning for the desired location and orientation
//!   of the tool center point (TCP) rather than any part of the robot.
//! - Experimental support for parameter extraction from URDF.
//! - Optional robot visualization, enabled with the `visualization` Cargo feature.
//!  
//! # Parameters
//!
//! This library uses seven kinematic parameters (_a1, a2, b, c1, c2, c3_, and _c4_). This solver assumes that the arm is
//! at zero when all joints stick straight up in the air, as seen in the image below. It also assumes that all
//! rotations are positive about the base axis of the robot. No other setup is required.
//!
//! ![OPW Diagram](https://bourumir-wyngs.github.io/rs-opw-kinematics/documentation/opw.gif)
//!
//! To use the library, fill out an `opw_kinematics::Parameters` data structure.
//!
//! ## Examples
//!
//! The following examples demonstrate various functionalities provided by this crate:
//!
//! - **basic.rs**: Basic inverse and forward kinematics, including handling of singularities.
//! - **constraints.rs**: Limiting the rotation range of robot joints.
//! - **jacobian.rs**: Calculating Jacobian matrices for kinematic analysis.
//! - **parallelogram.rs**: Supporting robotic arms with a parallelogram mechanism.
//! - **tool_and_base.rs**: Configuring robots with a tool attachment and positioning on a specified base.
//! - **frame.rs**: Using frames, a foundational concept in robotic programming for managing coordinates.
//! - **complete_visible_robot.rs**: Constructing a complete robot with both shape and kinematics, including visualization.

/// Re-export of the `glam` version used by public geometry APIs.
///
/// Downstream crates should import vector and quaternion types from here, for example
/// `rs_opw_kinematics::glam::DVec3`, to avoid type mismatches with another `glam` version.
pub use glam;

/// Loads and scales a triangle mesh using the crate's compatible Parry backend.
///
/// Available with the `rs-read-trimesh` feature, which is included in the default
/// `allow_filesystem` feature.
#[cfg(feature = "rs-read-trimesh")]
pub use rs_read_trimesh::load_trimesh;

pub mod parameters;
pub mod parameters_robots;

#[cfg(feature = "allow_filesystem")]
pub mod parameters_from_file;

pub mod ik_result;
pub mod kinematic_traits;
pub mod kinematics_impl;
pub mod pose;
mod singularity;
#[path = "utils/utils.rs"]
pub mod utils;

pub mod constraints;

pub mod tool;

pub mod frame;

pub mod parallelogram;

pub mod jacobian;

#[cfg(feature = "allow_filesystem")]
pub mod parameter_error;
#[cfg(feature = "allow_filesystem")]
pub mod urdf;

#[cfg(feature = "allow_filesystem")]
#[path = "utils/simplify_joint_name.rs"]
mod simplify_joint_name;

#[cfg(feature = "collisions")]
pub mod collisions;

#[cfg(feature = "stroke_planning")]
#[path = "path_plan/cartesian.rs"]
pub mod cartesian;

#[cfg(feature = "collisions")]
pub mod kinematics_with_shape;

#[path = "visualize/visualization.rs"]
#[cfg(feature = "visualization")]
pub mod visualization;

#[path = "visualize/camera_controller.rs"]
#[cfg(feature = "visualization")]
mod camera_controller;

#[cfg(feature = "stroke_planning")]
#[path = "path_plan/rrt.rs"]
pub mod rrt;

#[cfg(feature = "stroke_planning")]
#[path = "path_plan/rrt_to.rs"]
mod rrt_to;

#[cfg(test)]
mod tests;
