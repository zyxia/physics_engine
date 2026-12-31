//! Rigid-body algorithm laboratory. Collision geometry is fixed; broad phase and dynamics are plugins.
pub mod broad_phase;
pub mod collision;
pub mod native_server;
pub mod scenes;
pub mod solver;
pub mod viewer;
pub mod world;
pub use parry3d_f64::math::{Pose, Rotation, Vector as Vec3};
pub use parry3d_f64::shape::SharedShape;
