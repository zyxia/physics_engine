//! A geometry-only projected-gradient experiment for a triangle and sphere SDF.
//! No rigid-body world, collision pipeline, protocol, window or GPU is used here.
pub mod geometry;
pub mod iteration;
pub mod presets;
pub mod report;

pub use geometry::{ClosestPoint, Feature, SdfSample, Sphere, Triangle, closest_point};
pub use iteration::{IterationSample, IterationStatus, PgConfig, ProjectedGradient};
