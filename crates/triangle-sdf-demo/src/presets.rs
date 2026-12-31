//! Fixed geometry shared by the native UI and the headless entry point.
use crate::geometry::{Sphere, Triangle};
use glam::DVec3;

pub const SCENES: &[&str] = &[
    "interior",
    "separated",
    "tangent",
    "edge",
    "vertex",
    "center",
    "collinear",
    "point",
];

pub fn preset(name: &str) -> Result<(Triangle, Sphere), String> {
    let triangle = Triangle {
        vertices: [
            DVec3::new(-2., 0., -1.5),
            DVec3::new(2., 0., -1.5),
            DVec3::new(0., 0., 2.),
        ],
    };
    let sphere = Sphere {
        center: DVec3::new(0.35, 0.35, 0.15),
        radius: 0.8,
    };
    Ok(match name {
        "interior" => (triangle, sphere),
        "separated" => (
            triangle,
            Sphere {
                center: DVec3::new(0.35, 1.2, 0.15),
                ..sphere
            },
        ),
        "tangent" => (
            triangle,
            Sphere {
                center: DVec3::new(0.35, 0.8, 0.15),
                ..sphere
            },
        ),
        "edge" => (
            triangle,
            Sphere {
                center: DVec3::new(0., 0.3, -2.),
                ..sphere
            },
        ),
        "vertex" => (
            triangle,
            Sphere {
                center: DVec3::new(-2.5, 0.3, -2.),
                ..sphere
            },
        ),
        "center" => (
            triangle,
            Sphere {
                center: DVec3::new(0., 0., 0.),
                ..sphere
            },
        ),
        "collinear" => (
            Triangle {
                vertices: [DVec3::new(-2., 0., 0.), DVec3::ZERO, DVec3::new(2., 0., 0.)],
            },
            sphere,
        ),
        "point" => (
            Triangle {
                vertices: [DVec3::ZERO; 3],
            },
            sphere,
        ),
        _ => return Err(format!("scene must be one of: {}", SCENES.join(", "))),
    })
}

pub fn seed(triangle: Triangle, index: usize) -> Result<DVec3, String> {
    match index {
        0..=2 => Ok(triangle.vertices[index]),
        3 => Ok(triangle.vertices.iter().copied().sum::<DVec3>() / 3.),
        _ => Err("seed must be 0, 1, 2 (vertex) or 3 (centroid)".into()),
    }
}
