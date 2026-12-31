use glam::DVec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Triangle {
    pub vertices: [DVec3; 3],
}

impl Triangle {
    pub fn validate(self) -> Result<(), String> {
        if self.vertices.iter().all(|point| point.is_finite()) {
            Ok(())
        } else {
            Err("triangle vertices must be finite".into())
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    pub center: DVec3,
    pub radius: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SdfSample {
    pub distance: f64,
    pub phi: f64,
    /// Outward SDF gradient. Undefined at the sphere center.
    pub normal: Option<DVec3>,
    /// Sphere-surface point in the query direction; not unique at the center.
    pub sphere_point: Option<DVec3>,
}

impl Sphere {
    pub fn validate(self) -> Result<(), String> {
        if self.center.is_finite() && self.radius.is_finite() && self.radius >= 0. {
            Ok(())
        } else {
            Err("sphere center must be finite and radius finite/nonnegative".into())
        }
    }

    pub fn sample(self, point: DVec3) -> Result<SdfSample, String> {
        self.validate()?;
        if !point.is_finite() {
            return Err("SDF query point must be finite".into());
        }
        let offset = point - self.center;
        let distance = length(offset);
        let phi = distance - self.radius;
        if !offset.is_finite() || !distance.is_finite() || !phi.is_finite() {
            return Err("SDF query exceeds the finite f64 coordinate range".into());
        }
        let normal = (distance > 0.).then(|| offset / distance);
        let sphere_point = if self.radius == 0. {
            Some(self.center)
        } else {
            normal.map(|normal| self.center + self.radius * normal)
        };
        if sphere_point.is_some_and(|point| !point.is_finite()) {
            return Err("sphere-surface point exceeds the finite f64 range".into());
        }
        Ok(SdfSample {
            distance,
            phi,
            normal,
            sphere_point,
        })
    }

    pub fn phi(self, point: DVec3) -> Result<f64, String> {
        Ok(self.sample(point)?.phi)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Feature {
    Face,
    /// Edges 0=AB, 1=BC, 2=CA.
    Edge(usize),
    Vertex(usize),
    /// A collinear or point triangle, queried as its edge union.
    Degenerate,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosestPoint {
    pub point: DVec3,
    pub barycentric: [f64; 3],
    pub feature: Feature,
}

pub(crate) fn length(value: DVec3) -> f64 {
    value.x.hypot(value.y).hypot(value.z)
}

fn feature(weights: [f64; 3]) -> Feature {
    let zero = weights.map(|weight| weight <= 1e-12);
    for (index, &weight) in weights.iter().enumerate() {
        if weight >= 1. - 1e-12 {
            return Feature::Vertex(index);
        }
    }
    match zero {
        [_, _, true] => Feature::Edge(0),
        [true, _, _] => Feature::Edge(1),
        [_, true, _] => Feature::Edge(2),
        _ => Feature::Face,
    }
}

fn segment(point: DVec3, a: DVec3, b: DVec3, ia: usize, ib: usize) -> Result<ClosestPoint, String> {
    let edge = b - a;
    let scale = edge.abs().max_element();
    let t = if scale == 0. {
        0.
    } else {
        let scaled_edge = edge / scale;
        let value = ((point - a) / scale).dot(scaled_edge) / scaled_edge.length_squared();
        if value.is_nan() {
            return Err("segment projection exceeds the f64 range".into());
        }
        value.clamp(0., 1.)
    };
    let mut barycentric = [0.; 3];
    barycentric[ia] = 1. - t;
    barycentric[ib] = t;
    Ok(ClosestPoint {
        point: a + t * edge,
        barycentric,
        feature: feature(barycentric),
    })
}

/// Closed-form projection onto the finite triangle: supporting-plane projection
/// when inside, otherwise the closest of the three finite edge segments.
/// Collinear/point triangles naturally fall back to the same segment queries.
pub fn closest_point(point: DVec3, triangle: Triangle) -> Result<ClosestPoint, String> {
    triangle.validate()?;
    if !point.is_finite() {
        return Err("projection point must be finite".into());
    }
    let [a, b, c] = triangle.vertices;
    let ab = b - a;
    let ac = c - a;
    let scale = ab.abs().max_element().max(ac.abs().max_element());
    if !ab.is_finite() || !ac.is_finite() || !scale.is_finite() {
        return Err("triangle edge exceeds the finite f64 range".into());
    }
    let mut degenerate = scale == 0.;
    if scale > 0. {
        // Work relative to A and scale edges before cross products. This avoids
        // absolute-coordinate cancellation and the Gram determinant subtraction.
        let e0 = ab / scale;
        let e1 = ac / scale;
        let cross = e0.cross(e1);
        let area = length(cross);
        degenerate = area == 0.;
        if !degenerate {
            let normal = cross / area;
            let relative = point - a;
            let projected = relative - relative.dot(normal) * normal;
            let scaled = projected / scale;
            let v = scaled.cross(e1).dot(normal) / area;
            let w = e0.cross(scaled).dot(normal) / area;
            let weights = [1. - v - w, v, w];
            if weights
                .iter()
                .all(|value| value.is_finite() && *value >= 0.)
            {
                let result = point - relative.dot(normal) * normal;
                if !result.is_finite() {
                    return Err("face projection exceeds the f64 range".into());
                }
                return Ok(ClosestPoint {
                    point: result,
                    barycentric: weights,
                    feature: feature(weights),
                });
            }
        }
    }
    let mut best = segment(point, a, b, 0, 1)?;
    let mut distance = length(point - best.point);
    for candidate in [segment(point, b, c, 1, 2)?, segment(point, c, a, 2, 0)?] {
        let candidate_distance = length(point - candidate.point);
        if candidate_distance < distance {
            best = candidate;
            distance = candidate_distance;
        }
    }
    if !best.point.is_finite() || !distance.is_finite() {
        return Err("closest point exceeds the finite f64 range".into());
    }
    if degenerate {
        best.feature = Feature::Degenerate;
    }
    Ok(best)
}
