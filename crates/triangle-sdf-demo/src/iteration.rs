use crate::{Sphere, Triangle, closest_point, geometry::length};
use glam::DVec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PgConfig {
    pub initial_step: f64,
    pub armijo: f64,
    pub backtrack: f64,
    pub min_step: f64,
    pub max_backtracks: usize,
    pub tolerance: f64,
    pub max_iterations: usize,
}

impl Default for PgConfig {
    fn default() -> Self {
        Self {
            initial_step: 1.,
            armijo: 1e-4,
            backtrack: 0.5,
            min_step: 1e-14,
            max_backtracks: 64,
            tolerance: 1e-9,
            max_iterations: 256,
        }
    }
}

impl PgConfig {
    pub fn validate(self) -> Result<(), String> {
        if !self.initial_step.is_finite()
            || self.initial_step <= 0.
            || !self.min_step.is_finite()
            || self.min_step <= 0.
            || self.min_step > self.initial_step
            || !self.armijo.is_finite()
            || !(0. ..1.).contains(&self.armijo)
            || self.armijo == 0.
            || !self.backtrack.is_finite()
            || !(0. ..1.).contains(&self.backtrack)
            || self.backtrack == 0.
            || !self.tolerance.is_finite()
            || self.tolerance < 0.
            || self.max_backtracks == 0
            || self.max_backtracks > 128
            || self.max_iterations > 100_000
        {
            return Err("invalid projected-gradient parameters".into());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IterationStatus {
    Running,
    Converged,
    CenterSingularity,
    LineSearchStalled,
    IterationLimit,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IterationSample {
    pub k: usize,
    pub point: DVec3,
    pub unprojected: Option<DVec3>,
    pub distance: f64,
    pub phi: f64,
    pub normal: Option<DVec3>,
    pub sphere_point: Option<DVec3>,
    pub step_length: f64,
    pub displacement: f64,
    pub residual: f64,
    pub line_search_steps: usize,
}

#[derive(Clone, Debug)]
pub struct ProjectedGradient {
    pub triangle: Triangle,
    pub sphere: Sphere,
    pub config: PgConfig,
    pub trace: Vec<IterationSample>,
    pub status: IterationStatus,
    pub residual_reference: f64,
}

impl ProjectedGradient {
    /// The caller supplies a feasible seed (a vertex or convex combination).
    pub fn new(
        triangle: Triangle,
        sphere: Sphere,
        seed: DVec3,
        config: PgConfig,
    ) -> Result<Self, String> {
        config.validate()?;
        triangle.validate()?;
        let [a, b, c] = triangle.vertices;
        let diameter = length(b - a).max(length(c - b)).max(length(a - c));
        if !diameter.is_finite() {
            return Err("triangle diameter exceeds f64 range".into());
        }
        let mut run = Self {
            triangle,
            sphere,
            config,
            trace: Vec::new(),
            status: IterationStatus::Running,
            residual_reference: if diameter > 0. { diameter } else { 1. },
        };
        let sdf = sphere.sample(seed)?;
        let residual = run.residual(seed, sdf.normal)?;
        run.trace.push(IterationSample {
            k: 0,
            point: seed,
            unprojected: None,
            distance: sdf.distance,
            phi: sdf.phi,
            normal: sdf.normal,
            sphere_point: sdf.sphere_point,
            step_length: 0.,
            displacement: 0.,
            residual,
            line_search_steps: 0,
        });
        run.update_status();
        Ok(run)
    }

    fn residual(&self, point: DVec3, gradient: Option<DVec3>) -> Result<f64, String> {
        let Some(gradient) = gradient else {
            return Ok(0.);
        };
        let h = self.residual_reference;
        let projected = closest_point(point - h * gradient, self.triangle)?.point;
        let value = length(projected - point) / h;
        if value.is_finite() {
            Ok(value)
        } else {
            Err("non-finite projected residual".into())
        }
    }

    fn update_status(&mut self) {
        let current = self.trace.last().expect("initial sample exists");
        self.status = if current.normal.is_none() {
            IterationStatus::CenterSingularity
        } else if current.residual <= self.config.tolerance {
            IterationStatus::Converged
        } else if current.k >= self.config.max_iterations {
            IterationStatus::IterationLimit
        } else {
            IterationStatus::Running
        };
    }

    /// Append one accepted projected update; rejected trials do not add frames.
    pub fn step(&mut self) -> Result<bool, String> {
        if self.status != IterationStatus::Running {
            return Ok(false);
        }
        let current = *self.trace.last().expect("initial sample exists");
        let Some(gradient) = current.normal else {
            return Ok(false);
        };
        let mut alpha = self.config.initial_step;
        for reductions in 0..self.config.max_backtracks {
            if alpha < self.config.min_step {
                break;
            }
            let unprojected = current.point - alpha * gradient;
            let point = closest_point(unprojected, self.triangle)?.point;
            let direction = point - current.point;
            let displacement = length(direction);
            if displacement == 0. {
                break;
            }
            let sdf = self.sphere.sample(point)?;
            // Stable distance change; radius is a constant in the SDF objective.
            let scale = sdf.distance.max(current.distance);
            let change = direction.dot(
                (point - self.sphere.center) / scale + (current.point - self.sphere.center) / scale,
            ) / (sdf.distance / scale + current.distance / scale);
            if sdf.distance <= current.distance
                && change.is_finite()
                && change <= 0.
                && change <= self.config.armijo * gradient.dot(direction)
            {
                let residual = self.residual(point, sdf.normal)?;
                self.trace.push(IterationSample {
                    k: current.k + 1,
                    point,
                    unprojected: Some(unprojected),
                    distance: sdf.distance,
                    phi: sdf.phi,
                    normal: sdf.normal,
                    sphere_point: sdf.sphere_point,
                    step_length: alpha,
                    displacement,
                    residual,
                    line_search_steps: reductions,
                });
                self.update_status();
                return Ok(true);
            }
            alpha *= self.config.backtrack;
        }
        self.status = IterationStatus::LineSearchStalled;
        Ok(false)
    }

    pub fn run(&mut self) -> Result<(), String> {
        while self.step()? {}
        Ok(())
    }
}
