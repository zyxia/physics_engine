use crate::{
    Vec3,
    collision::{CollisionPipeline, Contact},
    world::{BodyId, World},
};
use std::time::Instant;

/// Timings for one fixed physics step. Every component is measured at its actual
/// boundary; the remainder of total is bookkeeping/clock overhead.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StepTimings {
    pub total_ns: u64,
    pub broad_ns: u64,
    pub narrow_ns: u64,
    pub solver_ns: u64,
    pub integration_ns: u64,
}

fn nanos(value: u128) -> u64 {
    u64::try_from(value).unwrap_or(u64::MAX)
}
fn elapsed(start: Option<Instant>) -> u64 {
    start.map_or(0, |start| nanos(start.elapsed().as_nanos()))
}

pub trait Solver {
    fn name(&self) -> &str;
    /// Owns time integration and constraint order; can query the shared collision pipeline repeatedly.
    fn step(
        &mut self,
        world: &mut World,
        collision: &mut CollisionPipeline,
        dt: f64,
        gravity: Vec3,
    );
    /// Optional measured execution. External solvers remain source-compatible;
    /// returning None means the plugin has not supplied phase instrumentation.
    fn step_profiled(
        &mut self,
        world: &mut World,
        collision: &mut CollisionPipeline,
        dt: f64,
        gravity: Vec3,
    ) -> Option<StepTimings> {
        self.step(world, collision, dt, gravity);
        None
    }
}
#[derive(Default)]
pub struct FreeFlight;
impl Solver for FreeFlight {
    fn name(&self) -> &str {
        "free"
    }
    fn step(&mut self, w: &mut World, c: &mut CollisionPipeline, dt: f64, g: Vec3) {
        free_step(w, c, dt, g, false);
    }
    fn step_profiled(
        &mut self,
        w: &mut World,
        c: &mut CollisionPipeline,
        dt: f64,
        g: Vec3,
    ) -> Option<StepTimings> {
        free_step(w, c, dt, g, true)
    }
}
fn free_step(
    w: &mut World,
    c: &mut CollisionPipeline,
    dt: f64,
    g: Vec3,
    profiled: bool,
) -> Option<StepTimings> {
    assert!(dt > 0. && dt.is_finite() && g.is_finite());
    let total = profiled.then(Instant::now);
    let kick = profiled.then(Instant::now);
    w.kick(g, dt);
    let kick_ns = elapsed(kick);
    c.detect(w);
    let drift = profiled.then(Instant::now);
    w.drift(dt);
    let integration_ns = kick_ns.saturating_add(elapsed(drift));
    total.map(|start| StepTimings {
        total_ns: elapsed(Some(start)),
        broad_ns: nanos(c.stats.broad_ns),
        narrow_ns: nanos(c.stats.narrow_ns),
        solver_ns: 0,
        integration_ns,
    })
}
pub struct Pgs {
    pub iterations: usize,
    pub stabilization: f64,
    pub slop: f64,
}
impl Default for Pgs {
    fn default() -> Self {
        Self {
            iterations: 20,
            stabilization: 0.2,
            slop: 0.001,
        }
    }
}
fn effective(w: &World, a: BodyId, b: BodyId, pa: Vec3, pb: Vec3, axis: Vec3) -> f64 {
    let x = w.body(a);
    let y = w.body(b);
    let ra = pa - x.pose.translation;
    let rb = pb - y.pose.translation;
    x.inverse_mass
        + y.inverse_mass
        + axis.dot(
            x.inv_inertia_world(ra.cross(axis)).cross(ra)
                + y.inv_inertia_world(rb.cross(axis)).cross(rb),
        )
}
fn relative(w: &World, a: BodyId, b: BodyId, pa: Vec3, pb: Vec3) -> Vec3 {
    w.body(b).point_velocity(pb) - w.body(a).point_velocity(pa)
}
fn impulse(w: &mut World, a: BodyId, b: BodyId, pa: Vec3, pb: Vec3, j: Vec3) {
    w.body_mut(a).impulse(pa, -j);
    w.body_mut(b).impulse(pb, j);
}
struct Row {
    c: Contact,
    n: f64,
    t: Vec3,
    target: f64,
}
impl Pgs {
    fn step_inner(
        &mut self,
        w: &mut World,
        collision: &mut CollisionPipeline,
        dt: f64,
        g: Vec3,
        profiled: bool,
    ) -> Option<StepTimings> {
        assert!(self.iterations > 0 && dt > 0. && dt.is_finite() && g.is_finite());
        assert!(self.stabilization.is_finite() && (0. ..=1.).contains(&self.stabilization));
        assert!(self.slop.is_finite() && self.slop >= 0.);
        let total = profiled.then(Instant::now);
        let kick = profiled.then(Instant::now);
        w.kick(g, dt);
        let kick_ns = elapsed(kick);
        collision.detect(w);
        let solve = profiled.then(Instant::now);
        let mut rows: Vec<_> = collision
            .contacts
            .iter()
            .map(|&c| {
                let vn = relative(w, c.a, c.b, c.point_a, c.point_b).dot(c.normal);
                let bias = if c.separation > 0. {
                    -c.separation / dt
                } else {
                    self.stabilization * (-c.separation - self.slop).max(0.) / dt
                };
                let target = if c.separation <= self.slop && vn < -1. {
                    bias.max(-vn * c.restitution)
                } else {
                    bias
                };
                Row {
                    c,
                    n: 0.,
                    t: Vec3::ZERO,
                    target,
                }
            })
            .collect();
        let joints = w.joints().to_vec();
        for _ in 0..self.iterations {
            for j in &joints {
                let pa = w.body(j.a).pose.transform_point(j.local_a);
                let pb = w.body(j.b).pose.transform_point(j.local_b);
                let d = pb - pa;
                let l = d.length();
                // A zero-length distance joint constrains its two anchors to coincide.
                // Its radial derivative is undefined at coincidence, so use three
                // Cartesian rows instead of silently dropping the joint there.
                if j.length == 0. {
                    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                        let k = effective(w, j.a, j.b, pa, pb, axis);
                        if k <= 1e-12 {
                            continue;
                        }
                        let vn = relative(w, j.a, j.b, pa, pb).dot(axis);
                        let lambda = (-self.stabilization * d.dot(axis) / dt - vn) / k;
                        impulse(w, j.a, j.b, pa, pb, axis * lambda);
                    }
                    continue;
                }
                // Coincident anchors with a positive rest length have no unique
                // radial axis. Choose a reproducible direction to separate them.
                let axis = if l < 1e-12 { Vec3::X } else { d / l };
                let k = effective(w, j.a, j.b, pa, pb, axis);
                if k <= 1e-12 {
                    continue;
                }
                let vn = relative(w, j.a, j.b, pa, pb).dot(axis);
                let lambda = (-self.stabilization * (l - j.length) / dt - vn) / k;
                impulse(w, j.a, j.b, pa, pb, axis * lambda);
            }
            for row in &mut rows {
                let c = row.c;
                let n = c.normal;
                let k = effective(w, c.a, c.b, c.point_a, c.point_b, n);
                if k <= 1e-12 {
                    continue;
                }
                let vn = relative(w, c.a, c.b, c.point_a, c.point_b).dot(n);
                let next = (row.n + (row.target - vn) / k).max(0.);
                impulse(w, c.a, c.b, c.point_a, c.point_b, n * (next - row.n));
                row.n = next;
                // Tangential impulse projected to the Coulomb disk.
                let v = relative(w, c.a, c.b, c.point_a, c.point_b);
                let vt = v - n * v.dot(n);
                let mut next_t = row.t;
                if vt.length_squared() > 1e-18 {
                    let tangent = vt.normalize();
                    let kt = effective(w, c.a, c.b, c.point_a, c.point_b, tangent);
                    if kt > 1e-12 {
                        next_t -= tangent * (vt.length() / kt);
                    }
                }
                let radius = c.friction * row.n;
                if next_t.length() > radius {
                    next_t = next_t.normalize_or_zero() * radius;
                }
                impulse(w, c.a, c.b, c.point_a, c.point_b, next_t - row.t);
                row.t = next_t;
            }
        }
        let solver_ns = elapsed(solve);
        let drift = profiled.then(Instant::now);
        w.drift(dt);
        let integration_ns = kick_ns.saturating_add(elapsed(drift));
        // As in the original step, row storage is released after drift. Include
        // that cleanup in total, without labeling it as integration or solving.
        drop(rows);
        drop(joints);
        total.map(|start| StepTimings {
            total_ns: elapsed(Some(start)),
            broad_ns: nanos(collision.stats.broad_ns),
            narrow_ns: nanos(collision.stats.narrow_ns),
            solver_ns,
            integration_ns,
        })
    }
}
impl Solver for Pgs {
    fn name(&self) -> &str {
        "pgs"
    }
    fn step(&mut self, w: &mut World, collision: &mut CollisionPipeline, dt: f64, g: Vec3) {
        self.step_inner(w, collision, dt, g, false);
    }
    fn step_profiled(
        &mut self,
        w: &mut World,
        collision: &mut CollisionPipeline,
        dt: f64,
        g: Vec3,
    ) -> Option<StepTimings> {
        self.step_inner(w, collision, dt, g, true)
    }
}
