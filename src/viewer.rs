//! A bounded interactive session over the same world, collision pipeline and solvers
//! used by the CLI. Rendering consumes snapshots and never integrates physics.

use crate::{
    Rotation, Vec3,
    broad_phase::{BroadPhase, BruteForce, SweepAndPrune},
    collision::CollisionPipeline,
    scenes,
    solver::{FreeFlight, Pgs, Solver},
    world::World,
};
use std::fmt::Write;

pub const VIEWER_DT: f64 = 1. / 120.;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ViewerConfig {
    pub scene: String,
    pub broad: String,
    pub solver: String,
    pub count: usize,
    pub iterations: usize,
}

impl Default for ViewerConfig {
    fn default() -> Self {
        Self {
            scene: "stack".into(),
            broad: "sap".into(),
            solver: "pgs".into(),
            count: 5,
            iterations: 20,
        }
    }
}

impl ViewerConfig {
    pub fn validate(&self) -> Result<(), String> {
        if !matches!(self.scene.as_str(), "stack" | "chain") {
            return Err("scene must be stack or chain".into());
        }
        if !matches!(self.broad.as_str(), "nxn" | "sap") {
            return Err("broad phase must be nxn or sap".into());
        }
        if !matches!(self.solver.as_str(), "pgs" | "free") {
            return Err("solver must be pgs or free".into());
        }
        if self.count > 64 {
            return Err("interactive count must be at most 64".into());
        }
        if self.iterations > 200 || (self.solver == "pgs" && self.iterations == 0) {
            return Err("PGS iterations must be 1..=200 (FreeFlight also accepts 0)".into());
        }
        Ok(())
    }
}

fn broad_phase(config: &ViewerConfig) -> Box<dyn BroadPhase> {
    if config.broad == "nxn" {
        Box::new(BruteForce)
    } else {
        Box::<SweepAndPrune>::default()
    }
}

pub struct ViewerSession {
    config: ViewerConfig,
    world: World,
    collision: CollisionPipeline,
    // Debug queries must not alter the solver's persistent manifold history.
    observer: CollisionPipeline,
    solver: Box<dyn Solver>,
    step: u64,
    snapshot: Option<String>,
}

impl ViewerSession {
    pub fn new(config: ViewerConfig) -> Result<Self, String> {
        config.validate()?;
        let world = if config.scene == "stack" {
            scenes::stack(config.count)
        } else {
            scenes::chain(config.count)
        };
        let solver: Box<dyn Solver> = if config.solver == "pgs" {
            Box::new(Pgs {
                iterations: config.iterations,
                ..Pgs::default()
            })
        } else {
            Box::new(FreeFlight)
        };
        Ok(Self {
            collision: CollisionPipeline::new(broad_phase(&config), 0.02),
            observer: CollisionPipeline::new(broad_phase(&config), 0.02),
            config,
            world,
            solver,
            step: 0,
            snapshot: None,
        })
    }

    /// Rebuild from the same deterministic scene. Invalid configuration leaves
    /// the existing session intact.
    pub fn reset(&mut self, config: ViewerConfig) -> Result<(), String> {
        *self = Self::new(config)?;
        Ok(())
    }

    pub fn config(&self) -> &ViewerConfig {
        &self.config
    }

    pub fn world(&self) -> &World {
        &self.world
    }

    pub fn step_index(&self) -> u64 {
        self.step
    }

    /// Advance a bounded number of actual Rust solver steps. Wall-clock playback
    /// speed never changes this fixed physical timestep.
    pub fn step(&mut self, steps: usize) -> Result<(), String> {
        if !(1..=240).contains(&steps) {
            return Err("steps per request must be 1..=240".into());
        }
        let next = self
            .step
            .checked_add(steps as u64)
            .ok_or("step counter overflow")?;
        self.snapshot = None;
        for _ in 0..steps {
            self.solver.step(
                &mut self.world,
                &mut self.collision,
                VIEWER_DT,
                Vec3::new(0., -9.81, 0.),
            );
            self.world.validate().map_err(str::to_owned)?;
            self.step += 1;
        }
        debug_assert_eq!(self.step, next);
        Ok(())
    }

    /// Serialize the current pose and its final-pose debug contacts. This uses a
    /// separate persistent collision pipeline, so inspecting/pausing the viewer
    /// cannot influence a later solver step. Only the two built-in cuboid scenes
    /// are exposed; adding geometry requires extending this render protocol.
    pub fn snapshot_json(&mut self) -> String {
        if let Some(snapshot) = &self.snapshot {
            return snapshot.clone();
        }
        self.observer.detect(&self.world);
        let mut json = String::with_capacity(2048 + self.world.bodies().len() * 500);
        write!(
            json,
            "{{\"config\":{{\"scene\":\"{}\",\"broad\":\"{}\",\"solver\":\"{}\",\"count\":{},\"iterations\":{}}},\"step\":{},\"time\":{},\"dt\":{},\"bodies\":[",
            self.config.scene, self.config.broad, self.config.solver, self.config.count,
            self.config.iterations, self.step, self.step as f64 * VIEWER_DT, VIEWER_DT,
        ).unwrap();
        for (id, body) in self.world.bodies().iter().enumerate() {
            comma(&mut json, id);
            write!(
                json,
                "{{\"id\":{id},\"dynamic\":{},\"position\":",
                body.is_dynamic()
            )
            .unwrap();
            vector(&mut json, body.pose.translation);
            json.push_str(",\"rotation\":");
            rotation(&mut json, body.pose.rotation);
            json.push_str(",\"linear_velocity\":");
            vector(&mut json, body.linear_velocity);
            json.push_str(",\"angular_velocity\":");
            vector(&mut json, body.angular_velocity);
            json.push('}');
        }
        json.push_str("],\"colliders\":[");
        for (id, collider) in self.world.colliders().iter().enumerate() {
            comma(&mut json, id);
            let pose = self.world.collider_pose(collider);
            write!(
                json,
                "{{\"id\":{id},\"body\":{},\"position\":",
                collider.body.0
            )
            .unwrap();
            vector(&mut json, pose.translation);
            json.push_str(",\"rotation\":");
            rotation(&mut json, pose.rotation);
            json.push_str(",\"half_extents\":");
            vector(
                &mut json,
                collider
                    .shape
                    .as_cuboid()
                    .expect("viewer scenes use cuboids")
                    .half_extents,
            );
            json.push('}');
        }
        json.push_str("],\"joints\":[");
        let mut max_joint_error = 0_f64;
        for (id, joint) in self.world.joints().iter().enumerate() {
            comma(&mut json, id);
            let a = self.world.body(joint.a).pose.transform_point(joint.local_a);
            let b = self.world.body(joint.b).pose.transform_point(joint.local_b);
            let error = ((b - a).length() - joint.length).abs();
            max_joint_error = max_joint_error.max(error);
            json.push_str("{\"a\":");
            vector(&mut json, a);
            json.push_str(",\"b\":");
            vector(&mut json, b);
            write!(json, ",\"length\":{},\"error\":{error}}}", joint.length).unwrap();
        }
        json.push_str("],\"pairs\":[");
        for (id, pair) in self.observer.pairs().iter().enumerate() {
            comma(&mut json, id);
            write!(json, "[{},{}]", pair.0.0, pair.1.0).unwrap();
        }
        json.push_str("],\"contacts\":[");
        let mut max_penetration = 0_f64;
        for (id, contact) in self.observer.contacts.iter().enumerate() {
            comma(&mut json, id);
            json.push_str("{\"point_a\":");
            vector(&mut json, contact.point_a);
            json.push_str(",\"point_b\":");
            vector(&mut json, contact.point_b);
            json.push_str(",\"normal\":");
            vector(&mut json, contact.normal);
            write!(json, ",\"separation\":{}}}", contact.separation).unwrap();
            max_penetration = max_penetration.max(-contact.separation);
        }
        write!(
            json,
            "],\"stats\":{{\"candidates\":{},\"contacts\":{},\"max_penetration\":{max_penetration},\"max_joint_error\":{max_joint_error},\"unsupported\":{}}}}}",
            self.observer.stats.candidates, self.observer.stats.contacts, self.observer.stats.unsupported,
        ).unwrap();
        self.snapshot = Some(json.clone());
        json
    }
}

fn comma(out: &mut String, index: usize) {
    if index != 0 {
        out.push(',');
    }
}

fn vector(out: &mut String, vector: Vec3) {
    write!(out, "[{},{},{}]", vector.x, vector.y, vector.z).unwrap();
}

fn rotation(out: &mut String, rotation: Rotation) {
    write!(
        out,
        "[{},{},{},{}]",
        rotation.x, rotation.y, rotation.z, rotation.w
    )
    .unwrap();
}
