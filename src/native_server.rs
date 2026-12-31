//! Physics producer for the native display protocol. No window or web dependency.
use crate::{
    Vec3,
    broad_phase::{BroadPhase, BruteForce, SweepAndPrune},
    collision::CollisionPipeline,
    scenes,
    solver::{FreeFlight, Pgs, Solver, StepTimings},
    world::World,
};
use physics_protocol::{
    ALL_DEBUG, Ack, AckKind, BodyDef, BodyState, BroadKind, ColliderDef, Command, DEBUG_AABBS,
    DEBUG_CONTACTS, DEBUG_JOINTS, DEBUG_PAIRS, DebugAabb, DebugContact, DebugData, DebugJoint,
    ErrorMessage, FrameState, Geometry, HelloAck, JointDef, MAX_COLLIDERS, MAX_DEBUG_ITEMS,
    MAX_JOINTS, MAX_PAYLOAD, Message, Pose, SceneConfig, SceneDef, SceneKind, SolverKind,
    StepTelemetry, Transport, VERSION,
};

pub const NATIVE_DT: f64 = 1. / 120.;
pub const MAX_STEP_BATCH: u32 = 240;

fn debug_budget(contacts: usize, joints: usize, aabbs: usize, pairs: usize) -> Result<(), String> {
    if contacts > MAX_DEBUG_ITEMS
        || joints > MAX_JOINTS
        || aabbs > MAX_COLLIDERS
        || pairs > MAX_DEBUG_ITEMS
    {
        return Err("debug item limit exceeded; disable layers or use a smaller scene".into());
    }
    // v1: generation/mask + four array counts, then 48/32/28/8 byte records.
    let bytes = 24 + contacts * 48 + joints * 32 + aabbs * 28 + pairs * 8;
    if bytes > MAX_PAYLOAD {
        return Err(
            "combined debug payload exceeds 4 MiB; disable layers or use a smaller scene".into(),
        );
    }
    Ok(())
}

fn broad(config: SceneConfig) -> Box<dyn BroadPhase> {
    match config.broad {
        BroadKind::Nxn => Box::new(BruteForce),
        BroadKind::Sap => Box::<SweepAndPrune>::default(),
    }
}

fn float(value: f64) -> Result<f32, String> {
    let projected = value as f32;
    if projected.is_finite() {
        Ok(projected)
    } else {
        Err("state cannot be represented as finite display f32".into())
    }
}

fn vector(value: Vec3) -> Result<[f32; 3], String> {
    Ok([float(value.x)?, float(value.y)?, float(value.z)?])
}

fn pose(value: crate::Pose) -> Result<Pose, String> {
    Ok(Pose {
        position: vector(value.translation)?,
        rotation: [
            float(value.rotation.x)?,
            float(value.rotation.y)?,
            float(value.rotation.z)?,
            float(value.rotation.w)?,
        ],
    })
}

struct Simulation {
    config: SceneConfig,
    generation: u32,
    tick: u64,
    world: World,
    solver: Box<dyn Solver>,
    collision: CollisionPipeline,
    observer: CollisionPipeline,
    faulted: bool,
    last_timings: Option<StepTimings>,
}

impl Simulation {
    fn new(config: SceneConfig, generation: u32) -> Result<Self, String> {
        config.validate().map_err(|error| error.to_string())?;
        let world = match config.scene {
            SceneKind::Stack => scenes::stack(config.count as usize),
            SceneKind::Chain => scenes::chain(config.count as usize),
        };
        let solver: Box<dyn Solver> = match config.solver {
            SolverKind::Pgs => Box::new(Pgs {
                iterations: config.iterations as usize,
                ..Pgs::default()
            }),
            SolverKind::Free => Box::new(FreeFlight),
        };
        Ok(Self {
            config,
            generation,
            tick: 0,
            world,
            solver,
            collision: CollisionPipeline::new(broad(config), 0.02),
            observer: CollisionPipeline::new(broad(config), 0.02),
            faulted: false,
            last_timings: None,
        })
    }

    fn scene(&self) -> Result<SceneDef, String> {
        let bodies = self
            .world
            .bodies()
            .iter()
            .enumerate()
            .map(|(id, body)| {
                Ok(BodyDef {
                    id: id as u32,
                    dynamic: body.is_dynamic(),
                    pose: pose(body.pose)?,
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        let colliders = self
            .world
            .colliders()
            .iter()
            .enumerate()
            .map(|(id, collider)| {
                let cuboid = collider
                    .shape
                    .as_cuboid()
                    .ok_or("native v1 scenes require cuboids")?;
                Ok(ColliderDef {
                    id: id as u32,
                    body_id: collider.body.0 as u32,
                    local_pose: pose(collider.local_pose)?,
                    geometry: Geometry::Cuboid {
                        half_extents: vector(cuboid.half_extents)?,
                    },
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        let joints = self
            .world
            .joints()
            .iter()
            .enumerate()
            .map(|(id, joint)| {
                Ok(JointDef {
                    id: id as u32,
                    body_a: joint.a.0 as u32,
                    body_b: joint.b.0 as u32,
                    local_a: vector(joint.local_a)?,
                    local_b: vector(joint.local_b)?,
                    length: float(joint.length)?,
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        Ok(SceneDef {
            generation: self.generation,
            config: self.config,
            dt: NATIVE_DT,
            bodies,
            colliders,
            joints,
        })
    }

    fn frame(&self) -> Result<FrameState, String> {
        if self.faulted {
            return Err("simulation faulted; reset the scene".into());
        }
        let bodies = self
            .world
            .bodies()
            .iter()
            .enumerate()
            .filter(|(_, body)| body.is_dynamic())
            .map(|(id, body)| {
                Ok(BodyState {
                    id: id as u32,
                    pose: pose(body.pose)?,
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        Ok(FrameState {
            generation: self.generation,
            bodies,
        })
    }

    fn step(&mut self, steps: u32, profiled: bool) -> Result<(), String> {
        if self.faulted {
            return Err("simulation faulted; reset the scene".into());
        }
        if !(1..=MAX_STEP_BATCH).contains(&steps) {
            return Err("steps must be in 1..=240".into());
        }
        self.tick
            .checked_add(u64::from(steps))
            .ok_or("simulation tick overflow")?;
        for _ in 0..steps {
            self.last_timings = if profiled {
                self.solver.step_profiled(
                    &mut self.world,
                    &mut self.collision,
                    NATIVE_DT,
                    Vec3::new(0., -9.81, 0.),
                )
            } else {
                self.solver.step(
                    &mut self.world,
                    &mut self.collision,
                    NATIVE_DT,
                    Vec3::new(0., -9.81, 0.),
                );
                None
            };
            if let Err(error) = self.world.validate() {
                self.faulted = true;
                return Err(format!("{error}; reset the scene"));
            }
            self.tick += 1;
        }
        Ok(())
    }

    fn telemetry(&self, enabled: bool) -> StepTelemetry {
        let sample = enabled.then_some(self.last_timings).flatten();
        let timings = sample.unwrap_or_default();
        StepTelemetry {
            generation: self.generation,
            sampled: sample.is_some(),
            total_ns: timings.total_ns,
            broad_ns: timings.broad_ns,
            narrow_ns: timings.narrow_ns,
            solver_ns: timings.solver_ns,
            integration_ns: timings.integration_ns,
        }
    }

    fn debug(&mut self, mask: u32) -> Result<DebugData, String> {
        if self.faulted {
            return Err("simulation faulted; reset the scene".into());
        }
        let mut data = DebugData {
            generation: self.generation,
            mask,
            contacts: Vec::new(),
            joints: Vec::new(),
            aabbs: Vec::new(),
            pairs: Vec::new(),
        };
        if mask & (DEBUG_CONTACTS | DEBUG_PAIRS) != 0 {
            self.observer.detect(&self.world);
        }
        debug_budget(
            if mask & DEBUG_CONTACTS != 0 {
                self.observer.contacts.len()
            } else {
                0
            },
            if mask & DEBUG_JOINTS != 0 {
                self.world.joints().len()
            } else {
                0
            },
            if mask & DEBUG_AABBS != 0 {
                self.world.colliders().len()
            } else {
                0
            },
            if mask & DEBUG_PAIRS != 0 {
                self.observer.pairs().len()
            } else {
                0
            },
        )?;
        if mask & DEBUG_CONTACTS != 0 {
            for contact in &self.observer.contacts {
                data.contacts.push(DebugContact {
                    collider_a: contact.pair.0.0 as u32,
                    collider_b: contact.pair.1.0 as u32,
                    point_a: vector(contact.point_a)?,
                    point_b: vector(contact.point_b)?,
                    normal: vector(contact.normal)?,
                    separation: float(contact.separation)?,
                });
            }
        }
        if mask & DEBUG_JOINTS != 0 {
            for (id, joint) in self.world.joints().iter().enumerate() {
                let a = self.world.body(joint.a).pose.transform_point(joint.local_a);
                let b = self.world.body(joint.b).pose.transform_point(joint.local_b);
                data.joints.push(DebugJoint {
                    id: id as u32,
                    a: vector(a)?,
                    b: vector(b)?,
                    error: float(((b - a).length() - joint.length).abs())?,
                });
            }
        }
        if mask & DEBUG_AABBS != 0 {
            for (id, collider) in self.world.colliders().iter().enumerate() {
                let aabb = collider
                    .shape
                    .compute_aabb(&self.world.collider_pose(collider));
                data.aabbs.push(DebugAabb {
                    collider_id: id as u32,
                    min: vector(aabb.mins - Vec3::splat(0.02))?,
                    max: vector(aabb.maxs + Vec3::splat(0.02))?,
                });
            }
        }
        if mask & DEBUG_PAIRS != 0 {
            data.pairs.extend(
                self.observer
                    .pairs()
                    .iter()
                    .map(|pair| [pair.0.0 as u32, pair.1.0 as u32]),
            );
        }
        Ok(data)
    }
}

fn send<T: Transport>(transport: &mut T, tick: u64, message: Message) -> Result<(), String> {
    transport
        .send(tick, &message)
        .map(|_| ())
        .map_err(|error| error.to_string())
}

fn error<T: Transport>(
    transport: &mut T,
    tick: u64,
    sequence: u32,
    code: u16,
    message: &str,
) -> Result<(), String> {
    send(
        transport,
        tick,
        Message::Error(ErrorMessage {
            request_sequence: sequence,
            code,
            message: message.into(),
        }),
    )
}

/// Serve one connection using a replaceable message transport. The initial pipe
/// implementation is just an adapter in the binary; it is not a protocol decision.
/// Every control transaction ends in ACK or ERROR, with at most one in flight.
pub fn run_server<T: Transport>(transport: &mut T, process_id: u32) -> Result<(), String> {
    let Some(first) = transport.receive().map_err(|error| error.to_string())? else {
        return Ok(());
    };
    let compatible = match &first.message {
        Message::Hello(hello) => {
            hello.min_version <= VERSION
                && hello.max_version >= VERSION
                && hello.process_id != 0
                && hello.process_id != process_id
                && first.header.simulation_tick == 0
        }
        _ => false,
    };
    if !compatible {
        error(
            transport,
            0,
            first.header.sequence,
            1,
            "expected compatible HELLO from a different process at tick zero",
        )?;
        return Err("handshake rejected".into());
    }
    let mut simulation = Simulation::new(SceneConfig::default(), 1)?;
    let mut debug_mask = 0;
    let mut telemetry_enabled = false;
    send(
        transport,
        0,
        Message::HelloAck(HelloAck {
            version: VERSION,
            process_id,
        }),
    )?;
    send(transport, 0, Message::SceneDef(simulation.scene()?))?;
    send(transport, 0, Message::FrameState(simulation.frame()?))?;
    while let Some(packet) = transport.receive().map_err(|error| error.to_string())? {
        let sequence = packet.header.sequence;
        let control = match packet.message {
            Message::Control(control) => control,
            _ => {
                error(
                    transport,
                    simulation.tick,
                    sequence,
                    2,
                    "expected CONTROL after handshake",
                )?;
                continue;
            }
        };
        if control.generation != simulation.generation
            || packet.header.simulation_tick != simulation.tick
        {
            error(
                transport,
                simulation.tick,
                sequence,
                2,
                "stale or future scene generation / simulation tick",
            )?;
            continue;
        }
        let (kind, include_frame) = match control.command {
            Command::Reset(config) => {
                let Some(generation) = simulation.generation.checked_add(1) else {
                    error(
                        transport,
                        simulation.tick,
                        sequence,
                        2,
                        "scene generation exhausted",
                    )?;
                    continue;
                };
                let replacement = match Simulation::new(config, generation) {
                    Ok(replacement) => replacement,
                    Err(reason) => {
                        error(transport, simulation.tick, sequence, 2, &reason)?;
                        continue;
                    }
                };
                simulation = replacement;
                send(transport, 0, Message::SceneDef(simulation.scene()?))?;
                (AckKind::Reset, true)
            }
            Command::Step { steps } => {
                if let Err(reason) = simulation.step(steps, telemetry_enabled) {
                    error(transport, simulation.tick, sequence, 3, &reason)?;
                    continue;
                }
                (AckKind::Step, true)
            }
            Command::Snapshot => (AckKind::Snapshot, true),
            Command::SetDebug { mask } => {
                if mask & !ALL_DEBUG != 0 {
                    error(
                        transport,
                        simulation.tick,
                        sequence,
                        2,
                        "unknown debug mask",
                    )?;
                    continue;
                }
                let data = match simulation.debug(mask) {
                    Ok(data) => data,
                    Err(reason) => {
                        error(transport, simulation.tick, sequence, 3, &reason)?;
                        continue;
                    }
                };
                debug_mask = mask;
                send(transport, simulation.tick, Message::DebugData(data))?;
                (AckKind::SetDebug, false)
            }
            Command::SetTelemetry { enabled } => {
                telemetry_enabled = enabled;
                send(
                    transport,
                    simulation.tick,
                    Message::Telemetry(simulation.telemetry(enabled)),
                )?;
                (AckKind::SetTelemetry, false)
            }
            Command::Shutdown => {
                send(
                    transport,
                    simulation.tick,
                    Message::Ack(Ack {
                        request_sequence: sequence,
                        generation: simulation.generation,
                        kind: AckKind::Shutdown,
                    }),
                )?;
                return Ok(());
            }
        };
        if include_frame {
            let frame = match simulation.frame() {
                Ok(frame) => frame,
                Err(reason) => {
                    error(transport, simulation.tick, sequence, 3, &reason)?;
                    continue;
                }
            };
            send(transport, simulation.tick, Message::FrameState(frame))?;
            if debug_mask != 0 {
                let data = match simulation.debug(debug_mask) {
                    Ok(data) => data,
                    Err(reason) => {
                        error(transport, simulation.tick, sequence, 3, &reason)?;
                        continue;
                    }
                };
                send(transport, simulation.tick, Message::DebugData(data))?;
            }
            if telemetry_enabled {
                send(
                    transport,
                    simulation.tick,
                    Message::Telemetry(simulation.telemetry(true)),
                )?;
            }
        }
        send(
            transport,
            simulation.tick,
            Message::Ack(Ack {
                request_sequence: sequence,
                generation: simulation.generation,
                kind,
            }),
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_step_batch_keeps_only_the_actual_last_solver_phase_sample() {
        let mut simulation = Simulation::new(SceneConfig::default(), 1).unwrap();
        simulation.step(4, true).unwrap();
        let sample = simulation.telemetry(true);
        assert!(sample.sampled);
        assert_eq!(simulation.tick, 4);
        assert_eq!(
            u128::from(sample.broad_ns),
            simulation.collision.stats.broad_ns
        );
        assert_eq!(
            u128::from(sample.narrow_ns),
            simulation.collision.stats.narrow_ns
        );
        simulation.debug(ALL_DEBUG).unwrap();
        assert_eq!(
            simulation.telemetry(true),
            sample,
            "debug observation is outside the measured step"
        );
    }

    #[test]
    fn projection_rejects_finite_values_that_overflow_display_f32() {
        assert!(float(f64::MAX).is_err());
        assert!(float(f64::INFINITY).is_err());
        assert_eq!(float(1. / 3.).unwrap(), (1. / 3.) as f32);
    }

    #[test]
    fn debug_payload_is_bounded_before_copying_observer_arrays() {
        assert!(debug_budget(65536, 0, 0, 0).is_ok());
        assert!(debug_budget(65537, 0, 0, 0).is_err());
        assert!(debug_budget(65536, 32768, 32768, 65536).is_err());
        assert!(debug_budget(usize::MAX, 0, 0, 0).is_err());
    }
}
