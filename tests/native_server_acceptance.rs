//! The consumer here is a real process separate from physics-server. No windows.
use physics_lab::{
    Vec3,
    broad_phase::{BruteForce, SweepAndPrune},
    collision::CollisionPipeline,
    scenes,
    solver::{Pgs, Solver},
    world::{BodyId, World},
};
use physics_protocol::{
    ALL_DEBUG, AckKind, BroadKind, Command, Control, DebugData, FrameState, FramedTransport, Hello,
    Message, Packet, SceneConfig, SceneDef, SceneKind, SolverKind, StepTelemetry, Transport,
};
use std::{
    io::{self, Write},
    process::{Child, ChildStdin, Command as Process, Stdio},
    sync::mpsc::{self, Receiver},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

struct Server {
    child: Child,
    writer: FramedTransport<io::Empty, ChildStdin>,
    incoming: Option<Receiver<Result<Option<Packet>, String>>>,
    reader: Option<JoinHandle<()>>,
    generation: u32,
    tick: u64,
}

impl Server {
    fn spawn() -> Self {
        let mut child = Process::new(env!("CARGO_BIN_EXE_physics-server"))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .unwrap();
        let input = child.stdin.take().unwrap();
        let output = child.stdout.take().unwrap();
        let (sender, incoming) = mpsc::sync_channel(1);
        let reader = thread::spawn(move || {
            let mut transport = FramedTransport::new(output, io::sink());
            loop {
                let result = transport.receive().map_err(|error| error.to_string());
                let done = !matches!(&result, Ok(Some(_)));
                if sender.send(result).is_err() || done {
                    break;
                }
            }
        });
        Self {
            child,
            writer: FramedTransport::new(io::empty(), input),
            incoming: Some(incoming),
            reader: Some(reader),
            generation: 0,
            tick: 0,
        }
    }

    fn receive(&mut self) -> Packet {
        self.incoming
            .as_ref()
            .unwrap()
            .recv_timeout(Duration::from_secs(15))
            .expect("server response exceeded deadline")
            .expect("protocol read")
            .expect("unexpected EOF")
    }

    fn handshake(&mut self) -> (SceneDef, FrameState) {
        self.writer
            .send(0, &Message::Hello(Hello::new(std::process::id())))
            .unwrap();
        let hello = self.receive();
        let Message::HelloAck(hello) = hello.message else {
            panic!("missing HELLO_ACK")
        };
        assert_eq!(hello.process_id, self.child.id());
        assert_ne!(hello.process_id, std::process::id());
        let scene = self.receive();
        assert_eq!(scene.header.simulation_tick, 0);
        let Message::SceneDef(scene) = scene.message else {
            panic!("missing SCENE_DEF")
        };
        self.generation = scene.generation;
        let frame = self.receive();
        let Message::FrameState(frame) = frame.message else {
            panic!("missing FRAME_STATE")
        };
        assert_eq!(frame.generation, self.generation);
        (scene, frame)
    }

    fn control(&mut self, command: Command) -> Vec<Packet> {
        let sequence = self
            .writer
            .send(
                self.tick,
                &Message::Control(Control {
                    generation: self.generation,
                    command,
                }),
            )
            .unwrap();
        self.finish_control(sequence)
    }

    fn finish_control(&mut self, sequence: u32) -> Vec<Packet> {
        let mut packets = Vec::new();
        loop {
            let packet = self.receive();
            if let Message::SceneDef(scene) = &packet.message {
                self.generation = scene.generation;
            }
            if let Message::FrameState(_) = &packet.message {
                self.tick = packet.header.simulation_tick;
            }
            let done = match &packet.message {
                Message::Ack(ack) => {
                    assert_eq!(ack.request_sequence, sequence);
                    assert_eq!(ack.generation, self.generation);
                    true
                }
                Message::Error(error) => {
                    assert_eq!(error.request_sequence, sequence);
                    true
                }
                _ => false,
            };
            packets.push(packet);
            assert!(packets.len() <= 5, "unbounded transaction");
            if done {
                return packets;
            }
        }
    }

    fn shutdown(mut self) {
        let packets = self.control(Command::Shutdown);
        assert!(matches!(packets[0].message, Message::Ack(ack) if ack.kind == AckKind::Shutdown));
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                assert!(status.success());
                break;
            }
            assert!(
                Instant::now() < deadline,
                "server did not exit after shutdown"
            );
            thread::sleep(Duration::from_millis(5));
        }
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        self.incoming.take(); // Unblock a reader that is waiting on the bounded channel.
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
    }
}

fn frame(packets: &[Packet]) -> &FrameState {
    packets
        .iter()
        .find_map(|packet| match &packet.message {
            Message::FrameState(frame) => Some(frame),
            _ => None,
        })
        .expect("missing frame")
}

fn debug(packets: &[Packet]) -> &DebugData {
    packets
        .iter()
        .find_map(|packet| match &packet.message {
            Message::DebugData(data) => Some(data),
            _ => None,
        })
        .expect("missing debug")
}

fn telemetry(packets: &[Packet]) -> &StepTelemetry {
    packets
        .iter()
        .find_map(|packet| match &packet.message {
            Message::Telemetry(data) => Some(data),
            _ => None,
        })
        .expect("missing telemetry")
}

#[test]
fn optional_telemetry_reports_the_latest_fixed_step_and_survives_pause() {
    let mut server = Server::spawn();
    server.handshake();
    assert!(
        !server
            .control(Command::Snapshot)
            .iter()
            .any(|packet| matches!(packet.message, Message::Telemetry(_)))
    );
    let enabled = server.control(Command::SetTelemetry { enabled: true });
    assert!(!telemetry(&enabled).sampled);
    assert_eq!(telemetry(&enabled).total_ns, 0);
    server.control(Command::SetDebug { mask: ALL_DEBUG });
    let stepped = server.control(Command::Step { steps: 120 });
    assert_eq!(stepped.len(), 4); // Frame, debug, telemetry, ACK.
    let sample = *telemetry(&stepped);
    assert!(sample.sampled && sample.total_ns > 0);
    assert!(
        sample.broad_ns > 0
            && sample.narrow_ns > 0
            && sample.solver_ns > 0
            && sample.integration_ns > 0
    );
    assert!(
        sample.broad_ns + sample.narrow_ns + sample.solver_ns + sample.integration_ns
            <= sample.total_ns
    );
    assert_eq!(server.tick, 120);
    for _ in 0..2 {
        let paused = server.control(Command::Snapshot);
        assert_eq!(
            *telemetry(&paused),
            sample,
            "inspection must not re-time observer or transport work"
        );
        assert_eq!(frame(&paused), frame(&stepped));
    }
    let reset = server.control(Command::Reset(SceneConfig::default()));
    assert_eq!(reset.len(), 5); // Scene, frame, debug, telemetry, ACK.
    assert!(!telemetry(&reset).sampled);
    assert_eq!(telemetry(&reset).generation, 2);
    assert_eq!(telemetry(&reset).total_ns, 0);
    assert_eq!(server.tick, 0);
    let disabled = server.control(Command::SetTelemetry { enabled: false });
    assert!(!telemetry(&disabled).sampled);
    assert!(
        !server
            .control(Command::Step { steps: 1 })
            .iter()
            .any(|packet| matches!(packet.message, Message::Telemetry(_)))
    );
    let reenabled = server.control(Command::SetTelemetry { enabled: true });
    assert!(
        !telemetry(&reenabled).sampled,
        "an unprofiled step cannot invent a sample"
    );
    assert!(telemetry(&server.control(Command::Step { steps: 1 })).sampled);
    server.shutdown();
}

#[test]
fn profiled_server_preserves_raw_physics_and_free_flight_reports_no_constraint_work() {
    for (solver_kind, iterations) in [(SolverKind::Pgs, 20), (SolverKind::Free, 0)] {
        let mut server = Server::spawn();
        server.handshake();
        server.control(Command::Reset(SceneConfig {
            count: 2,
            solver: solver_kind,
            iterations,
            ..SceneConfig::default()
        }));
        server.control(Command::SetTelemetry { enabled: true });
        let mut world = scenes::stack(2);
        let mut solver: Box<dyn Solver> = if solver_kind == SolverKind::Pgs {
            Box::new(Pgs::default())
        } else {
            Box::new(physics_lab::solver::FreeFlight)
        };
        let mut collision = CollisionPipeline::new(Box::<SweepAndPrune>::default(), 0.02);
        for _ in 0..120 {
            solver.step(
                &mut world,
                &mut collision,
                1. / 120.,
                Vec3::new(0., -9.81, 0.),
            );
        }
        let packets = server.control(Command::Step { steps: 120 });
        compare_raw_world(frame(&packets), &world);
        let measured = telemetry(&packets);
        assert!(measured.sampled && measured.total_ns > 0);
        if solver_kind == SolverKind::Free {
            assert_eq!(measured.solver_ns, 0);
        }
        server.shutdown();
    }
}

fn compare_raw_world(frame: &FrameState, world: &World) {
    assert_eq!(
        frame.bodies.len(),
        world
            .bodies()
            .iter()
            .filter(|body| body.is_dynamic())
            .count()
    );
    for body in &frame.bodies {
        let source = world.body(BodyId(body.id as usize));
        assert!(source.is_dynamic());
        let q = source.pose.rotation;
        for (actual, expected) in body
            .pose
            .position
            .into_iter()
            .zip(source.pose.translation.to_array())
        {
            assert_eq!(actual, expected as f32);
            assert!((f64::from(actual) - expected).abs() <= expected.abs().max(1.) * 6e-8);
        }
        assert_eq!(
            body.pose.rotation,
            [q.x as f32, q.y as f32, q.z as f32, q.w as f32]
        );
    }
}

#[test]
fn incompatible_versions_and_duplicate_process_identity_are_rejected_during_handshake() {
    for unsupported_version in [false, true] {
        let mut server = Server::spawn();
        let hello = if unsupported_version {
            Hello {
                min_version: 2,
                max_version: 3,
                process_id: std::process::id(),
            }
        } else {
            Hello::new(server.child.id())
        };
        let sequence = server.writer.send(0, &Message::Hello(hello)).unwrap();
        let packet = server.receive();
        assert!(
            matches!(packet.message, Message::Error(ref error) if error.code == 1 && error.request_sequence == sequence)
        );
    }
}

#[test]
fn separate_pid_handshake_static_scene_and_dynamic_only_frames() {
    let mut server = Server::spawn();
    let (scene, initial) = server.handshake();
    assert_eq!(scene.generation, 1);
    assert_eq!(scene.bodies.len(), 6);
    assert_eq!(scene.colliders.len(), 6);
    assert!(!scene.bodies[0].dynamic);
    assert_eq!(initial.bodies.len(), 5);
    assert!(initial.bodies.iter().all(|body| body.id != 0));
    let snapshot = server.control(Command::Snapshot);
    assert_eq!(frame(&snapshot), &initial);
    assert_eq!(server.tick, 0);
    assert!(
        !snapshot
            .iter()
            .any(|packet| matches!(packet.message, Message::SceneDef(_)))
    );
    server.control(Command::Step { steps: 1 });
    assert_eq!(server.tick, 1);
    let reset = server.control(Command::Reset(SceneConfig::default()));
    assert!(matches!(reset[0].message, Message::SceneDef(_)));
    assert_eq!(server.generation, 2);
    assert_eq!(server.tick, 0);
    assert_eq!(frame(&reset).bodies, initial.bodies);
    server.shutdown();
}

#[test]
fn pipe_frames_equal_original_f64_solver_projected_only_at_display_boundary() {
    for broad in [BroadKind::Nxn, BroadKind::Sap] {
        let mut server = Server::spawn();
        server.handshake();
        let config = SceneConfig {
            scene: SceneKind::Chain,
            broad,
            solver: SolverKind::Pgs,
            count: 20,
            iterations: 40,
        };
        server.control(Command::Reset(config));
        server.control(Command::SetDebug { mask: ALL_DEBUG });
        let mut world = scenes::chain(20);
        let mut solver = Pgs {
            iterations: 40,
            ..Pgs::default()
        };
        let mut collision = CollisionPipeline::new(
            if broad == BroadKind::Nxn {
                Box::new(BruteForce)
            } else {
                Box::<SweepAndPrune>::default()
            },
            0.02,
        );
        for _ in 0..5 {
            for _ in 0..120 {
                solver.step(
                    &mut world,
                    &mut collision,
                    1. / 120.,
                    Vec3::new(0., -9.81, 0.),
                );
            }
            let packets = server.control(Command::Step { steps: 120 });
            compare_raw_world(frame(&packets), &world);
            let data = debug(&packets);
            assert_eq!(data.joints.len(), 20);
            assert_eq!(data.aabbs.len(), 21);
            assert_eq!(data.mask, ALL_DEBUG);
            let repeat = server.control(Command::Snapshot);
            assert_eq!(frame(&packets), frame(&repeat));
        }
        assert_eq!(server.tick, 600);
        server.shutdown();
    }
}

#[test]
fn stale_generation_tick_and_invalid_step_do_not_advance_the_world() {
    let mut server = Server::spawn();
    let (_, initial) = server.handshake();
    for (generation, tick, command) in [
        (2, 0, Command::Snapshot),
        (1, 1, Command::Step { steps: 1 }),
        (1, 0, Command::Step { steps: 0 }),
        (1, 0, Command::Step { steps: 241 }),
    ] {
        let sequence = server
            .writer
            .send(
                tick,
                &Message::Control(Control {
                    generation,
                    command,
                }),
            )
            .unwrap();
        let result = server.finish_control(sequence);
        assert!(matches!(result[0].message, Message::Error(_)));
        assert_eq!(frame(&server.control(Command::Snapshot)), &initial);
        assert_eq!(server.tick, 0);
    }
    server.control(Command::Reset(SceneConfig::default()));
    let sequence = server
        .writer
        .send(
            0,
            &Message::Control(Control {
                generation: 1,
                command: Command::Step { steps: 1 },
            }),
        )
        .unwrap();
    assert!(matches!(
        server.finish_control(sequence)[0].message,
        Message::Error(_)
    ));
    assert_eq!(server.tick, 0);
    server.shutdown();
}

#[test]
fn free_flight_and_large_scene_use_the_same_binary_path_without_static_repetition() {
    let mut server = Server::spawn();
    server.handshake();
    server.control(Command::Reset(SceneConfig {
        solver: SolverKind::Free,
        count: 1,
        iterations: 0,
        ..SceneConfig::default()
    }));
    let packets = server.control(Command::Step { steps: 120 });
    assert!((frame(&packets).bodies[0].pose.position[1] + 4.395875).abs() < 1e-6);
    let packets = server.control(Command::Reset(SceneConfig {
        solver: SolverKind::Free,
        count: 2048,
        iterations: 0,
        ..SceneConfig::default()
    }));
    assert_eq!(frame(&packets).bodies.len(), 2048);
    assert_eq!(
        packets
            .iter()
            .find(|packet| matches!(packet.message, Message::FrameState(_)))
            .unwrap()
            .header
            .payload_length,
        8 + 2048 * 32
    );
    assert_eq!(
        frame(&server.control(Command::Step { steps: 1 }))
            .bodies
            .len(),
        2048
    );
    server.shutdown();
}

#[test]
fn malformed_binary_closes_the_real_server_without_hanging_or_unbounded_allocations() {
    let hello = Packet::new(1, 0, Message::Hello(Hello::new(std::process::id())))
        .unwrap()
        .encode()
        .unwrap();
    let mut repeated_sequence = hello.clone();
    repeated_sequence.extend_from_slice(&hello);
    let mut oversized = [0u8; 24];
    oversized[..4].copy_from_slice(b"PHYS");
    oversized[4..6].copy_from_slice(&1u16.to_le_bytes());
    oversized[6..8].copy_from_slice(&1u16.to_le_bytes());
    oversized[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
    oversized[12..16].copy_from_slice(&1u32.to_le_bytes());
    for bytes in [
        b"NOPE\x01\x00\x01\x00\x00\x00\x00\x00\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"
            .as_slice(),
        b"PHYS\x01\x00".as_slice(),
        &oversized,
        repeated_sequence.as_slice(),
    ] {
        let mut child = Process::new(env!("CARGO_BIN_EXE_physics-server"))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        let mut input = child.stdin.take().unwrap();
        input.write_all(bytes).unwrap();
        drop(input);
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Some(status) = child.try_wait().unwrap() {
                assert!(!status.success());
                break;
            }
            if Instant::now() >= deadline {
                let _ = child.kill();
                let _ = child.wait();
                panic!("malformed input hung server");
            }
            thread::sleep(Duration::from_millis(5));
        }
    }
}
