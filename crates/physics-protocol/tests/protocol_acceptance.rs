use physics_protocol::*;
use std::io::{self, Cursor, Read, Write};

fn pose(x: f32, y: f32, z: f32) -> Pose {
    Pose {
        position: [x, y, z],
        ..Pose::IDENTITY
    }
}
fn scene(generation: u32) -> SceneDef {
    SceneDef {
        generation,
        config: SceneConfig {
            count: 1,
            ..SceneConfig::default()
        },
        dt: 1. / 120.,
        bodies: vec![
            BodyDef {
                id: 10,
                dynamic: false,
                pose: pose(0., -0.5, 0.),
            },
            BodyDef {
                id: 42,
                dynamic: true,
                pose: pose(0., 0.5, 0.),
            },
        ],
        colliders: vec![
            ColliderDef {
                id: 3,
                body_id: 10,
                local_pose: Pose::IDENTITY,
                geometry: Geometry::Cuboid {
                    half_extents: [10., 0.5, 10.],
                },
            },
            ColliderDef {
                id: 8,
                body_id: 42,
                local_pose: pose(0.1, 0., 0.),
                geometry: Geometry::Cuboid {
                    half_extents: [0.5; 3],
                },
            },
        ],
        joints: vec![JointDef {
            id: 7,
            body_a: 10,
            body_b: 42,
            local_a: [0.; 3],
            local_b: [0.; 3],
            length: 1.,
        }],
    }
}
fn frame(generation: u32) -> FrameState {
    FrameState {
        generation,
        bodies: vec![BodyState {
            id: 42,
            pose: pose(0., 0.5, 0.),
        }],
    }
}
fn debug(generation: u32) -> DebugData {
    DebugData {
        generation,
        mask: ALL_DEBUG,
        contacts: vec![DebugContact {
            collider_a: 3,
            collider_b: 8,
            point_a: [0.; 3],
            point_b: [0.; 3],
            normal: [0., 1., 0.],
            separation: -0.001,
        }],
        joints: vec![DebugJoint {
            id: 7,
            a: [0.; 3],
            b: [0., 1., 0.],
            error: 0.,
        }],
        aabbs: vec![DebugAabb {
            collider_id: 8,
            min: [-0.5; 3],
            max: [0.5; 3],
        }],
        pairs: vec![[3, 8]],
    }
}
fn packet(seq: u32, tick: u64, message: Message) -> Packet {
    Packet::new(seq, tick, message).unwrap()
}
fn state() -> ClientState {
    let mut state = ClientState::default();
    state
        .apply(&packet(
            1,
            0,
            Message::HelloAck(HelloAck {
                version: VERSION,
                process_id: 222,
            }),
        ))
        .unwrap();
    state
        .apply(&packet(2, 0, Message::SceneDef(scene(1))))
        .unwrap();
    state
        .apply(&packet(3, 0, Message::FrameState(frame(1))))
        .unwrap();
    state
}
fn messages() -> Vec<Message> {
    vec![
        Message::Hello(Hello::new(111)),
        Message::HelloAck(HelloAck {
            version: VERSION,
            process_id: 222,
        }),
        Message::SceneDef(scene(1)),
        Message::FrameState(frame(1)),
        Message::Control(Control {
            generation: 1,
            command: Command::Reset(SceneConfig::default()),
        }),
        Message::Control(Control {
            generation: 1,
            command: Command::Step { steps: 4 },
        }),
        Message::Control(Control {
            generation: 1,
            command: Command::Snapshot,
        }),
        Message::Control(Control {
            generation: 1,
            command: Command::SetDebug { mask: ALL_DEBUG },
        }),
        Message::Control(Control {
            generation: 1,
            command: Command::Shutdown,
        }),
        Message::Ack(Ack {
            request_sequence: 2,
            generation: 1,
            kind: AckKind::Step,
        }),
        Message::Error(ErrorMessage {
            request_sequence: 2,
            code: 1,
            message: "无效控制 / invalid control".into(),
        }),
        Message::DebugData(debug(1)),
        Message::Control(Control {
            generation: 1,
            command: Command::SetTelemetry { enabled: true },
        }),
        Message::Control(Control {
            generation: 1,
            command: Command::SetTelemetry { enabled: false },
        }),
        Message::Telemetry(StepTelemetry {
            generation: 1,
            sampled: true,
            total_ns: 100,
            broad_ns: 10,
            narrow_ns: 20,
            solver_ns: 30,
            integration_ns: 10,
        }),
        Message::Ack(Ack {
            request_sequence: 2,
            generation: 1,
            kind: AckKind::SetTelemetry,
        }),
    ]
}

#[test]
fn header_layout_is_exactly_24_explicit_little_endian_bytes() {
    let header = Header::new(
        MessageType::FrameState,
        0x1122,
        0x12345678,
        0x0102030405060708,
    )
    .unwrap();
    let expected = [
        b'P', b'H', b'Y', b'S', 1, 0, 4, 0, 0x22, 0x11, 0, 0, 0x78, 0x56, 0x34, 0x12, 8, 7, 6, 5,
        4, 3, 2, 1,
    ];
    assert_eq!(header.encode().unwrap(), expected);
    assert_eq!(Header::decode(&expected).unwrap(), header);
}

fn telemetry_sample() -> StepTelemetry {
    StepTelemetry {
        generation: 1,
        sampled: true,
        total_ns: 100,
        broad_ns: 10,
        narrow_ns: 20,
        solver_ns: 30,
        integration_ns: 10,
    }
}

#[test]
fn telemetry_is_a_fixed_size_opt_in_extension_with_bounded_integer_durations() {
    let sample = telemetry_sample();
    let bytes = Message::Telemetry(sample).encode_payload().unwrap();
    assert_eq!(bytes.len(), 48);
    assert_eq!(&bytes[..8], &[1, 0, 0, 0, 1, 0, 0, 0]);
    assert_eq!(&bytes[8..16], &100u64.to_le_bytes());
    for index in [4usize, 5, 6] {
        let mut bad = bytes.clone();
        bad[index] = 2;
        assert!(Message::decode_payload(MessageType::Telemetry, &bad).is_err());
    }
    for length in 0..48 {
        assert!(Message::decode_payload(MessageType::Telemetry, &bytes[..length]).is_err());
    }
    assert!(
        Message::Telemetry(StepTelemetry {
            sampled: false,
            ..sample
        })
        .encode_payload()
        .is_err()
    );
    assert!(
        Message::Telemetry(StepTelemetry {
            total_ns: 1,
            ..sample
        })
        .encode_payload()
        .is_err()
    );
    assert!(
        Message::Telemetry(StepTelemetry {
            total_ns: u64::MAX,
            broad_ns: u64::MAX,
            narrow_ns: 1,
            solver_ns: 0,
            integration_ns: 0,
            ..sample
        })
        .encode_payload()
        .is_err()
    );
    let mut enable = Message::Control(Control {
        generation: 1,
        command: Command::SetTelemetry { enabled: true },
    })
    .encode_payload()
    .unwrap();
    assert_eq!(enable.len(), 12);
    enable[8] = 2;
    assert!(Message::decode_payload(MessageType::Control, &enable).is_err());
}

#[test]
fn telemetry_is_tied_to_the_current_scene_frame_and_cleared_on_new_frames() {
    let mut cache = state();
    let sample = telemetry_sample();
    assert!(
        cache
            .apply(&packet(4, 0, Message::Telemetry(sample)))
            .is_err()
    );
    cache
        .apply(&packet(4, 7, Message::FrameState(frame(1))))
        .unwrap();
    assert!(
        cache
            .apply(&packet(5, 6, Message::Telemetry(sample)))
            .is_err()
    );
    assert!(
        cache
            .apply(&packet(
                5,
                7,
                Message::Telemetry(StepTelemetry {
                    generation: 2,
                    ..sample
                })
            ))
            .is_err()
    );
    cache
        .apply(&packet(5, 7, Message::Telemetry(sample)))
        .unwrap();
    assert_eq!(cache.telemetry(), Some(&sample));
    cache
        .apply(&packet(6, 7, Message::FrameState(frame(1))))
        .unwrap();
    assert!(cache.telemetry().is_none());
    let empty = StepTelemetry {
        generation: 1,
        sampled: false,
        total_ns: 0,
        broad_ns: 0,
        narrow_ns: 0,
        solver_ns: 0,
        integration_ns: 0,
    };
    cache
        .apply(&packet(7, 7, Message::Telemetry(empty)))
        .unwrap();
    assert_eq!(cache.telemetry(), Some(&empty));
    cache
        .apply(&packet(8, 0, Message::SceneDef(scene(2))))
        .unwrap();
    assert!(cache.telemetry().is_none());
}

#[test]
fn every_message_and_control_variant_roundtrips_without_native_struct_layout() {
    for (i, message) in messages().into_iter().enumerate() {
        let p = packet(i as u32 + 1, 17, message.clone());
        let bytes = p.encode().unwrap();
        assert_eq!(bytes.len(), HEADER_SIZE + p.header.payload_length as usize);
        assert_eq!(Packet::decode(&bytes).unwrap(), p);
        assert_eq!(
            Message::decode_payload(message.kind(), &message.encode_payload().unwrap()).unwrap(),
            message
        );
    }
    assert_eq!(
        Message::FrameState(frame(1))
            .encode_payload()
            .unwrap()
            .len(),
        8 + 32
    );
}

#[test]
fn invalid_magic_version_type_header_size_payload_cap_and_zero_sequence_are_rejected() {
    let baseline = packet(1, 0, Message::Hello(Hello::new(1)))
        .encode()
        .unwrap();
    for (offset, value) in [(0, b'X'), (4, 2), (6, 99), (12, 0)] {
        let mut bytes = baseline[..HEADER_SIZE].to_vec();
        bytes[offset] = value;
        assert!(Header::decode(&bytes).is_err());
    }
    let mut oversized = baseline[..HEADER_SIZE].to_vec();
    oversized[8..12].copy_from_slice(&((MAX_PAYLOAD + 1) as u32).to_le_bytes());
    assert!(Header::decode(&oversized).is_err());
    assert!(Header::decode(&baseline[..23]).is_err());
    assert!(Header::decode(&baseline[..25]).is_err());
}

struct Fragmented {
    inner: Cursor<Vec<u8>>,
    chunk: usize,
}
impl Read for Fragmented {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let n = buf.len().min(self.chunk);
        self.inner.read(&mut buf[..n])
    }
}

#[test]
fn arbitrary_fragmentation_and_coalesced_messages_preserve_boundaries() {
    let expected: Vec<_> = messages()
        .into_iter()
        .enumerate()
        .map(|(i, m)| packet(i as u32 + 1, i as u64, m))
        .collect();
    let bytes: Vec<_> = expected.iter().flat_map(|p| p.encode().unwrap()).collect();
    for chunk in [1, 2, 3, 7, 23, 24, 25, 127, 4096] {
        let mut reader = PacketReader::new(Fragmented {
            inner: Cursor::new(bytes.clone()),
            chunk,
        });
        for p in &expected {
            assert_eq!(reader.read_packet().unwrap().as_ref(), Some(p));
        }
        assert!(reader.read_packet().unwrap().is_none());
        assert!(reader.read_packet().unwrap().is_none());
    }
}

#[test]
fn clean_eof_is_distinct_from_every_partial_header_and_payload() {
    let bytes = packet(1, 0, Message::Hello(Hello::new(1)))
        .encode()
        .unwrap();
    assert!(
        PacketReader::new(Cursor::new(Vec::<u8>::new()))
            .read_packet()
            .unwrap()
            .is_none()
    );
    for cut in 1..bytes.len() {
        let mut reader = PacketReader::new(Cursor::new(bytes[..cut].to_vec()));
        assert!(
            matches!(reader.read_packet(), Err(Error::Truncated)),
            "cut {cut}"
        );
        assert!(reader.read_packet().is_err(), "reader must remain poisoned");
    }
}

#[test]
fn receive_rejects_initial_gaps_replays_and_sequence_gaps() {
    let m = Message::Hello(Hello::new(1));
    for sequences in [vec![2], vec![1, 1], vec![1, 3]] {
        let bytes: Vec<_> = sequences
            .iter()
            .flat_map(|&s| packet(s, 0, m.clone()).encode().unwrap())
            .collect();
        let mut reader = PacketReader::new(Cursor::new(bytes));
        if sequences[0] == 1 {
            reader.read_packet().unwrap();
        }
        assert!(reader.read_packet().is_err());
        assert!(reader.read_packet().is_err());
    }
}

#[test]
fn malformed_array_lengths_reserved_fields_and_trailing_bytes_are_rejected() {
    let mut payload = Message::FrameState(frame(1)).encode_payload().unwrap();
    payload[4..8].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(Message::decode_payload(MessageType::FrameState, &payload).is_err());
    let mut short = Vec::new();
    short.extend_from_slice(&1u32.to_le_bytes());
    short.extend_from_slice(&16u32.to_le_bytes());
    assert!(Message::decode_payload(MessageType::FrameState, &short).is_err());
    let mut trailing = Message::Hello(Hello::new(1)).encode_payload().unwrap();
    trailing.push(0);
    assert!(Message::decode_payload(MessageType::Hello, &trailing).is_err());
    let mut reserved = Message::HelloAck(HelloAck {
        version: 1,
        process_id: 2,
    })
    .encode_payload()
    .unwrap();
    reserved[2] = 1;
    assert!(Message::decode_payload(MessageType::HelloAck, &reserved).is_err());
    let mut error = Message::Error(ErrorMessage {
        request_sequence: 1,
        code: 1,
        message: "x".into(),
    })
    .encode_payload()
    .unwrap();
    *error.last_mut().unwrap() = 255;
    assert!(Message::decode_payload(MessageType::Error, &error).is_err());
}

#[test]
fn nonfinite_positions_invalid_quaternions_geometry_and_topology_are_rejected() {
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut f = frame(1);
        f.bodies[0].pose.position[0] = bad;
        assert!(Message::FrameState(f).encode_payload().is_err());
    }
    for bad in [[0.; 4], [0., 0., 0., 2.]] {
        let mut f = frame(1);
        f.bodies[0].pose.rotation = bad;
        assert!(Message::FrameState(f).encode_payload().is_err());
    }
    let mut s = scene(1);
    s.colliders[0].body_id = 999;
    assert!(Message::SceneDef(s).encode_payload().is_err());
    let mut s = scene(1);
    s.colliders[0].geometry = Geometry::Cuboid {
        half_extents: [-1., 1., 1.],
    };
    assert!(Message::SceneDef(s).encode_payload().is_err());
    let mut s = scene(1);
    s.joints[0].body_b = 10;
    assert!(Message::SceneDef(s).encode_payload().is_err());
    let mut s = scene(1);
    s.bodies.push(s.bodies[0].clone());
    assert!(Message::SceneDef(s).encode_payload().is_err());
    let mut payload = Message::FrameState(frame(1)).encode_payload().unwrap();
    payload[12..16].copy_from_slice(&f32::NAN.to_le_bytes());
    assert!(Message::decode_payload(MessageType::FrameState, &payload).is_err());
}

#[test]
fn client_requires_handshake_scene_and_exact_dynamic_identity_set() {
    let mut no_handshake = ClientState::default();
    assert!(
        no_handshake
            .apply(&packet(1, 0, Message::SceneDef(scene(1))))
            .is_err()
    );
    let mut no_scene = ClientState::default();
    no_scene
        .apply(&packet(
            1,
            0,
            Message::HelloAck(HelloAck {
                version: 1,
                process_id: 1,
            }),
        ))
        .unwrap();
    assert!(
        no_scene
            .apply(&packet(2, 0, Message::FrameState(frame(1))))
            .is_err()
    );
    for bodies in [
        vec![],
        vec![BodyState {
            id: 10,
            pose: Pose::IDENTITY,
        }],
        vec![BodyState {
            id: 999,
            pose: Pose::IDENTITY,
        }],
        vec![
            BodyState {
                id: 42,
                pose: Pose::IDENTITY,
            },
            BodyState {
                id: 10,
                pose: Pose::IDENTITY,
            },
        ],
    ] {
        let mut state = state();
        let p = packet(
            4,
            1,
            Message::FrameState(FrameState {
                generation: 1,
                bodies,
            }),
        );
        assert!(state.apply(&p).is_err());
        assert_eq!(state.tick(), 0);
    }
    let mut duplicate = frame(1);
    duplicate.bodies.push(duplicate.bodies[0].clone());
    assert!(Message::FrameState(duplicate).encode_payload().is_err());
}

#[test]
fn scene_generations_gate_identity_reuse_and_ticks_do_not_move_backward() {
    let mut state = state();
    state
        .apply(&packet(4, 20, Message::FrameState(frame(1))))
        .unwrap();
    assert!(
        state
            .apply(&packet(5, 19, Message::FrameState(frame(1))))
            .is_err()
    );
    assert!(
        state
            .apply(&packet(5, 20, Message::FrameState(frame(2))))
            .is_err()
    );
    state
        .apply(&packet(5, 20, Message::FrameState(frame(1))))
        .unwrap();
    assert!(
        state
            .apply(&packet(6, 0, Message::SceneDef(scene(1))))
            .is_err()
    );
    assert!(
        state
            .apply(&packet(6, 0, Message::SceneDef(scene(3))))
            .is_err()
    );
    state
        .apply(&packet(6, 0, Message::SceneDef(scene(2))))
        .unwrap();
    assert!(state.frame().is_none());
    assert_eq!(state.generation(), Some(2));
    assert_eq!(state.tick(), 0);
    assert!(
        state
            .apply(&packet(7, 0, Message::FrameState(frame(1))))
            .is_err()
    );
    state
        .apply(&packet(7, 0, Message::FrameState(frame(2))))
        .unwrap();
}

#[test]
fn debug_masks_mappings_units_and_ack_ticks_are_checked() {
    let mut state = state();
    state
        .apply(&packet(4, 0, Message::DebugData(debug(1))))
        .unwrap();
    assert_eq!(state.debug().unwrap().contacts.len(), 1);
    let mut unknown = debug(1);
    unknown.aabbs[0].collider_id = 999;
    assert!(
        state
            .apply(&packet(5, 0, Message::DebugData(unknown)))
            .is_err()
    );
    assert!(
        state
            .apply(&packet(5, 1, Message::DebugData(debug(1))))
            .is_err()
    );
    let mut disabled = debug(1);
    disabled.mask = 0;
    assert!(Message::DebugData(disabled).encode_payload().is_err());
    let mut normal = debug(1);
    normal.contacts[0].normal = [0.; 3];
    assert!(Message::DebugData(normal).encode_payload().is_err());
    let mut reversed = debug(1);
    reversed.pairs[0] = [8, 3];
    assert!(Message::DebugData(reversed).encode_payload().is_err());
    let clear = DebugData {
        generation: 1,
        mask: 0,
        contacts: vec![],
        joints: vec![],
        aabbs: vec![],
        pairs: vec![],
    };
    state
        .apply(&packet(5, 0, Message::DebugData(clear)))
        .unwrap();
    assert_eq!(state.debug().unwrap().mask, 0);
    let ack = Ack {
        request_sequence: 2,
        generation: 1,
        kind: AckKind::SetDebug,
    };
    assert!(state.apply(&packet(6, 1, Message::Ack(ack))).is_err());
    state.apply(&packet(6, 0, Message::Ack(ack))).unwrap();
}

#[test]
fn f32_display_conversion_roundtrips_bits_and_quantifies_loss() {
    let values = [
        1.234567890123_f64,
        123456.7890123,
        -0.0000000123456789,
        100000001.,
    ];
    for value in values {
        let shown = value as f32;
        let error = (f64::from(shown) - value).abs();
        assert!(error <= f64::from(f32::EPSILON) * value.abs().max(f64::from(f32::MIN_POSITIVE)));
    }
    assert_ne!(
        f64::from(100000001_f64 as f32),
        100000001_f64,
        "display quantization is intentionally not lossless f64"
    );
    let mut f = frame(1);
    f.bodies[0].pose.position = [-0., f32::from_bits(1), 123456.79];
    let bytes = Message::FrameState(f).encode_payload().unwrap();
    let Message::FrameState(decoded) =
        Message::decode_payload(MessageType::FrameState, &bytes).unwrap()
    else {
        panic!()
    };
    assert_eq!(
        decoded.bodies[0].pose.position[0].to_bits(),
        (-0_f32).to_bits()
    );
    assert_eq!(decoded.bodies[0].pose.position[1].to_bits(), 1);
    assert_eq!(
        Message::FrameState(decoded).encode_payload().unwrap(),
        bytes
    );
}

#[test]
fn large_bounded_frames_and_scene_counts_work_without_static_repetition() {
    let large = FrameState {
        generation: 1,
        bodies: (0..MAX_BODIES as u32)
            .map(|id| BodyState {
                id,
                pose: pose(id as f32, 0., 0.),
            })
            .collect(),
    };
    let p = packet(1, 123, Message::FrameState(large.clone()));
    let bytes = p.encode().unwrap();
    assert_eq!(bytes.len(), HEADER_SIZE + 8 + MAX_BODIES * 32);
    assert!(bytes.len() < MAX_PAYLOAD);
    assert_eq!(
        Packet::decode(&bytes).unwrap().message,
        Message::FrameState(large)
    );
    let too_large = FrameState {
        generation: 1,
        bodies: (0..=MAX_BODIES as u32)
            .map(|id| BodyState {
                id,
                pose: Pose::IDENTITY,
            })
            .collect(),
    };
    assert!(Message::FrameState(too_large).encode_payload().is_err());
    let mut config = SceneConfig {
        count: 4096,
        ..SceneConfig::default()
    };
    assert!(config.validate().is_ok());
    config.count = 4097;
    assert!(config.validate().is_err());
}

#[derive(Default)]
struct FailingWriter {
    bytes: Vec<u8>,
    writes: usize,
}
impl Write for FailingWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.writes += 1;
        if self.writes > 1 {
            return Err(io::Error::new(io::ErrorKind::BrokenPipe, "test disconnect"));
        }
        let n = bytes.len().min(5);
        self.bytes.extend_from_slice(&bytes[..n]);
        Ok(n)
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn partial_write_errors_poison_writer_instead_of_reusing_a_sequence() {
    let mut writer = PacketWriter::new(FailingWriter::default());
    assert!(
        writer
            .write_packet(0, &Message::Hello(Hello::new(1)))
            .is_err()
    );
    assert!(
        writer
            .write_packet(0, &Message::Hello(Hello::new(1)))
            .is_err()
    );
    assert_eq!(writer.into_inner().bytes.len(), 5);
}

#[test]
fn framed_transport_flushes_messages_and_keeps_each_direction_sequence_independent() {
    let incoming = packet(
        1,
        0,
        Message::HelloAck(HelloAck {
            version: 1,
            process_id: 2,
        }),
    )
    .encode()
    .unwrap();
    let mut transport = FramedTransport::new(Cursor::new(incoming), Vec::<u8>::new());
    assert_eq!(
        transport.send(0, &Message::Hello(Hello::new(1))).unwrap(),
        1
    );
    assert_eq!(transport.receive().unwrap().unwrap().header.sequence, 1);
    assert_eq!(
        transport
            .send(
                0,
                &Message::Control(Control {
                    generation: 1,
                    command: Command::Snapshot
                })
            )
            .unwrap(),
        2
    );
    let (_, bytes) = transport.into_parts();
    let mut read = PacketReader::new(Cursor::new(bytes));
    assert_eq!(read.read_packet().unwrap().unwrap().header.sequence, 1);
    assert_eq!(read.read_packet().unwrap().unwrap().header.sequence, 2);
}

#[test]
fn oversized_header_is_rejected_before_any_payload_read_or_allocation() {
    struct Counted {
        inner: Cursor<Vec<u8>>,
        calls: usize,
    }
    impl Read for Counted {
        fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
            self.calls += 1;
            self.inner.read(out)
        }
    }
    let mut header = Header::new(MessageType::FrameState, 0, 1, 0)
        .unwrap()
        .encode()
        .unwrap();
    header[8..12].copy_from_slice(&((MAX_PAYLOAD + 1) as u32).to_le_bytes());
    let mut reader = PacketReader::new(Counted {
        inner: Cursor::new(header.to_vec()),
        calls: 0,
    });
    assert!(reader.read_packet().is_err());
    let counted = reader.into_inner();
    assert_eq!(counted.inner.position(), 24);
    assert_eq!(counted.calls, 2);
}

#[test]
fn combined_debug_arrays_cannot_exceed_the_global_payload_cap() {
    let contact = DebugContact {
        collider_a: 0,
        collider_b: 1,
        point_a: [0.; 3],
        point_b: [0.; 3],
        normal: [0., 1., 0.],
        separation: 0.,
    };
    let debug = DebugData {
        generation: 1,
        mask: ALL_DEBUG,
        contacts: vec![contact; MAX_DEBUG_ITEMS],
        joints: (0..MAX_JOINTS as u32)
            .map(|id| DebugJoint {
                id,
                a: [0.; 3],
                b: [0.; 3],
                error: 0.,
            })
            .collect(),
        aabbs: (0..MAX_COLLIDERS as u32)
            .map(|collider_id| DebugAabb {
                collider_id,
                min: [0.; 3],
                max: [1.; 3],
            })
            .collect(),
        pairs: vec![],
    };
    assert!(Message::DebugData(debug).encode_payload().is_err());
}
