//! Bounded, explicitly little-endian protocol for physics producer / display consumer.
//! This crate contains no simulation, renderer, window system or network dependency.
use std::{
    collections::BTreeSet,
    fmt,
    io::{self, Read, Write},
};

pub const MAGIC: [u8; 4] = *b"PHYS";
pub const VERSION: u16 = 1;
pub const HEADER_SIZE: usize = 24;
pub const MAX_PAYLOAD: usize = 4 * 1024 * 1024;
pub const MAX_BODIES: usize = 16384;
pub const MAX_COLLIDERS: usize = 32768;
pub const MAX_JOINTS: usize = 32768;
pub const MAX_DEBUG_ITEMS: usize = 65536;
pub const MAX_ERROR_BYTES: usize = 1024;
pub const DEBUG_CONTACTS: u32 = 1;
pub const DEBUG_JOINTS: u32 = 2;
pub const DEBUG_AABBS: u32 = 4;
pub const DEBUG_PAIRS: u32 = 8;
pub const ALL_DEBUG: u32 = 15;

#[derive(Debug)]
pub enum Error {
    Io(io::Error),
    Invalid(&'static str),
    Truncated,
}
impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O: {e}"),
            Self::Invalid(e) => f.write_str(e),
            Self::Truncated => f.write_str("truncated protocol message"),
        }
    }
}
impl std::error::Error for Error {}
impl From<io::Error> for Error {
    fn from(e: io::Error) -> Self {
        if e.kind() == io::ErrorKind::UnexpectedEof {
            Self::Truncated
        } else {
            Self::Io(e)
        }
    }
}
pub type Result<T> = std::result::Result<T, Error>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum MessageType {
    Hello = 1,
    HelloAck = 2,
    SceneDef = 3,
    FrameState = 4,
    Control = 5,
    Ack = 6,
    Error = 7,
    DebugData = 8,
    Telemetry = 9,
}
impl TryFrom<u16> for MessageType {
    type Error = Error;
    fn try_from(v: u16) -> Result<Self> {
        Ok(match v {
            1 => Self::Hello,
            2 => Self::HelloAck,
            3 => Self::SceneDef,
            4 => Self::FrameState,
            5 => Self::Control,
            6 => Self::Ack,
            7 => Self::Error,
            8 => Self::DebugData,
            9 => Self::Telemetry,
            _ => return Err(Error::Invalid("unknown message type")),
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub position: [f32; 3],
    pub rotation: [f32; 4],
}
impl Pose {
    pub const IDENTITY: Self = Self {
        position: [0.; 3],
        rotation: [0., 0., 0., 1.],
    };
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SceneKind {
    Stack = 1,
    Chain = 2,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BroadKind {
    Nxn = 1,
    Sap = 2,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SolverKind {
    Pgs = 1,
    Free = 2,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SceneConfig {
    pub scene: SceneKind,
    pub broad: BroadKind,
    pub solver: SolverKind,
    pub count: u32,
    pub iterations: u32,
}
impl Default for SceneConfig {
    fn default() -> Self {
        Self {
            scene: SceneKind::Stack,
            broad: BroadKind::Sap,
            solver: SolverKind::Pgs,
            count: 5,
            iterations: 20,
        }
    }
}
impl SceneConfig {
    pub fn validate(&self) -> Result<()> {
        if self.count > 4096
            || self.iterations > 200
            || (self.solver == SolverKind::Pgs && self.iterations == 0)
        {
            return Err(Error::Invalid("invalid scene count or iteration limit"));
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hello {
    pub min_version: u16,
    pub max_version: u16,
    pub process_id: u32,
}
impl Hello {
    pub fn new(process_id: u32) -> Self {
        Self {
            min_version: VERSION,
            max_version: VERSION,
            process_id,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HelloAck {
    pub version: u16,
    pub process_id: u32,
}
#[derive(Clone, Debug, PartialEq)]
pub struct BodyDef {
    pub id: u32,
    pub dynamic: bool,
    pub pose: Pose,
}
#[derive(Clone, Debug, PartialEq)]
pub enum Geometry {
    Cuboid { half_extents: [f32; 3] },
}
#[derive(Clone, Debug, PartialEq)]
pub struct ColliderDef {
    pub id: u32,
    pub body_id: u32,
    pub local_pose: Pose,
    pub geometry: Geometry,
}
#[derive(Clone, Debug, PartialEq)]
pub struct JointDef {
    pub id: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub local_a: [f32; 3],
    pub local_b: [f32; 3],
    pub length: f32,
}
#[derive(Clone, Debug, PartialEq)]
pub struct SceneDef {
    pub generation: u32,
    pub config: SceneConfig,
    pub dt: f64,
    pub bodies: Vec<BodyDef>,
    pub colliders: Vec<ColliderDef>,
    pub joints: Vec<JointDef>,
}
#[derive(Clone, Debug, PartialEq)]
pub struct BodyState {
    pub id: u32,
    pub pose: Pose,
}
#[derive(Clone, Debug, PartialEq)]
pub struct FrameState {
    pub generation: u32,
    pub bodies: Vec<BodyState>,
}
#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Reset(SceneConfig),
    Step { steps: u32 },
    Snapshot,
    SetDebug { mask: u32 },
    Shutdown,
    SetTelemetry { enabled: bool },
}
#[derive(Clone, Debug, PartialEq)]
pub struct Control {
    pub generation: u32,
    pub command: Command,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum AckKind {
    Reset = 1,
    Step = 2,
    Snapshot = 3,
    SetDebug = 4,
    Shutdown = 5,
    SetTelemetry = 6,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ack {
    pub request_sequence: u32,
    pub generation: u32,
    pub kind: AckKind,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ErrorMessage {
    pub request_sequence: u32,
    pub code: u16,
    pub message: String,
}
#[derive(Clone, Debug, PartialEq)]
pub struct DebugContact {
    pub collider_a: u32,
    pub collider_b: u32,
    pub point_a: [f32; 3],
    pub point_b: [f32; 3],
    pub normal: [f32; 3],
    pub separation: f32,
}
#[derive(Clone, Debug, PartialEq)]
pub struct DebugJoint {
    pub id: u32,
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub error: f32,
}
#[derive(Clone, Debug, PartialEq)]
pub struct DebugAabb {
    pub collider_id: u32,
    pub min: [f32; 3],
    pub max: [f32; 3],
}
#[derive(Clone, Debug, PartialEq)]
pub struct DebugData {
    pub generation: u32,
    pub mask: u32,
    pub contacts: Vec<DebugContact>,
    pub joints: Vec<DebugJoint>,
    pub aabbs: Vec<DebugAabb>,
    pub pairs: Vec<[u32; 2]>,
}
/// Optional, explicitly requested measurement of the most recent fixed physics
/// step. All values are nanoseconds; this carries no renderer or transport time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StepTelemetry {
    pub generation: u32,
    pub sampled: bool,
    pub total_ns: u64,
    pub broad_ns: u64,
    pub narrow_ns: u64,
    pub solver_ns: u64,
    pub integration_ns: u64,
}
#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    Hello(Hello),
    HelloAck(HelloAck),
    SceneDef(SceneDef),
    FrameState(FrameState),
    Control(Control),
    Ack(Ack),
    Error(ErrorMessage),
    DebugData(DebugData),
    Telemetry(StepTelemetry),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    pub message_type: MessageType,
    pub payload_length: u32,
    pub sequence: u32,
    pub simulation_tick: u64,
}
#[derive(Clone, Debug, PartialEq)]
pub struct Packet {
    pub header: Header,
    pub message: Message,
}

/// A complete-message transport. Pipes are one temporary implementation; neither
/// producer nor renderer needs to know its concrete byte-stream endpoints.
pub trait Transport {
    fn send(&mut self, tick: u64, message: &Message) -> Result<u32>;
    fn receive(&mut self) -> Result<Option<Packet>>;
}

fn ensure(condition: bool, message: &'static str) -> Result<()> {
    if condition {
        Ok(())
    } else {
        Err(Error::Invalid(message))
    }
}
fn finite(values: &[f32]) -> Result<()> {
    ensure(
        values.iter().all(|v| v.is_finite()),
        "non-finite display value",
    )
}
fn valid_pose(pose: &Pose) -> Result<()> {
    finite(&pose.position)?;
    finite(&pose.rotation)?;
    let norm: f64 = pose.rotation.iter().map(|&v| f64::from(v).powi(2)).sum();
    ensure(
        (norm - 1.).abs() <= 1e-3,
        "rotation must be a unit quaternion",
    )
}
fn generation(value: u32) -> Result<()> {
    ensure(value != 0, "scene generation zero is reserved")
}
fn valid_mask(mask: u32) -> Result<()> {
    ensure(mask & !ALL_DEBUG == 0, "unknown debug mask bits")
}

struct Encoder {
    bytes: Vec<u8>,
}
impl Encoder {
    fn new() -> Self {
        Self { bytes: Vec::new() }
    }
    fn bytes(&mut self, v: &[u8]) -> Result<()> {
        ensure(
            self.bytes
                .len()
                .checked_add(v.len())
                .is_some_and(|n| n <= MAX_PAYLOAD),
            "payload exceeds limit",
        )?;
        self.bytes.extend_from_slice(v);
        Ok(())
    }
    fn u8(&mut self, v: u8) -> Result<()> {
        self.bytes(&[v])
    }
    fn u16(&mut self, v: u16) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    fn u32(&mut self, v: u32) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    fn u64(&mut self, v: u64) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    fn f32(&mut self, v: f32) -> Result<()> {
        ensure(v.is_finite(), "non-finite display value")?;
        self.bytes(&v.to_le_bytes())
    }
    fn f64(&mut self, v: f64) -> Result<()> {
        ensure(v.is_finite(), "non-finite metadata value")?;
        self.bytes(&v.to_le_bytes())
    }
    fn vector(&mut self, v: [f32; 3]) -> Result<()> {
        for x in v {
            self.f32(x)?;
        }
        Ok(())
    }
    fn pose(&mut self, p: &Pose) -> Result<()> {
        valid_pose(p)?;
        self.vector(p.position)?;
        for x in p.rotation {
            self.f32(x)?;
        }
        Ok(())
    }
    fn count(&mut self, n: usize, max: usize) -> Result<()> {
        ensure(n <= max, "array count exceeds limit")?;
        self.u32(u32::try_from(n).map_err(|_| Error::Invalid("array count overflow"))?)
    }
    fn config(&mut self, c: SceneConfig) -> Result<()> {
        c.validate()?;
        self.u8(c.scene as u8)?;
        self.u8(c.broad as u8)?;
        self.u8(c.solver as u8)?;
        self.u8(0)?;
        self.u32(c.count)?;
        self.u32(c.iterations)
    }
}

struct Decoder<'a> {
    bytes: &'a [u8],
    offset: usize,
}
impl<'a> Decoder<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, offset: 0 }
    }
    fn bytes(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self
            .offset
            .checked_add(n)
            .ok_or(Error::Invalid("length overflow"))?;
        let slice = self.bytes.get(self.offset..end).ok_or(Error::Truncated)?;
        self.offset = end;
        Ok(slice)
    }
    fn u8(&mut self) -> Result<u8> {
        Ok(self.bytes(1)?[0])
    }
    fn u16(&mut self) -> Result<u16> {
        Ok(u16::from_le_bytes(self.bytes(2)?.try_into().unwrap()))
    }
    fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.bytes(4)?.try_into().unwrap()))
    }
    fn u64(&mut self) -> Result<u64> {
        Ok(u64::from_le_bytes(self.bytes(8)?.try_into().unwrap()))
    }
    fn f32(&mut self) -> Result<f32> {
        let v = f32::from_le_bytes(self.bytes(4)?.try_into().unwrap());
        ensure(v.is_finite(), "non-finite display value")?;
        Ok(v)
    }
    fn f64(&mut self) -> Result<f64> {
        let v = f64::from_le_bytes(self.bytes(8)?.try_into().unwrap());
        ensure(v.is_finite(), "non-finite metadata value")?;
        Ok(v)
    }
    fn vector(&mut self) -> Result<[f32; 3]> {
        Ok([self.f32()?, self.f32()?, self.f32()?])
    }
    fn pose(&mut self) -> Result<Pose> {
        let p = Pose {
            position: self.vector()?,
            rotation: [self.f32()?, self.f32()?, self.f32()?, self.f32()?],
        };
        valid_pose(&p)?;
        Ok(p)
    }
    fn zero8(&mut self) -> Result<()> {
        ensure(self.u8()? == 0, "reserved byte is nonzero")
    }
    fn zero16(&mut self) -> Result<()> {
        ensure(self.u16()? == 0, "reserved field is nonzero")
    }
    fn count(&mut self, max: usize, item_size: usize) -> Result<usize> {
        let n = self.u32()? as usize;
        ensure(n <= max, "array count exceeds limit")?;
        let bytes = n
            .checked_mul(item_size)
            .ok_or(Error::Invalid("array size overflow"))?;
        ensure(
            bytes <= self.bytes.len() - self.offset,
            "array exceeds remaining payload",
        )?;
        Ok(n)
    }
    fn config(&mut self) -> Result<SceneConfig> {
        let scene = match self.u8()? {
            1 => SceneKind::Stack,
            2 => SceneKind::Chain,
            _ => return Err(Error::Invalid("unknown scene")),
        };
        let broad = match self.u8()? {
            1 => BroadKind::Nxn,
            2 => BroadKind::Sap,
            _ => return Err(Error::Invalid("unknown broad phase")),
        };
        let solver = match self.u8()? {
            1 => SolverKind::Pgs,
            2 => SolverKind::Free,
            _ => return Err(Error::Invalid("unknown solver")),
        };
        self.zero8()?;
        let c = SceneConfig {
            scene,
            broad,
            solver,
            count: self.u32()?,
            iterations: self.u32()?,
        };
        c.validate()?;
        Ok(c)
    }
    fn finish(self) -> Result<()> {
        ensure(self.offset == self.bytes.len(), "trailing payload bytes")
    }
}

impl Header {
    pub fn new(
        message_type: MessageType,
        payload_length: u32,
        sequence: u32,
        simulation_tick: u64,
    ) -> Result<Self> {
        let h = Self {
            message_type,
            payload_length,
            sequence,
            simulation_tick,
        };
        h.validate()?;
        Ok(h)
    }
    fn validate(&self) -> Result<()> {
        ensure(
            self.payload_length as usize <= MAX_PAYLOAD,
            "payload exceeds limit",
        )?;
        ensure(self.sequence != 0, "sequence zero is reserved")
    }
    pub fn encode(&self) -> Result<[u8; HEADER_SIZE]> {
        self.validate()?;
        let mut out = [0u8; HEADER_SIZE];
        out[..4].copy_from_slice(&MAGIC);
        out[4..6].copy_from_slice(&VERSION.to_le_bytes());
        out[6..8].copy_from_slice(&(self.message_type as u16).to_le_bytes());
        out[8..12].copy_from_slice(&self.payload_length.to_le_bytes());
        out[12..16].copy_from_slice(&self.sequence.to_le_bytes());
        out[16..24].copy_from_slice(&self.simulation_tick.to_le_bytes());
        Ok(out)
    }
    pub fn decode(bytes: &[u8]) -> Result<Self> {
        ensure(
            bytes.len() == HEADER_SIZE,
            "header must have exactly 24 bytes",
        )?;
        ensure(bytes[..4] == MAGIC, "invalid protocol magic")?;
        ensure(
            u16::from_le_bytes(bytes[4..6].try_into().unwrap()) == VERSION,
            "unsupported protocol version",
        )?;
        Self::new(
            MessageType::try_from(u16::from_le_bytes(bytes[6..8].try_into().unwrap()))?,
            u32::from_le_bytes(bytes[8..12].try_into().unwrap()),
            u32::from_le_bytes(bytes[12..16].try_into().unwrap()),
            u64::from_le_bytes(bytes[16..24].try_into().unwrap()),
        )
    }
}

impl Message {
    pub fn kind(&self) -> MessageType {
        match self {
            Self::Hello(_) => MessageType::Hello,
            Self::HelloAck(_) => MessageType::HelloAck,
            Self::SceneDef(_) => MessageType::SceneDef,
            Self::FrameState(_) => MessageType::FrameState,
            Self::Control(_) => MessageType::Control,
            Self::Ack(_) => MessageType::Ack,
            Self::Error(_) => MessageType::Error,
            Self::DebugData(_) => MessageType::DebugData,
            Self::Telemetry(_) => MessageType::Telemetry,
        }
    }
    pub fn encode_payload(&self) -> Result<Vec<u8>> {
        let mut w = Encoder::new();
        match self {
            Self::Hello(h) => {
                ensure(
                    h.min_version > 0 && h.min_version <= h.max_version && h.process_id > 0,
                    "invalid hello",
                )?;
                w.u16(h.min_version)?;
                w.u16(h.max_version)?;
                w.u32(h.process_id)?;
            }
            Self::HelloAck(h) => {
                ensure(
                    h.version == VERSION && h.process_id > 0,
                    "invalid hello acknowledgement",
                )?;
                w.u16(h.version)?;
                w.u16(0)?;
                w.u32(h.process_id)?;
            }
            Self::SceneDef(s) => {
                validate_scene(s)?;
                w.u32(s.generation)?;
                w.config(s.config)?;
                w.f64(s.dt)?;
                w.count(s.bodies.len(), MAX_BODIES)?;
                for b in &s.bodies {
                    w.u32(b.id)?;
                    w.u8(u8::from(b.dynamic))?;
                    w.u8(0)?;
                    w.u16(0)?;
                    w.pose(&b.pose)?;
                }
                w.count(s.colliders.len(), MAX_COLLIDERS)?;
                for c in &s.colliders {
                    w.u32(c.id)?;
                    w.u32(c.body_id)?;
                    match c.geometry {
                        Geometry::Cuboid { half_extents } => {
                            w.u16(1)?;
                            w.u16(0)?;
                            w.vector(half_extents)?;
                        }
                    }
                    w.pose(&c.local_pose)?;
                }
                w.count(s.joints.len(), MAX_JOINTS)?;
                for j in &s.joints {
                    w.u32(j.id)?;
                    w.u32(j.body_a)?;
                    w.u32(j.body_b)?;
                    w.vector(j.local_a)?;
                    w.vector(j.local_b)?;
                    w.f32(j.length)?;
                }
            }
            Self::FrameState(f) => {
                generation(f.generation)?;
                ensure(
                    f.bodies.len() <= MAX_BODIES,
                    "frame body count exceeds limit",
                )?;
                unique(f.bodies.iter().map(|b| b.id))?;
                w.u32(f.generation)?;
                w.count(f.bodies.len(), MAX_BODIES)?;
                for b in &f.bodies {
                    w.u32(b.id)?;
                    w.pose(&b.pose)?;
                }
            }
            Self::Control(c) => {
                generation(c.generation)?;
                w.u32(c.generation)?;
                let kind = match c.command {
                    Command::Reset(_) => 1,
                    Command::Step { .. } => 2,
                    Command::Snapshot => 3,
                    Command::SetDebug { .. } => 4,
                    Command::Shutdown => 5,
                    Command::SetTelemetry { .. } => 6,
                };
                w.u16(kind)?;
                w.u16(0)?;
                match c.command {
                    Command::Reset(config) => w.config(config)?,
                    Command::Step { steps } => w.u32(steps)?,
                    Command::SetDebug { mask } => {
                        valid_mask(mask)?;
                        w.u32(mask)?;
                    }
                    Command::SetTelemetry { enabled } => {
                        w.u8(u8::from(enabled))?;
                        w.u8(0)?;
                        w.u16(0)?;
                    }
                    _ => {}
                }
            }
            Self::Ack(a) => {
                ensure(a.request_sequence > 0, "invalid acknowledged sequence")?;
                generation(a.generation)?;
                w.u32(a.request_sequence)?;
                w.u32(a.generation)?;
                w.u16(a.kind as u16)?;
                w.u16(0)?;
            }
            Self::Error(e) => {
                ensure(
                    e.request_sequence > 0 && e.code > 0,
                    "invalid error correlation/code",
                )?;
                w.u32(e.request_sequence)?;
                w.u16(e.code)?;
                w.u16(0)?;
                w.count(e.message.len(), MAX_ERROR_BYTES)?;
                w.bytes(e.message.as_bytes())?;
            }
            Self::DebugData(d) => {
                validate_debug(d)?;
                w.u32(d.generation)?;
                w.u32(d.mask)?;
                w.count(d.contacts.len(), MAX_DEBUG_ITEMS)?;
                for c in &d.contacts {
                    w.u32(c.collider_a)?;
                    w.u32(c.collider_b)?;
                    w.vector(c.point_a)?;
                    w.vector(c.point_b)?;
                    w.vector(c.normal)?;
                    w.f32(c.separation)?;
                }
                w.count(d.joints.len(), MAX_JOINTS)?;
                for j in &d.joints {
                    w.u32(j.id)?;
                    w.vector(j.a)?;
                    w.vector(j.b)?;
                    w.f32(j.error)?;
                }
                w.count(d.aabbs.len(), MAX_COLLIDERS)?;
                for a in &d.aabbs {
                    w.u32(a.collider_id)?;
                    w.vector(a.min)?;
                    w.vector(a.max)?;
                }
                w.count(d.pairs.len(), MAX_DEBUG_ITEMS)?;
                for pair in &d.pairs {
                    w.u32(pair[0])?;
                    w.u32(pair[1])?;
                }
            }
            Self::Telemetry(t) => {
                validate_telemetry(t)?;
                w.u32(t.generation)?;
                w.u8(u8::from(t.sampled))?;
                w.u8(0)?;
                w.u16(0)?;
                for ns in [
                    t.total_ns,
                    t.broad_ns,
                    t.narrow_ns,
                    t.solver_ns,
                    t.integration_ns,
                ] {
                    w.u64(ns)?;
                }
            }
        }
        Ok(w.bytes)
    }
    pub fn decode_payload(kind: MessageType, bytes: &[u8]) -> Result<Self> {
        ensure(bytes.len() <= MAX_PAYLOAD, "payload exceeds limit")?;
        let mut r = Decoder::new(bytes);
        let message = match kind {
            MessageType::Hello => Self::Hello(Hello {
                min_version: r.u16()?,
                max_version: r.u16()?,
                process_id: r.u32()?,
            }),
            MessageType::HelloAck => {
                let version = r.u16()?;
                r.zero16()?;
                Self::HelloAck(HelloAck {
                    version,
                    process_id: r.u32()?,
                })
            }
            MessageType::SceneDef => {
                let generation = r.u32()?;
                let config = r.config()?;
                let dt = r.f64()?;
                let count = r.count(MAX_BODIES, 36)?;
                let mut bodies = Vec::with_capacity(count);
                for _ in 0..count {
                    let id = r.u32()?;
                    let dynamic = match r.u8()? {
                        0 => false,
                        1 => true,
                        _ => return Err(Error::Invalid("invalid dynamic flag")),
                    };
                    r.zero8()?;
                    r.zero16()?;
                    bodies.push(BodyDef {
                        id,
                        dynamic,
                        pose: r.pose()?,
                    });
                }
                let count = r.count(MAX_COLLIDERS, 52)?;
                let mut colliders = Vec::with_capacity(count);
                for _ in 0..count {
                    let id = r.u32()?;
                    let body_id = r.u32()?;
                    ensure(r.u16()? == 1, "unknown geometry type")?;
                    r.zero16()?;
                    let geometry = Geometry::Cuboid {
                        half_extents: r.vector()?,
                    };
                    colliders.push(ColliderDef {
                        id,
                        body_id,
                        geometry,
                        local_pose: r.pose()?,
                    });
                }
                let count = r.count(MAX_JOINTS, 40)?;
                let mut joints = Vec::with_capacity(count);
                for _ in 0..count {
                    joints.push(JointDef {
                        id: r.u32()?,
                        body_a: r.u32()?,
                        body_b: r.u32()?,
                        local_a: r.vector()?,
                        local_b: r.vector()?,
                        length: r.f32()?,
                    });
                }
                Self::SceneDef(SceneDef {
                    generation,
                    config,
                    dt,
                    bodies,
                    colliders,
                    joints,
                })
            }
            MessageType::FrameState => {
                let generation = r.u32()?;
                let count = r.count(MAX_BODIES, 32)?;
                let mut bodies = Vec::with_capacity(count);
                for _ in 0..count {
                    bodies.push(BodyState {
                        id: r.u32()?,
                        pose: r.pose()?,
                    });
                }
                Self::FrameState(FrameState { generation, bodies })
            }
            MessageType::Control => {
                let generation = r.u32()?;
                let kind = r.u16()?;
                r.zero16()?;
                let command = match kind {
                    1 => Command::Reset(r.config()?),
                    2 => Command::Step { steps: r.u32()? },
                    3 => Command::Snapshot,
                    4 => Command::SetDebug { mask: r.u32()? },
                    5 => Command::Shutdown,
                    6 => {
                        let enabled = match r.u8()? {
                            0 => false,
                            1 => true,
                            _ => return Err(Error::Invalid("invalid telemetry enabled flag")),
                        };
                        r.zero8()?;
                        r.zero16()?;
                        Command::SetTelemetry { enabled }
                    }
                    _ => return Err(Error::Invalid("unknown control command")),
                };
                Self::Control(Control {
                    generation,
                    command,
                })
            }
            MessageType::Ack => {
                let request_sequence = r.u32()?;
                let generation = r.u32()?;
                let kind = match r.u16()? {
                    1 => AckKind::Reset,
                    2 => AckKind::Step,
                    3 => AckKind::Snapshot,
                    4 => AckKind::SetDebug,
                    5 => AckKind::Shutdown,
                    6 => AckKind::SetTelemetry,
                    _ => return Err(Error::Invalid("unknown acknowledgement kind")),
                };
                r.zero16()?;
                Self::Ack(Ack {
                    request_sequence,
                    generation,
                    kind,
                })
            }
            MessageType::Error => {
                let request_sequence = r.u32()?;
                let code = r.u16()?;
                r.zero16()?;
                let count = r.count(MAX_ERROR_BYTES, 1)?;
                let message = std::str::from_utf8(r.bytes(count)?)
                    .map_err(|_| Error::Invalid("error text is not UTF-8"))?
                    .to_owned();
                Self::Error(ErrorMessage {
                    request_sequence,
                    code,
                    message,
                })
            }
            MessageType::DebugData => {
                let generation = r.u32()?;
                let mask = r.u32()?;
                let count = r.count(MAX_DEBUG_ITEMS, 48)?;
                let mut contacts = Vec::with_capacity(count);
                for _ in 0..count {
                    contacts.push(DebugContact {
                        collider_a: r.u32()?,
                        collider_b: r.u32()?,
                        point_a: r.vector()?,
                        point_b: r.vector()?,
                        normal: r.vector()?,
                        separation: r.f32()?,
                    });
                }
                let count = r.count(MAX_JOINTS, 32)?;
                let mut joints = Vec::with_capacity(count);
                for _ in 0..count {
                    joints.push(DebugJoint {
                        id: r.u32()?,
                        a: r.vector()?,
                        b: r.vector()?,
                        error: r.f32()?,
                    });
                }
                let count = r.count(MAX_COLLIDERS, 28)?;
                let mut aabbs = Vec::with_capacity(count);
                for _ in 0..count {
                    aabbs.push(DebugAabb {
                        collider_id: r.u32()?,
                        min: r.vector()?,
                        max: r.vector()?,
                    });
                }
                let count = r.count(MAX_DEBUG_ITEMS, 8)?;
                let mut pairs = Vec::with_capacity(count);
                for _ in 0..count {
                    pairs.push([r.u32()?, r.u32()?]);
                }
                Self::DebugData(DebugData {
                    generation,
                    mask,
                    contacts,
                    joints,
                    aabbs,
                    pairs,
                })
            }
            MessageType::Telemetry => {
                let generation = r.u32()?;
                let sampled = match r.u8()? {
                    0 => false,
                    1 => true,
                    _ => return Err(Error::Invalid("invalid telemetry sampled flag")),
                };
                r.zero8()?;
                r.zero16()?;
                Self::Telemetry(StepTelemetry {
                    generation,
                    sampled,
                    total_ns: r.u64()?,
                    broad_ns: r.u64()?,
                    narrow_ns: r.u64()?,
                    solver_ns: r.u64()?,
                    integration_ns: r.u64()?,
                })
            }
        };
        r.finish()?;
        // Reuse the same semantic validation for local sends and remote receives.
        // Encoding remains bounded, and catches constraints which span arrays.
        message.encode_payload()?;
        Ok(message)
    }
}

fn unique(ids: impl Iterator<Item = u32>) -> Result<()> {
    let mut seen = BTreeSet::new();
    for id in ids {
        ensure(seen.insert(id), "duplicate stable ID")?;
    }
    Ok(())
}
fn validate_telemetry(t: &StepTelemetry) -> Result<()> {
    generation(t.generation)?;
    let components = t
        .broad_ns
        .checked_add(t.narrow_ns)
        .and_then(|sum| sum.checked_add(t.solver_ns))
        .and_then(|sum| sum.checked_add(t.integration_ns))
        .ok_or(Error::Invalid("telemetry component sum overflow"))?;
    ensure(
        components <= t.total_ns,
        "telemetry components exceed step total",
    )?;
    ensure(
        t.sampled || t.total_ns == 0,
        "unsampled telemetry must have zero durations",
    )
}
fn validate_scene(s: &SceneDef) -> Result<()> {
    generation(s.generation)?;
    s.config.validate()?;
    ensure(s.dt.is_finite() && s.dt > 0., "invalid simulation timestep")?;
    ensure(
        s.bodies.len() <= MAX_BODIES
            && s.colliders.len() <= MAX_COLLIDERS
            && s.joints.len() <= MAX_JOINTS,
        "scene count exceeds limit",
    )?;
    unique(s.bodies.iter().map(|b| b.id))?;
    unique(s.colliders.iter().map(|b| b.id))?;
    unique(s.joints.iter().map(|b| b.id))?;
    let bodies: BTreeSet<_> = s.bodies.iter().map(|b| b.id).collect();
    for b in &s.bodies {
        valid_pose(&b.pose)?;
    }
    for c in &s.colliders {
        ensure(
            bodies.contains(&c.body_id),
            "collider refers to unknown body",
        )?;
        valid_pose(&c.local_pose)?;
        match c.geometry {
            Geometry::Cuboid { half_extents } => {
                finite(&half_extents)?;
                ensure(
                    half_extents.iter().all(|&v| v > 0.),
                    "cuboid half extents must be positive",
                )?;
            }
        }
    }
    for j in &s.joints {
        ensure(
            j.body_a != j.body_b && bodies.contains(&j.body_a) && bodies.contains(&j.body_b),
            "joint has invalid body mapping",
        )?;
        finite(&j.local_a)?;
        finite(&j.local_b)?;
        ensure(
            j.length.is_finite() && j.length >= 0.,
            "invalid joint rest length",
        )?;
    }
    Ok(())
}
fn validate_debug(d: &DebugData) -> Result<()> {
    generation(d.generation)?;
    valid_mask(d.mask)?;
    ensure(
        d.contacts.len() <= MAX_DEBUG_ITEMS
            && d.joints.len() <= MAX_JOINTS
            && d.aabbs.len() <= MAX_COLLIDERS
            && d.pairs.len() <= MAX_DEBUG_ITEMS,
        "debug count exceeds limit",
    )?;
    ensure(
        (d.mask & DEBUG_CONTACTS != 0 || d.contacts.is_empty())
            && (d.mask & DEBUG_JOINTS != 0 || d.joints.is_empty())
            && (d.mask & DEBUG_AABBS != 0 || d.aabbs.is_empty())
            && (d.mask & DEBUG_PAIRS != 0 || d.pairs.is_empty()),
        "disabled debug layer contains data",
    )?;
    unique(d.joints.iter().map(|j| j.id))?;
    unique(d.aabbs.iter().map(|a| a.collider_id))?;
    let mut pairs = BTreeSet::new();
    for p in &d.pairs {
        ensure(
            p[0] < p[1] && pairs.insert(*p),
            "candidate pair is reversed, self-paired or duplicated",
        )?;
    }
    for c in &d.contacts {
        ensure(
            c.collider_a < c.collider_b,
            "contact collider pair must be canonical",
        )?;
        finite(&c.point_a)?;
        finite(&c.point_b)?;
        finite(&c.normal)?;
        ensure(c.separation.is_finite(), "non-finite separation")?;
        let norm: f64 = c.normal.iter().map(|&v| f64::from(v).powi(2)).sum();
        ensure(
            (norm - 1.).abs() <= 1e-3,
            "contact normal must be unit length",
        )?;
    }
    for j in &d.joints {
        finite(&j.a)?;
        finite(&j.b)?;
        ensure(
            j.error.is_finite() && j.error >= 0.,
            "invalid joint debug error",
        )?;
    }
    for a in &d.aabbs {
        finite(&a.min)?;
        finite(&a.max)?;
        ensure((0..3).all(|i| a.min[i] <= a.max[i]), "invalid AABB bounds")?;
    }
    Ok(())
}

impl Packet {
    pub fn new(sequence: u32, simulation_tick: u64, message: Message) -> Result<Self> {
        let payload = message.encode_payload()?;
        Ok(Self {
            header: Header::new(
                message.kind(),
                payload.len() as u32,
                sequence,
                simulation_tick,
            )?,
            message,
        })
    }
    pub fn encode(&self) -> Result<Vec<u8>> {
        let payload = self.message.encode_payload()?;
        ensure(
            self.header.message_type == self.message.kind()
                && self.header.payload_length as usize == payload.len(),
            "packet header does not match payload",
        )?;
        let mut bytes = Vec::with_capacity(HEADER_SIZE + payload.len());
        bytes.extend_from_slice(&self.header.encode()?);
        bytes.extend_from_slice(&payload);
        Ok(bytes)
    }
    pub fn decode(bytes: &[u8]) -> Result<Self> {
        let header = Header::decode(bytes.get(..HEADER_SIZE).ok_or(Error::Truncated)?)?;
        ensure(
            bytes.len() == HEADER_SIZE + header.payload_length as usize,
            "packet length does not match header",
        )?;
        let message = Message::decode_payload(header.message_type, &bytes[HEADER_SIZE..])?;
        Ok(Self { header, message })
    }
}

/// Strict, per-direction sequence checking over any `Read` byte stream. A clean
/// EOF between packets returns `None`; EOF inside a packet is a fatal error.
pub struct PacketReader<R> {
    inner: R,
    last: u32,
    failed: bool,
    finished: bool,
}
impl<R: Read> PacketReader<R> {
    pub fn new(inner: R) -> Self {
        Self {
            inner,
            last: 0,
            failed: false,
            finished: false,
        }
    }
    pub fn into_inner(self) -> R {
        self.inner
    }
    pub fn read_packet(&mut self) -> Result<Option<Packet>> {
        ensure(!self.failed, "reader is closed after protocol error")?;
        if self.finished {
            return Ok(None);
        }
        let result = self.read_next();
        if result.is_err() {
            self.failed = true;
        }
        result
    }
    fn read_next(&mut self) -> Result<Option<Packet>> {
        let mut bytes = [0u8; HEADER_SIZE];
        loop {
            match self.inner.read(&mut bytes[..1]) {
                Ok(0) => {
                    self.finished = true;
                    return Ok(None);
                }
                Ok(_) => break,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e.into()),
            }
        }
        self.inner.read_exact(&mut bytes[1..])?;
        let header = Header::decode(&bytes)?;
        let expected = self
            .last
            .checked_add(1)
            .ok_or(Error::Invalid("sequence exhausted; reconnect required"))?;
        ensure(header.sequence == expected, "invalid incoming sequence")?;
        // Header size/sequence are validated before allocating the bounded body.
        let mut payload = vec![0u8; header.payload_length as usize];
        self.inner.read_exact(&mut payload)?;
        let message = Message::decode_payload(header.message_type, &payload)?;
        self.last = header.sequence;
        Ok(Some(Packet { header, message }))
    }
}

/// Writes and flushes one complete bounded packet. Any write/flush error poisons
/// the writer because the peer may have received a partial message already.
pub struct PacketWriter<W> {
    inner: W,
    last: u32,
    failed: bool,
}
impl<W: Write> PacketWriter<W> {
    pub fn new(inner: W) -> Self {
        Self {
            inner,
            last: 0,
            failed: false,
        }
    }
    pub fn into_inner(self) -> W {
        self.inner
    }
    pub fn write_packet(&mut self, tick: u64, message: &Message) -> Result<u32> {
        ensure(!self.failed, "writer is closed after I/O error")?;
        let sequence = self
            .last
            .checked_add(1)
            .ok_or(Error::Invalid("sequence exhausted; reconnect required"))?;
        let payload = message.encode_payload()?;
        let header = Header::new(message.kind(), payload.len() as u32, sequence, tick)?.encode()?;
        let result = (|| -> io::Result<()> {
            self.inner.write_all(&header)?;
            self.inner.write_all(&payload)?;
            self.inner.flush()
        })();
        if let Err(error) = result {
            self.failed = true;
            return Err(error.into());
        }
        self.last = sequence;
        Ok(sequence)
    }
}

pub struct FramedTransport<R, W> {
    reader: PacketReader<R>,
    writer: PacketWriter<W>,
}
impl<R: Read, W: Write> FramedTransport<R, W> {
    pub fn new(reader: R, writer: W) -> Self {
        Self {
            reader: PacketReader::new(reader),
            writer: PacketWriter::new(writer),
        }
    }
    pub fn into_parts(self) -> (R, W) {
        (self.reader.into_inner(), self.writer.into_inner())
    }
}
impl<R: Read, W: Write> Transport for FramedTransport<R, W> {
    fn send(&mut self, tick: u64, message: &Message) -> Result<u32> {
        self.writer.write_packet(tick, message)
    }
    fn receive(&mut self) -> Result<Option<Packet>> {
        self.reader.read_packet()
    }
}

/// Display-side protocol state only. This is deliberately independent of physics
/// integration and rendering. A transaction layer must additionally correlate
/// ACK/ERROR request sequences with its single outstanding CONTROL request.
#[derive(Default, Debug)]
pub struct ClientState {
    hello_ack: Option<HelloAck>,
    scene: Option<SceneDef>,
    frame: Option<FrameState>,
    debug: Option<DebugData>,
    telemetry: Option<StepTelemetry>,
    sequence: u32,
    tick: u64,
}
impl ClientState {
    pub fn hello_ack(&self) -> Option<&HelloAck> {
        self.hello_ack.as_ref()
    }
    pub fn scene(&self) -> Option<&SceneDef> {
        self.scene.as_ref()
    }
    pub fn frame(&self) -> Option<&FrameState> {
        self.frame.as_ref()
    }
    pub fn debug(&self) -> Option<&DebugData> {
        self.debug.as_ref()
    }
    pub fn telemetry(&self) -> Option<&StepTelemetry> {
        self.telemetry.as_ref()
    }
    pub fn tick(&self) -> u64 {
        self.tick
    }
    pub fn generation(&self) -> Option<u32> {
        self.scene.as_ref().map(|s| s.generation)
    }
    pub fn apply(&mut self, packet: &Packet) -> Result<()> {
        ensure(
            packet.header.sequence
                == self
                    .sequence
                    .checked_add(1)
                    .ok_or(Error::Invalid("sequence exhausted"))?,
            "invalid client-state sequence",
        )?;
        ensure(
            packet.header.message_type == packet.message.kind(),
            "packet message type mismatch",
        )?;
        // Standalone callers may construct Packets without passing the codec.
        let encoded = packet.message.encode_payload()?;
        ensure(
            packet.header.payload_length as usize == encoded.len(),
            "packet payload length mismatch",
        )?;
        let tick = packet.header.simulation_tick;
        match &packet.message {
            Message::HelloAck(hello) => {
                ensure(
                    self.hello_ack.is_none() && self.scene.is_none() && tick == 0,
                    "unexpected hello acknowledgement",
                )?;
                self.hello_ack = Some(*hello);
            }
            Message::SceneDef(scene) => {
                ensure(
                    self.hello_ack.is_some() && tick == 0,
                    "scene requires handshake and tick zero",
                )?;
                let expected = self
                    .generation()
                    .map_or(Some(1), |g| g.checked_add(1))
                    .ok_or(Error::Invalid("scene generation exhausted"))?;
                ensure(
                    scene.generation == expected,
                    "scene generation must increase by one",
                )?;
                self.scene = Some(scene.clone());
                self.frame = None;
                self.debug = None;
                self.telemetry = None;
                self.tick = 0;
            }
            Message::FrameState(frame) => {
                let scene = self
                    .scene
                    .as_ref()
                    .ok_or(Error::Invalid("frame received before scene definition"))?;
                ensure(
                    frame.generation == scene.generation,
                    "frame belongs to stale or unknown scene generation",
                )?;
                ensure(tick >= self.tick, "simulation tick moved backwards")?;
                ensure(
                    self.frame.is_some() || tick == 0,
                    "first frame of a scene must have tick zero",
                )?;
                let expected: BTreeSet<_> = scene
                    .bodies
                    .iter()
                    .filter(|b| b.dynamic)
                    .map(|b| b.id)
                    .collect();
                let received: BTreeSet<_> = frame.bodies.iter().map(|b| b.id).collect();
                ensure(
                    received == expected,
                    "frame must contain every dynamic body exactly once and no static/unknown body",
                )?;
                self.frame = Some(frame.clone());
                self.debug = None;
                self.telemetry = None;
                self.tick = tick;
            }
            Message::DebugData(debug) => {
                let scene = self
                    .scene
                    .as_ref()
                    .ok_or(Error::Invalid("debug received before scene definition"))?;
                ensure(
                    self.frame.is_some()
                        && debug.generation == scene.generation
                        && tick == self.tick,
                    "debug generation/tick does not match current frame",
                )?;
                let colliders: BTreeSet<_> = scene.colliders.iter().map(|c| c.id).collect();
                let joints: BTreeSet<_> = scene.joints.iter().map(|j| j.id).collect();
                ensure(
                    debug.contacts.iter().all(|c| {
                        colliders.contains(&c.collider_a) && colliders.contains(&c.collider_b)
                    }) && debug
                        .aabbs
                        .iter()
                        .all(|a| colliders.contains(&a.collider_id))
                        && debug
                            .pairs
                            .iter()
                            .all(|p| colliders.contains(&p[0]) && colliders.contains(&p[1]))
                        && debug.joints.iter().all(|j| joints.contains(&j.id)),
                    "debug data refers to unknown geometry/topology",
                )?;
                self.debug = Some(debug.clone());
            }
            Message::Ack(ack) => {
                ensure(
                    self.frame.is_some()
                        && Some(ack.generation) == self.generation()
                        && tick == self.tick,
                    "acknowledgement generation/tick does not match current frame",
                )?;
            }
            Message::Telemetry(t) => {
                ensure(
                    self.frame.is_some()
                        && Some(t.generation) == self.generation()
                        && tick == self.tick,
                    "telemetry generation/tick does not match current frame",
                )?;
                ensure(
                    !t.sampled || tick > 0,
                    "tick zero has no completed physics-step sample",
                )?;
                self.telemetry = Some(*t);
            }
            Message::Error(_) => {
                // An ERROR may terminate a failed handshake or an invalid control.
                if self.scene.is_some() {
                    ensure(tick == self.tick, "error tick does not match current frame")?;
                }
            }
            Message::Hello(_) | Message::Control(_) => {
                return Err(Error::Invalid(
                    "client received a message in the wrong direction",
                ));
            }
        }
        self.sequence = packet.header.sequence;
        Ok(())
    }
}

#[cfg(test)]
mod exhaustion_tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn sequence_counters_never_wrap_and_writers_emit_no_bytes_after_exhaustion() {
        let mut writer = PacketWriter::new(Vec::<u8>::new());
        writer.last = u32::MAX;
        assert!(
            writer
                .write_packet(0, &Message::Hello(Hello::new(1)))
                .is_err()
        );
        assert!(writer.into_inner().is_empty());
        let bytes = Packet::new(1, 0, Message::Hello(Hello::new(1)))
            .unwrap()
            .encode()
            .unwrap();
        let mut reader = PacketReader::new(Cursor::new(bytes));
        reader.last = u32::MAX;
        assert!(reader.read_packet().is_err());
        assert!(reader.read_packet().is_err());
    }
}
