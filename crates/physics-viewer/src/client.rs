//! Bounded request/response consumer over one replaceable byte-stream transport.
use physics_protocol::{
    ALL_DEBUG, AckKind, ClientState, Command, Control, DebugData, FrameState, FramedTransport,
    Hello, Message, Packet, SceneConfig, SceneDef, StepTelemetry, Transport,
};
use std::{
    process::{Child, Command as ProcessCommand, Stdio},
    sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

pub const REQUEST_TIMEOUT: Duration = Duration::from_secs(10);

#[derive(Clone, Debug)]
pub struct Snapshot {
    pub scene: SceneDef,
    pub frame: FrameState,
    pub debug: Option<DebugData>,
    pub telemetry: Option<StepTelemetry>,
    pub tick: u64,
    pub viewer_pid: u32,
    pub server_pid: u32,
}

fn snapshot(
    state: &ClientState,
    server_pid: u32,
    telemetry_enabled: bool,
) -> Result<Snapshot, String> {
    Ok(Snapshot {
        scene: state.scene().cloned().ok_or("missing SCENE_DEF")?,
        frame: state.frame().cloned().ok_or("missing FRAME_STATE")?,
        debug: state.debug().cloned(),
        telemetry: if telemetry_enabled {
            state.telemetry().copied()
        } else {
            None
        },
        tick: state.tick(),
        viewer_pid: std::process::id(),
        server_pid,
    })
}

fn ack_kind(command: &Command) -> AckKind {
    match command {
        Command::Reset(_) => AckKind::Reset,
        Command::Step { .. } => AckKind::Step,
        Command::Snapshot => AckKind::Snapshot,
        Command::SetDebug { .. } => AckKind::SetDebug,
        Command::SetTelemetry { .. } => AckKind::SetTelemetry,
        Command::Shutdown => AckKind::Shutdown,
    }
}

/// Validate the response to the exact outstanding operation, not just whether
/// incoming scene/frame messages would be individually valid in a cache.
struct Transaction {
    kind: AckKind,
    sequence: u32,
    generation: u32,
    tick: u64,
    debug_mask: u32,
    reset_config: Option<SceneConfig>,
    telemetry_expected: bool,
    telemetry_disabled: bool,
    stage: u8,
}

impl Transaction {
    fn new(
        command: &Command,
        state: &ClientState,
        telemetry_enabled: bool,
    ) -> Result<Self, String> {
        let mut value = Self {
            kind: ack_kind(command),
            sequence: 0,
            generation: state.generation().ok_or("missing scene generation")?,
            tick: state.tick(),
            debug_mask: state.debug().map_or(0, |debug| debug.mask),
            reset_config: None,
            telemetry_expected: telemetry_enabled
                && matches!(
                    command,
                    Command::Reset(_) | Command::Step { .. } | Command::Snapshot
                ),
            telemetry_disabled: false,
            stage: 0,
        };
        match command {
            Command::Reset(config) => {
                config.validate().map_err(|error| error.to_string())?;
                value.generation = value
                    .generation
                    .checked_add(1)
                    .ok_or("scene generation exhausted")?;
                value.tick = 0;
                value.reset_config = Some(*config);
            }
            Command::Step { steps } => {
                if !(1..=240).contains(steps) {
                    return Err("step batch must be 1..=240".into());
                }
                value.tick = value
                    .tick
                    .checked_add(*steps as u64)
                    .ok_or("simulation tick exhausted")?;
            }
            Command::SetDebug { mask } => {
                if mask & !ALL_DEBUG != 0 {
                    return Err("unknown debug mask".into());
                }
                value.debug_mask = *mask;
            }
            Command::SetTelemetry { enabled } => {
                value.telemetry_expected = true;
                value.telemetry_disabled = !enabled;
            }
            Command::Snapshot | Command::Shutdown => {}
        }
        Ok(value)
    }

    fn accept(&mut self, packet: &Packet) -> Result<bool, String> {
        if packet.header.simulation_tick != self.tick {
            return Err("response tick differs from the requested transaction target".into());
        }
        match &packet.message {
            Message::SceneDef(scene) if self.kind == AckKind::Reset && self.stage == 0 => {
                if scene.generation != self.generation || Some(scene.config) != self.reset_config {
                    return Err(
                        "reset scene differs from the requested generation/configuration".into(),
                    );
                }
                self.stage = 1;
            }
            Message::FrameState(frame) => {
                let expected_stage = if self.kind == AckKind::Reset { 1 } else { 0 };
                if !matches!(
                    self.kind,
                    AckKind::Reset | AckKind::Step | AckKind::Snapshot
                ) || self.stage != expected_stage
                    || frame.generation != self.generation
                {
                    return Err("unexpected, repeated or wrong-generation FRAME_STATE".into());
                }
                self.stage += 1;
            }
            Message::DebugData(debug) => {
                let expected_stage = match self.kind {
                    AckKind::Reset => 2,
                    AckKind::Step | AckKind::Snapshot => 1,
                    AckKind::SetDebug => 0,
                    AckKind::Shutdown | AckKind::SetTelemetry => {
                        return Err("operation must not produce debug data".into());
                    }
                };
                if self.stage != expected_stage
                    || debug.generation != self.generation
                    || debug.mask != self.debug_mask
                {
                    return Err("unexpected debug data, generation or requested mask".into());
                }
                self.stage += 1;
            }
            Message::Telemetry(sample) => {
                let expected_stage = match self.kind {
                    AckKind::Reset => 2 + u8::from(self.debug_mask != 0),
                    AckKind::Step | AckKind::Snapshot => 1 + u8::from(self.debug_mask != 0),
                    AckKind::SetTelemetry => 0,
                    _ => return Err("unexpected telemetry for this operation".into()),
                };
                if !self.telemetry_expected
                    || self.stage != expected_stage
                    || sample.generation != self.generation
                    || (self.telemetry_disabled && sample.sampled)
                {
                    return Err("unexpected telemetry, generation or sample state".into());
                }
                self.stage += 1;
            }
            Message::Ack(ack) => {
                let complete = match self.kind {
                    AckKind::Reset => {
                        self.stage
                            == 2 + u8::from(self.debug_mask != 0)
                                + u8::from(self.telemetry_expected)
                    }
                    AckKind::Step | AckKind::Snapshot => {
                        self.stage
                            == 1 + u8::from(self.debug_mask != 0)
                                + u8::from(self.telemetry_expected)
                    }
                    AckKind::SetDebug | AckKind::SetTelemetry => self.stage == 1,
                    AckKind::Shutdown => self.stage == 0,
                };
                if !complete
                    || ack.request_sequence != self.sequence
                    || ack.kind != self.kind
                    || ack.generation != self.generation
                {
                    return Err("ACK does not complete the exact outstanding transaction".into());
                }
                return Ok(true);
            }
            _ => {
                return Err("unexpected response order/message for outstanding transaction".into());
            }
        }
        Ok(false)
    }
}

fn worker<T: Transport>(
    mut wire: T,
    commands: Receiver<Command>,
    results: SyncSender<Result<Snapshot, String>>,
) {
    let mut run = || -> Result<(), String> {
        let mut state = ClientState::default();
        wire.send(0, &Message::Hello(Hello::new(std::process::id())))
            .map_err(|error| error.to_string())?;
        let mut server_pid = None;
        for expected in 0..3 {
            let packet = wire
                .receive()
                .map_err(|error| error.to_string())?
                .ok_or("server closed during handshake")?;
            if packet.header.simulation_tick != 0 {
                return Err("all initial handshake messages must be at tick zero".into());
            }
            match (&packet.message, expected) {
                (Message::HelloAck(hello), 0) => {
                    if hello.process_id == 0 || hello.process_id == std::process::id() {
                        return Err("server must have a different real process ID".into());
                    }
                    server_pid = Some(hello.process_id);
                }
                (Message::SceneDef(_), 1) | (Message::FrameState(_), 2) => {}
                (Message::Error(error), _) => {
                    return Err(format!("handshake error {}: {}", error.code, error.message));
                }
                _ => return Err("unexpected handshake response order".into()),
            }
            state.apply(&packet).map_err(|error| error.to_string())?;
        }
        let server_pid = server_pid.ok_or("missing HELLO_ACK")?;
        let mut telemetry_enabled = false;
        results
            .try_send(Ok(snapshot(&state, server_pid, telemetry_enabled)?))
            .map_err(|_| "consumer dropped startup state")?;
        while let Ok(command) = commands.recv() {
            let mut transaction = Transaction::new(&command, &state, telemetry_enabled)?;
            let next_telemetry_enabled = match &command {
                Command::SetTelemetry { enabled } => *enabled,
                _ => telemetry_enabled,
            };
            let shutdown = matches!(command, Command::Shutdown);
            let request_sequence = wire
                .send(
                    state.tick(),
                    &Message::Control(Control {
                        generation: state.generation().ok_or("missing scene generation")?,
                        command,
                    }),
                )
                .map_err(|error| error.to_string())?;
            transaction.sequence = request_sequence;
            // At most SCENE_DEF, FRAME_STATE, DEBUG_DATA, TELEMETRY, ACK.
            // The bound also prevents a producer from flooding unrelated messages.
            let mut acknowledged = false;
            for _ in 0..5 {
                let packet = wire
                    .receive()
                    .map_err(|error| error.to_string())?
                    .ok_or("server closed before ACK")?;
                match &packet.message {
                    Message::Error(error) => {
                        if error.request_sequence != request_sequence {
                            return Err("ERROR references the wrong request".into());
                        }
                        return Err(format!("server error {}: {}", error.code, error.message));
                    }
                    _ => {
                        acknowledged = transaction.accept(&packet)?;
                        state.apply(&packet).map_err(|error| error.to_string())?;
                        if acknowledged {
                            break;
                        }
                    }
                }
            }
            if !acknowledged {
                return Err("command response exceeded its bounded message budget".into());
            }
            telemetry_enabled = next_telemetry_enabled;
            results
                .try_send(Ok(snapshot(&state, server_pid, telemetry_enabled)?))
                .map_err(|_| "consumer dropped or failed to consume previous state")?;
            if shutdown {
                break;
            }
        }
        Ok(())
    };
    if let Err(error) = run() {
        // Never wait on a full output queue, including while Drop is shutting down.
        let _ = results.try_send(Err(error));
    }
}

/// One child and one request in flight, with capacity-one command/result channels.
/// No frames are silently dropped: v1 applies producer backpressure via requests.
pub struct PipeClient {
    child: Child,
    commands: Option<SyncSender<Command>>,
    results: Receiver<Result<Snapshot, String>>,
    worker: Option<JoinHandle<()>>,
    pending_since: Option<Instant>,
    snapshot: Option<Snapshot>,
    stopped: bool,
    timeout: Duration,
}

impl PipeClient {
    pub fn spawn(server: &std::path::Path) -> Result<Self, String> {
        Self::spawn_with_timeout(server, REQUEST_TIMEOUT)
    }

    fn spawn_with_timeout(server: &std::path::Path, timeout: Duration) -> Result<Self, String> {
        let mut child = ProcessCommand::new(server)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .map_err(|error| {
                format!(
                    "cannot start {}: {error}; build physics-server first or pass --server PATH",
                    server.display()
                )
            })?;
        let input = child.stdout.take().ok_or("server stdout is not piped")?;
        let output = child.stdin.take().ok_or("server stdin is not piped")?;
        let (command_tx, command_rx) = mpsc::sync_channel(1);
        let (result_tx, result_rx) = mpsc::sync_channel(1);
        let wire = FramedTransport::new(input, output);
        let worker = thread::Builder::new()
            .name("physics-pipe-reader".into())
            .spawn(move || worker(wire, command_rx, result_tx))
            .map_err(|error| {
                let _ = child.kill();
                let _ = child.wait();
                error.to_string()
            })?;
        let mut client = Self {
            child,
            commands: Some(command_tx),
            results: result_rx,
            worker: Some(worker),
            pending_since: Some(Instant::now()),
            snapshot: None,
            stopped: false,
            timeout,
        };
        client.wait()?;
        if client.snapshot().server_pid != client.child.id() {
            return Err("HELLO_ACK process ID does not match the spawned server".into());
        }
        Ok(client)
    }

    pub fn snapshot(&self) -> &Snapshot {
        self.snapshot
            .as_ref()
            .expect("startup completed before exposure")
    }
    pub fn is_pending(&self) -> bool {
        self.pending_since.is_some()
    }

    pub fn request(&mut self, command: Command) -> Result<(), String> {
        if self.stopped {
            return Err("server has been shut down".into());
        }
        if self.is_pending() {
            return Err("only one physics request may be in flight".into());
        }
        match self
            .commands
            .as_ref()
            .ok_or("worker stopped")?
            .try_send(command)
        {
            Ok(()) => {
                self.pending_since = Some(Instant::now());
                Ok(())
            }
            Err(TrySendError::Full(_)) => Err("bounded command queue is full".into()),
            Err(TrySendError::Disconnected(_)) => Err("physics worker has disconnected".into()),
        }
    }

    fn accept(&mut self, result: Result<Snapshot, String>) -> Result<(), String> {
        self.pending_since = None;
        match result {
            Ok(snapshot) => {
                self.snapshot = Some(snapshot);
                Ok(())
            }
            Err(error) => {
                self.abort();
                Err(error)
            }
        }
    }

    pub fn poll(&mut self) -> Result<bool, String> {
        match self.results.try_recv() {
            Ok(result) => {
                self.accept(result)?;
                Ok(true)
            }
            Err(TryRecvError::Disconnected) if self.stopped => Ok(false),
            Err(TryRecvError::Disconnected) => {
                self.abort();
                Err("physics worker disconnected".into())
            }
            Err(TryRecvError::Empty) => {
                if self
                    .pending_since
                    .is_some_and(|start| start.elapsed() >= self.timeout)
                {
                    self.abort();
                    return Err("physics request exceeded the 10 second deadline".into());
                }
                Ok(false)
            }
        }
    }

    pub fn wait(&mut self) -> Result<&Snapshot, String> {
        if self.is_pending() {
            let remaining = self
                .timeout
                .saturating_sub(self.pending_since.unwrap().elapsed());
            match self.results.recv_timeout(remaining) {
                Ok(result) => self.accept(result)?,
                Err(error) => {
                    self.abort();
                    return Err(format!("physics response deadline/disconnect: {error}"));
                }
            }
        }
        Ok(self.snapshot())
    }

    pub fn transact(&mut self, command: Command) -> Result<&Snapshot, String> {
        self.request(command)?;
        self.wait()
    }

    pub fn shutdown(&mut self) -> Result<(), String> {
        if self.stopped {
            return Ok(());
        }
        if self.is_pending() {
            self.wait()?;
        }
        self.transact(Command::Shutdown)?;
        self.stopped = true;
        self.commands.take();
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            match self.child.try_wait().map_err(|error| error.to_string())? {
                Some(status) if status.success() => break,
                Some(status) => return Err(format!("physics-server exited with {status}")),
                None if Instant::now() >= deadline => {
                    self.abort();
                    return Err("server did not exit after shutdown ACK".into());
                }
                None => thread::sleep(Duration::from_millis(2)),
            }
        }
        self.reap_worker();
        Ok(())
    }

    fn abort(&mut self) {
        self.stopped = true;
        self.pending_since = None;
        self.commands.take();
        if !matches!(self.child.try_wait(), Ok(Some(_))) {
            let _ = self.child.kill();
            let _ = self.child.wait();
        }
    }

    fn reap_worker(&mut self) {
        if let Some(worker) = self.worker.take() {
            let deadline = Instant::now() + Duration::from_millis(250);
            while !worker.is_finished() && Instant::now() < deadline {
                thread::sleep(Duration::from_millis(2));
            }
            if worker.is_finished() {
                let _ = worker.join();
            }
            // A broken external --server may leave descendants holding pipe FDs.
            // Detach the blocked worker after this bound instead of hanging Drop.
        }
    }
}

impl Drop for PipeClient {
    fn drop(&mut self) {
        // Kill/wait closes pipe endpoints, releasing a worker blocked in read/write.
        self.abort();
        self.reap_worker();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use physics_protocol::{Ack, DEBUG_CONTACTS, DebugData, FrameState, Header};

    fn packet(message: Message, tick: u64) -> Packet {
        Packet {
            header: Header {
                message_type: message.kind(),
                payload_length: message.encode_payload().unwrap().len() as u32,
                sequence: 1,
                simulation_tick: tick,
            },
            message,
        }
    }
    fn transaction(kind: AckKind, tick: u64) -> Transaction {
        Transaction {
            kind,
            sequence: 7,
            generation: 3,
            tick,
            debug_mask: 0,
            reset_config: None,
            telemetry_expected: false,
            telemetry_disabled: false,
            stage: 0,
        }
    }
    fn ack(kind: AckKind, tick: u64) -> Packet {
        packet(
            Message::Ack(Ack {
                request_sequence: 7,
                generation: 3,
                kind,
            }),
            tick,
        )
    }
    fn frame(tick: u64) -> Packet {
        packet(
            Message::FrameState(FrameState {
                generation: 3,
                bodies: Vec::new(),
            }),
            tick,
        )
    }

    #[test]
    fn step_requires_one_frame_at_the_exact_requested_tick_before_ack() {
        let mut tx = transaction(AckKind::Step, 11);
        assert!(tx.accept(&ack(AckKind::Step, 11)).is_err());
        assert!(tx.accept(&frame(10)).is_err());
        assert!(!tx.accept(&frame(11)).unwrap());
        assert!(tx.accept(&frame(11)).is_err());
        let mut wrong = ack(AckKind::Step, 11);
        if let Message::Ack(ack) = &mut wrong.message {
            ack.request_sequence = 8;
        }
        assert!(tx.accept(&wrong).is_err());
        assert!(tx.accept(&ack(AckKind::Snapshot, 11)).is_err());
        assert!(tx.accept(&ack(AckKind::Step, 11)).unwrap());
    }

    #[test]
    fn reset_requires_requested_new_scene_then_frame_at_tick_zero() {
        let config = SceneConfig::default();
        let mut tx = transaction(AckKind::Reset, 0);
        tx.reset_config = Some(config);
        assert!(tx.accept(&frame(0)).is_err());
        let scene = SceneDef {
            generation: 3,
            config,
            dt: 1. / 120.,
            bodies: Vec::new(),
            colliders: Vec::new(),
            joints: Vec::new(),
        };
        assert!(
            !tx.accept(&packet(Message::SceneDef(scene.clone()), 0))
                .unwrap()
        );
        assert!(
            tx.accept(&packet(Message::SceneDef(scene.clone()), 0))
                .is_err()
        );
        assert!(tx.accept(&ack(AckKind::Reset, 0)).is_err());
        assert!(!tx.accept(&frame(0)).unwrap());
        assert!(tx.accept(&ack(AckKind::Reset, 0)).unwrap());
        let mut step = transaction(AckKind::Step, 0);
        assert!(step.accept(&packet(Message::SceneDef(scene), 0)).is_err());
    }

    #[test]
    fn debug_transaction_checks_mask_and_does_not_accept_unrequested_frame() {
        let mut tx = transaction(AckKind::SetDebug, 12);
        tx.debug_mask = DEBUG_CONTACTS;
        let mut data = DebugData {
            generation: 3,
            mask: 0,
            contacts: Vec::new(),
            joints: Vec::new(),
            aabbs: Vec::new(),
            pairs: Vec::new(),
        };
        assert!(
            tx.accept(&packet(Message::DebugData(data.clone()), 12))
                .is_err()
        );
        assert!(tx.accept(&frame(12)).is_err());
        data.mask = DEBUG_CONTACTS;
        assert!(!tx.accept(&packet(Message::DebugData(data), 12)).unwrap());
        assert!(tx.accept(&ack(AckKind::SetDebug, 12)).unwrap());
        let mut shutdown = transaction(AckKind::Shutdown, 12);
        assert!(shutdown.accept(&frame(12)).is_err());
        assert!(shutdown.accept(&ack(AckKind::Shutdown, 12)).unwrap());
    }

    #[test]
    fn enabled_debug_requires_its_matching_response_before_ack() {
        let mut tx = transaction(AckKind::Snapshot, 5);
        tx.debug_mask = DEBUG_CONTACTS;
        tx.accept(&frame(5)).unwrap();
        assert!(tx.accept(&ack(AckKind::Snapshot, 5)).is_err());
        let data = DebugData {
            generation: 3,
            mask: DEBUG_CONTACTS,
            contacts: Vec::new(),
            joints: Vec::new(),
            aabbs: Vec::new(),
            pairs: Vec::new(),
        };
        tx.accept(&packet(Message::DebugData(data), 5)).unwrap();
        assert!(tx.accept(&ack(AckKind::Snapshot, 5)).unwrap());
    }

    fn telemetry(tick: u64, sampled: bool) -> Packet {
        packet(
            Message::Telemetry(StepTelemetry {
                generation: 3,
                sampled,
                total_ns: if sampled { 100 } else { 0 },
                broad_ns: if sampled { 10 } else { 0 },
                narrow_ns: if sampled { 20 } else { 0 },
                solver_ns: if sampled { 30 } else { 0 },
                integration_ns: if sampled { 10 } else { 0 },
            }),
            tick,
        )
    }

    #[test]
    fn opted_in_step_requires_current_tick_telemetry_before_ack() {
        let mut tx = transaction(AckKind::Step, 11);
        tx.telemetry_expected = true;
        assert!(tx.accept(&telemetry(11, true)).is_err());
        assert!(!tx.accept(&frame(11)).unwrap());
        assert!(tx.accept(&ack(AckKind::Step, 11)).is_err());
        assert!(tx.accept(&telemetry(10, true)).is_err());
        assert!(!tx.accept(&telemetry(11, true)).unwrap());
        assert!(tx.accept(&telemetry(11, true)).is_err());
        assert!(tx.accept(&ack(AckKind::Step, 11)).unwrap());
    }

    #[test]
    fn telemetry_must_be_opted_in_and_disable_clears_the_display_sample() {
        let mut old = transaction(AckKind::Snapshot, 5);
        old.accept(&frame(5)).unwrap();
        assert!(old.accept(&telemetry(5, true)).is_err());
        let mut disable = transaction(AckKind::SetTelemetry, 5);
        disable.telemetry_expected = true;
        disable.telemetry_disabled = true;
        assert!(disable.accept(&telemetry(5, true)).is_err());
        assert!(!disable.accept(&telemetry(5, false)).unwrap());
        assert!(disable.accept(&ack(AckKind::SetTelemetry, 5)).unwrap());
    }

    #[test]
    #[cfg(unix)]
    fn timeout_and_drop_remain_bounded_when_descendant_keeps_stdout_open() {
        use std::{fs, os::unix::fs::PermissionsExt, time::SystemTime};
        let directory =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../results/test-fixtures");
        fs::create_dir_all(&directory).unwrap();
        let name = SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = directory.join(format!("unresponsive-server-{name}.py"));
        let marker = directory.join(format!("unresponsive-server-{name}.pid"));
        let script = format!(
            "#!/usr/bin/env python3\nimport os,time\nchild=os.fork()\nif child==0:\n time.sleep(30)\n os._exit(0)\nwith open({:?},'w') as marker:\n marker.write(str(child))\ntime.sleep(30)\n",
            marker.to_string_lossy()
        );
        fs::write(&path, script).unwrap();
        fs::set_permissions(&path, fs::Permissions::from_mode(0o700)).unwrap();
        let start = Instant::now();
        let result = PipeClient::spawn_with_timeout(&path, Duration::from_secs(1));
        let elapsed = start.elapsed();
        let child_pid = fs::read_to_string(&marker).ok();
        if let Some(pid) = &child_pid {
            let _ = ProcessCommand::new("kill")
                .arg("-TERM")
                .arg(pid.trim())
                .status();
        }
        fs::remove_file(&path).unwrap();
        let _ = fs::remove_file(&marker);
        let error = result.err().expect("unresponsive producer was accepted");
        assert!(error.contains("deadline"), "unexpected error path: {error}");
        assert!(
            child_pid.is_some(),
            "test producer did not establish its inherited pipe descriptor"
        );
        assert!(
            elapsed < Duration::from_secs(2),
            "timeout/Drop joined an externally held pipe indefinitely"
        );
    }
}
