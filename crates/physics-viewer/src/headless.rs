use crate::{
    client::{PipeClient, Snapshot},
    options::Options,
};
use physics_protocol::{Command, FramedTransport, Message, Transport};
use std::{fmt::Write, fs::File, io};

/// Exercise exactly the native consumer's process and binary protocol path,
/// without calling any window or GPU API.
pub fn run(options: &Options) -> Result<(), String> {
    let mut client = PipeClient::spawn(&options.server)?;
    client.transact(Command::Reset(options.config))?;
    client.transact(Command::SetDebug {
        mask: options.debug_mask,
    })?;
    if options.telemetry {
        client.transact(Command::SetTelemetry { enabled: true })?;
    }
    let mut remaining = options.steps;
    while remaining > 0 {
        let steps = remaining.min(240);
        client.transact(Command::Step { steps })?;
        remaining -= steps;
    }
    let final_state = client.snapshot();
    if let Some(path) = &options.dump {
        let file = File::create(path)
            .map_err(|error| format!("cannot create {}: {error}", path.display()))?;
        let mut capture = FramedTransport::new(io::empty(), file);
        capture
            .send(0, &Message::SceneDef(final_state.scene.clone()))
            .map_err(|error| error.to_string())?;
        capture
            .send(
                final_state.tick,
                &Message::FrameState(final_state.frame.clone()),
            )
            .map_err(|error| error.to_string())?;
        if let Some(debug) = &final_state.debug {
            capture
                .send(final_state.tick, &Message::DebugData(debug.clone()))
                .map_err(|error| error.to_string())?;
        }
        if let Some(sample) = &final_state.telemetry {
            capture
                .send(final_state.tick, &Message::Telemetry(*sample))
                .map_err(|error| error.to_string())?;
        }
    }
    println!("{}", summary_json(final_state));
    client.shutdown()?;
    Ok(())
}

pub fn summary_json(snapshot: &Snapshot) -> String {
    let mut output = String::new();
    write!(output, "{{\"viewer_pid\":{},\"server_pid\":{},\"generation\":{},\"tick\":{},\"dt\":{},\"dynamic_count\":{},\"static_count\":{},\"collider_count\":{},\"joint_count\":{},\"bodies\":[",
        snapshot.viewer_pid,snapshot.server_pid,snapshot.frame.generation,snapshot.tick,snapshot.scene.dt,
        snapshot.frame.bodies.len(),snapshot.scene.bodies.iter().filter(|body|!body.dynamic).count(),
        snapshot.scene.colliders.len(),snapshot.scene.joints.len()).unwrap();
    for (index, body) in snapshot.frame.bodies.iter().enumerate() {
        if index > 0 {
            output.push(',');
        }
        let p = body.pose.position;
        let q = body.pose.rotation;
        write!(
            output,
            "{{\"id\":{},\"position\":[{},{},{}],\"rotation\":[{},{},{},{}]}}",
            body.id, p[0], p[1], p[2], q[0], q[1], q[2], q[3]
        )
        .unwrap();
    }
    if let Some(debug) = &snapshot.debug {
        write!(
            output,
            "],\"debug_mask\":{},\"contacts\":{},\"aabbs\":{},\"pairs\":{}",
            debug.mask,
            debug.contacts.len(),
            debug.aabbs.len(),
            debug.pairs.len()
        )
        .unwrap();
    } else {
        output.push_str("],\"debug_mask\":0,\"contacts\":0,\"aabbs\":0,\"pairs\":0");
    }
    if let Some(sample) = &snapshot.telemetry {
        write!(output, ",\"telemetry\":{{\"sampled\":{},\"tick\":{},\"total_ns\":{},\"broad_ns\":{},\"narrow_ns\":{},\"solver_ns\":{},\"integration_ns\":{}}}", sample.sampled, snapshot.tick, sample.total_ns, sample.broad_ns, sample.narrow_ns, sample.solver_ns, sample.integration_ns).unwrap();
    } else {
        output.push_str(",\"telemetry\":null");
    }
    output.push('}');
    output
}
