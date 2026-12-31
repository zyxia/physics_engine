use physics_lab::{
    Vec3,
    broad_phase::{BroadPhase, BruteForce, SweepAndPrune},
    collision::CollisionPipeline,
    scenes,
    solver::{FreeFlight, Pgs, Solver},
    world::World,
};
use std::{process::ExitCode, time::Instant};

const DT: f64 = 1. / 120.;
const HELP: &str = "physics-lab [stack|chain] [sap|nxn] [pgs|free] [steps] [count] [iterations]
Defaults: stack sap pgs 600 5 20
Fixed timestep: 1/120 s; gravity: (0, -9.81, 0); count: dynamic boxes/links.
Steps and PGS iterations must be positive. FreeFlight ignores iterations.
Summary CSV goes to stdout; final body states go to stderr.
Example: cargo run --offline --release -- chain sap pgs 1200 20 20";

struct Options {
    scene: String,
    broad: String,
    solver: String,
    steps: usize,
    count: usize,
    iterations: usize,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        if args.len() > 6 {
            return Err("expected at most six positional arguments".into());
        }
        let get = |i: usize, default: &str| {
            args.get(i)
                .map(String::as_str)
                .unwrap_or(default)
                .to_owned()
        };
        let number = |i, default, name| -> Result<usize, String> {
            get(i, default)
                .parse()
                .map_err(|_| format!("{name} must be a nonnegative integer"))
        };
        let options = Self {
            scene: get(0, "stack"),
            broad: get(1, "sap"),
            solver: get(2, "pgs"),
            steps: number(3, "600", "steps")?,
            count: number(4, "5", "count")?,
            iterations: number(5, "20", "iterations")?,
        };
        if !matches!(options.scene.as_str(), "stack" | "chain") {
            return Err("scene must be stack or chain".into());
        }
        if !matches!(options.broad.as_str(), "sap" | "nxn") {
            return Err("broad phase must be sap or nxn".into());
        }
        if !matches!(options.solver.as_str(), "pgs" | "free") {
            return Err("solver must be pgs or free".into());
        }
        if options.steps == 0 || (options.solver == "pgs" && options.iterations == 0) {
            return Err("steps and PGS iterations must be positive".into());
        }
        Ok(options)
    }
}

fn max_joint_error(world: &World) -> f64 {
    world.joints().iter().fold(0., |error, joint| {
        let a = world.body(joint.a).pose.transform_point(joint.local_a);
        let b = world.body(joint.b).pose.transform_point(joint.local_b);
        error.max(((b - a).length() - joint.length).abs())
    })
}

fn run(options: Options) -> Result<(), String> {
    let mut world = match options.scene.as_str() {
        "stack" => scenes::stack(options.count),
        "chain" => scenes::chain(options.count),
        _ => unreachable!(),
    };
    let broad: Box<dyn BroadPhase> = match options.broad.as_str() {
        "sap" => Box::new(SweepAndPrune::default()),
        "nxn" => Box::new(BruteForce),
        _ => unreachable!(),
    };
    let mut collision = CollisionPipeline::new(broad, 0.02);
    let mut solver: Box<dyn Solver> = match options.solver.as_str() {
        "pgs" => Box::new(Pgs {
            iterations: options.iterations,
            ..Pgs::default()
        }),
        "free" => Box::new(FreeFlight),
        _ => unreachable!(),
    };
    let mut broad_ns = 0u128;
    let mut narrow_ns = 0u128;
    let mut max_detected_penetration = 0f64;
    let mut max_post_step_joint_error = 0f64;
    let mut candidates = 0usize;
    let mut contacts = 0usize;
    let mut unsupported = 0usize;
    let start = Instant::now();
    for step in 0..options.steps {
        solver.step(&mut world, &mut collision, DT, Vec3::new(0., -9.81, 0.));
        world
            .validate()
            .map_err(|error| format!("step {}: {error}", step + 1))?;
        broad_ns += collision.stats.broad_ns;
        narrow_ns += collision.stats.narrow_ns;
        candidates += collision.stats.candidates;
        contacts += collision.stats.contacts;
        unsupported += collision.stats.unsupported;
        for contact in &collision.contacts {
            max_detected_penetration = max_detected_penetration.max(-contact.separation);
        }
        max_post_step_joint_error = max_post_step_joint_error.max(max_joint_error(&world));
    }
    let total_ms = start.elapsed().as_secs_f64() * 1000.;
    // A final, untimed query samples the actual final pose, after the last drift.
    collision.detect(&world);
    let final_penetration = collision
        .contacts
        .iter()
        .fold(0f64, |p, c| p.max(-c.separation));
    println!(
        "scene,broad,solver,steps,bodies,colliders,joints,iterations,dt,total_ms,broad_ms,narrow_ms,candidate_samples,contact_samples,max_detected_penetration,final_penetration,max_post_step_joint_error,final_joint_error,unsupported_samples,final_unsupported"
    );
    println!(
        "{},{},{},{},{},{},{},{},{:.9},{:.3},{:.3},{:.3},{},{},{:.6},{:.6},{:.6},{:.6},{},{}",
        options.scene,
        collision.broad_name(),
        solver.name(),
        options.steps,
        world.bodies().len(),
        world.colliders().len(),
        world.joints().len(),
        if options.solver == "pgs" {
            options.iterations
        } else {
            0
        },
        DT,
        total_ms,
        broad_ns as f64 / 1e6,
        narrow_ns as f64 / 1e6,
        candidates,
        contacts,
        max_detected_penetration,
        final_penetration,
        max_post_step_joint_error,
        max_joint_error(&world),
        unsupported,
        collision.stats.unsupported,
    );
    for (i, body) in world.bodies().iter().enumerate() {
        eprintln!(
            "body {i}: position={:?} rotation={:?} velocity={:?} angular_velocity={:?}",
            body.pose.translation, body.pose.rotation, body.linear_velocity, body.angular_velocity,
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() == 1 && matches!(args[0].as_str(), "--help" | "-h") {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    match Options::parse(&args).and_then(run) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}\n\n{HELP}");
            ExitCode::from(2)
        }
    }
}
