mod native;
mod options;

use options::{HELP, Options};
use std::process::ExitCode;
use triangle_sdf_demo::{
    iteration::{PgConfig, ProjectedGradient},
    presets,
    report::report,
};

fn make_iteration(
    options: &Options,
    name: &str,
    seed_index: usize,
) -> Result<ProjectedGradient, String> {
    let (triangle, mut sphere) = presets::preset(name)?;
    if let Some(center) = options.center {
        sphere.center = center;
    }
    if let Some(radius) = options.radius {
        sphere.radius = radius;
    }
    let config = PgConfig {
        initial_step: options.initial_step,
        tolerance: options.tolerance,
        max_iterations: options.iterations,
        ..PgConfig::default()
    };
    ProjectedGradient::new(
        triangle,
        sphere,
        presets::seed(triangle, seed_index)?,
        config,
    )
}

fn run_headless(options: &Options) -> Result<(), String> {
    let mut iteration = make_iteration(options, &options.scene, options.seed)?;
    iteration.run()?;
    let text = report(&iteration);
    if let Some(path) = &options.trace_out {
        std::fs::write(path, &text)
            .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
    }
    print!("{text}");
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() == 1 && matches!(args[0].as_str(), "--help" | "-h") {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    let result = Options::parse(&args).and_then(|options| {
        if options.headless {
            run_headless(&options)
        } else {
            native::launch(options)
        }
    });
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("triangle-sdf-demo: {error}");
            ExitCode::from(1)
        }
    }
}
