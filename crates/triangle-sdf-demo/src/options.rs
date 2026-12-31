use glam::DVec3;
use std::path::PathBuf;
use triangle_sdf_demo::presets::SCENES;

pub const HELP: &str = "triangle-sdf-demo [--headless] [--scene NAME] [--iterations N]
  [--seed 0|1|2|3] [--initial-step LENGTH] [--tolerance EPS]
  [--center X Y Z] [--radius R] [--trace-out PATH]
  [--window-width N] [--window-height N]
  [--capture PATH] [--capture-after-iterations N] [--exit-after-capture]

Scenes: interior, separated, tangent, edge, vertex, center, collinear, point.
Default: interior, vertex-0 seed, 128 real iterations maximum, step length 1.
Headless/help never initialize a window. All math is f64; display uses f32.
Native: N single iteration, Space play/pause, R reset, Tab seed, 1..8 preset.
Arrow keys move center X/Z, W/S center Y, +/- radius, F fit; drag orbit/wheel zoom.
The demo performs geometry queries only, without rigid-body dynamics or IPC.
Capture opens a native window and writes PNG + a plain-text mathematical report.";

#[derive(Clone, Debug)]
pub struct Options {
    pub headless: bool,
    pub scene: String,
    pub iterations: usize,
    pub seed: usize,
    pub initial_step: f64,
    pub tolerance: f64,
    pub center: Option<DVec3>,
    pub radius: Option<f64>,
    pub trace_out: Option<PathBuf>,
    pub capture: Option<PathBuf>,
    pub capture_after_iterations: usize,
    pub exit_after_capture: bool,
    pub window_width: u32,
    pub window_height: u32,
}

impl Options {
    pub fn parse(args: &[String]) -> Result<Self, String> {
        let mut options = Self {
            headless: false,
            scene: "interior".into(),
            iterations: 128,
            seed: 0,
            initial_step: 1.,
            tolerance: 1e-9,
            center: None,
            radius: None,
            trace_out: None,
            capture: None,
            capture_after_iterations: 24,
            exit_after_capture: false,
            window_width: 1280,
            window_height: 840,
        };
        let mut args = args.iter();
        while let Some(flag) = args.next() {
            let value = |args: &mut std::slice::Iter<'_, String>| {
                args.next()
                    .cloned()
                    .ok_or_else(|| format!("{flag} requires a value"))
            };
            match flag.as_str() {
                "--headless" => options.headless = true,
                "--exit-after-capture" => options.exit_after_capture = true,
                "--scene" => options.scene = value(&mut args)?,
                "--iterations" => {
                    options.iterations = value(&mut args)?
                        .parse()
                        .map_err(|_| "invalid iteration count")?
                }
                "--seed" => options.seed = value(&mut args)?.parse().map_err(|_| "invalid seed")?,
                "--initial-step" => {
                    options.initial_step = value(&mut args)?
                        .parse()
                        .map_err(|_| "invalid initial step")?
                }
                "--tolerance" => {
                    options.tolerance =
                        value(&mut args)?.parse().map_err(|_| "invalid tolerance")?
                }
                "--radius" => {
                    options.radius = Some(value(&mut args)?.parse().map_err(|_| "invalid radius")?)
                }
                "--center" => {
                    let mut xyz = [0.; 3];
                    for coordinate in &mut xyz {
                        *coordinate = value(&mut args)?.parse().map_err(|_| "invalid center")?;
                    }
                    options.center = Some(DVec3::from_array(xyz));
                }
                "--trace-out" => options.trace_out = Some(value(&mut args)?.into()),
                "--capture" => options.capture = Some(value(&mut args)?.into()),
                "--capture-after-iterations" => {
                    options.capture_after_iterations = value(&mut args)?
                        .parse()
                        .map_err(|_| "invalid capture iteration")?
                }
                "--window-width" => {
                    options.window_width = value(&mut args)?.parse().map_err(|_| "invalid width")?
                }
                "--window-height" => {
                    options.window_height =
                        value(&mut args)?.parse().map_err(|_| "invalid height")?
                }
                _ => return Err(format!("unknown option: {flag}")),
            }
        }
        if !SCENES.contains(&options.scene.as_str()) {
            return Err("unknown scene; use --help to list presets".into());
        }
        if options.iterations > 10_000
            || options.capture_after_iterations > 10_000
            || options.seed > 3
        {
            return Err("iterations/capture iterations must be <=10000 and seed in 0..=3".into());
        }
        if !options.initial_step.is_finite()
            || options.initial_step <= 0.
            || !options.tolerance.is_finite()
            || options.tolerance <= 0.
            || options.center.is_some_and(|center| !center.is_finite())
            || options
                .radius
                .is_some_and(|radius| !radius.is_finite() || radius < 0.)
        {
            return Err("step/tolerance must be finite and positive; center finite; radius finite and nonnegative".into());
        }
        if !(640..=4096).contains(&options.window_width)
            || !(600..=2160).contains(&options.window_height)
        {
            return Err("window width must be 640..=4096, height 600..=2160".into());
        }
        if options.headless && options.capture.is_some() {
            return Err("--capture opens a native window; use --trace-out for headless".into());
        }
        if options.exit_after_capture && options.capture.is_none() {
            return Err("--exit-after-capture requires --capture".into());
        }
        Ok(options)
    }
}
