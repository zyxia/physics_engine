use physics_protocol::{ALL_DEBUG, BroadKind, SceneConfig, SceneKind, SolverKind};
use std::path::PathBuf;

pub const HELP: &str = "physics-viewer [--headless] [--server PATH] [--scene stack|chain]
  [--broad nxn|sap] [--solver pgs|free] [--count N] [--iterations N]
  [--steps N] [--dump PATH] [--capture PATH] [--capture-after-ticks N]
  [--exit-after-capture] [--no-debug] [--no-telemetry] [--window-width N] [--window-height N]

Without --headless, opens a native 3D window. Headless/help never initialize a window.
The viewer starts a separate sibling physics-server over temporary stdin/stdout pipes.
Headless defaults to 600 steps; native starts paused. The simulation remains in Rust f64
inside the server; this process receives display-only f32 poses through protocol v1.

Native controls: Space play/pause, N single step, R reset, F fit camera.
1 stack, 2 chain; B broad phase; S solver; [ / ] body count; - / = iterations.
C contact normals; J joints; A AABBs; P candidate pairs; Esc quit.
Drag to orbit, right-drag or Shift-drag to pan, wheel to zoom.
Capture flags open a visible window: run those only when a window is wanted.
Automatic capture has a 60 second total deadline and exits nonzero on failure.
Window size is in logical points: width 640..=4096, height 480..=2160,
default 1280 x 840. These options are accepted but unused in headless mode.";

#[derive(Clone, Debug)]
pub struct Options {
    pub headless: bool,
    pub server: PathBuf,
    pub config: SceneConfig,
    pub steps: u32,
    pub debug_mask: u32,
    pub telemetry: bool,
    pub dump: Option<PathBuf>,
    pub capture: Option<PathBuf>,
    pub capture_after_ticks: u64,
    pub exit_after_capture: bool,
    pub window_width: u32,
    pub window_height: u32,
}

impl Options {
    pub fn parse(args: &[String]) -> Result<Self, String> {
        let exe = std::env::current_exe().map_err(|error| error.to_string())?;
        let mut result = Self {
            headless: false,
            server: exe.with_file_name(if cfg!(windows) {
                "physics-server.exe"
            } else {
                "physics-server"
            }),
            config: SceneConfig::default(),
            steps: 600,
            debug_mask: ALL_DEBUG,
            telemetry: true,
            dump: None,
            capture: None,
            capture_after_ticks: 600,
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
                "--headless" => result.headless = true,
                "--no-debug" => result.debug_mask = 0,
                "--no-telemetry" => result.telemetry = false,
                "--exit-after-capture" => result.exit_after_capture = true,
                "--server" => result.server = value(&mut args)?.into(),
                "--dump" => result.dump = Some(value(&mut args)?.into()),
                "--capture" => result.capture = Some(value(&mut args)?.into()),
                "--scene" => {
                    result.config.scene = match value(&mut args)?.as_str() {
                        "stack" => SceneKind::Stack,
                        "chain" => SceneKind::Chain,
                        _ => return Err("scene must be stack or chain".into()),
                    }
                }
                "--broad" => {
                    result.config.broad = match value(&mut args)?.as_str() {
                        "nxn" => BroadKind::Nxn,
                        "sap" => BroadKind::Sap,
                        _ => return Err("broad phase must be nxn or sap".into()),
                    }
                }
                "--solver" => {
                    result.config.solver = match value(&mut args)?.as_str() {
                        "pgs" => SolverKind::Pgs,
                        "free" => SolverKind::Free,
                        _ => return Err("solver must be pgs or free".into()),
                    }
                }
                "--count" => {
                    result.config.count = value(&mut args)?
                        .parse()
                        .map_err(|_| "count must be a nonnegative integer")?
                }
                "--iterations" => {
                    result.config.iterations = value(&mut args)?
                        .parse()
                        .map_err(|_| "iterations must be a nonnegative integer")?
                }
                "--steps" => {
                    result.steps = value(&mut args)?
                        .parse()
                        .map_err(|_| "steps must be a nonnegative integer")?
                }
                "--capture-after-ticks" => {
                    result.capture_after_ticks = value(&mut args)?
                        .parse()
                        .map_err(|_| "capture tick must be a nonnegative integer")?
                }
                "--window-width" => {
                    result.window_width = value(&mut args)?
                        .parse()
                        .map_err(|_| "window width must be an integer in 640..=4096")?
                }
                "--window-height" => {
                    result.window_height = value(&mut args)?
                        .parse()
                        .map_err(|_| "window height must be an integer in 480..=2160")?
                }
                _ => return Err(format!("unknown option: {flag}")),
            }
        }
        result
            .config
            .validate()
            .map_err(|error| error.to_string())?;
        if !(640..=4096).contains(&result.window_width) {
            return Err("window width must be an integer in 640..=4096 logical points".into());
        }
        if !(480..=2160).contains(&result.window_height) {
            return Err("window height must be an integer in 480..=2160 logical points".into());
        }
        if result.headless && result.capture.is_some() {
            return Err(
                "--capture needs the native window; use --dump for headless binary output".into(),
            );
        }
        if result.exit_after_capture && result.capture.is_none() {
            return Err("--exit-after-capture requires --capture".into());
        }
        if result.steps > 10_000_000 || result.capture_after_ticks > 10_000_000 {
            return Err("requested run exceeds the 10,000,000 tick command limit".into());
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn parse(args: &[&str]) -> Result<Options, String> {
        Options::parse(
            &args
                .iter()
                .map(|value| value.to_string())
                .collect::<Vec<_>>(),
        )
    }
    #[test]
    fn headless_is_selected_before_any_window_initialization() {
        let options = parse(&[
            "--headless",
            "--scene",
            "chain",
            "--count",
            "20",
            "--solver",
            "free",
            "--iterations",
            "0",
        ])
        .unwrap();
        assert!(options.headless);
        assert_eq!(options.config.count, 20);
        assert_eq!(options.config.solver, SolverKind::Free);
        assert!(parse(&["--headless", "--capture", "capture.png"]).is_err());
        assert!(parse(&["--count", "4097"]).is_err());
        assert!(parse(&["--unknown"]).is_err());
    }

    #[test]
    fn explicit_window_sizes_make_native_layout_checks_reproducible() {
        let defaults = parse(&[]).unwrap();
        assert_eq!((defaults.window_width, defaults.window_height), (1280, 840));
        let smaller = parse(&["--window-width", "1000", "--window-height", "700"]).unwrap();
        assert_eq!((smaller.window_width, smaller.window_height), (1000, 700));
        let headless = parse(&[
            "--headless",
            "--window-width",
            "1600",
            "--window-height",
            "1000",
        ])
        .unwrap();
        assert!(headless.headless);
        assert_eq!(
            (headless.window_width, headless.window_height),
            (1600, 1000)
        );
    }

    #[test]
    fn window_dimensions_reject_unsupported_or_incomplete_sizes() {
        for args in [
            vec!["--window-width", "639"],
            vec!["--window-width", "4097"],
            vec!["--window-height", "479"],
            vec!["--window-height", "2161"],
            vec!["--window-width", "0"],
            vec!["--window-height", "-1"],
            vec!["--window-width", "1000.5"],
            vec!["--window-height", "NaN"],
            vec!["--window-width"],
            vec!["--window-height"],
        ] {
            assert!(parse(&args).is_err(), "{args:?}");
        }
        assert!(parse(&["--window-width", "640", "--window-height", "480"]).is_ok());
        assert!(parse(&["--window-width", "4096", "--window-height", "2160"]).is_ok());
    }
}
