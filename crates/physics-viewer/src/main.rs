use physics_viewer::{
    headless,
    options::{HELP, Options},
};
use std::process::ExitCode;

mod native;

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    // These branches run before Window::from_config, miniquad or any GPU API.
    if args.len() == 1 && matches!(args[0].as_str(), "--help" | "-h") {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    let result = Options::parse(&args).and_then(|options| {
        if options.headless {
            headless::run(&options)
        } else {
            native::launch(options)
        }
    });
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("physics-viewer: {error}");
            ExitCode::from(1)
        }
    }
}
