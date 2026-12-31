//! Binary stdout is exclusively protocol traffic. Human diagnostics use stderr.
use physics_lab::native_server::run_server;
use physics_protocol::FramedTransport;
use std::{
    io::{self, BufWriter},
    process::ExitCode,
};

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() == 1 && matches!(args[0].as_str(), "--help" | "-h") {
        println!(
            "physics-server [--stdio]\nTemporary v1 transport: binary stdin/stdout pipes, no network listener.\nStart physics-viewer to negotiate, configure and control this separate process."
        );
        return ExitCode::SUCCESS;
    }
    if !args.is_empty() && args != ["--stdio"] {
        eprintln!("usage: physics-server [--stdio]");
        return ExitCode::from(2);
    }
    let input = io::stdin();
    let output = io::stdout();
    let mut transport = FramedTransport::new(input.lock(), BufWriter::new(output.lock()));
    match run_server(&mut transport, std::process::id()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("physics-server: {error}");
            ExitCode::from(1)
        }
    }
}
