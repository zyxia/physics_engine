//! Local-only visualization server. Physics still runs through the library traits.
use physics_lab::viewer::{ViewerConfig, ViewerSession};
use std::{
    collections::BTreeMap,
    fmt::Write as _,
    io::{self, Read, Write},
    net::{TcpListener, TcpStream},
    process::ExitCode,
    time::Duration,
};

const DEFAULT_PORT: u16 = 8765;
const MAX_HEADER_BYTES: usize = 8192;

struct Request {
    method: String,
    target: String,
    headers: BTreeMap<String, String>,
}

struct Response {
    status: u16,
    content_type: &'static str,
    body: Vec<u8>,
}

impl Response {
    fn json(value: String) -> Self {
        Self {
            status: 200,
            content_type: "application/json; charset=utf-8",
            body: value.into_bytes(),
        }
    }

    fn error(status: u16, message: &str) -> Self {
        let mut escaped = String::new();
        for ch in message.chars() {
            match ch {
                '"' => escaped.push_str("\\\""),
                '\\' => escaped.push_str("\\\\"),
                ch if ch < '\u{20}' => write!(escaped, "\\u{:04x}", ch as u32).unwrap(),
                ch => escaped.push(ch),
            }
        }
        let mut response = Self::json(format!("{{\"error\":\"{escaped}\"}}"));
        response.status = status;
        response
    }

    fn asset(body: &[u8], content_type: &'static str) -> Self {
        Self {
            status: 200,
            content_type,
            body: body.to_vec(),
        }
    }
}

fn parse_request(bytes: &[u8]) -> Result<Request, &'static str> {
    let header = std::str::from_utf8(bytes).map_err(|_| "request header must be UTF-8")?;
    let mut lines = header.split("\r\n");
    let mut first = lines
        .next()
        .ok_or("missing request line")?
        .split_whitespace();
    let method = first.next().ok_or("missing method")?;
    let target = first.next().ok_or("missing target")?;
    let version = first.next().ok_or("missing HTTP version")?;
    if first.next().is_some()
        || !matches!(version, "HTTP/1.1" | "HTTP/1.0")
        || !target.starts_with('/')
    {
        return Err("invalid request line");
    }
    let mut headers = BTreeMap::new();
    for line in lines.take_while(|line| !line.is_empty()) {
        let (key, value) = line.split_once(':').ok_or("invalid header")?;
        if headers
            .insert(key.trim().to_ascii_lowercase(), value.trim().to_owned())
            .is_some()
        {
            return Err("duplicate header");
        }
    }
    // All viewer requests use query parameters and an empty body.
    if headers.contains_key("transfer-encoding")
        || headers
            .get("content-length")
            .is_some_and(|value| value != "0")
    {
        return Err("request bodies are not supported");
    }
    Ok(Request {
        method: method.into(),
        target: target.into(),
        headers,
    })
}

fn read_request(stream: &mut TcpStream) -> Result<Request, &'static str> {
    let mut bytes = Vec::new();
    let mut chunk = [0u8; 1024];
    loop {
        let size = stream
            .read(&mut chunk)
            .map_err(|_| "request read timed out")?;
        if size == 0 {
            return Err("incomplete request");
        }
        bytes.extend_from_slice(&chunk[..size]);
        if bytes.len() > MAX_HEADER_BYTES {
            return Err("request header too large");
        }
        if let Some(end) = bytes.windows(4).position(|part| part == b"\r\n\r\n") {
            return parse_request(&bytes[..end + 4]);
        }
    }
}

fn query_params(query: &str) -> Result<BTreeMap<&str, &str>, &'static str> {
    let mut result = BTreeMap::new();
    if query.is_empty() {
        return Ok(result);
    }
    for field in query.split('&') {
        let (key, value) = field
            .split_once('=')
            .ok_or("expected key=value query parameters")?;
        if key.is_empty()
            || value.is_empty()
            || !key
                .bytes()
                .chain(value.bytes())
                .all(|c| c.is_ascii_alphanumeric() || c == b'-' || c == b'_')
        {
            return Err("invalid query parameter");
        }
        if result.insert(key, value).is_some() {
            return Err("duplicate query parameter");
        }
    }
    Ok(result)
}

fn reset_config(params: &BTreeMap<&str, &str>) -> Result<ViewerConfig, String> {
    let mut config = ViewerConfig::default();
    for (&key, &value) in params {
        match key {
            "scene" => config.scene = value.into(),
            "broad" => config.broad = value.into(),
            "solver" => config.solver = value.into(),
            "count" => config.count = value.parse().map_err(|_| "count must be an integer")?,
            "iterations" => {
                config.iterations = value.parse().map_err(|_| "iterations must be an integer")?
            }
            _ => return Err("unknown configuration parameter".into()),
        }
    }
    config.validate()?;
    Ok(config)
}

fn route(request: &Request, session: &mut ViewerSession, port: u16) -> Response {
    let local_host = format!("127.0.0.1:{port}");
    let local_name = format!("localhost:{port}");
    let host = request
        .headers
        .get("host")
        .map(String::as_str)
        .unwrap_or("");
    if host != local_host && host != local_name {
        return Response::error(403, "use the viewer's localhost address");
    }
    if request
        .headers
        .get("origin")
        .is_some_and(|origin| origin != &format!("http://{host}"))
        || request
            .headers
            .get("sec-fetch-site")
            .is_some_and(|site| site == "cross-site")
    {
        return Response::error(403, "cross-origin requests are not supported");
    }
    let (path, query) = request
        .target
        .split_once('?')
        .unwrap_or((&request.target, ""));
    if !matches!(request.method.as_str(), "GET" | "POST") {
        return Response::error(405, "method must be GET or POST");
    }
    let params = match query_params(query) {
        Ok(params) => params,
        Err(error) => return Response::error(400, error),
    };
    match (request.method.as_str(), path) {
        ("GET", "/") if params.is_empty() => Response::asset(
            include_bytes!("../../web/index.html"),
            "text/html; charset=utf-8",
        ),
        ("GET", "/viewer.js") if params.is_empty() => Response::asset(
            include_bytes!("../../web/viewer.js"),
            "text/javascript; charset=utf-8",
        ),
        ("GET", "/viewer.css") if params.is_empty() => Response::asset(
            include_bytes!("../../web/viewer.css"),
            "text/css; charset=utf-8",
        ),
        ("GET", "/favicon.ico") => Response {
            status: 204,
            content_type: "image/x-icon",
            body: Vec::new(),
        },
        ("GET", "/api/state") if params.is_empty() => Response::json(session.snapshot_json()),
        ("POST", "/api/reset") => {
            match reset_config(&params).and_then(|config| session.reset(config)) {
                Ok(()) => Response::json(session.snapshot_json()),
                Err(error) => Response::error(400, &error),
            }
        }
        ("POST", "/api/step") => {
            if params.keys().any(|&key| key != "steps") {
                return Response::error(400, "unknown step parameter");
            }
            let steps = match params.get("steps").unwrap_or(&"1").parse::<usize>() {
                Ok(steps) => steps,
                Err(_) => return Response::error(400, "steps must be an integer"),
            };
            match session.step(steps) {
                Ok(()) => Response::json(session.snapshot_json()),
                Err(error) => Response::error(400, &error),
            }
        }
        ("GET", "/api/reset" | "/api/step") | ("POST", "/api/state") => {
            Response::error(405, "use POST to reset/step and GET to read state")
        }
        (_, "/api/state") => Response::error(400, "state does not accept query parameters"),
        _ => Response::error(404, "not found"),
    }
}

fn send_response(stream: &mut TcpStream, response: Response) -> io::Result<()> {
    let reason = match response.status {
        200 => "OK",
        204 => "No Content",
        400 => "Bad Request",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        _ => "Internal Server Error",
    };
    write!(
        stream,
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n\r\n",
        response.status,
        reason,
        response.content_type,
        response.body.len()
    )?;
    stream.write_all(&response.body)
}

fn serve(port: u16) -> Result<(), String> {
    let listener = TcpListener::bind(("127.0.0.1", port))
        .map_err(|error| format!("cannot open localhost port {port}: {error}"))?;
    let port = listener
        .local_addr()
        .map_err(|error| error.to_string())?
        .port();
    let mut session = ViewerSession::new(ViewerConfig::default())?;
    println!("Physics Lab 3D viewer: http://127.0.0.1:{port}");
    println!("Local session; fixed Rust simulation timestep 1/120 s. Stop with Ctrl+C.");
    for connection in listener.incoming() {
        let mut stream = match connection {
            Ok(stream) => stream,
            Err(error) => {
                eprintln!("connection: {error}");
                continue;
            }
        };
        let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
        let _ = stream.set_write_timeout(Some(Duration::from_secs(5)));
        let response = match read_request(&mut stream) {
            Ok(request) => route(&request, &mut session, port),
            Err(error) => Response::error(400, error),
        };
        // A closed browser tab may disconnect while the last request completes.
        if let Err(error) = send_response(&mut stream, response) {
            eprintln!("response: {error}");
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() == 1 && matches!(args[0].as_str(), "--help" | "-h") {
        println!(
            "viewer [--port PORT]\nDefault: http://127.0.0.1:{DEFAULT_PORT}\nUse --port 0 to select an available port."
        );
        return ExitCode::SUCCESS;
    }
    let port = match args.as_slice() {
        [] => DEFAULT_PORT,
        [flag, value] if flag == "--port" => match value.parse::<u16>() {
            Ok(port) => port,
            Err(_) => {
                eprintln!("port must be an integer in 0..=65535");
                return ExitCode::from(2);
            }
        },
        _ => {
            eprintln!("usage: viewer [--port PORT]");
            return ExitCode::from(2);
        }
    };
    match serve(port) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(1)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(method: &str, target: &str) -> Request {
        parse_request(
            format!("{method} {target} HTTP/1.1\r\nHost: 127.0.0.1:8765\r\n\r\n").as_bytes(),
        )
        .unwrap()
    }

    #[test]
    fn state_read_is_nonmutating_and_step_requires_post() {
        let mut session = ViewerSession::new(ViewerConfig::default()).unwrap();
        let state = route(&request("GET", "/api/state"), &mut session, DEFAULT_PORT).body;
        assert_eq!(
            route(
                &request("GET", "/api/step?steps=1"),
                &mut session,
                DEFAULT_PORT
            )
            .status,
            405
        );
        assert_eq!(
            route(&request("GET", "/api/state"), &mut session, DEFAULT_PORT).body,
            state
        );
        let result = route(
            &request("POST", "/api/step?steps=1"),
            &mut session,
            DEFAULT_PORT,
        );
        assert_eq!(result.status, 200);
        assert!(
            String::from_utf8(result.body)
                .unwrap()
                .contains("\"step\":1")
        );
    }

    #[test]
    fn invalid_reset_and_step_leave_session_unchanged() {
        let mut session = ViewerSession::new(ViewerConfig::default()).unwrap();
        let initial = session.snapshot_json();
        for path in [
            "/api/reset?count=999",
            "/api/reset?scene=nope",
            "/api/reset?unknown=1",
            "/api/reset?count=2&count=3",
            "/api/step?steps=0",
            "/api/step?steps=241",
            "/api/step?extra=1",
        ] {
            assert_eq!(
                route(&request("POST", path), &mut session, DEFAULT_PORT).status,
                400,
                "{path}"
            );
            assert_eq!(session.snapshot_json(), initial);
        }
    }

    #[test]
    fn reset_selects_the_actual_scene_and_algorithms() {
        let mut session = ViewerSession::new(ViewerConfig::default()).unwrap();
        let result = route(
            &request(
                "POST",
                "/api/reset?scene=chain&count=20&broad=nxn&solver=free&iterations=0",
            ),
            &mut session,
            DEFAULT_PORT,
        );
        assert_eq!(result.status, 200);
        assert_eq!(session.world().bodies().len(), 21);
        assert_eq!(session.world().joints().len(), 20);
    }

    #[test]
    fn only_whitelisted_assets_are_served_and_origins_are_checked() {
        let mut session = ViewerSession::new(ViewerConfig::default()).unwrap();
        for path in ["/", "/viewer.js", "/viewer.css"] {
            let result = route(&request("GET", path), &mut session, DEFAULT_PORT);
            assert_eq!(result.status, 200);
            assert!(!result.body.is_empty());
        }
        assert_eq!(
            route(
                &request("GET", "/../Cargo.toml"),
                &mut session,
                DEFAULT_PORT
            )
            .status,
            404
        );
        let mut req = request("POST", "/api/step");
        req.headers
            .insert("origin".into(), "https://example.invalid".into());
        assert_eq!(route(&req, &mut session, DEFAULT_PORT).status, 403);
        req.headers.remove("origin");
        req.headers
            .insert("host".into(), "example.invalid:8765".into());
        assert_eq!(route(&req, &mut session, DEFAULT_PORT).status, 403);
    }

    #[test]
    fn malformed_requests_and_bodies_are_rejected() {
        for raw in [
            "bad\r\n\r\n",
            "POST /api/step HTTP/1.1\r\nContent-Length: 1\r\n\r\n",
            "POST /api/step HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n",
            "GET / HTTP/1.1\r\nHost: a\r\nHost: b\r\n\r\n",
        ] {
            assert!(parse_request(raw.as_bytes()).is_err());
        }
    }
}
