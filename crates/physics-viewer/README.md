# Native display consumer

This package depends on `physics-protocol` and `macroquad`, never on the physics engine or Parry. It draws received poses; it does not integrate bodies or solve constraints. The WebGL baseline is not used.

Retina viewport/scissor now use physical framebuffer pixels while UI and mouse hit testing stay logical. `--window-width` / `--window-height` make two-size checks reproducible. The UI shows locally sampled Render FPS and the latest real fixed physics step's total/broad/narrow/solver times; paused physics retains its last sample. Telemetry uses the opt-in binary type-9 extension; `--no-telemetry` preserves communication with a legacy producer. Binary snapshot files may also contain a TELEMETRY packet after DEBUG_DATA.

Build the two real processes from the workspace root:

```sh
cargo build --offline -p physics-lab --bin physics-server -p physics-viewer --bin physics-viewer
cargo run --offline -p physics-viewer -- --headless --scene chain --count 20 --iterations 40 --steps 600 --dump results/chain.phys
```

The viewer spawns the sibling `physics-server` binary. Use `--server PATH` to select a different server location. Headless output is a JSON summary containing the two actual PIDs, scene generation, tick, and received f32 poses. `--dump PATH` records SCENE_DEF, FRAME_STATE and optional DEBUG_DATA packets; this is a bounded binary snapshot file, not a fresh live connection handshake or a complete replay history.

`--headless` and `--help` are handled before any window initialization. The first version uses child stdin/stdout pipes as an adapter; the request/response driver is generic over `Transport`. Commands and results each have capacity one, only one transaction may be outstanding, and ACK ends the transaction. Producer backpressure prevents a frame queue from growing. There is no streaming latest-frame/drop policy yet.

Responses must satisfy the exact requested tick, generation, configuration and message order. Each request has a ten-second deadline. Failure kills and reaps the direct child. Worker cleanup waits up to 250 ms, then detaches if a broken external producer leaves descendants holding inherited pipe descriptors. This does not terminate arbitrary producer descendants; the bundled server does not create any.

When a visible native window is wanted:

```sh
cargo run --offline -p physics-viewer -- --scene chain --count 20 --iterations 40
```

Space plays/pauses; N steps once; R resets; F fits the camera. 1/2 select stack/chain, B switches broad phase, S switches solver. Brackets change body count and minus/equals change iterations; these configuration changes reset the scene. C/J/A/P toggle contacts, joints, AABBs and pairs. Drag orbits, wheel zooms, right-drag or Shift-drag pans. The renderer composes body poses with collider local transforms and uses stable IDs from the current scene generation.

For a later, explicitly visible framebuffer check:

```sh
cargo run --offline -p physics-viewer -- --scene chain --count 20 --iterations 40 --capture results/native-chain.png --capture-after-ticks 600 --exit-after-capture
```

That command **opens a native window**. It captures the application's framebuffer plus a neighboring JSON state summary. Automatic capture has a sixty-second progress deadline, and failure/cancellation is reported as a nonzero result. Native rendering, input and framebuffer capture were deliberately not run while the user was resting; only compilation, headless two-process execution and pure capture-exit logic were tested. Do not treat the capture command as a verified GPU screenshot until it is actually run.
