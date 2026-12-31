//! Native drawing only: poses are received from the physics-server child.
use macroquad::prelude::*;
use physics_protocol::{
    BroadKind, Command, DEBUG_AABBS, DEBUG_CONTACTS, DEBUG_JOINTS, DEBUG_PAIRS, Geometry, Pose,
    SceneKind, SolverKind,
};
use physics_viewer::{
    client::{PipeClient, Snapshot},
    headless::summary_json,
    layout::ViewerLayout,
    options::Options,
    performance::RenderFpsCounter,
};
use std::{
    cell::RefCell,
    collections::BTreeMap,
    path::Path,
    rc::Rc,
    time::{Duration, Instant},
};

const BG: Color = Color::new(0.047, 0.067, 0.10, 1.);
const PANEL: Color = Color::new(0.075, 0.10, 0.145, 1.);
const EDGE: Color = Color::new(0.15, 0.20, 0.26, 1.);
const INK: Color = Color::new(0.88, 0.92, 0.95, 1.);
const MUTED: Color = Color::new(0.48, 0.57, 0.65, 1.);
const ACCENT: Color = Color::new(0.41, 0.83, 0.72, 1.);
const JOINT: Color = Color::new(0.53, 0.65, 0.99, 1.);
const CONTACT: Color = Color::new(1., 0.64, 0.39, 1.);
const PAIR: Color = Color::new(0.84, 0.65, 0.34, 1.);

pub fn launch(options: Options) -> Result<(), String> {
    let mut client = PipeClient::spawn(&options.server)?;
    client.transact(Command::Reset(options.config))?;
    client.transact(Command::SetDebug {
        mask: options.debug_mask,
    })?;
    if options.telemetry {
        client.transact(Command::SetTelemetry { enabled: true })?;
    }
    let config = Conf {
        window_title: "Physics Lab - Native Protocol v1".into(),
        window_width: options.window_width as i32,
        window_height: options.window_height as i32,
        window_resizable: true,
        high_dpi: true,
        sample_count: 4,
        ..Default::default()
    };
    let automatic_capture = options.exit_after_capture;
    let outcome = Rc::new(RefCell::new(None));
    let completed = outcome.clone();
    // This is the only window-creation call. main handles help/headless first.
    macroquad::Window::from_config(config, async move {
        *completed.borrow_mut() = Some(run(options, client).await);
    });
    let result = outcome.borrow_mut().take();
    match result {
        Some(result) => result,
        None if automatic_capture => Err("window closed before automatic capture completed".into()),
        None => Ok(()),
    }
}

const CAPTURE_TIMEOUT: Duration = Duration::from_secs(60);

fn automatic_capture_status(
    automatic: bool,
    captured: bool,
    elapsed: Duration,
    error: Option<&str>,
) -> Option<Result<(), String>> {
    if !automatic {
        return None;
    }
    if let Some(error) = error {
        return Some(Err(error.into()));
    }
    if captured {
        return Some(Ok(()));
    }
    if elapsed >= CAPTURE_TIMEOUT {
        return Some(Err(
            "automatic native capture exceeded its 60 second deadline".into(),
        ));
    }
    None
}

#[derive(Clone)]
struct Orbit {
    target: Vec3,
    yaw: f32,
    pitch: f32,
    distance: f32,
    previous_mouse: Vec2,
    drag_started_in_stage: bool,
}

impl Orbit {
    fn new(snapshot: &Snapshot) -> Self {
        let mut value = Self {
            target: vec3(0., 2.5, 0.),
            yaw: 0.65,
            pitch: 0.3,
            distance: 15.,
            previous_mouse: Vec2::ZERO,
            drag_started_in_stage: false,
        };
        value.fit(snapshot);
        value
    }
    fn fit(&mut self, snapshot: &Snapshot) {
        let positions: Vec<_> = snapshot
            .frame
            .bodies
            .iter()
            .map(|body| v(body.pose.position))
            .collect();
        if positions.is_empty() {
            self.target = Vec3::ZERO;
            self.distance = 12.;
            return;
        }
        let low = positions
            .iter()
            .fold(Vec3::splat(f32::INFINITY), |a, &b| a.min(b));
        let high = positions
            .iter()
            .fold(Vec3::splat(f32::NEG_INFINITY), |a, &b| a.max(b));
        self.target = (low + high) * 0.5;
        self.yaw = 0.65;
        self.pitch = 0.28;
        self.distance = (high - low).length().max(4.) * 1.8 + 2.;
        if snapshot.scene.config.scene == SceneKind::Chain && snapshot.tick == 0 {
            self.target.y -= (snapshot.scene.config.count as f32 * 0.13).min(4.);
        }
    }
    fn input(&mut self, layout: &ViewerLayout) {
        let current = Vec2::from(mouse_position());
        let inside = layout.contains_stage_point(current.x, current.y);
        let pressed = is_mouse_button_pressed(MouseButton::Left)
            || is_mouse_button_pressed(MouseButton::Right);
        let delta = if pressed {
            Vec2::ZERO
        } else {
            current - self.previous_mouse
        };
        self.previous_mouse = current;
        let left = is_mouse_button_down(MouseButton::Left);
        let right = is_mouse_button_down(MouseButton::Right);
        if pressed {
            self.drag_started_in_stage = inside;
        }
        if !left && !right {
            self.drag_started_in_stage = false;
        }
        if !inside {
            return;
        }
        if self.drag_started_in_stage
            && (right
                || (left && (is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift))))
        {
            let right = vec3(self.yaw.cos(), 0., -self.yaw.sin());
            self.target -= right * delta.x * self.distance * 0.0012;
            self.target.y += delta.y * self.distance * 0.0012;
        } else if self.drag_started_in_stage && left {
            self.yaw -= delta.x * 0.006;
            self.pitch = (self.pitch + delta.y * 0.006).clamp(-1.2, 1.45);
        }
        self.distance = (self.distance * (-mouse_wheel().1 * 0.09).exp()).clamp(1., 2000.);
    }
    fn camera(&self, layout: &ViewerLayout) -> Camera3D {
        let eye = self.target
            + vec3(
                self.pitch.cos() * self.yaw.sin(),
                self.pitch.sin(),
                self.pitch.cos() * self.yaw.cos(),
            ) * self.distance;
        Camera3D {
            position: eye,
            target: self.target,
            up: Vec3::Y,
            aspect: Some(layout.aspect),
            viewport: Some(layout.viewport),
            z_near: 0.03,
            z_far: 20000.,
            ..Default::default()
        }
    }
}

fn v(array: [f32; 3]) -> Vec3 {
    Vec3::from_array(array)
}
fn q(pose: Pose) -> Quat {
    Quat::from_array(pose.rotation)
}
fn point(pose: Pose, local: Vec3) -> Vec3 {
    v(pose.position) + q(pose) * local
}
fn compose(body: Pose, local: Pose) -> Pose {
    Pose {
        position: point(body, v(local.position)).to_array(),
        rotation: (q(body) * q(local)).to_array(),
    }
}

fn body_poses(snapshot: &Snapshot) -> BTreeMap<u32, Pose> {
    let mut poses: BTreeMap<_, _> = snapshot
        .scene
        .bodies
        .iter()
        .map(|body| (body.id, body.pose))
        .collect();
    for body in &snapshot.frame.bodies {
        poses.insert(body.id, body.pose);
    }
    poses
}

fn cube(pose: Pose, half: Vec3, color: Color) {
    let corners = corners().map(|p| point(pose, p * half));
    let faces = [
        ([1, 2, 6, 5], Vec3::X),
        ([0, 4, 7, 3], -Vec3::X),
        ([3, 7, 6, 2], Vec3::Y),
        ([0, 1, 5, 4], -Vec3::Y),
        ([4, 5, 6, 7], Vec3::Z),
        ([0, 3, 2, 1], -Vec3::Z),
    ];
    let light = vec3(-0.5, 0.85, 0.7).normalize();
    let mut vertices = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(36);
    for (face, normal) in faces {
        let brightness = 0.50 + 0.50 * (q(pose) * normal).dot(light).max(0.);
        let shaded = Color::new(
            color.r * brightness,
            color.g * brightness,
            color.b * brightness,
            1.,
        );
        let base = vertices.len() as u16;
        vertices.extend(face.map(|i| Vertex::new2(corners[i], Vec2::ZERO, shaded)));
        indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    draw_mesh(&Mesh {
        vertices,
        indices,
        texture: None,
    });
    edges(
        corners,
        Color::new(color.r * 0.5, color.g * 0.5, color.b * 0.5, 1.),
    );
}

fn corners() -> [Vec3; 8] {
    [
        vec3(-1., -1., -1.),
        vec3(1., -1., -1.),
        vec3(1., 1., -1.),
        vec3(-1., 1., -1.),
        vec3(-1., -1., 1.),
        vec3(1., -1., 1.),
        vec3(1., 1., 1.),
        vec3(-1., 1., 1.),
    ]
}

fn edges(c: [Vec3; 8], color: Color) {
    for (a, b) in [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ] {
        draw_line_3d(c[a], c[b], color);
    }
}

fn scene(snapshot: &Snapshot, mask: u32) {
    let poses = body_poses(snapshot);
    let definitions: BTreeMap<_, _> = snapshot
        .scene
        .bodies
        .iter()
        .map(|body| (body.id, body))
        .collect();
    let extent = if snapshot.scene.config.scene == SceneKind::Chain {
        (snapshot.scene.config.count as f32 * 0.6).max(12.)
    } else {
        12.
    };
    let slices = extent.ceil().min(100.) as i32;
    for i in -slices..=slices {
        let color = if i % 5 == 0 {
            EDGE
        } else {
            Color::new(0.11, 0.16, 0.22, 1.)
        };
        draw_line_3d(
            vec3(-extent, 0.003, i as f32),
            vec3(extent, 0.003, i as f32),
            color,
        );
        draw_line_3d(
            vec3(i as f32, 0.003, -extent),
            vec3(i as f32, 0.003, extent),
            color,
        );
    }
    let mut centers = BTreeMap::new();
    for collider in &snapshot.scene.colliders {
        let Some(&body) = poses.get(&collider.body_id) else {
            continue;
        };
        let pose = compose(body, collider.local_pose);
        let Geometry::Cuboid { half_extents } = collider.geometry;
        let dynamic = definitions
            .get(&collider.body_id)
            .is_some_and(|body| body.dynamic);
        cube(
            pose,
            v(half_extents),
            if dynamic {
                ACCENT
            } else {
                Color::new(0.24, 0.31, 0.39, 1.)
            },
        );
        centers.insert(collider.id, v(pose.position));
    }
    if let Some(debug) = &snapshot.debug {
        if mask & DEBUG_JOINTS != 0 {
            for joint in &debug.joints {
                draw_line_3d(v(joint.a), v(joint.b), JOINT);
                draw_sphere(v(joint.a), 0.025, None, JOINT);
            }
        }
        if mask & DEBUG_AABBS != 0 {
            for aabb in &debug.aabbs {
                let lo = v(aabb.min);
                let hi = v(aabb.max);
                edges(
                    corners().map(|p| {
                        vec3(
                            if p.x < 0. { lo.x } else { hi.x },
                            if p.y < 0. { lo.y } else { hi.y },
                            if p.z < 0. { lo.z } else { hi.z },
                        )
                    }),
                    Color::new(0.42, 0.35, 0.22, 1.),
                );
            }
        }
        if mask & DEBUG_PAIRS != 0 {
            for pair in &debug.pairs {
                if let (Some(&a), Some(&b)) = (centers.get(&pair[0]), centers.get(&pair[1])) {
                    draw_line_3d(a, b, PAIR);
                }
            }
        }
        if mask & DEBUG_CONTACTS != 0 {
            for contact in &debug.contacts {
                let p = (v(contact.point_a) + v(contact.point_b)) * 0.5;
                let normal = v(contact.normal);
                let tip = p + normal * 0.35;
                let side = normal
                    .cross(if normal.y.abs() > 0.9 {
                        Vec3::X
                    } else {
                        Vec3::Y
                    })
                    .normalize_or_zero();
                draw_line_3d(p, tip, CONTACT);
                draw_line_3d(tip, tip - normal * 0.08 + side * 0.035, CONTACT);
                draw_line_3d(tip, tip - normal * 0.08 - side * 0.035, CONTACT);
                draw_sphere(p, 0.025, None, CONTACT);
            }
        }
    }
}

fn button(rect: Rect, label: &str, enabled: bool, active: bool) -> bool {
    let hover = rect.contains(Vec2::from(mouse_position()));
    draw_rectangle(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        if active {
            ACCENT
        } else if hover && enabled {
            EDGE
        } else {
            PANEL
        },
    );
    draw_rectangle_lines(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        1.,
        if active { ACCENT } else { EDGE },
    );
    let color = if !enabled {
        MUTED
    } else if active {
        BG
    } else {
        INK
    };
    let size = 17.;
    let measure = measure_text(label, None, size as u16, 1.);
    draw_text(
        label,
        rect.x + (rect.w - measure.width) * 0.5,
        rect.y + rect.h * 0.5 + size * 0.33,
        size,
        color,
    );
    enabled && hover && is_mouse_button_pressed(MouseButton::Left)
}
fn label(text: &str, x: f32, y: f32, size: f32, color: Color) {
    draw_text(text, x, y, size, color);
}

fn debug_rows(height: f32) -> (f32, f32, f32, f32) {
    if height < 600. {
        (334., 347., 30., 25.)
    } else {
        (355., 372., 39., 32.)
    }
}

fn capture(
    path: &Path,
    snapshot: &Snapshot,
    layout: &ViewerLayout,
    fps: Option<f64>,
) -> Result<(), String> {
    let filename = path.to_str().ok_or("capture path is not UTF-8")?;
    if path
        .parent()
        .is_some_and(|parent| !parent.as_os_str().is_empty() && !parent.is_dir())
    {
        return Err("capture parent directory does not exist".into());
    }
    let image = get_screen_data();
    std::panic::catch_unwind(|| image.export_png(filename))
        .map_err(|_| "cannot save native framebuffer PNG")?;
    let mut report = summary_json(snapshot);
    report.pop();
    let vp = layout.viewport;
    let clip = layout.scissor;
    report.push_str(&format!(",\"render\":{{\"logical_width\":{},\"logical_height\":{},\"framebuffer_width\":{},\"framebuffer_height\":{},\"dpi_scale\":{},\"viewport\":[{},{},{},{}],\"scissor\":[{},{},{},{}],\"aspect\":{},\"fps\":{}}}}}",
        screen_width(), screen_height(), image.width, image.height, screen_dpi_scale(),
        vp.0,vp.1,vp.2,vp.3,clip.0,clip.1,clip.2,clip.3,layout.aspect,
        fps.map_or_else(|| "null".into(), |value| format!("{value:.3}"))));
    std::fs::write(path.with_extension("json"), report).map_err(|error| error.to_string())?;
    eprintln!(
        "native framebuffer saved: {} (tick {}, generation {})",
        path.display(),
        snapshot.tick,
        snapshot.frame.generation
    );
    Ok(())
}

async fn run(options: Options, mut client: PipeClient) -> Result<(), String> {
    let mut camera = Orbit::new(client.snapshot());
    let mut playing = options.capture.is_some();
    let mut config = options.config;
    let mut mask = options.debug_mask;
    let mut error: Option<String> = None;
    let mut needs_fit = false;
    let mut captured = false;
    let mut last_step = get_time();
    let started = Instant::now();
    let mut render_fps = RenderFpsCounter::new();
    let result = loop {
        render_fps.record_frame(started.elapsed());
        if let Some(result) = automatic_capture_status(
            options.exit_after_capture,
            captured,
            started.elapsed(),
            error.as_deref(),
        ) {
            break result;
        }
        if is_key_pressed(KeyCode::Escape) {
            break if options.exit_after_capture && !captured {
                Err("automatic capture cancelled before completion".into())
            } else {
                Ok(())
            };
        }
        match client.poll() {
            Ok(true) => {
                if needs_fit {
                    camera.fit(client.snapshot());
                    needs_fit = false;
                }
            }
            Ok(false) => {}
            Err(message) => {
                playing = false;
                error = Some(message);
            }
        }
        let width = screen_width();
        let height = screen_height();
        let (framebuffer_width, framebuffer_height) = macroquad::miniquad::window::screen_size();
        let layout = ViewerLayout::new(
            width,
            height,
            framebuffer_width.max(0.) as u32,
            framebuffer_height.max(0.) as u32,
        );
        let sidebar = layout.sidebar_width;
        let stage = Rect::new(
            layout.stage.x,
            layout.stage.y,
            layout.stage.w,
            layout.stage.h,
        );
        camera.input(&layout);
        if is_key_pressed(KeyCode::F) {
            camera.fit(client.snapshot());
        }
        if is_key_pressed(KeyCode::Space) && error.is_none() {
            playing = !playing;
        }
        let pending = client.is_pending();
        let enabled = !pending && error.is_none();
        let mut next_command = None;
        if is_key_pressed(KeyCode::N) && enabled {
            playing = false;
            next_command = Some(Command::Step { steps: 1 });
        }
        if is_key_pressed(KeyCode::R) && enabled {
            playing = false;
            next_command = Some(Command::Reset(config));
            needs_fit = true;
        }
        if enabled {
            if is_key_pressed(KeyCode::Key1) {
                config.scene = SceneKind::Stack;
                config.count = 5;
                config.iterations = 20;
                next_command = Some(Command::Reset(config));
                needs_fit = true;
            }
            if is_key_pressed(KeyCode::Key2) {
                config.scene = SceneKind::Chain;
                config.count = 20;
                config.iterations = 40;
                next_command = Some(Command::Reset(config));
                needs_fit = true;
            }
            if is_key_pressed(KeyCode::B) {
                config.broad = if config.broad == BroadKind::Sap {
                    BroadKind::Nxn
                } else {
                    BroadKind::Sap
                };
                next_command = Some(Command::Reset(config));
            }
            if is_key_pressed(KeyCode::S) {
                config.solver = if config.solver == SolverKind::Pgs {
                    SolverKind::Free
                } else {
                    SolverKind::Pgs
                };
                if config.iterations == 0 {
                    config.iterations = 20;
                }
                next_command = Some(Command::Reset(config));
            }
            if is_key_pressed(KeyCode::LeftBracket) {
                config.count = config.count.saturating_sub(1);
                next_command = Some(Command::Reset(config));
                needs_fit = true;
            }
            if is_key_pressed(KeyCode::RightBracket) {
                config.count = (config.count + 1).min(4096);
                next_command = Some(Command::Reset(config));
                needs_fit = true;
            }
            if is_key_pressed(KeyCode::Minus) {
                config.iterations = config.iterations.saturating_sub(5).max(1);
                next_command = Some(Command::Reset(config));
            }
            if is_key_pressed(KeyCode::Equal) {
                config.iterations = (config.iterations + 5).min(200);
                next_command = Some(Command::Reset(config));
            }
            let mut changed = false;
            for (key, bit) in [
                (KeyCode::C, DEBUG_CONTACTS),
                (KeyCode::J, DEBUG_JOINTS),
                (KeyCode::A, DEBUG_AABBS),
                (KeyCode::P, DEBUG_PAIRS),
            ] {
                if is_key_pressed(key) {
                    mask ^= bit;
                    changed = true;
                }
            }
            if changed {
                next_command = Some(Command::SetDebug { mask });
            }
        }
        clear_background(BG);
        if layout.is_drawable() {
            set_camera(&camera.camera(&layout));
            // Macroquad forwards viewport/scissor directly in framebuffer pixels.
            unsafe {
                get_internal_gl().quad_gl.scissor(Some(layout.scissor));
            }
            scene(client.snapshot(), mask);
            set_default_camera(); // Flush scene while its physical clip is active.
            unsafe {
                get_internal_gl().quad_gl.scissor(None);
            }
        }
        draw_rectangle(0., 0., sidebar, height, PANEL);
        draw_line(sidebar, 0., sidebar, height, 1., EDGE);
        draw_rectangle(sidebar, 0., width - sidebar, 74., PANEL);
        label("PHYSICS LAB", 22., 30., 17., ACCENT);
        label("NATIVE / PROTOCOL v1", 22., 56., 15., MUTED);
        let title = if config.scene == SceneKind::Stack {
            "Rigid-body stack"
        } else if stage.w < 600. {
            "Joint chain"
        } else {
            "Distance-joint chain"
        };
        label(
            title,
            sidebar + 24.,
            33.,
            if stage.w < 600. { 18. } else { 22. },
            INK,
        );
        label(
            &format!(
                "Render FPS {}",
                render_fps
                    .last_fps()
                    .map_or_else(|| "--".into(), |fps| format!("{fps:.1}"))
            ),
            width - 172.,
            33.,
            16.,
            ACCENT,
        );
        label(
            &format!(
                "Physics tick {}  /  {:.3} s  /  generation {}",
                client.snapshot().tick,
                client.snapshot().tick as f64 * client.snapshot().scene.dt,
                client.snapshot().frame.generation
            ),
            sidebar + 24.,
            57.,
            if stage.w < 600. { 12. } else { 15. },
            MUTED,
        );
        label("EXPERIMENT", 22., 104., 16., MUTED);
        if button(
            Rect::new(20., 121., 105., 34.),
            "1  Stack",
            enabled,
            config.scene == SceneKind::Stack,
        ) {
            config.scene = SceneKind::Stack;
            config.count = 5;
            config.iterations = 20;
            next_command = Some(Command::Reset(config));
            needs_fit = true;
        }
        if button(
            Rect::new(133., 121., 105., 34.),
            "2  Chain",
            enabled,
            config.scene == SceneKind::Chain,
        ) {
            config.scene = SceneKind::Chain;
            config.count = 20;
            config.iterations = 40;
            next_command = Some(Command::Reset(config));
            needs_fit = true;
        }
        let broad = if config.broad == BroadKind::Sap {
            "B  Broad: SAP"
        } else {
            "B  Broad: NxN"
        };
        if button(Rect::new(20., 168., 218., 34.), broad, enabled, false) {
            config.broad = if config.broad == BroadKind::Sap {
                BroadKind::Nxn
            } else {
                BroadKind::Sap
            };
            next_command = Some(Command::Reset(config));
        }
        let solver = if config.solver == SolverKind::Pgs {
            "S  Solver: PGS"
        } else {
            "S  Solver: FreeFlight"
        };
        if button(Rect::new(20., 210., 218., 34.), solver, enabled, false) {
            config.solver = if config.solver == SolverKind::Pgs {
                SolverKind::Free
            } else {
                SolverKind::Pgs
            };
            if config.iterations == 0 {
                config.iterations = 20;
            }
            next_command = Some(Command::Reset(config));
        }
        label(
            &format!("Bodies: {}   [ / ]", config.count),
            22.,
            279.,
            17.,
            INK,
        );
        label(
            &format!("Iterations: {}   - / =", config.iterations),
            22.,
            309.,
            17.,
            INK,
        );
        let (debug_heading, debug_start, debug_stride, debug_height) = debug_rows(height);
        label("DEBUG LAYERS", 22., debug_heading, 16., MUTED);
        for (row, bit, text) in [
            (0, DEBUG_CONTACTS, "C  Contacts / normals"),
            (1, DEBUG_JOINTS, "J  Distance joints"),
            (2, DEBUG_AABBS, "A  Expanded AABBs"),
            (3, DEBUG_PAIRS, "P  Candidate pairs"),
        ] {
            if button(
                Rect::new(
                    20.,
                    debug_start + row as f32 * debug_stride,
                    218.,
                    debug_height,
                ),
                text,
                enabled,
                mask & bit != 0,
            ) {
                mask ^= bit;
                next_command = Some(Command::SetDebug { mask });
            }
        }
        let snapshot = client.snapshot();
        if height >= 680. {
            label("CURRENT STATE", 22., 559., 16., MUTED);
        }
        if height >= 680.
            && let Some(debug) = &snapshot.debug
        {
            let penetration = debug
                .contacts
                .iter()
                .fold(0_f32, |a, c| a.max(-c.separation));
            let joint = debug.joints.iter().fold(0_f32, |a, j| a.max(j.error.abs()));
            let contacts = if debug.mask & DEBUG_CONTACTS != 0 {
                debug.contacts.len().to_string()
            } else {
                "off".into()
            };
            let pairs = if debug.mask & DEBUG_PAIRS != 0 {
                debug.pairs.len().to_string()
            } else {
                "off".into()
            };
            label(
                &format!("Contacts {contacts}   Pairs {pairs}"),
                22.,
                587.,
                17.,
                INK,
            );
            label(
                &if debug.mask & DEBUG_CONTACTS != 0 {
                    format!("Penetration {:.5} m", penetration)
                } else {
                    "Penetration: off".into()
                },
                22.,
                616.,
                16.,
                INK,
            );
            label(
                &if debug.mask & DEBUG_JOINTS != 0 {
                    format!("Joint error {:.5} m", joint)
                } else {
                    "Joint error: off".into()
                },
                22.,
                644.,
                16.,
                INK,
            );
        }
        if height >= 770. {
            label(
                &format!("Viewer PID {}", snapshot.viewer_pid),
                22.,
                height - 65.,
                14.,
                MUTED,
            );
            label(
                &format!("Server PID {}", snapshot.server_pid),
                22.,
                height - 42.,
                14.,
                MUTED,
            );
            label(
                "Rust f64 -> binary -> f32 display",
                22.,
                height - 19.,
                12.,
                MUTED,
            );
        }
        let bottom = height - 90.;
        draw_rectangle(sidebar, bottom, width - sidebar, 90., PANEL);
        let control_width = if stage.w < 600. {
            ((stage.w - 64.) / 4.).max(1.)
        } else {
            90.
        };
        let control_x = |index: usize| sidebar + 20. + index as f32 * (control_width + 8.);
        if button(
            Rect::new(control_x(0), bottom + 12., control_width, 34.),
            if playing { "Pause" } else { "Play" },
            error.is_none(),
            playing,
        ) {
            playing = !playing;
        }
        if button(
            Rect::new(control_x(1), bottom + 12., control_width, 34.),
            "N  Step",
            enabled,
            false,
        ) {
            playing = false;
            next_command = Some(Command::Step { steps: 1 });
        }
        if button(
            Rect::new(control_x(2), bottom + 12., control_width, 34.),
            "R  Reset",
            enabled,
            false,
        ) {
            playing = false;
            next_command = Some(Command::Reset(config));
            needs_fit = true;
        }
        if button(
            Rect::new(
                width - 20. - control_width,
                bottom + 12.,
                control_width,
                34.,
            ),
            "F  Fit",
            true,
            false,
        ) {
            camera.fit(snapshot);
        }
        if stage.w >= 650. {
            label(
                &format!(
                    "{:.3} s / tick {}",
                    snapshot.tick as f64 * snapshot.scene.dt,
                    snapshot.tick
                ),
                control_x(3) + 6.,
                bottom + 34.,
                15.,
                INK,
            );
        }
        let sample = snapshot.telemetry.as_ref().filter(|sample| sample.sampled);
        let values = sample.map(|sample| {
            [
                sample.total_ns,
                sample.broad_ns,
                sample.narrow_ns,
                sample.solver_ns,
            ]
        });
        for (index, name) in ["Step", "Broad", "Narrow", "Solve"].iter().enumerate() {
            let value = values.map_or_else(
                || "--".into(),
                |values| {
                    let ns = values[index];
                    if stage.w < 600. && ns > 0 && ns < 1000 {
                        "<0.001".into()
                    } else if stage.w >= 600. && ns > 0 && ns < 10_000 {
                        format!("{:.6}", ns as f64 / 1_000_000.)
                    } else {
                        format!("{:.3}", ns as f64 / 1_000_000.)
                    }
                },
            );
            label(
                &format!("{name} {value} ms"),
                sidebar + 18. + index as f32 * (stage.w - 28.) / 4.,
                bottom + 73.,
                if stage.w < 600. { 11. } else { 14. },
                INK,
            );
        }
        label(
            if stage.w < 600. {
                "Drag / wheel / Shift-drag"
            } else {
                "Drag orbit | wheel zoom | Shift/right-drag pan | physics timings: latest step"
            },
            sidebar + 18.,
            bottom - 12.,
            12.,
            MUTED,
        );
        if let Some(message) = &error {
            label(
                &format!("ERROR: {message}"),
                sidebar + 22.,
                100.,
                17.,
                CONTACT,
            );
        }
        if enabled && next_command.is_none() && playing && get_time() - last_step >= 1. / 30. {
            let mut steps = 4;
            if options.capture.is_some() && !captured {
                if snapshot.tick >= options.capture_after_ticks {
                    playing = false;
                    steps = 0;
                } else {
                    steps = steps.min((options.capture_after_ticks - snapshot.tick) as u32);
                }
            }
            if steps > 0 {
                next_command = Some(Command::Step { steps });
                last_step = get_time();
            }
        }
        if let Some(command) = next_command
            && let Err(message) = client.request(command)
        {
            playing = false;
            error = Some(message);
        }
        if let Some(path) = options.capture.as_ref()
            && !captured
            && !client.is_pending()
            && error.is_none()
            && client.snapshot().tick >= options.capture_after_ticks
        {
            playing = false;
            match capture(path, client.snapshot(), &layout, render_fps.last_fps()) {
                Ok(()) => {
                    captured = true;
                }
                Err(message) => {
                    error = Some(message);
                    captured = true;
                }
            }
        }
        next_frame().await;
    };
    // A failed/deadline-limited capture must not wait for another protocol
    // transaction. Drop immediately kills/reaps the child and bounds its worker.
    result?;
    client.shutdown()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn compact_sidebar_keeps_all_debug_controls_inside_short_windows() {
        for height in [480., 550., 600., 700., 840.] {
            let (heading, start, stride, button_height) = debug_rows(height);
            assert!(heading > 309., "must not overlap iteration settings");
            assert!(start > heading);
            assert!(start + 3. * stride + button_height < height);
        }
    }
    #[test]
    fn native_camera_consumes_the_physical_retina_viewport_and_aspect() {
        let camera = Orbit {
            target: Vec3::ZERO,
            yaw: 0.65,
            pitch: 0.3,
            distance: 12.,
            previous_mouse: Vec2::ZERO,
            drag_started_in_stage: false,
        };
        let retina = ViewerLayout::new(1280., 840., 2560, 1680);
        let native = camera.camera(&retina);
        assert_eq!(native.viewport, Some((520, 180, 2040, 1352)));
        assert_eq!(native.aspect, Some(2040. / 1352.));
        let resized = ViewerLayout::new(1024., 768., 2048, 1536);
        let native = camera.camera(&resized);
        assert_eq!(native.viewport, Some((520, 180, 1528, 1208)));
        assert_eq!(native.aspect, Some(1528. / 1208.));
    }

    #[test]
    fn automatic_capture_reports_failure_and_deadline_without_a_window() {
        assert!(
            automatic_capture_status(false, false, Duration::from_secs(120), Some("failed"))
                .is_none()
        );
        assert!(automatic_capture_status(true, false, Duration::ZERO, None).is_none());
        assert!(
            automatic_capture_status(true, true, Duration::ZERO, None)
                .unwrap()
                .is_ok()
        );
        assert!(
            automatic_capture_status(true, true, Duration::ZERO, Some("capture failed"))
                .unwrap()
                .is_err()
        );
        assert!(
            automatic_capture_status(true, false, CAPTURE_TIMEOUT, None)
                .unwrap()
                .is_err()
        );
    }
}
