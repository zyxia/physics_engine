//! Geometry display for the accepted projected-gradient steps.
use crate::{make_iteration, options::Options};
use glam::DVec3;
use macroquad::prelude::*;
use std::{
    cell::RefCell,
    path::Path,
    rc::Rc,
    time::{Duration, Instant},
};
use triangle_sdf_demo::{
    IterationStatus, ProjectedGradient, Sphere, Triangle,
    presets::{SCENES, seed},
    report::{report, verdict},
};

const BG: Color = Color::new(0.045, 0.065, 0.10, 1.);
const PANEL: Color = Color::new(0.075, 0.10, 0.145, 1.);
const INK: Color = Color::new(0.88, 0.92, 0.96, 1.);
const MUTED: Color = Color::new(0.48, 0.58, 0.67, 1.);
const TRIANGLE: Color = Color::new(0.30, 0.72, 0.77, 1.);
const SPHERE: Color = Color::new(0.65, 0.58, 0.86, 1.);
const ACCENT: Color = Color::new(0.42, 0.88, 0.62, 1.);
const ITERATE: Color = Color::new(1., 0.67, 0.30, 1.);
const PREVIOUS: Color = Color::new(0.37, 0.76, 1., 1.);
const TRIAL: Color = Color::new(1., 0.86, 0.26, 1.);
const PROJECTED: Color = Color::new(0.34, 1., 0.61, 1.);
const SURFACE: Color = Color::new(0.97, 0.46, 0.74, 1.);
const DISPLAY_LIMIT: f64 = 10_000.;

fn validate_display(triangle: Triangle, sphere: Sphere) -> Result<(), String> {
    if triangle
        .vertices
        .iter()
        .chain(std::iter::once(&sphere.center))
        .any(|p| !p.is_finite() || p.abs().max_element() > DISPLAY_LIMIT)
        || !sphere.radius.is_finite()
        || sphere.radius > DISPLAY_LIMIT
    {
        return Err("native display requires coordinates/radius within +/-10000; use --headless for larger f64 geometry".into());
    }
    Ok(())
}

pub fn launch(options: Options) -> Result<(), String> {
    let simulation = make_iteration(&options, &options.scene, options.seed)?;
    validate_display(simulation.triangle, simulation.sphere)?;
    let config = Conf {
        window_title: "Triangle / Sphere SDF - Projected Gradient".into(),
        window_width: options.window_width as i32,
        window_height: options.window_height as i32,
        window_resizable: true,
        high_dpi: true,
        sample_count: 4,
        ..Default::default()
    };
    let automatic = options.exit_after_capture;
    let outcome = Rc::new(RefCell::new(None));
    let completed = outcome.clone();
    macroquad::Window::from_config(config, async move {
        *completed.borrow_mut() = Some(run(options, simulation).await);
    });
    let result = outcome.borrow_mut().take();
    result.unwrap_or_else(|| {
        if automatic {
            Err("window closed before capture completed".into())
        } else {
            Ok(())
        }
    })
}

#[derive(Clone, Copy)]
struct Layout {
    stage: Rect,
    viewport: (i32, i32, i32, i32),
    scissor: (i32, i32, i32, i32),
}
fn layout(w: f32, h: f32, fw: f32, fh: f32) -> Layout {
    let left = 340_f32.min(w * 0.44);
    let stage = Rect::new(left, 64_f32.min(h), (w - left).max(0.), (h - 150.).max(0.));
    if w <= 0. || h <= 0. || fw <= 0. || fh <= 0. || stage.h <= 0. {
        return Layout {
            stage,
            viewport: (0, 0, 0, 0),
            scissor: (0, 0, 0, 0),
        };
    }
    let x = (left * fw / w).round() as i32;
    let top = (stage.y * fh / h).round() as i32;
    let bottom = ((stage.y + stage.h) * fh / h).round() as i32;
    let width = fw as i32 - x;
    Layout {
        stage,
        viewport: (x, fh as i32 - bottom, width, bottom - top),
        scissor: (x, top, width, bottom - top),
    }
}
fn inside(rect: Rect, point: Vec2) -> bool {
    point.x >= rect.x && point.x < rect.right() && point.y >= rect.y && point.y < rect.bottom()
}
fn v(point: DVec3) -> Vec3 {
    vec3(point.x as f32, point.y as f32, point.z as f32)
}

struct Orbit {
    target: Vec3,
    distance: f32,
    yaw: f32,
    pitch: f32,
    previous: Vec2,
    dragging: bool,
}
impl Orbit {
    fn new(triangle: Triangle, sphere: Sphere) -> Self {
        let mut camera = Self {
            target: Vec3::ZERO,
            distance: 8.,
            yaw: 0.58,
            pitch: 0.43,
            previous: Vec2::ZERO,
            dragging: false,
        };
        camera.fit(triangle, sphere);
        camera
    }
    fn fit(&mut self, triangle: Triangle, sphere: Sphere) {
        let mut low = v(sphere.center) - Vec3::splat(sphere.radius as f32);
        let mut high = v(sphere.center) + Vec3::splat(sphere.radius as f32);
        for vertex in triangle.vertices {
            low = low.min(v(vertex));
            high = high.max(v(vertex));
        }
        self.target = (low + high) * 0.5;
        self.distance = (high - low).length().max(3.) * 1.5 + 1.;
        self.yaw = 0.58;
        self.pitch = 0.43;
    }
    fn input(&mut self, stage: Rect) {
        let mouse = Vec2::from(mouse_position());
        let pressed = is_mouse_button_pressed(MouseButton::Left)
            || is_mouse_button_pressed(MouseButton::Right);
        let delta = if pressed {
            Vec2::ZERO
        } else {
            mouse - self.previous
        };
        self.previous = mouse;
        let left = is_mouse_button_down(MouseButton::Left);
        let right = is_mouse_button_down(MouseButton::Right);
        if pressed {
            self.dragging = inside(stage, mouse);
        }
        if !left && !right {
            self.dragging = false;
        }
        if !inside(stage, mouse) {
            return;
        }
        if self.dragging
            && (right
                || (left && (is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift))))
        {
            self.target -=
                vec3(self.yaw.cos(), 0., -self.yaw.sin()) * delta.x * self.distance * 0.0013;
            self.target.y += delta.y * self.distance * 0.0013;
        } else if self.dragging && left {
            self.yaw -= delta.x * 0.006;
            self.pitch = (self.pitch + delta.y * 0.006).clamp(-1.2, 1.45);
        }
        self.distance = (self.distance * (-mouse_wheel().1 * 0.08).exp()).clamp(0.1, 1_000_000.);
    }
    fn camera(&self, layout: Layout) -> Camera3D {
        let p = self.pitch;
        let y = self.yaw;
        Camera3D {
            position: self.target
                + self.distance * vec3(p.cos() * y.sin(), p.sin(), p.cos() * y.cos()),
            target: self.target,
            up: Vec3::Y,
            aspect: Some(layout.viewport.2 as f32 / layout.viewport.3.max(1) as f32),
            viewport: Some(layout.viewport),
            z_near: 0.02,
            z_far: (self.distance * 12.).max(100.),
            ..Default::default()
        }
    }
}

fn arrow(a: Vec3, b: Vec3, color: Color) {
    draw_line_3d(a, b, color);
    let direction = (b - a).normalize_or_zero();
    let side = direction
        .cross(if direction.y.abs() > 0.9 {
            Vec3::X
        } else {
            Vec3::Y
        })
        .normalize_or_zero();
    let length = (b - a).length().min(0.1);
    draw_line_3d(b, b - direction * length + side * length * 0.45, color);
    draw_line_3d(b, b - direction * length - side * length * 0.45, color);
}
fn wire_sphere(sphere: Sphere) {
    let c = v(sphere.center);
    let r = sphere.radius as f32;
    let segments = 48;
    for latitude in -5..=5 {
        let phi = latitude as f32 * std::f32::consts::FRAC_PI_2 / 6.;
        for i in 0..segments {
            let a = i as f32 * std::f32::consts::TAU / segments as f32;
            let b = (i + 1) as f32 * std::f32::consts::TAU / segments as f32;
            draw_line_3d(
                c + r * vec3(phi.cos() * a.cos(), phi.sin(), phi.cos() * a.sin()),
                c + r * vec3(phi.cos() * b.cos(), phi.sin(), phi.cos() * b.sin()),
                SPHERE,
            );
        }
    }
    for longitude in 0..12 {
        let theta = longitude as f32 * std::f32::consts::TAU / 12.;
        for i in 0..segments {
            let a =
                -std::f32::consts::FRAC_PI_2 + i as f32 * std::f32::consts::PI / segments as f32;
            let b = -std::f32::consts::FRAC_PI_2
                + (i + 1) as f32 * std::f32::consts::PI / segments as f32;
            draw_line_3d(
                c + r * vec3(a.cos() * theta.cos(), a.sin(), a.cos() * theta.sin()),
                c + r * vec3(b.cos() * theta.cos(), b.sin(), b.cos() * theta.sin()),
                SPHERE,
            );
        }
    }
    draw_sphere(c, 0.035, None, SPHERE);
}
fn draw_geometry(pg: &ProjectedGradient, projection: Option<[DVec3; 3]>) {
    for i in -6..=6 {
        let f = i as f32;
        let grid = Color::new(0.14, 0.20, 0.26, 1.);
        draw_line_3d(vec3(-6., -0.025, f), vec3(6., -0.025, f), grid);
        draw_line_3d(vec3(f, -0.025, -6.), vec3(f, -0.025, 6.), grid);
    }
    let [a, b, c] = pg.triangle.vertices.map(v);
    draw_mesh(&Mesh {
        vertices: vec![
            Vertex::new2(a, Vec2::ZERO, Color::new(0.12, 0.28, 0.34, 0.65)),
            Vertex::new2(b, Vec2::ZERO, Color::new(0.12, 0.28, 0.34, 0.65)),
            Vertex::new2(c, Vec2::ZERO, Color::new(0.12, 0.28, 0.34, 0.65)),
        ],
        indices: vec![0, 1, 2],
        texture: None,
    });
    for (p, q) in [(a, b), (b, c), (c, a)] {
        draw_line_3d(p, q, TRIANGLE);
    }
    for vertex in pg.triangle.vertices {
        draw_sphere(v(vertex), 0.055, None, TRIANGLE);
    }
    wire_sphere(pg.sphere);
    for pair in pg.trace.windows(2) {
        draw_sphere(v(pair[0].point), 0.025, None, ITERATE);
        draw_line_3d(v(pair[0].point), v(pair[1].point), ITERATE);
    }
    let current = pg.trace.last().expect("initial iterate exists");
    if let Some([p, q, projected]) = projection {
        draw_sphere(v(p), 0.06, None, PREVIOUS);
        draw_sphere(v(q), 0.045, None, TRIAL);
        draw_sphere(v(projected), 0.055, None, PROJECTED);
        arrow(v(p), v(q), TRIAL);
        arrow(v(q), v(projected), PROJECTED);
    } else {
        draw_sphere(v(current.point), 0.060, None, PREVIOUS);
    }
    if let Some(s) = current.sphere_point {
        draw_sphere(v(s), 0.055, None, SURFACE);
        draw_line_3d(v(current.point), v(s), SURFACE);
        if let Some(n) = current.normal {
            arrow(v(s), v(s + n * 0.5), INK);
        }
    }
}

fn screen_point(matrix: Mat4, stage: Rect, point: DVec3) -> Option<Vec2> {
    let clip = matrix * v(point).extend(1.);
    if !clip.is_finite() || clip.w <= 0. || clip.truncate().abs().max_element() > clip.w {
        return None;
    }
    Some(vec2(
        stage.x + (1. + clip.x / clip.w) * stage.w * 0.5,
        stage.y + (1. - clip.y / clip.w) * stage.h * 0.5,
    ))
}

fn projection_labels(matrix: Mat4, stage: Rect, [p, q, projected]: [DVec3; 3]) {
    // Offset the labels, never the points. P and Q' can coincide on screen.
    for (point, label, color, offset, radius) in [
        (p, "P", PREVIOUS, vec2(-43., 12.), 8.),
        (q, "Q", TRIAL, vec2(12., -40.), 5.),
        (projected, "Q'", PROJECTED, vec2(43., 22.), 3.),
    ] {
        let Some(at) = screen_point(matrix, stage, point) else {
            continue;
        };
        let tag = (at + offset).clamp(
            vec2(stage.x + 16., stage.y + 13.),
            vec2(stage.right() - 16., stage.bottom() - 13.),
        );
        draw_line(at.x, at.y, tag.x, tag.y, 1.5, color);
        draw_circle_lines(at.x, at.y, radius, 2., color);
        draw_rectangle(tag.x - 15., tag.y - 12., 30., 24., BG);
        draw_rectangle_lines(tag.x - 15., tag.y - 12., 30., 24., 2., color);
        let width = measure_text(label, None, 21, 1.).width;
        text(label, tag.x - width / 2., tag.y + 6., 21., color);
    }
}

fn text(value: &str, x: f32, y: f32, size: f32, color: Color) {
    draw_text(value, x, y, size, color);
}
fn button(rect: Rect, value: &str, active: bool) -> bool {
    draw_rectangle(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        if active { ACCENT } else { PANEL },
    );
    draw_rectangle_lines(rect.x, rect.y, rect.w, rect.h, 1., MUTED);
    let size = 16.;
    let width = measure_text(value, None, size as u16, 1.).width;
    text(
        value,
        rect.x + (rect.w - width) * 0.5,
        rect.y + rect.h * 0.5 + 5.,
        size,
        if active { BG } else { INK },
    );
    inside(rect, Vec2::from(mouse_position())) && is_mouse_button_pressed(MouseButton::Left)
}
fn stopped(pg: &ProjectedGradient) -> bool {
    pg.status != IterationStatus::Running
}
fn ready_for_capture(pg: &ProjectedGradient, target: usize) -> bool {
    pg.trace.last().unwrap().k >= target || stopped(pg)
}
fn save_capture(path: &Path, pg: &ProjectedGradient, layout: Layout) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let image = get_screen_data();
    let filename = path.to_str().ok_or("capture path is not UTF-8")?;
    std::panic::catch_unwind(|| image.export_png(filename))
        .map_err(|_| "cannot save framebuffer PNG")?;
    let p = layout.viewport;
    let s = layout.scissor;
    let detail = format!(
        "{}\nNATIVE FRAMEBUFFER\nlogical={}x{} dpi={} pixels={}x{}\nviewport=({},{},{},{}) scissor=({},{},{},{})\n",
        report(pg),
        screen_width(),
        screen_height(),
        screen_dpi_scale(),
        image.width,
        image.height,
        p.0,
        p.1,
        p.2,
        p.3,
        s.0,
        s.1,
        s.2,
        s.3
    );
    std::fs::write(path.with_extension("txt"), detail).map_err(|e| e.to_string())
}

async fn run(options: Options, mut pg: ProjectedGradient) -> Result<(), String> {
    let mut name = options.scene.clone();
    let mut seed_index = options.seed;
    let mut camera = Orbit::new(pg.triangle, pg.sphere);
    let mut playing = options.capture.is_some();
    let start = Instant::now();
    let mut last_step = get_time();
    let mut captured = false;
    let mut error: Option<String> = None;
    let mut reset_next = false;
    loop {
        if options.exit_after_capture {
            if let Some(error) = error {
                return Err(error);
            }
            if captured {
                return Ok(());
            }
            if start.elapsed() >= Duration::from_secs(60) {
                return Err("capture exceeded the 60 second deadline".into());
            }
        }
        if is_key_pressed(KeyCode::Escape) {
            return if options.exit_after_capture && !captured {
                Err("capture cancelled".into())
            } else {
                Ok(())
            };
        }
        let w = screen_width();
        let h = screen_height();
        let (fw, fh) = macroquad::miniquad::window::screen_size();
        let viewport = layout(w, h, fw, fh);
        let stage = viewport.stage;
        camera.input(stage);
        if is_key_pressed(KeyCode::F) {
            camera.fit(pg.triangle, pg.sphere);
        }
        let mut reset = std::mem::take(&mut reset_next);
        let mut one_step = is_key_pressed(KeyCode::N);
        if is_key_pressed(KeyCode::Space) {
            playing = !playing;
        }
        if one_step {
            playing = false;
        }
        if is_key_pressed(KeyCode::R) {
            reset = true;
            playing = false;
        }
        if is_key_pressed(KeyCode::Tab) {
            seed_index = (seed_index + 1) % 4;
            reset = true;
            playing = false;
        }
        for (key, index) in [
            KeyCode::Key1,
            KeyCode::Key2,
            KeyCode::Key3,
            KeyCode::Key4,
            KeyCode::Key5,
            KeyCode::Key6,
            KeyCode::Key7,
            KeyCode::Key8,
        ]
        .iter()
        .zip(0..)
        {
            if is_key_pressed(*key) {
                name = SCENES[index].to_string();
                match make_iteration(&options, &name, seed_index) {
                    Ok(next) => {
                        pg = next;
                        error = None;
                        camera.fit(pg.triangle, pg.sphere);
                    }
                    Err(e) => error = Some(e),
                }
                playing = false;
                reset = false;
            }
        }
        let mut movement = DVec3::ZERO;
        for (key, axis) in [
            (KeyCode::Left, -DVec3::X),
            (KeyCode::Right, DVec3::X),
            (KeyCode::Up, -DVec3::Z),
            (KeyCode::Down, DVec3::Z),
            (KeyCode::W, DVec3::Y),
            (KeyCode::S, -DVec3::Y),
        ] {
            if is_key_pressed(key) {
                movement += axis * 0.05;
            }
        }
        if movement != DVec3::ZERO {
            pg.sphere.center = (pg.sphere.center + movement)
                .clamp(DVec3::splat(-DISPLAY_LIMIT), DVec3::splat(DISPLAY_LIMIT));
            reset = true;
            playing = false;
        }
        if is_key_pressed(KeyCode::Equal) || is_key_pressed(KeyCode::KpAdd) {
            pg.sphere.radius = (pg.sphere.radius + 0.05).min(DISPLAY_LIMIT);
            reset = true;
            playing = false;
        }
        if is_key_pressed(KeyCode::Minus) || is_key_pressed(KeyCode::KpSubtract) {
            pg.sphere.radius = (pg.sphere.radius - 0.05).max(0.);
            reset = true;
            playing = false;
        }
        if is_key_pressed(KeyCode::LeftBracket) {
            pg.config.initial_step = (pg.config.initial_step * 0.5).max(1e-4);
            reset = true;
            playing = false;
        }
        if is_key_pressed(KeyCode::RightBracket) {
            pg.config.initial_step = (pg.config.initial_step * 2.).min(100.);
            reset = true;
            playing = false;
        }
        if reset {
            match ProjectedGradient::new(
                pg.triangle,
                pg.sphere,
                seed(pg.triangle, seed_index)?,
                pg.config,
            ) {
                Ok(next) => {
                    pg = next;
                    error = None;
                }
                Err(e) => error = Some(e),
            }
        }
        let current = pg.trace.last().unwrap();
        let projection = current
            .unprojected
            .map(|q| [pg.trace[current.k - 1].point, q, current.point]);
        clear_background(BG);
        if viewport.viewport.2 > 0 && viewport.viewport.3 > 0 {
            let view = camera.camera(viewport);
            set_camera(&view);
            unsafe {
                get_internal_gl().quad_gl.scissor(Some(viewport.scissor));
            }
            draw_geometry(&pg, projection);
            set_default_camera();
            if let Some(points) = projection
                && stage.w >= 32.
                && stage.h >= 26.
            {
                projection_labels(view.matrix(), stage, points);
            }
            unsafe {
                get_internal_gl().quad_gl.scissor(None);
            }
        }
        draw_rectangle(0., 0., stage.x, h, PANEL);
        draw_line(stage.x, 0., stage.x, h, 1., MUTED);
        draw_rectangle(stage.x, 0., stage.w, 64., PANEL);
        text("TRIANGLE / SDF", 20., 29., 20., ACCENT);
        text("Live projected-gradient steps", 20., 52., 14., MUTED);
        text(
            "Sphere distance over a finite triangle",
            stage.x + 20.,
            29.,
            if stage.w < 600. { 15. } else { 20. },
            INK,
        );
        text(
            "N step / Space play-pause / R reset",
            stage.x + 20.,
            51.,
            14.,
            MUTED,
        );
        let normal_text = current.normal.map_or_else(
            || "undefined".to_string(),
            |n| format!("{:.3} {:.3} {:.3}", n.x, n.y, n.z),
        );
        let surface_text = current.sphere_point.map_or_else(
            || "not unique".to_string(),
            |p| format!("{:.3} {:.3} {:.3}", p.x, p.y, p.z),
        );
        let mut rows = vec![
            (format!("Preset: {name}"), INK),
            ("1 interior  2 separated  3 tangent".into(), MUTED),
            ("4 edge  5 vertex  6 center  7/8 degen".into(), MUTED),
            (
                format!(
                    "center: {:.2} {:.2} {:.2}",
                    pg.sphere.center.x, pg.sphere.center.y, pg.sphere.center.z
                ),
                INK,
            ),
            (format!("radius: {:.3}", pg.sphere.radius), INK),
            (
                format!("Iteration: {} / {}", current.k, pg.config.max_iterations),
                ITERATE,
            ),
            (format!("Status: {:?}", pg.status), INK),
            (format!("Current phi: {:+.9}", current.phi), ITERATE),
            (format!("Solver verdict: {}", verdict(&pg)), ACCENT),
            (
                (if current.phi < 0. {
                    "Negative phi: overlap witness"
                } else if current.phi == 0. {
                    "Current point is on the surface"
                } else if pg.status == IterationStatus::Converged {
                    "Result at configured residual tolerance"
                } else {
                    "Positive sample is not separation proof"
                })
                .into(),
                MUTED,
            ),
        ];
        let xyz = |p: DVec3| format!("{:+.5}  {:+.5}  {:+.5}", p.x, p.y, p.z);
        if let Some([p, q, projected]) = projection {
            rows.extend([
                (
                    format!(
                        "Accepted step {}    Backtracks: {}",
                        current.k, current.line_search_steps
                    ),
                    INK,
                ),
                (format!("Accepted alpha: {:.6e}", current.step_length), INK),
                ("P   current.point".into(), PREVIOUS),
                (format!("P   {}", xyz(p)), PREVIOUS),
                ("Q   unprojected = P - alpha * grad(P)".into(), TRIAL),
                (format!("Q   {}", xyz(q)), TRIAL),
                ("Q'  point = closest_point(Q, triangle)".into(), PROJECTED),
                (format!("Q'  {}", xyz(projected)), PROJECTED),
                (format!("Displacement: {:.3e}", current.displacement), INK),
            ]);
        } else {
            rows.push((format!("Seed   {}", xyz(current.point)), PREVIOUS));
        }
        rows.extend([
            (format!("Current normal: {normal_text}"), INK),
            (format!("Sphere point s: {surface_text}"), SURFACE),
            (format!("PG residual: {:.3e}", current.residual), INK),
            (
                format!("Residual tolerance: {:.1e}", pg.config.tolerance),
                MUTED,
            ),
            (
                format!("Initial alpha: {:.3e}  [ / ]", pg.config.initial_step),
                MUTED,
            ),
            (format!("Seed: {seed_index}  (Tab cycles)"), MUTED),
            ("Pink s: radial sphere surface point".into(), SURFACE),
            ("White n: outward SDF normal".into(), INK),
        ]);
        let spacing = ((h - 120.) / rows.len() as f32).clamp(13., 27.);
        for (row, (value, color)) in rows.iter().enumerate() {
            text(
                value,
                20.,
                86. + row as f32 * spacing,
                if spacing < 20. { 11. } else { 14. },
                *color,
            );
        }
        if current.normal.is_none() {
            text(
                if current.sphere_point.is_some() {
                    "At center: normal undefined; zero-radius surface point is center"
                } else {
                    "At center: no unique normal / sphere point"
                },
                stage.x + 15.,
                88.,
                13.,
                SURFACE,
            );
        }
        let bottom = h - 86.;
        draw_rectangle(stage.x, bottom, stage.w, 86., PANEL);
        let bw = ((stage.w - 56.) / 4.).clamp(45., 105.);
        if button(
            Rect::new(stage.x + 16., bottom + 10., bw, 32.),
            if playing { "Pause" } else { "Play" },
            playing,
        ) {
            playing = !playing;
        }
        if button(
            Rect::new(stage.x + 24. + bw, bottom + 10., bw, 32.),
            "N Step",
            false,
        ) {
            one_step = true;
            playing = false;
        }
        if button(
            Rect::new(stage.x + 32. + 2. * bw, bottom + 10., bw, 32.),
            "R Reset",
            false,
        ) {
            reset_next = true;
            playing = false;
        }
        if button(
            Rect::new(stage.x + 40. + 3. * bw, bottom + 10., bw, 32.),
            "F Fit",
            false,
        ) {
            camera.fit(pg.triangle, pg.sphere);
        }
        text(
            "Arrows X/Z | W/S Y | +/- radius",
            stage.x + 16.,
            bottom + 60.,
            13.,
            MUTED,
        );
        text(
            "Drag orbit / wheel zoom / Shift or right-drag pan",
            stage.x + 16.,
            bottom + 78.,
            if stage.w < 600. { 11. } else { 13. },
            MUTED,
        );
        if let Some(error) = &error {
            text(error, stage.x + 15., 110., 14., SURFACE);
        }
        if let Some(path) = options.capture.as_ref()
            && !reset_next
            && !captured
            && ready_for_capture(&pg, options.capture_after_iterations)
        {
            playing = false;
            match save_capture(path, &pg, viewport) {
                Ok(()) => captured = true,
                Err(e) => error = Some(e),
            }
        }
        if error.is_none() && (one_step || (playing && get_time() - last_step >= 0.12)) {
            match pg.step() {
                Ok(true) => last_step = get_time(),
                Ok(false) => playing = false,
                Err(e) => {
                    error = Some(e);
                    playing = false;
                }
            }
        }
        next_frame().await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use triangle_sdf_demo::{PgConfig, presets::preset};
    #[test]
    fn native_display_rejects_large_geometry_without_starting_a_window() {
        let (triangle, sphere) = preset("interior").unwrap();
        assert!(validate_display(triangle, sphere).is_ok());
        assert!(
            validate_display(
                triangle,
                Sphere {
                    center: DVec3::new(1e30, 0., 0.),
                    ..sphere
                }
            )
            .is_err()
        );
        assert!(
            validate_display(
                triangle,
                Sphere {
                    radius: 1e300,
                    ..sphere
                }
            )
            .is_err()
        );
    }

    #[test]
    fn early_stop_capture_uses_real_iteration_instead_of_padding_to_target() {
        let (triangle, sphere) = preset("interior").unwrap();
        let pg = ProjectedGradient::new(
            triangle,
            sphere,
            triangle.vertices[0],
            PgConfig {
                max_iterations: 0,
                ..PgConfig::default()
            },
        )
        .unwrap();
        assert!(ready_for_capture(&pg, 24));
        assert_eq!(pg.trace.len(), 1);
        assert_eq!(pg.trace[0].k, 0);
    }
    #[test]
    fn retina_viewport_is_physical_and_excludes_ui() {
        let l = layout(1280., 840., 2560., 1680.);
        assert_eq!(l.viewport, (680, 172, 1880, 1380));
        assert_eq!(l.scissor, (680, 128, 1880, 1380));
        assert!(!inside(l.stage, vec2(339., 80.)));
        assert!(!inside(l.stage, vec2(400., 754.)));
    }

    #[test]
    fn projection_labels_use_logical_stage_coordinates_and_clip_behind_camera() {
        let stage = layout(1280., 840., 2560., 1680.).stage;
        let view = Mat4::perspective_rh_gl(90_f32.to_radians(), stage.w / stage.h, 0.1, 50.);
        let label = screen_point(view, stage, DVec3::new(1., 1., -2.)).unwrap();
        assert!(label.distance(vec2(982.5, 236.5)) < 0.001);
        assert!(screen_point(view, stage, DVec3::Z).is_none());
        assert!(screen_point(view, stage, DVec3::new(10., 0., -2.)).is_none());
    }
}
