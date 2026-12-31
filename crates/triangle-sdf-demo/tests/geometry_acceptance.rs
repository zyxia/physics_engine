use glam::DVec3;
use triangle_sdf_demo::{
    Feature, IterationStatus, PgConfig, ProjectedGradient, Sphere, Triangle, closest_point, presets,
};

fn triangle() -> Triangle {
    Triangle {
        vertices: [DVec3::ZERO, DVec3::new(2., 0., 0.), DVec3::new(0., 2., 0.)],
    }
}
fn near(actual: DVec3, expected: DVec3, tolerance: f64) {
    assert!(
        (actual - expected).length() <= tolerance,
        "{actual:?} != {expected:?}"
    );
}
fn feasible(point: DVec3, tri: Triangle) {
    let projection = closest_point(point, tri).unwrap();
    near(point, projection.point, 1e-9);
    assert!(projection.barycentric.iter().all(|&w| w >= -1e-12));
    assert!((projection.barycentric.iter().sum::<f64>() - 1.).abs() < 1e-12);
}

#[test]
fn finite_triangle_projection_covers_faces_edges_and_vertices() {
    for (input, expected, feature) in [
        (
            DVec3::new(0.5, 0.5, 3.),
            DVec3::new(0.5, 0.5, 0.),
            Feature::Face,
        ),
        (DVec3::new(1., -0.5, 0.25), DVec3::X, Feature::Edge(0)),
        (DVec3::new(-0.4, -0.4, 0.2), DVec3::ZERO, Feature::Vertex(0)),
        (
            DVec3::new(2., 2., 1.),
            DVec3::new(1., 1., 0.),
            Feature::Edge(1),
        ),
        (DVec3::new(-1., 1., 0.), DVec3::Y, Feature::Edge(2)),
    ] {
        let result = closest_point(input, triangle()).unwrap();
        near(result.point, expected, 1e-12);
        assert_eq!(result.feature, feature);
        feasible(result.point, triangle());
    }
}

#[test]
fn sphere_samples_preserve_signed_gap_surface_point_and_outward_normal() {
    let query_point = DVec3::new(0.5, 0.5, 0.);
    for (z, expected) in [(2., 1.), (1., 0.), (0.3, -0.7)] {
        let sphere = Sphere {
            center: DVec3::new(0.5, 0.5, z),
            radius: 1.,
        };
        let sample = sphere.sample(query_point).unwrap();
        assert!((sample.phi - expected).abs() < 1e-12);
        near(sample.normal.unwrap(), -DVec3::Z, 1e-12);
        near(
            query_point - sample.sphere_point.unwrap(),
            sample.phi * sample.normal.unwrap(),
            1e-12,
        );
    }
}

#[test]
fn vertex_samples_can_be_positive_while_iterations_find_negative_interior() {
    let (tri, sphere) = presets::preset("interior").unwrap();
    assert!(tri.vertices.iter().all(|&p| sphere.phi(p).unwrap() > 0.));
    let mut run =
        ProjectedGradient::new(tri, sphere, tri.vertices[0], PgConfig::default()).unwrap();
    run.run().unwrap();
    let last = run.trace.last().unwrap();
    assert_eq!(run.status, IterationStatus::Converged);
    assert!(run.trace[0].phi > 0. && last.phi < 0.);
    near(last.point, DVec3::new(0.35, 0., 0.15), 1e-8);
    assert!((last.phi + 0.45).abs() < 1e-12);
}

#[test]
fn center_has_no_fabricated_normal_or_surface_direction() {
    let sphere = Sphere {
        center: DVec3::new(0.5, 0.5, 0.),
        radius: 0.8,
    };
    let run =
        ProjectedGradient::new(triangle(), sphere, sphere.center, PgConfig::default()).unwrap();
    let initial = run.trace[0];
    assert_eq!(initial.phi, -0.8);
    assert_eq!(initial.normal, None);
    assert_eq!(initial.sphere_point, None);
    assert_eq!(run.status, IterationStatus::CenterSingularity);
    assert_eq!(run.trace.len(), 1);
}

#[test]
fn zero_radius_is_a_point_surface_without_a_center_gradient() {
    let sphere = Sphere {
        center: DVec3::new(0.5, 0.5, 0.),
        radius: 0.,
    };
    let sample = sphere.sample(sphere.center).unwrap();
    assert_eq!(sample.phi, 0.);
    assert_eq!(sample.normal, None);
    assert_eq!(sample.sphere_point, Some(sphere.center));
}

#[test]
fn point_and_collinear_triangles_use_their_finite_convex_hull() {
    let line = Triangle {
        vertices: [DVec3::ZERO, DVec3::X, DVec3::X * 2.],
    };
    let query = closest_point(DVec3::new(1.5, 2., 0.), line).unwrap();
    near(query.point, DVec3::X * 1.5, 1e-12);
    assert_eq!(query.feature, Feature::Degenerate);
    feasible(query.point, line);
    let point = Triangle {
        vertices: [DVec3::new(2., 3., 4.); 3],
    };
    let result = closest_point(DVec3::ZERO, point).unwrap();
    assert_eq!(result.point, point.vertices[0]);
    assert_eq!(result.feature, Feature::Degenerate);
    let mut run = ProjectedGradient::new(
        point,
        Sphere {
            center: DVec3::ZERO,
            radius: 1.,
        },
        point.vertices[0],
        PgConfig::default(),
    )
    .unwrap();
    assert_eq!(run.status, IterationStatus::Converged);
    assert!(!run.step().unwrap());
}

#[test]
fn skinny_faces_and_large_coordinate_offsets_remain_finite() {
    let skinny = Triangle {
        vertices: [DVec3::ZERO, DVec3::X, DVec3::new(1., 1e-12, 0.)],
    };
    let query = closest_point(DVec3::new(0.75, 2.5e-13, 3.), skinny).unwrap();
    near(query.point, DVec3::new(0.75, 2.5e-13, 0.), 1e-14);
    let shift = DVec3::splat(1e9);
    let moved = Triangle {
        vertices: triangle().vertices.map(|p| p + shift),
    };
    near(
        closest_point(shift + DVec3::new(0.5, 0.5, 3.), moved)
            .unwrap()
            .point,
        shift + DVec3::new(0.5, 0.5, 0.),
        1e-7,
    );
}

#[test]
fn arbitrary_rigid_transform_preserves_projection_and_sdf_samples() {
    let tri = triangle();
    let input = DVec3::new(0.5, 0.5, 3.);
    let projected = closest_point(input, tri).unwrap();
    let rotation = glam::DQuat::from_axis_angle(DVec3::new(1., 2., -3.).normalize(), 0.73);
    let shift = DVec3::new(4., -3., 2.);
    let moved = Triangle {
        vertices: tri.vertices.map(|p| rotation * p + shift),
    };
    let result = closest_point(rotation * input + shift, moved).unwrap();
    near(result.point, rotation * projected.point + shift, 1e-12);
    assert_eq!(result.feature, projected.feature);
    let sphere = Sphere {
        center: input,
        radius: 0.8,
    };
    let sample = sphere.sample(projected.point).unwrap();
    let transformed = Sphere {
        center: rotation * input + shift,
        radius: 0.8,
    }
    .sample(result.point)
    .unwrap();
    near(
        transformed.normal.unwrap(),
        rotation * sample.normal.unwrap(),
        1e-12,
    );
    near(
        transformed.sphere_point.unwrap(),
        rotation * sample.sphere_point.unwrap() + shift,
        1e-12,
    );
    assert!((transformed.phi - sample.phi).abs() < 1e-12);
}

#[test]
fn accepted_steps_are_real_feasible_monotone_and_reuse_their_sdf_values() {
    let (tri, sphere) = presets::preset("interior").unwrap();
    let seed = tri.vertices[0];
    let mut run = ProjectedGradient::new(tri, sphere, seed, PgConfig::default()).unwrap();
    assert_eq!(run.trace[0].point, seed);
    assert!(run.trace[0].unprojected.is_none());
    run.run().unwrap();
    let last = run.trace.last().unwrap();
    println!(
        "default: {:?}, k={}, phi={}, residual={}",
        run.status, last.k, last.phi, last.residual
    );
    assert_eq!(run.status, IterationStatus::Converged);
    assert!(run.trace.len() > 2);
    assert!(run.trace.iter().any(|s| s.line_search_steps > 0));
    assert!(last.residual <= run.config.tolerance);
    for pair in run.trace.windows(2) {
        let [before, after] = pair else {
            unreachable!()
        };
        assert_eq!(after.k, before.k + 1);
        assert!(after.phi <= before.phi);
        let q = after.unprojected.unwrap();
        near(
            q,
            before.point - after.step_length * before.normal.unwrap(),
            1e-12,
        );
        let expected = closest_point(q, tri).unwrap().point;
        near(after.point, expected, 1e-12);
        let sdf = sphere.sample(after.point).unwrap();
        assert_eq!(after.distance, sdf.distance);
        assert_eq!(after.phi, sdf.phi);
        assert_eq!(after.normal, sdf.normal);
        assert_eq!(after.sphere_point, sdf.sphere_point);
        assert!((after.displacement - (after.point - before.point).length()).abs() < 1e-12);
        feasible(after.point, tri);
    }
    let length = run.trace.len();
    assert!(!run.step().unwrap());
    assert_eq!(run.trace.len(), length);
}

#[test]
fn radius_constant_does_not_change_the_iteration_path() {
    let (tri, sphere) = presets::preset("interior").unwrap();
    let mut a = ProjectedGradient::new(tri, sphere, tri.vertices[0], PgConfig::default()).unwrap();
    let mut b = ProjectedGradient::new(
        tri,
        Sphere {
            radius: 1e100,
            ..sphere
        },
        tri.vertices[0],
        PgConfig::default(),
    )
    .unwrap();
    a.run().unwrap();
    b.run().unwrap();
    assert_eq!(a.status, b.status);
    assert_eq!(a.trace.len(), b.trace.len());
    for (a, b) in a.trace.iter().zip(&b.trace) {
        assert_eq!(a.point, b.point);
        assert_eq!(a.step_length, b.step_length);
        assert_eq!(a.residual, b.residual);
    }
}

#[test]
fn huge_trial_step_does_not_cause_false_initial_convergence() {
    let (tri, sphere) = presets::preset("interior").unwrap();
    for initial_step in [1e12, 1e20] {
        let run = ProjectedGradient::new(
            tri,
            sphere,
            tri.vertices[0],
            PgConfig {
                initial_step,
                ..PgConfig::default()
            },
        )
        .unwrap();
        assert_eq!(run.status, IterationStatus::Running);
        assert!(run.trace[0].residual > 0.01);
        assert!((run.residual_reference - 16.25_f64.sqrt()).abs() < 1e-14);
    }
}

#[test]
fn iteration_limit_and_failed_line_search_do_not_add_fake_convergence() {
    let (tri, sphere) = presets::preset("interior").unwrap();
    let mut limited = ProjectedGradient::new(
        tri,
        sphere,
        tri.vertices[0],
        PgConfig {
            max_iterations: 1,
            ..PgConfig::default()
        },
    )
    .unwrap();
    assert!(limited.step().unwrap());
    assert_eq!(limited.status, IterationStatus::IterationLimit);
    assert_eq!(limited.trace.len(), 2);
    let mut stalled = ProjectedGradient::new(
        tri,
        sphere,
        DVec3::new(0.36, 0., 0.15),
        PgConfig {
            max_backtracks: 1,
            ..PgConfig::default()
        },
    )
    .unwrap();
    assert!(!stalled.step().unwrap());
    assert_eq!(stalled.status, IterationStatus::LineSearchStalled);
    assert_eq!(stalled.trace.len(), 1);
    assert!(stalled.trace[0].unprojected.is_none());
    let mut tiny = ProjectedGradient::new(
        tri,
        sphere,
        tri.vertices[0],
        PgConfig {
            initial_step: 1e-12,
            max_iterations: 2,
            ..PgConfig::default()
        },
    )
    .unwrap();
    tiny.run().unwrap();
    assert_eq!(tiny.status, IterationStatus::IterationLimit);
    assert!(tiny.trace.last().unwrap().residual > 0.01);
}

#[test]
fn iterations_reach_known_face_edge_vertex_and_line_presets() {
    for (name, expected) in [
        ("separated", DVec3::new(0.35, 0., 0.15)),
        ("tangent", DVec3::new(0.35, 0., 0.15)),
        ("edge", DVec3::new(0., 0., -1.5)),
        ("vertex", DVec3::new(-2., 0., -1.5)),
        ("collinear", DVec3::new(0.35, 0., 0.)),
    ] {
        let (tri, sphere) = presets::preset(name).unwrap();
        let mut run =
            ProjectedGradient::new(tri, sphere, tri.vertices[0], PgConfig::default()).unwrap();
        run.run().unwrap();
        let last = run.trace.last().unwrap();
        assert_eq!(run.status, IterationStatus::Converged, "{name}");
        near(last.point, expected, 1e-8);
        for sample in &run.trace {
            feasible(sample.point, tri);
        }
    }
}

#[test]
fn invalid_geometry_and_parameters_return_errors() {
    assert!(closest_point(DVec3::splat(f64::NAN), triangle()).is_err());
    assert!(
        Sphere {
            center: DVec3::ZERO,
            radius: -1.
        }
        .sample(DVec3::ZERO)
        .is_err()
    );
    let (tri, sphere) = presets::preset("interior").unwrap();
    let bad = Triangle {
        vertices: [DVec3::splat(f64::INFINITY); 3],
    };
    assert!(ProjectedGradient::new(bad, sphere, DVec3::ZERO, PgConfig::default()).is_err());
    for config in [
        PgConfig {
            initial_step: 0.,
            ..PgConfig::default()
        },
        PgConfig {
            tolerance: f64::NAN,
            ..PgConfig::default()
        },
        PgConfig {
            backtrack: 1.,
            ..PgConfig::default()
        },
        PgConfig {
            max_backtracks: 0,
            ..PgConfig::default()
        },
    ] {
        assert!(ProjectedGradient::new(tri, sphere, tri.vertices[0], config).is_err());
    }
}
