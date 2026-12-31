use math::{Matrix, Q, QDot, Quat, U, Vec3, apply_h};

fn tilted() -> Q {
    // Deliberately non-unit input, with a non-identity rotation.
    Q::new(Vec3::new(1., 2., 3.), Quat::from_xyzw(1., -2., 3., 4.))
}

#[test]
fn rest_and_pure_translation() {
    let q = tilted();
    assert_eq!(q.h() * U::default(), QDot::default());
    let u = U {
        linear: Vec3::new(2., -1., 3.),
        angular: Vec3::ZERO,
    };
    let qdot = q.h() * u;
    assert_eq!(qdot.to_array(), [2., -1., 3., 0., 0., 0., 0.]);
    let next = q.integrate(u, 0.25);
    assert_eq!(next.position, q.position + 0.25 * u.linear);
    assert!(next.orientation().abs_diff_eq(q.orientation(), 1e-14));
}

#[test]
fn h_has_identity_and_quaternion_blocks() {
    let q = tilted();
    let h: Matrix<7, 6> = q.h();
    let hi: Matrix<4, 3> = q.hi();
    assert_eq!(h.block(3, 3), hi);
    assert_eq!(h.block(0, 3), Matrix([[0.; 3]; 3]));
    assert_eq!(h.block(3, 0), Matrix([[0.; 3]; 4]));
    let gram: Matrix<6, 6> = h.transpose() * h;
    for (i, row) in gram.0.iter().enumerate() {
        let mut expected = [0.; 6];
        expected[i] = if i < 3 { 1. } else { 0.25 };
        assert!(row.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-14));
    }
}

#[test]
fn world_axis_derivatives_match_centered_differences() {
    let q = tilted();
    assert!((q.orientation().length() - 1.).abs() < 1e-14);
    let [x, y, z, w] = q.orientation().to_array();
    assert_eq!(q.to_array(), [1., 2., 3., w, x, y, z]);
    let dt = 1e-6;
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        let u = U {
            linear: Vec3::ZERO,
            angular: 3. * axis,
        };
        let rotate = |t: f64| Quat::from_scaled_axis(t * u.angular) * q.orientation();
        let [dx, dy, dz, dw] = ((rotate(dt) - rotate(-dt)) * (0.5 / dt)).to_array();
        let qdot = q.h() * u;
        for (actual, expected) in qdot.orientation.into_iter().zip([dw, dx, dy, dz]) {
            assert!((actual - expected).abs() < 1e-9);
        }
        assert_eq!(qdot.to_array(), q.h() * u.to_array());
    }
}

#[test]
fn euler_update_rotates_in_world_space_and_stays_normalized() {
    let mut q = tilted();
    let u = U {
        linear: Vec3::ZERO,
        angular: 3. * Vec3::Z,
    };
    let dt = 0.1;
    // A normalized Euler step rotates through 2 atan(|ω| dt / 2).
    let angle = 2. * (u.angular.length() * dt / 2.).atan();
    let expected = Quat::from_rotation_z(angle) * q.orientation();
    q = q.integrate(u, dt);
    assert!(q.orientation().abs_diff_eq(expected, 1e-14));
    for _ in 0..1000 {
        q = q.integrate(u, dt);
        assert!((q.orientation().length() - 1.).abs() < 1e-14);
    }
}

#[test]
fn block_diagonal_map_keeps_body_order() {
    let q = [tilted(), Q::new(Vec3::ZERO, Quat::IDENTITY)];
    let u = [
        U {
            linear: Vec3::new(-1., 0.25, 7.),
            angular: Vec3::new(2., 3., -4.),
        },
        U {
            linear: Vec3::X,
            angular: Vec3::Y,
        },
    ];
    let rates: Vec<_> = apply_h(&q, &u).collect();
    assert_eq!(rates, [q[0].h() * u[0], q[1].h() * u[1]]);
    assert_eq!(apply_h(&[], &[]).len(), 0);
}

#[test]
fn translation_fuses_multiply_and_add_before_rounding() {
    let v = f64::MAX * Vec3::X;
    let q = Q::new(-v, Quat::IDENTITY);
    let u = U {
        linear: v,
        ..U::default()
    };
    assert_eq!(q.integrate(u, 2.).position, v);
}

#[test]
#[should_panic(expected = "linear velocity")]
fn nonfinite_velocity_is_rejected_before_dense_multiplication() {
    let u = U {
        linear: Vec3::splat(f64::INFINITY),
        ..U::default()
    };
    let _ = tilted().h() * u;
}

#[test]
#[should_panic(expected = "dt")]
fn nan_step_identifies_dt_even_at_rest() {
    let _ = tilted().integrate(U::default(), f64::NAN);
}

#[test]
fn checked_step_distinguishes_invalid_data_from_output_overflow() {
    let mut q = Q::new(Vec3::ZERO, Quat::IDENTITY);
    let huge = f64::MAX * Vec3::X;
    let zero = Vec3::ZERO;
    for (linear, angular, dt, problem) in [
        (zero, zero, f64::INFINITY, "dt"),
        (Vec3::NAN, zero, 1., "linear"),
        (zero, Vec3::NAN, 1., "angular"),
        (huge, zero, 2., "position overflow"),
        (zero, huge, 4., "orientation overflow"),
    ] {
        let err = q.try_integrate(U { linear, angular }, dt).unwrap_err();
        assert!(err.contains(problem), "expected {problem}, got {err}");
    }

    q.position = Vec3::NAN;
    assert!(
        Q::try_new(q.position, q.orientation())
            .unwrap_err()
            .contains("position")
    );
    let err = q.try_integrate(U::default(), 1.).unwrap_err();
    assert!(err.contains("position"));
}

#[test]
#[should_panic(expected = "body 1: angular velocity")]
fn block_map_reports_body_and_parameter() {
    let u = U {
        angular: Vec3::NAN,
        ..U::default()
    };
    let _ = apply_h(&[tilted(); 2], &[U::default(), u]).nth(1);
}

#[test]
fn orientation_is_independent_of_input_scale() {
    let rotation = tilted().orientation();
    for scale in [1e-250, 1e250] {
        let q = Q::new(Vec3::ZERO, rotation * scale);
        assert!(q.orientation().abs_diff_eq(rotation, 1e-14));
    }
}

#[test]
#[should_panic(expected = "orientation")]
fn zero_quaternion_is_not_a_rotation() {
    Q::new(Vec3::ZERO, Quat::from_xyzw(0., 0., 0., 0.));
}
