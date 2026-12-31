use math::{Matrix, Quat, U, Vec3, contact_jacobian, contact_normal_velocity};

const R_A: Vec3 = Vec3::new(1., -2., 0.5);
const R_B: Vec3 = Vec3::new(-0.5, 1., 3.);
const N: Vec3 = Vec3::new(2. / 3., 1. / 3., -2. / 3.);

#[test]
fn jacobian_gives_relative_normal_speed() {
    let a = U {
        linear: Vec3::new(2., 3., -1.),
        angular: Vec3::new(-1., 0.5, 4.),
    };
    let b = U {
        linear: Vec3::new(-2., 1., 0.5),
        angular: Vec3::new(2., -3., 1.),
    };
    let va = a.linear + a.angular.cross(R_A);
    let vb = b.linear + b.angular.cross(R_B);
    let j: Matrix<1, 12> = contact_jacobian(R_A, R_B, N);
    let speed = contact_normal_velocity(R_A, R_B, N, [a, b]);
    assert!((speed - N.dot(vb - va)).abs() < 1e-12);
    assert!((j * [a, b] - speed).abs() < 1e-12);
    assert_eq!(speed, contact_normal_velocity(R_B, R_A, -N, [b, a]));

    // Independently advance each anchor about its center, keeping N fixed.
    let gap = |t: f64| {
        let displacement =
            |u: U, r: Vec3| t * u.linear + (Quat::from_scaled_axis(t * u.angular) * r - r);
        N.dot(displacement(b, R_B) - displacement(a, R_A))
    };
    let dt = 1e-6;
    assert!((speed - (gap(dt) - gap(-dt)) / (2. * dt)).abs() < 1e-9);
}

#[test]
fn normal_speed_cancels_large_common_translation_before_projection() {
    let n = Vec3::new(2., 2., 1.) / 3.;
    let a = U {
        linear: Vec3::splat(1e16),
        ..U::default()
    };
    let b = U {
        linear: a.linear + Vec3::new(-4., 2., 0.),
        ..a
    };
    assert_eq!(contact_normal_velocity(n, -n, n, [a, b]), -4. / 3.);

    // Adding this spin to either absolute point velocity would round it away.
    let spinning = U {
        angular: 1e-13 * Vec3::Z,
        ..a
    };
    let speed = contact_normal_velocity(Vec3::X, -Vec3::X, Vec3::Y, [spinning, a]);
    assert_eq!(speed, -1e-13);
}

#[test]
fn transpose_gives_linear_and_angular_impulses_in_body_order() {
    let j = contact_jacobian(R_A, R_B, N);
    let lambda = 2.5;
    let actual: [f64; 12] = j.transpose() * [lambda];
    let p = N * lambda;
    let expected = [-p, R_A.cross(-p), p, R_B.cross(p)];
    let (blocks, _) = actual.as_chunks::<3>();
    for (&block, impulse) in blocks.iter().zip(expected) {
        assert!(Vec3::from_array(block).abs_diff_eq(impulse, 1e-12));
    }
}

#[test]
fn transpose_accumulates_both_contacts_on_the_middle_body() {
    let ab = contact_jacobian(R_A, R_B, Vec3::X);
    let bc = contact_jacobian(R_A, R_B, Vec3::Y);
    let mut rows = [[0.; 18]; 2];
    rows[0][..12].copy_from_slice(&ab.0[0]);
    rows[1][6..].copy_from_slice(&bc.0[0]);

    let impulses = Matrix(rows).transpose() * [2., 3.];
    let (blocks, _) = impulses.as_chunks::<3>();
    let p = 2. * Vec3::X;
    let q = 3. * Vec3::Y;
    assert_eq!(blocks[2], (p - q).to_array());
    assert_eq!(blocks[3], (R_B.cross(p) - R_A.cross(q)).to_array());
}

#[test]
fn arbitrary_row_dots_all_four_velocity_blocks() {
    let row = Matrix([[1., 2., 3., 4., 5., 6., 7., 8., 9., 10., 11., 12.]]);
    let a = U {
        linear: Vec3::X,
        angular: Vec3::Y,
    };
    let b = U {
        linear: Vec3::Z,
        angular: -Vec3::X,
    };
    assert_eq!(row * [a, b], 1. + 5. + 9. - 10.);
}

#[test]
#[should_panic(expected = "r_a")]
fn invalid_contact_offset_is_rejected_at_construction() {
    contact_jacobian(Vec3::new(f64::NAN, 0., 0.), R_B, N);
}

#[test]
#[should_panic(expected = "r_b cross normal overflow")]
fn finite_offsets_cannot_produce_an_infinite_jacobian() {
    let arm = Vec3::new(f64::MAX, -f64::MAX, 0.);
    contact_jacobian(R_A, arm, (Vec3::X + Vec3::Y).normalize());
}

#[test]
#[should_panic(expected = "invalid velocity B")]
fn normal_speed_identifies_the_invalid_body() {
    let bad = U {
        angular: Vec3::NAN,
        ..U::default()
    };
    contact_normal_velocity(R_A, R_B, N, [U::default(), bad]);
}
