//! Rigid-body kinematics from [Andrews & Erleben, SIGGRAPH 2021](https://siggraphcontact.github.io/assets/files/SIGGRAPH21_friction_contact_notes.pdf).
//! All velocities and contact offsets use world coordinates. Packed `q` and
//! `qdot` put the scalar first (wxyz) as in (73). glam's `Quat` uses xyzw.
//!
//! Physical operations require finite inputs and results. They panic on invalid
//! data unless using a `try_` method. Raw matrix/array products follow IEEE 754.
//! For contact decisions use [contact_normal_velocity] to cancel common motion
//! before projecting. A general [J] product can lose small relative velocities.
//!
//! ```
//! use math::{Q, Quat, U, Vec3, contact_jacobian, contact_normal_velocity};
//! let q = Q::new(Vec3::ZERO, Quat::IDENTITY);
//! let u = U { linear: Vec3::X, angular: Vec3::Z };
//! let qdot = q.h() * u;
//! assert_eq!(qdot.orientation, [0., 0., 0., 0.5]);
//! let next = q.integrate(u, 0.01);
//! assert!(next.orientation().is_normalized());
//!
//! let pair = [u, U::default()];
//! let speed = contact_normal_velocity(Vec3::X, -Vec3::X, Vec3::X, pair);
//! assert_eq!(speed, -1.); // A approaches stationary B.
//! assert_eq!(contact_jacobian(Vec3::X, -Vec3::X, Vec3::X) * pair, speed);
//! ```

mod matrix;

pub use glam::{DMat3 as Mat3, DMat4 as Mat4, DQuat as Quat, DVec3 as Vec3};
pub use matrix::Matrix;
use std::ops::Mul;

/// Generalized position (71), with a unit rotation from body to world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Q {
    pub position: Vec3,
    orientation: Quat,
}

/// Seven rates. The quaternion derivative (wxyz) can be zero and is never normalized.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct QDot {
    pub position: Vec3,
    pub orientation: [f64; 4],
}

/// Six generalized velocities at the center of mass, ordered (v, ω).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct U {
    pub linear: Vec3,
    pub angular: Vec3,
}

/// One diagonal body block of the kinematic map (74).
pub type H = Matrix<7, 6>;
/// One normal contact row (17), acting on (v_A, ω_A, v_B, ω_B).
pub type J = Matrix<1, 12>;

impl Q {
    /// Normalizes the input. Panics on non-finite data or a zero quaternion.
    pub fn new(position: Vec3, orientation: Quat) -> Self {
        Self::try_new(position, orientation).expect("invalid pose")
    }

    /// Check external pose data before normalization.
    pub fn try_new(position: Vec3, orientation: Quat) -> Result<Self, &'static str> {
        if !position.is_finite() {
            return Err("position must be finite");
        }
        // Scale before squaring to avoid overflow and underflow in the norm.
        let scale = glam::DVec4::from(orientation).abs().max_element();
        if !orientation.is_finite() || scale == 0. {
            return Err("orientation must be finite and nonzero");
        }
        Ok(Self {
            position,
            orientation: (orientation / scale).normalize(),
        })
    }

    pub fn orientation(self) -> Quat {
        self.orientation
    }

    pub fn to_array(self) -> [f64; 7] {
        let [px, py, pz] = self.position.to_array();
        let [x, y, z, w] = self.orientation.to_array();
        [px, py, pz, w, x, y, z]
    }

    /// Equation (73) gives dQ/dt = ½ (0, ω_world) ⊗ Q, with ω on the left.
    #[inline]
    pub fn hi(self) -> Matrix<4, 3> {
        let [x, y, z, w] = (self.orientation * 0.5).to_array();
        Matrix([[-x, -y, -z], [w, z, -y], [-z, w, x], [y, -x, w]])
    }

    /// H(q) = diag(I₃, Hᵢ). Multiplying by [U] produces [QDot].
    pub fn h(self) -> H {
        let mut rows = [[0.; 6]; 7];
        for (i, row) in rows[..3].iter_mut().enumerate() {
            row[i] = 1.;
        }
        for (row, rotation) in rows[3..].iter_mut().zip(self.hi().0) {
            row[3..].copy_from_slice(&rotation);
        }
        Matrix(rows)
    }

    /// Apply the two diagonal blocks of H directly, without materializing H.
    #[inline]
    pub fn try_qdot(self, u: U) -> Result<QDot, &'static str> {
        if !self.position.is_finite() {
            return Err("position must be finite");
        }
        u.validate()?;
        Ok(QDot {
            position: u.linear,
            orientation: self.hi() * u.angular.to_array(),
        })
    }

    /// Euler step (75) followed by normalization. Panics if [Self::try_integrate] fails.
    #[must_use]
    pub fn integrate(self, u: U, dt: f64) -> Self {
        self.try_integrate(u, dt).expect("invalid integration step")
    }

    /// Accepts any finite signed step. Rejects invalid inputs and overflow.
    pub fn try_integrate(self, u: U, dt: f64) -> Result<Self, &'static str> {
        if !dt.is_finite() {
            return Err("dt must be finite");
        }
        let qdot = self.try_qdot(u)?;
        let [w, x, y, z] = qdot.orientation;
        let position = qdot.position.mul_add(Vec3::splat(dt), self.position);
        let orientation = self.orientation + Quat::from_xyzw(x, y, z, w) * dt;
        if !position.is_finite() {
            return Err("integrated position overflow");
        }
        if !orientation.is_finite() {
            return Err("integrated orientation overflow");
        }
        Self::try_new(position, orientation)
    }
}

impl QDot {
    pub fn to_array(self) -> [f64; 7] {
        let [vx, vy, vz] = self.position.to_array();
        let [w, x, y, z] = self.orientation;
        [vx, vy, vz, w, x, y, z]
    }
}

impl U {
    /// Check both velocity components, including after direct field updates.
    #[inline]
    pub fn validate(self) -> Result<(), &'static str> {
        if !self.linear.is_finite() {
            return Err("linear velocity must be finite");
        }
        if !self.angular.is_finite() {
            return Err("angular velocity must be finite");
        }
        Ok(())
    }

    /// World velocity at an offset from the center of mass, as in (15).
    pub fn point_velocity(self, offset: Vec3) -> Vec3 {
        self.validate().expect("invalid point velocity input");
        assert!(offset.is_finite(), "offset must be finite");
        let velocity = self.linear + self.angular.cross(offset);
        assert!(velocity.is_finite(), "point velocity overflow");
        velocity
    }

    pub fn to_array(self) -> [f64; 6] {
        let [vx, vy, vz] = self.linear.to_array();
        let [wx, wy, wz] = self.angular.to_array();
        [vx, vy, vz, wx, wy, wz]
    }
}

impl Mul<U> for H {
    type Output = QDot;

    fn mul(self, u: U) -> QDot {
        u.validate().expect("invalid H input");
        let product = self * u.to_array();
        assert!(
            product.into_iter().all(f64::is_finite),
            "non-finite H product"
        );
        let [vx, vy, vz, w, x, y, z] = product;
        QDot {
            position: Vec3::new(vx, vy, vz),
            orientation: [w, x, y, z],
        }
    }
}

/// Apply the 7N × 6N map (72–74) in order. Each body is checked when consumed.
#[inline]
pub fn apply_h(q: &[Q], u: &[U]) -> impl ExactSizeIterator<Item = QDot> {
    assert_eq!(q.len(), u.len(), "expected one velocity per body");
    q.iter().zip(u).enumerate().map(|(i, (q, &u))| {
        q.try_qdot(u)
            .unwrap_or_else(|err| panic!("body {i}: {err}"))
    })
}

fn check_contact(r_a: Vec3, r_b: Vec3, normal: Vec3) {
    assert!(r_a.is_finite(), "r_a must be finite");
    assert!(r_b.is_finite(), "r_b must be finite");
    assert!(
        normal.is_normalized(),
        "normal must be a finite unit vector"
    );
}

/// Normal velocity (14–15), positive for separation. Offsets and normal follow
/// [contact_jacobian]. Subtract translations before adding the angular terms.
/// No dead zone is applied. Choose any decision tolerance in relative speed units.
pub fn contact_normal_velocity(r_a: Vec3, r_b: Vec3, normal: Vec3, [a, b]: [U; 2]) -> f64 {
    check_contact(r_a, r_b, normal);
    a.validate().expect("invalid velocity A");
    b.validate().expect("invalid velocity B");
    let linear = b.linear - a.linear;
    let angular = b.angular.cross(r_b) - a.angular.cross(r_a);
    let speed = normal.dot(linear + angular);
    assert!(speed.is_finite(), "contact normal velocity overflow");
    speed
}

/// Normal Jacobian (13–17). Supply r = contact point − center of mass
/// for each body, and a unit normal from A to B. For the sign of the gap
/// rate prefer [contact_normal_velocity] over a dense row product.
pub fn contact_jacobian(r_a: Vec3, r_b: Vec3, normal: Vec3) -> J {
    check_contact(r_a, r_b, normal);
    let a = r_a.cross(normal);
    let b = r_b.cross(normal);
    assert!(a.is_finite(), "r_a cross normal overflow");
    assert!(b.is_finite(), "r_b cross normal overflow");
    Matrix([pack_pair([-normal, -a, normal, b])])
}

impl Mul<[U; 2]> for J {
    type Output = f64;

    fn mul(self, [a, b]: [U; 2]) -> f64 {
        a.validate().expect("invalid velocity A");
        b.validate().expect("invalid velocity B");
        let product = (self * pack_pair([a.linear, a.angular, b.linear, b.angular]))[0];
        assert!(product.is_finite(), "non-finite J product");
        product
    }
}

fn pack_pair(blocks: [Vec3; 4]) -> [f64; 12] {
    std::array::from_fn(|i| blocks[i / 3][i % 3])
}
