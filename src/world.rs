use crate::{Pose, Rotation, SharedShape, Vec3};

fn valid_pose(pose: Pose) -> bool {
    pose.translation.is_finite() && pose.rotation.is_finite() && pose.rotation.is_normalized()
}

fn valid_body(body: &Body) -> bool {
    valid_pose(body.pose)
        && body.linear_velocity.is_finite()
        && body.angular_velocity.is_finite()
        && body.inverse_mass.is_finite()
        && body.inverse_mass >= 0.
        && body.inverse_inertia.is_finite()
        && if body.is_dynamic() {
            body.inverse_inertia.min_element() > 0.
        } else {
            body.inverse_inertia == Vec3::ZERO
                && body.linear_velocity == Vec3::ZERO
                && body.angular_velocity == Vec3::ZERO
        }
}

fn valid_material(material: Material) -> bool {
    material.friction.is_finite()
        && material.friction >= 0.
        && (0. ..=1.).contains(&material.restitution)
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BodyId(pub usize);
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ColliderId(pub usize);
#[derive(Clone, Debug)]
pub struct Body {
    pub pose: Pose,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub inverse_mass: f64,
    /// Principal inverse inertia in the local body frame, whose origin is the COM.
    pub inverse_inertia: Vec3,
}
impl Body {
    pub fn fixed(pose: Pose) -> Self {
        assert!(
            valid_pose(pose),
            "body pose must be finite with a unit rotation"
        );
        Self {
            pose,
            linear_velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            inverse_mass: 0.,
            inverse_inertia: Vec3::ZERO,
        }
    }
    pub fn dynamic(pose: Pose, mass: f64, principal_inertia: Vec3) -> Self {
        assert!(
            mass.is_finite()
                && mass > 0.
                && principal_inertia.is_finite()
                && principal_inertia.min_element() > 0.
        );
        let body = Self {
            inverse_mass: 1. / mass,
            inverse_inertia: principal_inertia.recip(),
            ..Self::fixed(pose)
        };
        assert!(
            valid_body(&body),
            "inverse mass and inertia must be finite and positive"
        );
        body
    }
    pub fn is_dynamic(&self) -> bool {
        self.inverse_mass > 0.
    }
    pub fn inv_inertia_world(&self, v: Vec3) -> Vec3 {
        self.pose.rotation * (self.inverse_inertia * (self.pose.rotation.inverse() * v))
    }
    pub fn point_velocity(&self, p: Vec3) -> Vec3 {
        self.linear_velocity + self.angular_velocity.cross(p - self.pose.translation)
    }
    pub fn impulse(&mut self, p: Vec3, j: Vec3) {
        self.linear_velocity += j * self.inverse_mass;
        self.angular_velocity += self.inv_inertia_world((p - self.pose.translation).cross(j));
    }
    pub fn integrate(&mut self, dt: f64) {
        if self.is_dynamic() {
            self.pose.translation += dt * self.linear_velocity;
            self.pose.rotation = (Rotation::from_scaled_axis(dt * self.angular_velocity)
                * self.pose.rotation)
                .normalize();
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Material {
    pub friction: f64,
    pub restitution: f64,
}
impl Default for Material {
    fn default() -> Self {
        Self {
            friction: 0.5,
            restitution: 0.,
        }
    }
}
#[derive(Clone)]
pub struct Collider {
    pub body: BodyId,
    pub local_pose: Pose,
    pub shape: SharedShape,
    pub material: Material,
    pub group: u32,
    pub mask: u32,
}
#[derive(Clone, Copy, Debug)]
pub struct DistanceJoint {
    pub a: BodyId,
    pub b: BodyId,
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub length: f64,
}
/// Append-only stable handles in v0.1; no solver-specific data live here.
/// IDs belong to this world (or its clone), and are never reused. Direct mutation
/// must preserve the invariants checked by `validate`.
#[derive(Default, Clone)]
pub struct World {
    bodies: Vec<Body>,
    colliders: Vec<Collider>,
    joints: Vec<DistanceJoint>,
}
impl World {
    pub fn add_body(&mut self, b: Body) -> BodyId {
        assert!(valid_body(&b), "invalid body state");
        let id = BodyId(self.bodies.len());
        self.bodies.push(b);
        id
    }
    pub fn add_collider(
        &mut self,
        body: BodyId,
        local_pose: Pose,
        shape: SharedShape,
        material: Material,
    ) -> ColliderId {
        assert!(body.0 < self.bodies.len() && valid_pose(local_pose) && valid_material(material));
        let id = ColliderId(self.colliders.len());
        self.colliders.push(Collider {
            body,
            local_pose,
            shape,
            material,
            group: 1,
            mask: u32::MAX,
        });
        id
    }
    pub fn add_joint(&mut self, j: DistanceJoint) {
        assert!(self.valid_joint(&j), "invalid distance joint");
        self.joints.push(j);
    }
    fn valid_joint(&self, j: &DistanceJoint) -> bool {
        j.a != j.b
            && j.a.0 < self.bodies.len()
            && j.b.0 < self.bodies.len()
            && j.local_a.is_finite()
            && j.local_b.is_finite()
            && j.length.is_finite()
            && j.length >= 0.
    }
    /// Validate storage and finite physical state after direct experimental edits.
    /// Shape dimensions and correspondence between collider geometry and inertia
    /// remain the caller's responsibility.
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.bodies.iter().any(|body| !valid_body(body)) {
            return Err("invalid body state");
        }
        if self.colliders.iter().any(|collider| {
            collider.body.0 >= self.bodies.len()
                || !valid_pose(collider.local_pose)
                || !valid_material(collider.material)
        }) {
            return Err("invalid collider state");
        }
        if self.joints.iter().any(|joint| !self.valid_joint(joint)) {
            return Err("invalid distance joint");
        }
        Ok(())
    }
    pub fn body(&self, id: BodyId) -> &Body {
        &self.bodies[id.0]
    }
    pub fn body_mut(&mut self, id: BodyId) -> &mut Body {
        &mut self.bodies[id.0]
    }
    pub fn collider(&self, id: ColliderId) -> &Collider {
        &self.colliders[id.0]
    }
    pub fn collider_mut(&mut self, id: ColliderId) -> &mut Collider {
        &mut self.colliders[id.0]
    }
    pub fn bodies(&self) -> &[Body] {
        &self.bodies
    }
    pub fn bodies_mut(&mut self) -> &mut [Body] {
        &mut self.bodies
    }
    pub fn colliders(&self) -> &[Collider] {
        &self.colliders
    }
    pub fn joints(&self) -> &[DistanceJoint] {
        &self.joints
    }
    pub fn collider_pose(&self, c: &Collider) -> Pose {
        self.body(c.body).pose * c.local_pose
    }
    pub fn kick(&mut self, gravity: Vec3, dt: f64) {
        assert!(gravity.is_finite() && dt.is_finite() && dt > 0.);
        for b in &mut self.bodies {
            if b.is_dynamic() {
                b.linear_velocity += gravity * dt;
            }
        }
    }
    pub fn drift(&mut self, dt: f64) {
        assert!(dt.is_finite() && dt > 0.);
        for b in &mut self.bodies {
            b.integrate(dt);
        }
    }
}
