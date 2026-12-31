use physics_lab::{
    Pose, Rotation, SharedShape, Vec3, scenes,
    world::{Body, BodyId, DistanceJoint, Material, World},
};

#[test]
fn stable_handles_and_multiple_colliders_do_not_change_body_identity() {
    let mut world = World::default();
    let first = world.add_body(Body::fixed(Pose::IDENTITY));
    let collider = world.add_collider(
        first,
        Pose::IDENTITY,
        SharedShape::ball(1.),
        Material::default(),
    );
    for i in 0..100 {
        scenes::box_body(
            &mut world,
            Vec3::new(i as f64, 2., 0.),
            Vec3::splat(0.5),
            1.,
        );
    }
    let offset = Pose::from_translation(Vec3::new(0., 3., 0.));
    let second = world.add_collider(first, offset, SharedShape::ball(0.5), Material::default());
    assert_eq!(first, BodyId(0));
    assert_eq!(world.collider(collider).body, first);
    assert_eq!(world.collider(second).body, first);
    assert_eq!(world.bodies().len(), 101);
    assert_eq!(world.colliders().len(), 102);
    assert_eq!(
        world.collider_pose(world.collider(second)).translation,
        Vec3::new(0., 3., 0.)
    );
    let cloned = world.clone();
    assert_eq!(cloned.collider(second).body, first);
    assert_eq!(cloned.validate(), Ok(()));
}

#[test]
fn off_center_impulse_uses_rotated_principal_inertia() {
    let mut body = Body::dynamic(
        Pose::from_parts(
            Vec3::ZERO,
            Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2),
        ),
        2.,
        Vec3::new(2., 4., 8.),
    );
    assert!((body.inv_inertia_world(Vec3::X) - Vec3::X / 4.).length() < 1e-12);
    assert!((body.inv_inertia_world(Vec3::Y) - Vec3::Y / 2.).length() < 1e-12);
    body.impulse(Vec3::X, Vec3::Y * 2.);
    assert!((body.linear_velocity - Vec3::Y).length() < 1e-12);
    assert!((body.angular_velocity - Vec3::Z / 4.).length() < 1e-12);
    assert!((body.point_velocity(Vec3::X) - Vec3::Y * 1.25).length() < 1e-12);
}

#[test]
fn static_body_is_unchanged_by_gravity_impulses_and_integration() {
    let mut world = World::default();
    let id = world.add_body(Body::fixed(Pose::from_translation(Vec3::new(1., 2., 3.))));
    let before = world.body(id).clone();
    world.kick(Vec3::new(0., -9.81, 0.), 0.1);
    world.body_mut(id).impulse(Vec3::X, Vec3::new(1., 2., 3.));
    world.drift(0.1);
    assert_eq!(world.body(id).pose, before.pose);
    assert_eq!(world.body(id).linear_velocity, Vec3::ZERO);
    assert_eq!(world.body(id).angular_velocity, Vec3::ZERO);
}

#[test]
fn validation_catches_invalid_experimental_mutations() {
    let mut world = scenes::stack(1);
    assert_eq!(world.validate(), Ok(()));
    world.body_mut(BodyId(1)).angular_velocity.x = f64::NAN;
    assert!(world.validate().is_err());
    world.body_mut(BodyId(1)).angular_velocity = Vec3::ZERO;
    world.body_mut(BodyId(1)).pose.rotation = Rotation::from_xyzw(0., 0., 0., 2.);
    assert!(world.validate().is_err());
    world.body_mut(BodyId(1)).pose.rotation = Rotation::IDENTITY;
    world.collider_mut(physics_lab::world::ColliderId(0)).body = BodyId(999);
    assert!(world.validate().is_err());
}

#[test]
#[should_panic(expected = "inverse mass and inertia")]
fn reciprocal_overflow_is_rejected_at_construction() {
    Body::dynamic(Pose::IDENTITY, 1e-320, Vec3::ONE);
}

#[test]
#[should_panic(expected = "invalid distance joint")]
fn nonfinite_joint_anchor_is_rejected() {
    let mut world = scenes::stack(1);
    world.add_joint(DistanceJoint {
        a: BodyId(0),
        b: BodyId(1),
        local_a: Vec3::splat(f64::NAN),
        local_b: Vec3::ZERO,
        length: 1.,
    });
}

#[test]
fn scene_geometry_is_deterministic_and_uses_fixed_anchor_or_floor() {
    for (world, dynamics, joints) in [(scenes::stack(5), 5, 0), (scenes::chain(20), 20, 20)] {
        assert_eq!(world.bodies().len(), dynamics + 1);
        assert_eq!(world.colliders().len(), dynamics + 1);
        assert_eq!(world.joints().len(), joints);
        assert!(!world.body(BodyId(0)).is_dynamic());
        assert!(world.bodies()[1..].iter().all(Body::is_dynamic));
        assert_eq!(world.validate(), Ok(()));
    }
}
