use physics_lab::{
    Pose, Rotation, Vec3,
    broad_phase::{BruteForce, SweepAndPrune},
    collision::CollisionPipeline,
    scenes,
    solver::{FreeFlight, Pgs, Solver},
    world::{Body, BodyId, ColliderId, DistanceJoint, World},
};

const DT: f64 = 1. / 120.;
const GRAVITY: Vec3 = Vec3::new(0., -9.81, 0.);

fn collision() -> CollisionPipeline {
    CollisionPipeline::new(Box::<SweepAndPrune>::default(), 0.02)
}

fn assert_finite(world: &World) {
    for body in world.bodies() {
        assert!(body.pose.translation.is_finite());
        assert!(body.pose.rotation.is_finite());
        assert!(body.linear_velocity.is_finite());
        assert!(body.angular_velocity.is_finite());
        assert!((body.pose.rotation.length_squared() - 1.).abs() < 1e-12);
    }
}

fn joint_error(world: &World) -> f64 {
    world.joints().iter().fold(0_f64, |error, joint| {
        let a = world.body(joint.a).pose.transform_point(joint.local_a);
        let b = world.body(joint.b).pose.transform_point(joint.local_b);
        error.max(((b - a).length() - joint.length).abs())
    })
}

#[test]
fn gravity_falls_onto_ground_and_stays_at_rest() {
    let mut world = scenes::stack(1);
    world.body_mut(BodyId(1)).pose.translation.y = 3.;
    let fixed_pose = world.body(BodyId(0)).pose;
    let mut solver = Pgs::default();
    let mut collision = collision();
    let mut peak_penetration = 0_f64;
    for _ in 0..600 {
        solver.step(&mut world, &mut collision, DT, GRAVITY);
        assert_eq!(collision.stats.unsupported, 0);
        for contact in &collision.contacts {
            peak_penetration = peak_penetration.max(-contact.separation);
        }
        assert_finite(&world);
    }
    let body = world.body(BodyId(1));
    println!(
        "drop: y={}, speed={}, peak_penetration={peak_penetration}",
        body.pose.translation.y,
        body.linear_velocity.length()
    );
    assert!((body.pose.translation.y - 0.5).abs() < 0.003);
    assert!(body.linear_velocity.length() < 0.001);
    assert!(peak_penetration < 0.02);
    assert_eq!(world.body(BodyId(0)).pose, fixed_pose);
}

#[test]
fn five_box_stack_remains_ordered_with_small_penetration() {
    let mut world = scenes::stack(5);
    let mut solver = Pgs::default();
    let mut collision = collision();
    let mut peak_penetration = 0_f64;
    for _ in 0..600 {
        solver.step(&mut world, &mut collision, DT, GRAVITY);
        assert_finite(&world);
        assert_eq!(collision.stats.unsupported, 0);
        for contact in &collision.contacts {
            peak_penetration = peak_penetration.max(-contact.separation);
        }
    }
    println!("stack: peak_penetration={peak_penetration}");
    assert!(peak_penetration < 0.01);
    for (index, body) in world.bodies().iter().enumerate().skip(1) {
        assert!((body.pose.translation.y - (index as f64 - 0.5)).abs() < 0.03);
        assert!(body.pose.translation.x.abs() < 0.03);
        assert!(body.pose.translation.z.abs() < 0.03);
        assert!(body.linear_velocity.length() < 0.03);
    }
}

#[test]
fn free_flight_matches_semi_implicit_euler_and_passes_through_ground() {
    let mut world = scenes::stack(1);
    let initial_y = world.body(BodyId(1)).pose.translation.y;
    let mut solver = FreeFlight;
    let mut collision = collision();
    let mut saw_contact = false;
    let steps = 120;
    for _ in 0..steps {
        solver.step(&mut world, &mut collision, DT, GRAVITY);
        saw_contact |= !collision.contacts.is_empty();
    }
    let body = world.body(BodyId(1));
    let n = steps as f64;
    let expected_y = initial_y + GRAVITY.y * DT * DT * n * (n + 1.) / 2.;
    assert!((body.pose.translation.y - expected_y).abs() < 1e-12);
    assert!((body.linear_velocity.y - GRAVITY.y * DT * n).abs() < 1e-12);
    assert!(body.pose.translation.y < -4.);
    assert!(
        saw_contact,
        "FreeFlight still invokes the shared narrow phase"
    );
    assert_finite(&world);
}

#[test]
fn solver_swap_uses_the_same_world_and_narrow_phase_contract() {
    let mut world = scenes::stack(1);
    world.body_mut(BodyId(1)).pose.translation.y = 0.5;
    let mut collision = collision();
    let mut solver: Box<dyn Solver> = Box::new(FreeFlight);
    solver.step(&mut world, &mut collision, DT, Vec3::ZERO);
    let free_contacts = collision.contacts.clone();
    assert!(!free_contacts.is_empty());
    solver = Box::<Pgs>::default();
    solver.step(&mut world, &mut collision, DT, GRAVITY);
    assert_eq!(world.bodies().len(), 2);
    assert_eq!(world.colliders().len(), 2);
    assert_eq!(world.collider(ColliderId(1)).body, BodyId(1));
    assert_eq!(free_contacts.len(), collision.contacts.len());
    for (a, b) in free_contacts.iter().zip(&collision.contacts) {
        assert_eq!(a.pair, b.pair);
        assert_eq!(a.point_a, b.point_a);
        assert_eq!(a.point_b, b.point_b);
        assert_eq!(a.normal, b.normal);
        assert_eq!(a.separation, b.separation);
    }
    assert!(world.body(BodyId(1)).linear_velocity.y.abs() < 0.001);
}

fn slide(friction: f64) -> (f64, f64) {
    let mut world = scenes::stack(1);
    world.body_mut(BodyId(1)).pose.translation.y = 0.5;
    world.body_mut(BodyId(1)).linear_velocity.x = 2.;
    for id in [ColliderId(0), ColliderId(1)] {
        world.collider_mut(id).material.friction = friction;
    }
    let mut solver = Pgs::default();
    let mut collision = collision();
    for _ in 0..120 {
        solver.step(&mut world, &mut collision, DT, GRAVITY);
        assert_finite(&world);
    }
    let body = world.body(BodyId(1));
    (body.pose.translation.x, body.linear_velocity.x)
}

#[test]
fn coulomb_friction_slows_a_sliding_box() {
    let frictionless = slide(0.);
    let rough = slide(0.5);
    println!("slide: frictionless={frictionless:?}, rough={rough:?}");
    assert!((frictionless.1 - 2.).abs() < 1e-10);
    assert!((frictionless.0 - 2.).abs() < 1e-10);
    assert!(rough.1.abs() < 0.01);
    assert!(rough.0 > 0.1 && rough.0 < 0.8);
}

#[test]
fn off_center_contact_generates_angular_response() {
    let mut world = scenes::stack(1);
    let body = world.body_mut(BodyId(1));
    body.pose.translation.y = 0.6;
    body.pose.rotation = Rotation::from_scaled_axis(Vec3::Z * 0.3);
    body.linear_velocity.y = -2.;
    let mut collision = collision();
    Pgs::default().step(&mut world, &mut collision, DT, Vec3::ZERO);
    assert!(!collision.contacts.is_empty());
    let body = world.body(BodyId(1));
    println!("off-center impact: omega={:?}", body.angular_velocity);
    assert!(body.angular_velocity.z < -0.2);
    assert!(body.linear_velocity.y > -2.);
    assert_finite(&world);
}

#[test]
fn restitution_bounces_fast_impacts_and_suppresses_slow_jitter() {
    let impact = |speed: f64, restitution: f64| {
        let mut world = scenes::stack(1);
        world.body_mut(BodyId(1)).pose.translation.y = 0.5;
        world.body_mut(BodyId(1)).linear_velocity.y = -speed;
        for id in [ColliderId(0), ColliderId(1)] {
            let material = &mut world.collider_mut(id).material;
            material.friction = 0.;
            material.restitution = restitution;
        }
        Pgs::default().step(&mut world, &mut collision(), DT, Vec3::ZERO);
        world.body(BodyId(1)).linear_velocity.y
    };
    assert!(impact(2., 0.).abs() < 1e-6);
    assert!((impact(2., 1.) - 2.).abs() < 1e-6);
    assert!(impact(0.5, 1.).abs() < 1e-6);
}

#[test]
fn distance_joint_controls_single_pendulum_error() {
    let mut world = scenes::chain(1);
    let mut collision = collision();
    let mut solver = Pgs::default();
    let mut peak_error = 0_f64;
    for _ in 0..1200 {
        solver.step(&mut world, &mut collision, DT, GRAVITY);
        peak_error = peak_error.max(joint_error(&world));
        assert_finite(&world);
    }
    println!("single joint: peak_error={peak_error}");
    assert!(peak_error < 0.01);
    assert_eq!(
        world.body(BodyId(0)).pose.translation,
        Vec3::new(0., 5., 0.)
    );
}

#[test]
fn off_center_joint_anchor_uses_angular_effective_mass() {
    let mut world = World::default();
    let fixed = world.add_body(Body::fixed(Pose::IDENTITY));
    let moving = world.add_body(Body::dynamic(
        Pose::from_translation(Vec3::X),
        1.,
        Vec3::ONE,
    ));
    world.body_mut(moving).linear_velocity = -Vec3::Y;
    world.add_joint(DistanceJoint {
        a: fixed,
        b: moving,
        local_a: Vec3::ZERO,
        local_b: Vec3::new(-0.5, 0.5, 0.),
        length: 0.5_f64.sqrt(),
    });
    Pgs::default().step(&mut world, &mut collision(), DT, Vec3::ZERO);
    let body = world.body(moving);
    assert!((body.linear_velocity - Vec3::new(1. / 3., -2. / 3., 0.)).length() < 1e-12);
    assert!((body.angular_velocity - Vec3::new(0., 0., -1. / 3.)).length() < 1e-12);
}

#[test]
fn twenty_link_chain_is_reproducible_with_nxn_and_sap() {
    let initial = scenes::chain(20);
    let mut nxn_world = initial.clone();
    let mut sap_world = initial;
    let mut nxn = CollisionPipeline::new(Box::new(BruteForce), 0.02);
    let mut sap = collision();
    let mut nxn_solver = Pgs {
        iterations: 40,
        ..Pgs::default()
    };
    let mut sap_solver = Pgs {
        iterations: 40,
        ..Pgs::default()
    };
    let mut peak_error = 0_f64;
    for _ in 0..600 {
        nxn_solver.step(&mut nxn_world, &mut nxn, DT, GRAVITY);
        sap_solver.step(&mut sap_world, &mut sap, DT, GRAVITY);
        peak_error = peak_error.max(joint_error(&sap_world));
        assert_finite(&sap_world);
        assert_eq!(nxn.pairs(), sap.pairs());
        assert_eq!(nxn.stats.unsupported, 0);
        assert_eq!(sap.stats.unsupported, 0);
        for (a, b) in nxn_world.bodies().iter().zip(sap_world.bodies()) {
            assert_eq!(a.pose, b.pose);
            assert_eq!(a.linear_velocity, b.linear_velocity);
            assert_eq!(a.angular_velocity, b.angular_velocity);
        }
    }
    // This is a regression bound for this exact local-PGS setup, not a
    // high-accuracy claim. Long chains exhibit substantial transient stretch.
    println!("20-link chain, dt=1/120, 600 steps, 40 iterations: peak_error={peak_error}");
    assert!(peak_error < 0.2);
}

#[test]
fn zero_length_joint_constrains_all_anchor_velocity_components() {
    let mut world = World::default();
    let fixed = world.add_body(Body::fixed(Pose::IDENTITY));
    let moving = world.add_body(Body::dynamic(Pose::IDENTITY, 1., Vec3::ONE));
    world.body_mut(moving).linear_velocity = Vec3::new(1., -2., 3.);
    world.add_joint(DistanceJoint {
        a: fixed,
        b: moving,
        local_a: Vec3::ZERO,
        local_b: Vec3::ZERO,
        length: 0.,
    });
    Pgs::default().step(&mut world, &mut collision(), DT, GRAVITY);
    assert!(world.body(moving).linear_velocity.length() < 1e-12);
    assert!(joint_error(&world) < 1e-12);
}

#[test]
fn coincident_positive_length_joint_separates_deterministically() {
    let mut world = World::default();
    let fixed = world.add_body(Body::fixed(Pose::IDENTITY));
    let moving = world.add_body(Body::dynamic(Pose::IDENTITY, 1., Vec3::ONE));
    world.add_joint(DistanceJoint {
        a: fixed,
        b: moving,
        local_a: Vec3::ZERO,
        local_b: Vec3::ZERO,
        length: 1.,
    });
    let mut collision = collision();
    let mut solver = Pgs::default();
    for _ in 0..120 {
        solver.step(&mut world, &mut collision, DT, Vec3::ZERO);
    }
    assert!((world.body(moving).pose.translation.x - 1.).abs() < 1e-10);
    assert!(joint_error(&world) < 1e-10);
    assert_finite(&world);
}

#[test]
#[should_panic]
fn pgs_rejects_invalid_stabilization() {
    Pgs {
        stabilization: f64::NAN,
        ..Pgs::default()
    }
    .step(&mut World::default(), &mut collision(), DT, GRAVITY);
}
