use physics_lab::{
    Pose, Rotation, SharedShape, Vec3,
    broad_phase::{BroadPhase, BruteForce, Pair, Proxy, SweepAndPrune},
    collision::{CollisionPipeline, Contact},
    scenes,
    world::{Body, BodyId, ColliderId, Material, World},
};

fn pipeline(sap: bool) -> CollisionPipeline {
    CollisionPipeline::new(
        if sap {
            Box::new(SweepAndPrune::default())
        } else {
            Box::new(BruteForce)
        },
        0.02,
    )
}

fn assert_vec(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).length() < 1e-9,
        "{actual:?} != {expected:?}"
    );
}

fn assert_contacts(a: &[Contact], b: &[Contact]) {
    assert_eq!(a.len(), b.len());
    for (a, b) in a.iter().zip(b) {
        assert_eq!(a.pair, b.pair);
        assert_eq!((a.a, a.b), (b.a, b.b));
        assert_vec(a.point_a, b.point_a);
        assert_vec(a.point_b, b.point_b);
        assert_vec(a.normal, b.normal);
        assert!((a.separation - b.separation).abs() < 1e-9);
        assert_eq!((a.friction, a.restitution), (b.friction, b.restitution));
    }
}

fn ball(w: &mut World, pos: Vec3, dynamic: bool) -> (BodyId, ColliderId) {
    let body = w.add_body(if dynamic {
        Body::dynamic(Pose::from_translation(pos), 1.0, Vec3::splat(0.4))
    } else {
        Body::fixed(Pose::from_translation(pos))
    });
    let collider = w.add_collider(
        body,
        Pose::IDENTITY,
        SharedShape::ball(1.0),
        Material::default(),
    );
    (body, collider)
}

#[test]
fn nxn_and_sap_match_shuffled_aabbs_and_touching_endpoints() {
    // Deliberately non-spatial input ordering, exact x ties, all three axes, filters.
    let mut proxies: Vec<_> = (0..96)
        .map(|i| {
            let x = ((i * 37) % 17) as f64 * 0.25;
            let y = ((i * 13) % 11) as f64 * 0.3;
            let z = ((i * 7) % 5) as f64 * 0.5;
            Proxy {
                id: ColliderId(i),
                body: BodyId(i / 2),
                min: Vec3::new(x, y, z),
                max: Vec3::new(x + 0.5, y + 0.6, z + 0.5),
                dynamic: i % 3 != 0,
                group: 1 << (i % 3),
                mask: if i % 7 == 0 { 1 } else { u32::MAX },
            }
        })
        .collect();
    let mut nxn = BruteForce;
    let mut sap = SweepAndPrune::default();
    for _ in 0..4 {
        let (mut a, mut b) = (Vec::new(), Vec::new());
        nxn.candidates(&proxies, &mut a);
        sap.candidates(&proxies, &mut b);
        a.sort_unstable();
        b.sort_unstable();
        assert!(!a.is_empty());
        assert_eq!(a, b);
        assert_eq!(
            a.len(),
            a.iter().collect::<std::collections::BTreeSet<_>>().len()
        );
        proxies.rotate_left(17);
    }
    let mut p = proxies[0];
    p.id = ColliderId(1000);
    p.body = BodyId(1000);
    p.dynamic = true;
    p.group = 1;
    p.mask = u32::MAX;
    p.min = Vec3::ZERO;
    p.max = Vec3::ONE;
    let mut q = p;
    q.id = ColliderId(1001);
    q.body = BodyId(1001);
    q.min = Vec3::ONE;
    q.max = Vec3::splat(2.0);
    let mut out = Vec::new();
    sap.candidates(&[q, p], &mut out);
    assert_eq!(out, vec![Pair::new(p.id, q.id)]);
}

#[test]
fn scene_candidates_and_fixed_narrow_phase_match_after_motion_and_replacement() {
    for mut world in [scenes::stack(5), scenes::chain(20)] {
        let mut nxn = pipeline(false);
        let mut sap = pipeline(true);
        for frame in 0..90 {
            world.kick(Vec3::new(0.0, -9.81, 0.0), 1.0 / 120.0);
            world.drift(1.0 / 120.0);
            nxn.detect(&world);
            sap.detect(&world);
            assert_eq!(nxn.pairs(), sap.pairs(), "frame {frame}");
            assert_contacts(&nxn.contacts, &sap.contacts);
            assert_eq!(nxn.stats.unsupported, 0);
            assert_eq!(sap.stats.unsupported, 0);
        }
        let expected = nxn.contacts.clone();
        nxn.replace_broad_phase(Box::new(SweepAndPrune::default()));
        nxn.detect(&world);
        assert_contacts(&expected, &nxn.contacts);
        nxn.reset_cache();
        sap.reset_cache();
        nxn.detect(&world);
        sap.detect(&world);
        // Persistent manifolds can retain different valid features than a cold
        // query under deep overlap. Equal histories must still give equal results.
        assert_contacts(&nxn.contacts, &sap.contacts);
    }
}

#[test]
fn filters_remove_fixed_fixed_same_body_and_masked_pairs() {
    let mut w = World::default();
    let (_, fixed_a) = ball(&mut w, Vec3::ZERO, false);
    let (_, fixed_b) = ball(&mut w, Vec3::ZERO, false);
    let (dynamic, dynamic_a) = ball(&mut w, Vec3::ZERO, true);
    let dynamic_b = w.add_collider(
        dynamic,
        Pose::IDENTITY,
        SharedShape::ball(1.0),
        Material::default(),
    );
    let (_, masked) = ball(&mut w, Vec3::ZERO, true);
    w.collider_mut(masked).mask = 0;
    for sap in [false, true] {
        let mut c = pipeline(sap);
        c.detect(&w);
        assert_eq!(
            c.pairs(),
            &[
                Pair::new(fixed_a, dynamic_a),
                Pair::new(fixed_a, dynamic_b),
                Pair::new(fixed_b, dynamic_a),
                Pair::new(fixed_b, dynamic_b)
            ]
        );
        assert_eq!(c.contacts.len(), 4);
    }
    // Collision masks must agree in both directions.
    w.collider_mut(masked).mask = 1;
    w.collider_mut(masked).group = 2;
    w.collider_mut(dynamic_a).mask = 1;
    let mut c = pipeline(true);
    c.detect(&w);
    assert!(!c.pairs().contains(&Pair::new(dynamic_a, masked)));
}

#[test]
fn contact_points_normal_and_separation_obey_world_space_convention() {
    let mut w = World::default();
    let (_, a) = ball(&mut w, Vec3::ZERO, false);
    let (_, b) = ball(&mut w, Vec3::new(1.5, 0.0, 0.0), true);
    let mut c = pipeline(true);
    c.detect(&w);
    assert_eq!(c.contacts.len(), 1);
    let contact = c.contacts[0];
    assert_eq!(contact.pair, Pair::new(a, b));
    assert_vec(contact.normal, Vec3::X);
    assert_vec(contact.point_a, Vec3::X);
    assert_vec(contact.point_b, Vec3::new(0.5, 0.0, 0.0));
    assert!((contact.separation + 0.5).abs() < 1e-10);
    assert!(
        ((contact.point_b - contact.point_a).dot(contact.normal) - contact.separation).abs()
            < 1e-10
    );

    let transform = Pose {
        translation: Vec3::new(4.0, -3.0, 2.0),
        rotation: Rotation::from_scaled_axis(Vec3::new(0.4, -0.2, 0.7)),
    };
    for body in w.bodies_mut() {
        body.pose = transform * body.pose;
    }
    c.detect(&w);
    let moved = c.contacts[0];
    assert_vec(moved.point_a, transform.transform_point(contact.point_a));
    assert_vec(moved.point_b, transform.transform_point(contact.point_b));
    assert_vec(moved.normal, transform.rotation * contact.normal);
    assert!((moved.separation - contact.separation).abs() < 1e-10);
}

#[test]
fn rotated_collider_local_pose_and_compound_subshape_frames_are_respected() {
    let mut w = World::default();
    let root = Pose {
        translation: Vec3::new(3.0, 2.0, -1.0),
        rotation: Rotation::from_scaled_axis(Vec3::new(0.3, 0.6, -0.2)),
    };
    let local = Pose {
        translation: Vec3::new(0.5, 0.2, -0.4),
        rotation: Rotation::from_scaled_axis(Vec3::new(-0.2, 0.1, 0.5)),
    };
    let child = Pose {
        translation: Vec3::new(0.4, -0.3, 0.2),
        rotation: Rotation::from_scaled_axis(Vec3::new(0.2, 0.0, -0.3)),
    };
    let surface_frame = root * local * child;
    let fixed = w.add_body(Body::fixed(root));
    w.add_collider(
        fixed,
        local,
        SharedShape::compound(vec![(child, SharedShape::cuboid(1.0, 1.0, 1.0))]),
        Material::default(),
    );
    let dynamic = w.add_body(Body::dynamic(
        Pose::from_translation(surface_frame.transform_point(Vec3::new(1.4, 0.0, 0.0))),
        1.0,
        Vec3::ONE,
    ));
    w.add_collider(
        dynamic,
        Pose::IDENTITY,
        SharedShape::ball(0.5),
        Material::default(),
    );
    let mut c = pipeline(true);
    c.detect(&w);
    assert_eq!(c.stats.unsupported, 0);
    assert_eq!(c.contacts.len(), 1);
    let contact = c.contacts[0];
    assert_vec(contact.normal, surface_frame.rotation * Vec3::X);
    assert_vec(contact.point_a, surface_frame.transform_point(Vec3::X));
    assert_vec(
        contact.point_b,
        surface_frame.transform_point(Vec3::new(0.9, 0.0, 0.0)),
    );
    assert!((contact.separation + 0.1).abs() < 1e-9);
}

#[test]
fn cache_invalidates_when_collider_shape_is_replaced_or_mutated() {
    let mut w = World::default();
    let (_, a) = ball(&mut w, Vec3::ZERO, false);
    let (_, b) = ball(&mut w, Vec3::new(1.5, 0.0, 0.0), true);
    w.collider_mut(a).shape = SharedShape::compound(vec![
        (
            Pose::from_translation(Vec3::new(0.0, 0.25, 0.0)),
            SharedShape::ball(1.0),
        ),
        (
            Pose::from_translation(Vec3::new(0.0, -0.25, 0.0)),
            SharedShape::ball(1.0),
        ),
    ]);
    let mut c = pipeline(true);
    c.detect(&w);
    assert_eq!(c.contacts.len(), 2);
    w.collider_mut(a).shape = SharedShape::ball(1.0);
    c.detect(&w);
    let mut fresh = pipeline(true);
    fresh.detect(&w);
    assert_contacts(&c.contacts, &fresh.contacts);
    assert_eq!(c.contacts[0].pair, Pair::new(a, b));
    // make_mut uses copy-on-write; caches retain the old shape identity.
    w.collider_mut(a)
        .shape
        .make_mut()
        .as_ball_mut()
        .unwrap()
        .radius = 1.1;
    c.detect(&w);
    fresh.reset_cache();
    fresh.detect(&w);
    assert_contacts(&c.contacts, &fresh.contacts);
    assert!((c.contacts[0].separation + 0.6).abs() < 1e-10);
}

#[test]
fn stale_pairs_and_contacts_disappear_when_separated_or_filtered() {
    let mut w = World::default();
    let (_, a) = ball(&mut w, Vec3::ZERO, false);
    let (b, _) = ball(&mut w, Vec3::X, true);
    let mut c = pipeline(true);
    c.detect(&w);
    assert_eq!(c.contacts.len(), 1);
    w.body_mut(b).pose.translation = Vec3::splat(10.0);
    c.detect(&w);
    assert!(c.pairs().is_empty());
    assert!(c.contacts.is_empty());
    w.body_mut(b).pose.translation = Vec3::X;
    c.detect(&w);
    assert_eq!(c.contacts.len(), 1);
    w.collider_mut(a).mask = 0;
    c.detect(&w);
    assert!(c.pairs().is_empty());
    assert!(c.contacts.is_empty());
}

#[test]
fn finite_large_friction_does_not_overflow_material_mixing() {
    let mut w = World::default();
    let (_, a) = ball(&mut w, Vec3::ZERO, false);
    let (_, b) = ball(&mut w, Vec3::X, true);
    w.collider_mut(a).material.friction = 1e200;
    w.collider_mut(b).material.friction = 1e200;
    let mut c = pipeline(true);
    c.detect(&w);
    assert!(c.contacts[0].friction.is_finite());
    assert!((c.contacts[0].friction / 1e200 - 1.0).abs() < 1e-14);
}

#[test]
fn prediction_margin_keeps_near_contacts_and_allows_conservative_candidates() {
    let mut w = World::default();
    ball(&mut w, Vec3::ZERO, false);
    let (b, _) = ball(&mut w, Vec3::new(2.01, 0.0, 0.0), true);
    let mut c = pipeline(true);
    c.detect(&w);
    assert_eq!(c.pairs().len(), 1);
    assert_eq!(c.contacts.len(), 1);
    assert!((c.contacts[0].separation - 0.01).abs() < 1e-10);
    w.body_mut(b).pose.translation.x = 2.03;
    c.detect(&w);
    // Each AABB grows by prediction, while narrow phase accepts one prediction.
    assert_eq!(c.pairs().len(), 1);
    assert!(c.contacts.is_empty());
    w.body_mut(b).pose.translation.x = 2.05;
    c.detect(&w);
    assert!(c.pairs().is_empty());
}

#[test]
fn plugin_output_is_filtered_canonicalized_and_deduplicated() {
    struct NoisyBroadPhase;
    impl BroadPhase for NoisyBroadPhase {
        fn name(&self) -> &str {
            "noisy-test"
        }
        fn candidates(&mut self, _: &[Proxy], out: &mut Vec<Pair>) {
            out.extend([
                Pair(ColliderId(1), ColliderId(0)),
                Pair(ColliderId(0), ColliderId(1)),
                Pair(ColliderId(0), ColliderId(0)),
                Pair(ColliderId(0), ColliderId(999)),
            ]);
        }
    }
    let mut w = World::default();
    ball(&mut w, Vec3::ZERO, false);
    ball(&mut w, Vec3::X, true);
    let mut c = CollisionPipeline::new(Box::new(NoisyBroadPhase), 0.02);
    c.detect(&w);
    assert_eq!(c.pairs(), &[Pair::new(ColliderId(0), ColliderId(1))]);
    assert_eq!(c.contacts.len(), 1);
    assert_eq!(c.stats.candidates, 1);
}

#[test]
fn unsupported_shape_pairs_are_reported_without_stale_contacts() {
    let mut w = World::default();
    let (_, a) = ball(&mut w, Vec3::ZERO, false);
    let (_, b) = ball(&mut w, Vec3::X, true);
    let mut c = pipeline(true);
    c.detect(&w);
    assert_eq!(c.contacts.len(), 1);
    w.collider_mut(a).shape = SharedShape::halfspace(Vec3::Y);
    w.collider_mut(b).shape = SharedShape::halfspace(-Vec3::Y);
    for _ in 0..2 {
        c.detect(&w);
        assert_eq!(c.stats.candidates, 1);
        assert_eq!(c.stats.unsupported, 1);
        assert_eq!(c.stats.contacts, 0);
        assert!(c.contacts.is_empty());
    }
}
