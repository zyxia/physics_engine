use crate::{
    Pose, SharedShape, Vec3,
    world::{Body, BodyId, DistanceJoint, Material, World},
};
pub fn box_body(w: &mut World, pos: Vec3, half: Vec3, mass: f64) -> BodyId {
    assert!(half.is_finite() && half.min_element() > 0. && mass.is_finite() && mass >= 0.);
    let body = if mass == 0. {
        Body::fixed(Pose::from_translation(pos))
    } else {
        Body::dynamic(
            Pose::from_translation(pos),
            mass,
            (mass / 3.)
                * Vec3::new(
                    half.y * half.y + half.z * half.z,
                    half.x * half.x + half.z * half.z,
                    half.x * half.x + half.y * half.y,
                ),
        )
    };
    let id = w.add_body(body);
    w.add_collider(
        id,
        Pose::IDENTITY,
        SharedShape::cuboid(half.x, half.y, half.z),
        Material::default(),
    );
    id
}
pub fn stack(n: usize) -> World {
    let mut w = World::default();
    box_body(
        &mut w,
        Vec3::new(0., -0.5, 0.),
        Vec3::new(10., 0.5, 10.),
        0.,
    );
    for i in 0..n {
        box_body(
            &mut w,
            Vec3::new(0., 0.55 + i as f64 * 1.02, 0.),
            Vec3::splat(0.5),
            1.,
        );
    }
    w
}
pub fn chain(n: usize) -> World {
    let mut w = World::default();
    let mut prev = box_body(&mut w, Vec3::new(0., 5., 0.), Vec3::splat(0.15), 0.);
    for i in 0..n {
        let b = box_body(
            &mut w,
            Vec3::new((i + 1) as f64 * 0.5, 5., 0.),
            Vec3::splat(0.12),
            1.,
        );
        w.add_joint(DistanceJoint {
            a: prev,
            b,
            local_a: Vec3::ZERO,
            local_b: Vec3::ZERO,
            length: 0.5,
        });
        prev = b;
    }
    w
}
