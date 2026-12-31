use physics_lab::{
    Vec3,
    broad_phase::SweepAndPrune,
    collision::CollisionPipeline,
    scenes,
    solver::{FreeFlight, Pgs, Solver, StepTimings},
    world::World,
};
use std::time::Instant;

fn pipeline() -> CollisionPipeline {
    CollisionPipeline::new(Box::<SweepAndPrune>::default(), 0.02)
}

fn same_world(a: &World, b: &World) {
    for (a, b) in a.bodies().iter().zip(b.bodies()) {
        assert_eq!(a.pose, b.pose);
        assert_eq!(a.linear_velocity, b.linear_velocity);
        assert_eq!(a.angular_velocity, b.angular_velocity);
    }
}

fn valid_measurement(t: StepTimings, collision: &CollisionPipeline, outer_ns: u128) {
    assert!(t.total_ns > 0 && t.integration_ns > 0);
    assert_eq!(u128::from(t.broad_ns), collision.stats.broad_ns);
    assert_eq!(u128::from(t.narrow_ns), collision.stats.narrow_ns);
    assert!(u128::from(t.total_ns) <= outer_ns);
    assert!(t.broad_ns + t.narrow_ns + t.solver_ns + t.integration_ns <= t.total_ns);
}

#[test]
fn profiled_pgs_uses_identical_arithmetic_and_measures_actual_phase_boundaries() {
    for initial in [scenes::stack(5), scenes::chain(20)] {
        let mut normal = initial.clone();
        let mut profiled = initial;
        let (mut normal_pipeline, mut profiled_pipeline) = (pipeline(), pipeline());
        let (mut a, mut b) = (Pgs::default(), Pgs::default());
        for _ in 0..240 {
            a.step(
                &mut normal,
                &mut normal_pipeline,
                1. / 120.,
                Vec3::new(0., -9.81, 0.),
            );
            let outer = Instant::now();
            let timings = b
                .step_profiled(
                    &mut profiled,
                    &mut profiled_pipeline,
                    1. / 120.,
                    Vec3::new(0., -9.81, 0.),
                )
                .unwrap();
            valid_measurement(timings, &profiled_pipeline, outer.elapsed().as_nanos());
            assert!(timings.solver_ns > 0);
            same_world(&normal, &profiled);
        }
    }
}

#[test]
fn free_flight_has_zero_constraint_time_and_identical_integrated_state() {
    let mut normal = scenes::stack(2);
    let mut profiled = normal.clone();
    let (mut a, mut b) = (FreeFlight, FreeFlight);
    let (mut normal_pipeline, mut profiled_pipeline) = (pipeline(), pipeline());
    for _ in 0..120 {
        a.step(
            &mut normal,
            &mut normal_pipeline,
            1. / 120.,
            Vec3::new(0., -9.81, 0.),
        );
        let outer = Instant::now();
        let timings = b
            .step_profiled(
                &mut profiled,
                &mut profiled_pipeline,
                1. / 120.,
                Vec3::new(0., -9.81, 0.),
            )
            .unwrap();
        valid_measurement(timings, &profiled_pipeline, outer.elapsed().as_nanos());
        assert_eq!(timings.solver_ns, 0);
        same_world(&normal, &profiled);
    }
}

#[test]
fn an_uninstrumented_external_solver_reports_unavailable_instead_of_estimates() {
    struct Custom;
    impl Solver for Custom {
        fn name(&self) -> &str {
            "custom"
        }
        fn step(&mut self, world: &mut World, pipeline: &mut CollisionPipeline, dt: f64, g: Vec3) {
            world.kick(g, dt);
            pipeline.detect(world);
            world.drift(dt);
        }
    }
    let mut world = scenes::stack(1);
    assert!(
        Custom
            .step_profiled(&mut world, &mut pipeline(), 1. / 120., -Vec3::Y)
            .is_none()
    );
    assert!(world.bodies()[1].linear_velocity.y < 0.);
}
