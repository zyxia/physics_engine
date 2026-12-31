use physics_lab::{
    Vec3,
    broad_phase::SweepAndPrune,
    collision::CollisionPipeline,
    scenes,
    solver::{Pgs, Solver},
    viewer::{VIEWER_DT, ViewerConfig, ViewerSession},
    world::{BodyId, World},
};

fn same_state(a: &World, b: &World) {
    assert_eq!(a.bodies().len(), b.bodies().len());
    for (a, b) in a.bodies().iter().zip(b.bodies()) {
        assert_eq!(a.pose, b.pose);
        assert_eq!(a.linear_velocity, b.linear_velocity);
        assert_eq!(a.angular_velocity, b.angular_velocity);
    }
}

#[test]
fn viewer_snapshots_describe_initial_rust_scene_and_world_geometry() {
    let mut session = ViewerSession::new(ViewerConfig::default()).unwrap();
    let json = session.snapshot_json();
    assert_eq!(session.snapshot_json(), json);
    assert!(json.starts_with("{\"config\":{\"scene\":\"stack\""));
    assert!(json.contains("\"step\":0,\"time\":0,"));
    assert!(json.contains("\"dynamic\":false,\"position\":[0,-0.5,0],\"rotation\":[0,0,0,1]"));
    assert!(json.contains("\"half_extents\":[10,0.5,10]"));
    assert!(json.contains("\"joints\":[],\"pairs\":[[1,2],[2,3],[3,4],[4,5]]"));
    assert_eq!(session.world().bodies().len(), 6);
    assert_eq!(session.world().validate(), Ok(()));
}

#[test]
fn viewer_steps_actual_solver_and_observation_does_not_perturb_its_history() {
    let mut session = ViewerSession::new(ViewerConfig::default()).unwrap();
    let mut reference = scenes::stack(5);
    let mut solver = Pgs::default();
    let mut collision = CollisionPipeline::new(Box::<SweepAndPrune>::default(), 0.02);
    for _ in 0..240 {
        session.snapshot_json();
        session.snapshot_json();
        session.step(1).unwrap();
        solver.step(
            &mut reference,
            &mut collision,
            VIEWER_DT,
            Vec3::new(0., -9.81, 0.),
        );
        same_state(session.world(), &reference);
    }
    assert_eq!(session.step_index(), 240);
    assert!(session.world().body(BodyId(1)).pose.translation.y > 0.49);
    let json = session.snapshot_json();
    assert!(json.contains("\"step\":240,\"time\":2,"));
    assert!(!json.contains("\"contacts\":[]"));
}

#[test]
fn free_flight_reset_and_failed_configuration_preserve_expected_state() {
    let config = ViewerConfig {
        solver: "free".into(),
        count: 1,
        iterations: 0,
        ..ViewerConfig::default()
    };
    let mut session = ViewerSession::new(config.clone()).unwrap();
    session.step(120).unwrap();
    let body = session.world().body(BodyId(1));
    let n = 120.;
    let expected_y = 0.55 - 9.81 * VIEWER_DT * VIEWER_DT * n * (n + 1.) / 2.;
    assert!((body.pose.translation.y - expected_y).abs() < 1e-12);
    assert!((body.linear_velocity.y + 9.81).abs() < 1e-12);
    let old_pose = body.pose;
    assert!(
        session
            .reset(ViewerConfig {
                scene: "invalid".into(),
                ..config.clone()
            })
            .is_err()
    );
    assert_eq!(session.step_index(), 120);
    assert_eq!(session.world().body(BodyId(1)).pose, old_pose);
    session.reset(config).unwrap();
    assert_eq!(session.step_index(), 0);
    assert_eq!(session.world().body(BodyId(1)).pose.translation.y, 0.55);
    assert_eq!(session.world().body(BodyId(1)).linear_velocity, Vec3::ZERO);
    session
        .reset(ViewerConfig {
            scene: "chain".into(),
            broad: "nxn".into(),
            count: 20,
            ..ViewerConfig::default()
        })
        .unwrap();
    assert_eq!(session.world().joints().len(), 20);
    let json = session.snapshot_json();
    assert!(json.contains("\"scene\":\"chain\",\"broad\":\"nxn\""));
    assert!(
        json.contains("\"joints\":[{\"a\":[0,5,0],\"b\":[0.5,5,0],\"length\":0.5,\"error\":0}")
    );
}

#[test]
fn viewer_bounds_requests_and_rejects_invalid_algorithms() {
    for config in [
        ViewerConfig {
            count: 65,
            ..ViewerConfig::default()
        },
        ViewerConfig {
            iterations: 0,
            ..ViewerConfig::default()
        },
        ViewerConfig {
            iterations: 201,
            ..ViewerConfig::default()
        },
        ViewerConfig {
            broad: "tree".into(),
            ..ViewerConfig::default()
        },
        ViewerConfig {
            solver: "xpbd".into(),
            ..ViewerConfig::default()
        },
        ViewerConfig {
            scene: "other".into(),
            ..ViewerConfig::default()
        },
    ] {
        assert!(ViewerSession::new(config).is_err());
    }
    let mut session = ViewerSession::new(ViewerConfig::default()).unwrap();
    assert!(session.step(0).is_err());
    assert!(session.step(241).is_err());
    assert_eq!(session.step_index(), 0);
    assert!(
        ViewerConfig {
            count: 0,
            ..ViewerConfig::default()
        }
        .validate()
        .is_ok()
    );
}
