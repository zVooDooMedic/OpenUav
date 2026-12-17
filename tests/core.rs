use openuav::geom::{Vec2, Vec3};
use openuav::perception;
use openuav::planner::{plan_path, PlanOptions};
use openuav::sim::{run, SimConfig};
use openuav::vehicle::VehicleState;
use openuav::world::World;

fn options(phone_keepout: f32) -> PlanOptions {
    PlanOptions {
        drone_radius: 0.30,
        safety: 0.65,
        phone_keepout,
        resolution: 0.25,
    }
}

#[test]
fn person_advances_along_path() {
    let mut world = World::new();
    let start = world.person.pos;
    for _ in 0..200 {
        world.person.update(0.1);
    }
    assert!(
        world.person.pos.distance(start) > 1.0,
        "person did not advance: {:?}",
        world.person.pos
    );
    assert!(world.person.segment > 0, "person did not advance a segment");
}

#[test]
fn planner_routes_to_tag_approach_and_pad() {
    let world = World::new();
    let dynamic = [Vec2::new(5.0, 1.5)];

    let tag = plan_path(
        &world,
        Vec2::new(10.5, 2.0),
        Vec2::new(7.0, 4.5),
        &dynamic,
        &options(2.0),
        Vec3::new(1.2, 2.0, 0.0),
    )
    .expect("tag approach route");
    assert!(tag.len() > 2, "tag route is trivial");
    assert!(tag.last().unwrap().distance(Vec2::new(7.0, 4.5)) < 0.3);
    for p in &tag {
        assert!(
            world.point_clear(Vec3::new(p.x, p.y, 1.0), 0.30, 0.65, 2.0),
            "tag route point not clear: {p:?}"
        );
    }

    let pad = plan_path(
        &world,
        Vec2::new(7.0, 4.5),
        Vec2::new(2.0, 5.5),
        &[],
        &options(1.62),
        Vec3::new(2.0, 2.0, 0.0),
    )
    .expect("pad route");
    assert!(pad.len() > 1, "pad route is trivial");
    assert!(pad.last().unwrap().distance(Vec2::new(2.0, 5.5)) < 0.3);
    for p in &pad {
        assert!(
            world.point_clear(Vec3::new(p.x, p.y, 1.0), 0.30, 0.65, 1.62),
            "pad route point not clear: {p:?}"
        );
    }
}

#[test]
fn camera_render_contains_scene() {
    let world = World::new();
    let state = VehicleState {
        pos: Vec3::new(7.0, 4.5, 1.5),
        yaw: 0.0,
        vel: Vec3::ZERO,
        battery: 100.0,
    };
    let view = perception::perceive(&world, &state, 32, 14);
    let non_space: usize = view
        .cells
        .iter()
        .map(|row| row.chars().filter(|c| *c != ' ').count())
        .sum();
    assert!(non_space > 50, "camera view is mostly empty: {non_space}");
}

#[test]
fn sim_completes_recall_follow_hold_and_return() {
    let mut world = World::new();
    let cfg = SimConfig {
        duration_s: 150.0,
        ..SimConfig::default()
    };
    let result = run(&mut world, &cfg);

    assert!(!result.failed, "simulation failed");
    assert!(result.landed, "simulation did not land");
    assert!(result.land_distance < 0.5, "landed far from pad");
    assert_eq!(result.violations, 0, "phone keep-out violations");
    assert!(
        result.min_phone_distance >= 1.5,
        "came within the phone keep-out: {}",
        result.min_phone_distance
    );
    assert!(
        result.min_clearance >= 0.60,
        "below the safety margin: {}",
        result.min_clearance
    );

    let phases: Vec<&str> = result.frames.iter().map(|f| f.phase.as_str()).collect();
    assert!(phases.contains(&"recall"), "missing recall phase");
    assert!(phases.contains(&"follow"), "missing follow phase");
    assert!(phases.contains(&"hold"), "missing hold phase");
    assert!(phases.contains(&"return"), "missing return phase");
    assert_eq!(phases.last(), Some(&"landed"), "did not finish landed");

    let html_path = std::env::temp_dir().join("openuav_test_flight.html");
    openuav::report::write_html(&result.frames, &html_path).expect("write trace");
    let html = std::fs::read_to_string(&html_path).expect("read trace");
    assert!(html.contains("const FRAMES"), "trace has no frame data");
    assert!(html.contains("Keep-out violations"), "trace has no summary");
    let _ = std::fs::remove_file(html_path);
}
