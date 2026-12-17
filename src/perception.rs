//! Perception boundary. The simulator projects the world into a coarse
//! first-person view and detections. A real build replaces `render_camera`
//! and the detection loop with a depth camera plus an object detector, while
//! keeping the same types so the planner and supervisor do not care where the
//! measurements came from.

use crate::geom::{bearing_degrees, Vec3};
use crate::vehicle::VehicleState;
use crate::world::World;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DetectionKind {
    Person,
    Obstacle,
    Device,
    LandingPad,
    Phone,
}

#[derive(Clone, Debug)]
pub struct Detection {
    pub kind: DetectionKind,
    pub pos: Vec3,
    pub confidence: f32,
    pub bearing: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct Attitude {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub yaw_rate: f32,
}

pub struct CameraView {
    pub width: usize,
    pub height: usize,
    pub cells: Vec<String>,
    pub detections: Vec<Detection>,
    pub attitude: Attitude,
}

pub fn perceive(world: &World, drone: &VehicleState, width: usize, height: usize) -> CameraView {
    let cells = world.render_camera(&drone.pos, drone.yaw, 0.35, width, height);
    let mut detections = Vec::new();

    let person_dist = drone.pos.distance(world.person.pos);
    if person_dist < 12.0 {
        detections.push(Detection {
            kind: DetectionKind::Person,
            pos: world.person.pos,
            confidence: (1.0 - person_dist / 12.0).max(0.0),
            bearing: bearing_degrees(drone.pos, world.person.pos),
        });
    }

    for obstacle in &world.obstacles {
        let center = obstacle.center();
        let dist = drone.pos.distance(center);
        if dist < 8.0 {
            let kind = match obstacle.kind {
                crate::world::ObstacleKind::Device => DetectionKind::Device,
                _ => DetectionKind::Obstacle,
            };
            detections.push(Detection {
                kind,
                pos: center,
                confidence: (1.0 - dist / 8.0).max(0.0),
                bearing: bearing_degrees(drone.pos, center),
            });
        }
    }

    let pad_dist = drone.pos.distance(world.landing_pad);
    if pad_dist < 8.0 {
        detections.push(Detection {
            kind: DetectionKind::LandingPad,
            pos: world.landing_pad,
            confidence: (1.0 - pad_dist / 8.0).max(0.0),
            bearing: bearing_degrees(drone.pos, world.landing_pad),
        });
    }

    let attitude = Attitude {
        roll: (drone.vel.x * 0.12).clamp(-0.4, 0.4),
        pitch: (-drone.vel.y * 0.12).clamp(-0.4, 0.4),
        yaw: drone.yaw,
        yaw_rate: 0.0,
    };

    CameraView {
        width,
        height,
        cells,
        detections,
        attitude,
    }
}
