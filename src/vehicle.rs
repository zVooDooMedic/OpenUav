//! Kinematic vehicle model for the simulator. Real flights hand velocity and
//! attitude setpoints to a flight controller over MAVLink; this class is the
//! reference behaviour used to test the autonomy stack without hardware.

use crate::geom::{wrap_angle, Vec3};

pub struct VehicleState {
    pub pos: Vec3,
    pub yaw: f32,
    pub vel: Vec3,
    pub battery: f32,
}

pub struct Vehicle {
    pub state: VehicleState,
    pub max_speed: f32,
    pub max_accel: f32,
    pub max_climb: f32,
    pub max_yaw_rate: f32,
}

impl Vehicle {
    pub fn new(pos: Vec3) -> Self {
        Self {
            state: VehicleState {
                pos,
                yaw: 0.0,
                vel: Vec3::ZERO,
                battery: 100.0,
            },
            max_speed: 1.6,
            max_accel: 2.5,
            max_climb: 1.2,
            max_yaw_rate: 1.2,
        }
    }

    pub fn step(&mut self, target: Vec3, target_yaw: f32, dt: f32) {
        let to_target = target.sub(self.state.pos);
        let horizontal = to_target.horizontal();
        let dist = horizontal.length();

        let desired_speed = if dist > 1e-4 {
            (dist / dt).min(self.max_speed) * 0.9
        } else {
            0.0
        };
        let desired_h = if dist > 1e-4 {
            horizontal.scale(desired_speed / dist)
        } else {
            Vec3::ZERO
        };
        let dz = (target.z - self.state.pos.z).clamp(-self.max_climb * dt, self.max_climb * dt);
        let target_vel = Vec3::new(desired_h.x, desired_h.y, dz);

        let err = target_vel.sub(self.state.vel);
        let max_delta = self.max_accel * dt;
        let err_len = err.length();
        let scale = if err_len > max_delta {
            max_delta / err_len
        } else {
            1.0
        };
        self.state.vel = self.state.vel.add(err.scale(scale));
        self.state.pos = self.state.pos.add(self.state.vel.scale(dt));

        let err_yaw = wrap_angle(target_yaw - self.state.yaw);
        let max_dyaw = self.max_yaw_rate * dt;
        self.state.yaw += err_yaw.clamp(-max_dyaw, max_dyaw);

        self.state.battery = (self.state.battery - dt * 0.015).max(0.0);
    }
}
