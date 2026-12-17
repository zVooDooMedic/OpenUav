//! Simulation loop: state machine, replanning, BLE/fiducial fix handoff,
//! obstacle avoidance, landing, and the frame stream used by the trace viewer.

use crate::beacon::{ble_fix, dock_fix, keepout_for, FixSource, PhoneFix, RssiModel};
use crate::geom::{Vec2, Vec3};
use crate::perception::{self, CameraView};
use crate::planner::{plan_path, PlanOptions};
use crate::vehicle::Vehicle;
use crate::world::World;

#[derive(Clone, Debug)]
pub struct SimConfig {
    pub duration_s: f32,
    pub dt: f32,
    pub preview_hold_s: f32,
    pub cruise_alt: f32,
    pub drone_radius: f32,
    pub safety: f32,
    pub desired_phone_keepout: f32,
    pub tag_range: f32,
    pub follow_distance: f32,
    pub takeoff_delay: f32,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            duration_s: 150.0,
            dt: 0.1,
            preview_hold_s: 1.8,
            cruise_alt: 1.5,
            drone_radius: 0.30,
            safety: 0.65,
            desired_phone_keepout: 1.5,
            tag_range: 6.0,
            follow_distance: 3.0,
            takeoff_delay: 4.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Preflight,
    Recall,
    Follow,
    Hold,
    Return,
    Landed,
    Failed,
}

fn phase_name(phase: Phase) -> &'static str {
    match phase {
        Phase::Preflight => "preflight",
        Phase::Recall => "recall",
        Phase::Follow => "follow",
        Phase::Hold => "hold",
        Phase::Return => "return",
        Phase::Landed => "landed",
        Phase::Failed => "failed",
    }
}

fn follow_target(path: &[Vec2], pos: Vec2, lookahead: f32) -> Vec2 {
    if path.is_empty() {
        return pos;
    }
    if path.len() == 1 {
        return path[0];
    }
    let mut target = *path.last().unwrap();
    let mut traveled = 0.0;
    for i in 1..path.len() {
        let seg = path[i].distance(path[i - 1]);
        if traveled + seg >= lookahead {
            let t = if seg > 1e-6 {
                (lookahead - traveled) / seg
            } else {
                1.0
            };
            return path[i - 1].lerp(path[i], t.clamp(0.0, 1.0));
        }
        traveled += seg;
        target = path[i];
    }
    target
}

#[derive(Clone, Debug)]
pub struct Frame {
    pub t: f32,
    pub phase: String,
    pub drone: Vec3,
    pub yaw: f32,
    pub planned: Vec<Vec2>,
    pub actual: Vec<Vec2>,
    pub camera: Vec<String>,
    pub message: String,
    pub phone: Vec3,
    pub phone_uncertainty: f32,
    pub phone_distance: f32,
    pub clearance: f32,
    pub person: Vec3,
    pub source: &'static str,
}

pub struct SimResult {
    pub frames: Vec<Frame>,
    pub min_phone_distance: f32,
    pub min_clearance: f32,
    pub violations: usize,
    pub landed: bool,
    pub land_distance: f32,
    pub failed: bool,
}

pub fn run(world: &mut World, cfg: &SimConfig) -> SimResult {
    let mut sim = Sim {
        world,
        cfg,
        vehicle: Vehicle::new(Vec3::new(10.5, 2.0, 0.25)),
        fix: PhoneFix {
            pos: Vec3::ZERO,
            source: FixSource::BleRssi,
            uncertainty: 1.0,
            quality: 0.35,
            rssi: None,
        },
        phase: Phase::Preflight,
        path: Vec::new(),
        goal: Vec2::ZERO,
        last_goal: None,
        actual: Vec::new(),
        preview_until: f32::INFINITY,
        replan_at: 0.0,
        person_out_since: None,
        landed: false,
        landed_at: None,
        tag_goal: None,
        t: 0.0,
        frames: Vec::new(),
        record_acc: 0.0,
        min_phone_distance: f32::INFINITY,
        min_clearance: f32::INFINITY,
        violations: 0,
        land_distance: f32::INFINITY,
        failed: false,
        model: RssiModel::new(),
    };
    sim.run_loop();
    sim.finish()
}

struct Sim<'a> {
    world: &'a mut World,
    cfg: &'a SimConfig,
    vehicle: Vehicle,
    fix: PhoneFix,
    phase: Phase,
    path: Vec<Vec2>,
    goal: Vec2,
    last_goal: Option<Vec2>,
    actual: Vec<Vec2>,
    preview_until: f32,
    replan_at: f32,
    person_out_since: Option<f32>,
    landed: bool,
    landed_at: Option<f32>,
    t: f32,
    frames: Vec<Frame>,
    record_acc: f32,
    min_phone_distance: f32,
    min_clearance: f32,
    violations: usize,
    land_distance: f32,
    failed: bool,
    model: RssiModel,
    tag_goal: Option<Vec2>,
}

impl<'a> Sim<'a> {
    fn run_loop(&mut self) {
        while self.t < self.cfg.duration_s {
            self.step();
            if self.phase == Phase::Failed {
                break;
            }
        }
        if !self.landed && self.phase != Phase::Failed {
            self.phase = Phase::Return;
        }
    }

    fn step(&mut self) {
        let dt = self.cfg.dt;
        self.world.person.update(dt);
        self.t += dt;

        let dist_phone = self.vehicle.state.pos.distance(self.world.phone);
        let bearing = (self.world.phone.y - self.vehicle.state.pos.y)
            .atan2(self.world.phone.x - self.vehicle.state.pos.x);
        let rssi = self.model.rssi_for_distance(dist_phone) as i16;
        if dist_phone < self.cfg.tag_range {
            self.fix = dock_fix(self.world.phone, Vec3::ZERO);
            self.tag_goal = None;
        } else {
            self.fix = ble_fix(
                &self.vehicle.state.pos,
                self.world.phone,
                rssi,
                &self.model,
                bearing,
            );
        }

        let person_inside = self.world.person.inside_room(
            self.world.room_min,
            self.world.room_max,
            0.4,
        );

        if self.landed {
            if let Some(at) = self.landed_at {
                if self.t >= at + self.cfg.takeoff_delay
                    && self.t < self.cfg.duration_s - 40.0
                {
                    self.landed = false;
                    self.landed_at = None;
                    self.phase = Phase::Follow;
                }
            }
            if self.landed {
                self.phase = Phase::Landed;
                self.goal = Vec2::new(self.world.landing_pad.x, self.world.landing_pad.y);
            }
        } else {
            match self.phase {
                Phase::Preflight => {
                    self.goal = self.recall_goal(dist_phone);
                    self.phase = Phase::Recall;
                }
                Phase::Recall => {
                    self.goal = self.recall_goal(dist_phone);
                }
                Phase::Follow => {
                    if person_inside {
                        self.goal = self.follow_point();
                    } else {
                        self.goal = Vec2::new(self.world.hold_point.x, self.world.hold_point.y);
                        if self.person_out_since.is_none() {
                            self.person_out_since = Some(self.t);
                        }
                        self.phase = Phase::Hold;
                    }
                }
                Phase::Hold => {
                    if person_inside {
                        self.goal = self.follow_point();
                        self.phase = Phase::Follow;
                        self.person_out_since = None;
                    } else {
                        self.goal = Vec2::new(self.world.hold_point.x, self.world.hold_point.y);
                    }
                }
                Phase::Return => {
                    self.goal = self.recall_goal(dist_phone);
                }
                Phase::Landed | Phase::Failed => {}
            }
        }

        if matches!(self.phase, Phase::Follow | Phase::Hold)
            && self.t > self.cfg.duration_s - 40.0
        {
            self.phase = Phase::Return;
            if let Some(out_t) = self.person_out_since {
                if self.t - out_t > 20.0 {
                    self.phase = Phase::Return;
                }
            }
        }

        if self.phase == Phase::Hold {
            if let Some(out_t) = self.person_out_since {
                if self.t - out_t > 20.0 {
                    self.phase = Phase::Return;
                }
            }
        }

        // Replan on a new goal, at a fixed rate, or when the path is gone.
        let phone_keepout = match self.fix.source {
            FixSource::BleRssi => self.cfg.desired_phone_keepout + 0.5,
            FixSource::DockTag => keepout_for(&self.fix, self.cfg.desired_phone_keepout),
        };
        let options = PlanOptions {
            drone_radius: self.cfg.drone_radius,
            safety: self.cfg.safety,
            phone_keepout,
            resolution: 0.25,
        };
        let start = Vec2::new(self.vehicle.state.pos.x, self.vehicle.state.pos.y);
        let dynamic = [Vec2::new(self.world.person.pos.x, self.world.person.pos.y)];
        let goal_changed = self.last_goal != Some(self.goal);

        if self.t >= self.replan_at || goal_changed || self.path.is_empty() {
            let fresh = plan_path(
                self.world,
                start,
                self.goal,
                &dynamic,
                &options,
                self.fix.pos,
            );
            if std::env::var_os("OPENUAV_DEBUG").is_some() {
                eprintln!(
                    "PLAN t={:.2} goal={:?} start={:?} fix={:?} keepout={:.2} fresh={} dyn={:?}",
                    self.t,
                    self.goal,
                    start,
                    self.fix.source,
                    options.phone_keepout,
                    fresh.is_some(),
                    dynamic
                );
            }
            match fresh {
                Some(new_path) => {
                    let preview = goal_changed || self.path.is_empty();
                    if preview {
                        self.preview_until = self.t + self.cfg.preview_hold_s * 0.7;
                    }
                    self.path = new_path;
                    self.last_goal = Some(self.goal);
                }
                None => {
                    let fallback_goal = Vec2::new(self.world.hold_point.x, self.world.hold_point.y);
                    if let Some(fallback) = plan_path(
                        self.world,
                        start,
                        fallback_goal,
                        &dynamic,
                        &options,
                        self.fix.pos,
                    ) {
                        let preview = self.path.is_empty();
                        self.path = fallback;
                        self.goal = fallback_goal;
                        self.last_goal = Some(self.goal);
                        if preview {
                            self.preview_until = self.t + self.cfg.preview_hold_s * 0.7;
                        }
                    } else {
                        self.path.clear();
                        self.phase = Phase::Failed;
                        self.failed = true;
                    }
                }
            }
            self.replan_at = self.t + 0.5;
        }

        let target = if self.t < self.preview_until || self.path.is_empty() {
            let pos = self.vehicle.state.pos;
            let hover = Vec3::new(pos.x, pos.y, pos.z);
            let yaw = self.yaw_to(self.goal);
            (hover, yaw)
        } else {
            let desired = follow_target(&self.path, start, 0.7);
            let alt = self.target_altitude();
            (Vec3::new(desired.x, desired.y, alt), self.yaw_to(desired))
        };

        let (target, yaw) = target;
        if std::env::var_os("OPENUAV_DEBUG").is_some() && (self.t * 10.0).fract() < 0.12 {
            eprintln!(
                "t={:.2} phase={:?} goal={:?} path={} preview={:.2} last={:?} target={:.2},{:.2},{:.2} pos={:.2},{:.2},{:.2}",
                self.t,
                self.phase,
                self.goal,
                self.path.len(),
                self.preview_until,
                self.last_goal,
                target.x,
                target.y,
                target.z,
                self.vehicle.state.pos.x,
                self.vehicle.state.pos.y,
                self.vehicle.state.pos.z
            );
        }
        self.vehicle.step(target, yaw, dt);

        if matches!(self.phase, Phase::Recall | Phase::Return) && !self.landed {
            let d_pad = (self.vehicle.state.pos.x - self.world.landing_pad.x)
                .hypot(self.vehicle.state.pos.y - self.world.landing_pad.y);
            if d_pad < 0.75 && self.vehicle.state.pos.z < 0.6 {
                self.goal = Vec2::new(self.world.landing_pad.x, self.world.landing_pad.y);
            }
            if d_pad < 0.5 && self.vehicle.state.pos.z < 0.2 {
                self.landed = true;
                self.landed_at = Some(self.t);
                self.phase = Phase::Landed;
                self.land_distance = d_pad;
            }
        }

        self.record_acc += dt;
        if self.record_acc >= 0.2 {
            self.record_acc = 0.0;
            self.record_frame();
        }
    }

    fn recall_goal(&mut self, dist_phone: f32) -> Vec2 {
        if self.fix.source == FixSource::BleRssi && dist_phone > self.cfg.tag_range {
            if self.tag_goal.is_none() {
                self.tag_goal = Some(self.find_tag_approach());
            }
            self.tag_goal.unwrap()
        } else {
            self.tag_goal = None;
            Vec2::new(self.world.landing_pad.x, self.world.landing_pad.y)
        }
    }

    fn find_tag_approach(&self) -> Vec2 {
        let base = Vec2::new(self.fix.pos.x, self.fix.pos.y);
        let drone_xy = Vec2::new(self.vehicle.state.pos.x, self.vehicle.state.pos.y);
        let to_drone = drone_xy.sub(base).normalized();
        let base_bearing = to_drone.y.atan2(to_drone.x);
        let keepout = self.cfg.desired_phone_keepout + 0.5;
        let start = Vec2::new(self.vehicle.state.pos.x, self.vehicle.state.pos.y);
        let dynamic = [Vec2::new(self.world.person.pos.x, self.world.person.pos.y)];
        let options = PlanOptions {
            drone_radius: self.cfg.drone_radius,
            safety: self.cfg.safety,
            phone_keepout: keepout,
            resolution: 0.25,
        };
        let mut angle = 0.0_f32;
        while angle < 360.0 {
            let a = base_bearing + angle.to_radians();
            let p = base.add(Vec2::new(a.cos() * 6.2, a.sin() * 6.2));
            let p = Vec2::new(p.x.clamp(0.9, 11.1), p.y.clamp(0.9, 8.1));
            let clear = self.world.point_clear(
                Vec3::new(p.x, p.y, 1.0),
                self.cfg.drone_radius,
                self.cfg.safety,
                keepout,
            );
            let clearance = self.world.clearance(Vec3::new(p.x, p.y, 1.0), self.cfg.drone_radius);
            let enough_clear = clearance > 1.3;
            let reachable = clear
                && enough_clear
                && plan_path(
                    self.world,
                    start,
                    p,
                    &dynamic,
                    &options,
                    self.fix.pos,
                )
                .is_some()
                && plan_path(
                    self.world,
                    p,
                    Vec2::new(self.world.landing_pad.x, self.world.landing_pad.y),
                    &[],
                    &options,
                    self.fix.pos,
                )
                .is_some();
            if std::env::var_os("OPENUAV_DEBUG").is_some() {
                eprintln!(
                    "tag candidate ({:.2},{:.2}) clear={} clear_dist={:.2} reachable={}",
                    p.x,
                    p.y,
                    clear,
                    clearance,
                    reachable
                );
            }
            if reachable {
                return p;
            }
            angle += 2.0;
        }
        Vec2::new(7.0, 4.5)
    }

    fn follow_point(&self) -> Vec2 {
        let person = self.world.person.pos;
        let vel = self.world.person.velocity();
        let mut tangent = Vec2::new(vel.x, vel.y);
        if tangent.length() < 0.1 {
            tangent = Vec2::new(1.0, 0.0);
        }
        tangent = tangent.normalized();
        let left = Vec2::new(-tangent.y, tangent.x);
        let mut offset = left.scale(self.cfg.follow_distance);
        let mut target = Vec2::new(person.x + offset.x, person.y + offset.y);
        let phone_dist = (target.x - self.world.phone.x).hypot(target.y - self.world.phone.y);
        let inside = target.x > 0.6
            && target.x < 9.4
            && target.y > 0.6
            && target.y < 6.4
            && phone_dist > 2.6;
        if !inside {
            offset = Vec2::new(tangent.y, -tangent.x).scale(self.cfg.follow_distance);
            target = Vec2::new(person.x + offset.x, person.y + offset.y);
        }
        target
    }

    fn target_altitude(&self) -> f32 {
        let dist = (self.goal.x - self.vehicle.state.pos.x)
            .hypot(self.goal.y - self.vehicle.state.pos.y);
        match self.phase {
            Phase::Recall | Phase::Return => {
                if dist < 1.2 {
                    0.12
                } else if dist < 3.0 {
                    0.9
                } else {
                    self.cfg.cruise_alt
                }
            }
            _ => self.cfg.cruise_alt,
        }
    }

    fn yaw_to(&self, target: Vec2) -> f32 {
        let dx = target.x - self.vehicle.state.pos.x;
        let dy = target.y - self.vehicle.state.pos.y;
        dy.atan2(dx)
    }

    fn record_frame(&mut self) {
        let view: CameraView = perception::perceive(
            self.world,
            &self.vehicle.state,
            32,
            14,
        );
        let pos = Vec2::new(self.vehicle.state.pos.x, self.vehicle.state.pos.y);
        if self
            .actual
            .last()
            .map(|p| p.distance(pos) > 0.25)
            .unwrap_or(true)
        {
            self.actual.push(pos);
            if self.actual.len() > 700 {
                self.actual.remove(0);
            }
        }
        let phone_distance = self.world.phone_distance(self.vehicle.state.pos);
        let clearance = self.world.clearance(self.vehicle.state.pos, self.cfg.drone_radius);
        self.min_phone_distance = self.min_phone_distance.min(phone_distance);
        self.min_clearance = self.min_clearance.min(clearance);
        if phone_distance < 1.45 {
            self.violations += 1;
        }

        let message = match self.phase {
            Phase::Preflight => "Planning path; holding for preview.".to_string(),
            Phase::Recall if self.fix.source == FixSource::BleRssi => {
                "BLE coarse fix; flying to tag approach.".to_string()
            }
            Phase::Recall => "AprilTag fix locked; final approach to pad.".to_string(),
            Phase::Follow => "Following person at standoff.".to_string(),
            Phase::Hold => "Person left the room; holding at the corner.".to_string(),
            Phase::Return => "Returning to the landing pad.".to_string(),
            Phase::Landed => "Landed on the pad.".to_string(),
            Phase::Failed => "No safe path; holding.".to_string(),
        };

        self.frames.push(Frame {
            t: self.t,
            phase: phase_name(self.phase).to_string(),
            drone: self.vehicle.state.pos,
            yaw: self.vehicle.state.yaw,
            planned: self.path.clone(),
            actual: self.actual.clone(),
            camera: view.cells,
            message,
            phone: self.fix.pos,
            phone_uncertainty: self.fix.uncertainty,
            phone_distance,
            clearance,
            person: self.world.person.pos,
            source: if self.fix.source == FixSource::BleRssi {
                "ble"
            } else {
                "dock"
            },
        });
    }

    fn finish(mut self) -> SimResult {
        if self.frames.is_empty() {
            self.record_frame();
        }
        let min_phone = if self.min_phone_distance.is_finite() {
            self.min_phone_distance
        } else {
            self.vehicle.state.pos.distance(self.world.phone)
        };
        let min_clearance = if self.min_clearance.is_finite() {
            self.min_clearance
        } else {
            self.world.clearance(self.vehicle.state.pos, self.cfg.drone_radius)
        };
        SimResult {
            frames: self.frames,
            min_phone_distance: min_phone,
            min_clearance,
            violations: self.violations,
            landed: self.landed,
            land_distance: self.land_distance,
            failed: self.failed,
        }
    }
}