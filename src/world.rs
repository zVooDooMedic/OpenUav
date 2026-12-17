//! World model: static obstacles, the phone dock, the landing pad, and the
//! person the drone is asked to watch. All positions are metres in a local
//! frame with Z up. The room is 10 m by 7 m; the east wall has a door gap at
//! Y 3.0..4.2 so the person can leave and come back.

use crate::geom::{Vec2, Vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObstacleKind {
    Wall,
    Table,
    Shelf,
    Pillar,
    Device,
}

#[derive(Clone, Copy, Debug)]
pub struct Obstacle {
    pub min: Vec3,
    pub max: Vec3,
    pub kind: ObstacleKind,
}

impl Obstacle {
    pub fn box_(min: Vec3, max: Vec3, kind: ObstacleKind) -> Self {
        Self { min, max, kind }
    }

    pub fn center(&self) -> Vec3 {
        Vec3::new(
            (self.min.x + self.max.x) * 0.5,
            (self.min.y + self.max.y) * 0.5,
            (self.min.z + self.max.z) * 0.5,
        )
    }

    /// Distance from a 2D point to the obstacle footprint. Zero inside.
    pub fn dist2d(&self, p: Vec2) -> f32 {
        let dx = (self.min.x - p.x).max(p.x - self.max.x).max(0.0);
        let dy = (self.min.y - p.y).max(p.y - self.max.y).max(0.0);
        (dx * dx + dy * dy).sqrt()
    }

    pub fn contains_xy(&self, p: Vec2, pad: f32) -> bool {
        p.x >= self.min.x - pad
            && p.x <= self.max.x + pad
            && p.y >= self.min.y - pad
            && p.y <= self.max.y + pad
    }
}

#[derive(Clone, Debug)]
pub struct Person {
    pub pos: Vec3,
    pub radius: f32,
    pub path: Vec<Vec2>,
    pub segment: usize,
    pub speed: f32,
}

impl Person {
    pub fn new(path: Vec<Vec2>, speed: f32) -> Self {
        let pos = Vec3::new(path[0].x, path[0].y, 0.0);
        Self {
            pos,
            radius: 0.3,
            path,
            segment: 0,
            speed,
        }
    }

    pub fn update(&mut self, dt: f32) {
        let mut remaining = self.speed * dt;
        loop {
            let last = self.path.len().saturating_sub(1);
            if self.segment >= last {
                self.segment = 0;
                if remaining <= 0.0 {
                    break;
                }
                continue;
            }
            let b = self.path[self.segment + 1];
            let current = Vec2::new(self.pos.x, self.pos.y);
            let to_b = b.sub(current);
            let dist = to_b.length();
            if dist < 1e-6 {
                self.segment += 1;
                continue;
            }
            if remaining >= dist {
                self.pos.x = b.x;
                self.pos.y = b.y;
                self.segment += 1;
                remaining -= dist;
            } else {
                self.pos.x = current.x + to_b.x / dist * remaining;
                self.pos.y = current.y + to_b.y / dist * remaining;
                remaining = 0.0;
            }
            if remaining <= 0.0 {
                break;
            }
        }
    }

    pub fn inside_room(&self, min: Vec2, max: Vec2, margin: f32) -> bool {
        self.pos.x > min.x + margin
            && self.pos.x < max.x - margin
            && self.pos.y > min.y + margin
            && self.pos.y < max.y - margin
    }

    pub fn velocity(&self) -> Vec3 {
        let last = self.path.len().saturating_sub(1);
        let next = if self.segment < last {
            self.path[self.segment + 1]
        } else {
            self.path[0]
        };
        let current = Vec2::new(self.pos.x, self.pos.y);
        let delta = next.sub(current);
        let len = delta.length();
        if len < 1e-6 {
            return Vec3::ZERO;
        }
        let dir = delta.scale(1.0 / len);
        Vec3::new(dir.x, dir.y, 0.0).scale(self.speed)
    }
}

pub struct World {
    pub obstacles: Vec<Obstacle>,
    pub room_min: Vec2,
    pub room_max: Vec2,
    pub phone: Vec3,
    pub landing_pad: Vec3,
    pub pad_half: f32,
    pub hold_point: Vec3,
    pub person: Person,
}

impl World {
    pub fn new() -> Self {
        let room_min = Vec2::new(0.0, 0.0);
        let room_max = Vec2::new(12.0, 9.0);
        let wall_h = 2.4;
        let t = 0.15;

        let mut obstacles = Vec::new();

        // Walls. The east wall has a door gap at Y 4.5..6.0.
        obstacles.push(Obstacle::box_(
            Vec3::new(-t, -t, 0.0),
            Vec3::new(t, 9.0 + t, wall_h),
            ObstacleKind::Wall,
        ));
        obstacles.push(Obstacle::box_(
            Vec3::new(12.0, -t, 0.0),
            Vec3::new(12.0 + t, 4.5, wall_h),
            ObstacleKind::Wall,
        ));
        obstacles.push(Obstacle::box_(
            Vec3::new(12.0, 6.0, 0.0),
            Vec3::new(12.0 + t, 9.0 + t, wall_h),
            ObstacleKind::Wall,
        ));
        obstacles.push(Obstacle::box_(
            Vec3::new(-t, -t, 0.0),
            Vec3::new(12.0 + t, t, wall_h),
            ObstacleKind::Wall,
        ));
        obstacles.push(Obstacle::box_(
            Vec3::new(-t, 9.0 - t, 0.0),
            Vec3::new(12.0 + t, 9.0 + t, wall_h),
            ObstacleKind::Wall,
        ));

        // Table.
        obstacles.push(Obstacle::box_(
            Vec3::new(5.1, 1.5, 0.0),
            Vec3::new(6.9, 2.5, 0.75),
            ObstacleKind::Table,
        ));

        // Pillar.
        obstacles.push(Obstacle::box_(
            Vec3::new(8.8, 3.8, 0.0),
            Vec3::new(9.2, 4.2, 2.2),
            ObstacleKind::Pillar,
        ));

        // Another camera / surveillance device on a short pole.
        obstacles.push(Obstacle::box_(
            Vec3::new(10.35, 6.85, 0.0),
            Vec3::new(10.65, 7.15, 1.8),
            ObstacleKind::Device,
        ));

        let phone = Vec3::new(2.0, 2.0, 0.0);
        let landing_pad = Vec3::new(2.0, 5.5, 0.0);

        let path = vec![
            Vec2::new(5.0, 1.5),
            Vec2::new(8.0, 1.5),
            Vec2::new(10.0, 3.0),
            Vec2::new(11.4, 4.8),
            Vec2::new(13.5, 4.8),
            Vec2::new(13.5, 7.5),
            Vec2::new(11.4, 6.5),
            Vec2::new(9.0, 7.5),
            Vec2::new(7.0, 6.0),
            Vec2::new(6.0, 4.0),
            Vec2::new(5.0, 2.5),
            Vec2::new(5.0, 1.5),
        ];

        let person = Person::new(path, 0.7);

        Self {
            obstacles,
            room_min,
            room_max,
            phone,
            landing_pad,
            pad_half: 0.4,
            hold_point: Vec3::new(3.0, 7.0, 1.5),
            person,
        }
    }

    pub fn person_distance(&self, p: Vec3) -> f32 {
        let dx = p.x - self.person.pos.x;
        let dy = p.y - self.person.pos.y;
        (dx * dx + dy * dy).sqrt()
    }

    /// True if a sphere of the given radius at p can fit without touching any
    /// static obstacle, the person, or the phone keep-out circle.
    pub fn point_clear(
        &self,
        p: Vec3,
        drone_radius: f32,
        safety: f32,
        phone_keepout: f32,
    ) -> bool {
        let r = drone_radius + safety;
        if p.z < 0.05 || p.z > 2.8 {
            return false;
        }
        let phone_dist = (p.x - self.phone.x).hypot(p.y - self.phone.y);
        if phone_dist < phone_keepout + r {
            return false;
        }
        for obstacle in &self.obstacles {
            if obstacle.dist2d(Vec2::new(p.x, p.y)) < r {
                return false;
            }
        }
        let person_dist = self.person_distance(p);
        if person_dist < self.person.radius + r && p.z < 1.9 {
            return false;
        }
        true
    }

    /// Minimum distance from a point to any surface, minus the drone radius.
    /// Used for telemetry and for the visual overlay.
    pub fn clearance(&self, p: Vec3, drone_radius: f32) -> f32 {
        let mut best = f32::INFINITY;
        for obstacle in &self.obstacles {
            best = best.min(obstacle.dist2d(Vec2::new(p.x, p.y)) - drone_radius);
        }
        let person_gap = self.person_distance(p) - self.person.radius - drone_radius;
        if p.z < 1.9 {
            best = best.min(person_gap);
        }
        best
    }

    pub fn phone_distance(&self, p: Vec3) -> f32 {
        (p.x - self.phone.x).hypot(p.y - self.phone.y)
    }

    /// Ray/AABB intersection. Returns the distance along the ray, if any.
    pub fn ray_aabb(origin: Vec3, dir: Vec3, min: Vec3, max: Vec3) -> Option<f32> {
        let mut tmin = 0.0f32;
        let mut tmax = f32::INFINITY;

        for axis in 0..3 {
            let (o, d, lo, hi) = match axis {
                0 => (origin.x, dir.x, min.x, max.x),
                1 => (origin.y, dir.y, min.y, max.y),
                _ => (origin.z, dir.z, min.z, max.z),
            };
            if d.abs() < 1e-9 {
                if o < lo || o > hi {
                    return None;
                }
            } else {
                let t1 = (lo - o) / d;
                let t2 = (hi - o) / d;
                let t0 = t1.min(t2);
                let t1 = t1.max(t2);
                tmin = tmin.max(t0);
                tmax = tmax.min(t1);
                if tmin > tmax {
                    return None;
                }
            }
        }

        if tmax >= 0.0 {
            Some(tmin.max(0.0))
        } else {
            None
        }
    }

    /// Ray/vertical-cylinder intersection for the person.
    pub fn ray_cylinder(
        origin: Vec3,
        dir: Vec3,
        center: Vec2,
        radius: f32,
        z_min: f32,
        z_max: f32,
    ) -> Option<f32> {
        let ox = origin.x - center.x;
        let oy = origin.y - center.y;
        let a = dir.x * dir.x + dir.y * dir.y;
        if a < 1e-9 {
            return None;
        }
        let b = 2.0 * (ox * dir.x + oy * dir.y);
        let c = ox * ox + oy * oy - radius * radius;
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return None;
        }
        let root = disc.sqrt();
        let t0 = (-b - root) / (2.0 * a);
        let t1 = (-b + root) / (2.0 * a);
        let t = if t0 >= 0.0 {
            t0
        } else if t1 >= 0.0 {
            t1
        } else {
            return None;
        };
        let z = origin.z + dir.z * t;
        if z >= z_min && z <= z_max {
            Some(t)
        } else {
            None
        }
    }

    /// First-hit distance along a ray, or None if the ray is clear to `max_dist`.
    pub fn ray_distance(&self, origin: Vec3, dir: Vec3, max_dist: f32) -> Option<f32> {
        let mut best: Option<f32> = None;
        for obstacle in &self.obstacles {
            if let Some(t) = Self::ray_aabb(origin, dir, obstacle.min, obstacle.max) {
                if t <= max_dist && best.map(|b| t < b).unwrap_or(true) {
                    best = Some(t);
                }
            }
        }
        if let Some(t) = Self::ray_cylinder(
            origin,
            dir,
            Vec2::new(self.person.pos.x, self.person.pos.y),
            self.person.radius,
            0.0,
            1.8,
        ) {
            if t <= max_dist && best.map(|b| t < b).unwrap_or(true) {
                best = Some(t);
            }
        }
        best
    }

    /// Coarse first-person view for the pilot display. Each cell is one
    /// character: distance bands from clear to very close.
    pub fn render_camera(
        &self,
        drone: &Vec3,
        yaw: f32,
        pitch: f32,
        width: usize,
        height: usize,
    ) -> Vec<String> {
        let fwd = Vec2::new(yaw.cos(), yaw.sin());
        let right = Vec2::new(-yaw.sin(), yaw.cos());
        let aspect = width as f32 / height as f32;
        let max_dist = 8.0;
        let step = 0.04;
        let mut rows: Vec<String> = Vec::with_capacity(height);

        for y in 0..height {
            let mut row = String::with_capacity(width);
            // v = -1 at the bottom, +1 at the top.
            let v = if height == 1 {
                0.0
            } else {
                1.0 - 2.0 * (y as f32 / (height - 1) as f32)
            };
            for x in 0..width {
                let u = if width == 1 {
                    0.0
                } else {
                    2.0 * (x as f32 / (width - 1) as f32) - 1.0
                };
                let spread = 0.85;
                let dir = Vec3::new(
                    fwd.x * (1.0 + u * spread) + right.x * (u * spread),
                    fwd.y * (1.0 + u * spread) + right.y * (u * spread),
                    -pitch - v * 0.28,
                )
                .normalized();

                let mut hit = None;
                let mut travelled = 0.0;
                while travelled <= max_dist {
                    if let Some(t) = self.ray_distance(
                        *drone,
                        dir,
                        max_dist - travelled,
                    ) {
                        hit = Some(travelled + t);
                        break;
                    }
                    travelled += step;
                }

                let ch = match hit {
                    None => ' ',
                    Some(d) if d > 6.0 => '.',
                    Some(d) if d > 4.0 => ':',
                    Some(d) if d > 2.5 => 'o',
                    Some(d) if d > 1.4 => '#',
                    Some(_) => '@',
                };
                let _ = aspect;
                row.push(ch);
            }
            rows.push(row);
        }
        rows
    }
}