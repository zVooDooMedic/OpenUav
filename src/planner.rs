//! 2.5D grid planner: inflate obstacles and the phone keep-out circle, then
//! A* with 8-way movement and line-of-sight smoothing. Altitude is held by
//! the vehicle; the planner is deliberately conservative so every cell is
//! traversable by a sphere of the configured radius.

use crate::geom::{Vec2, Vec3};
use crate::world::World;

#[derive(Clone, Debug)]
pub struct PlanOptions {
    pub drone_radius: f32,
    pub safety: f32,
    pub phone_keepout: f32,
    pub resolution: f32,
}

impl Default for PlanOptions {
    fn default() -> Self {
        Self {
            drone_radius: 0.35,
            safety: 0.45,
            phone_keepout: 1.85,
            resolution: 0.25,
        }
    }
}

pub struct Grid {
    pub origin: Vec2,
    pub resolution: f32,
    pub width: usize,
    pub height: usize,
    pub blocked: Vec<bool>,
}

impl Grid {
    pub fn new(world: &World, options: &PlanOptions, phone_pos: Vec3, dynamic: &[Vec2]) -> Self {
        let margin = 1.5;
        let origin = Vec2::new(world.room_min.x - margin, world.room_min.y - margin);
        let max = Vec2::new(world.room_max.x + margin, world.room_max.y + margin);
        let width = ((max.x - origin.x) / options.resolution).ceil() as usize;
        let height = ((max.y - origin.y) / options.resolution).ceil() as usize;
        let mut blocked = vec![false; width * height];

        let r = options.drone_radius + options.safety;
        let phone_r = options.phone_keepout + r;

        for obstacle in &world.obstacles {
            let min = Vec2::new(obstacle.min.x, obstacle.min.y);
            let max = Vec2::new(obstacle.max.x, obstacle.max.y);
            let x0 = ((min.x - r - origin.x) / options.resolution)
                .floor()
                .max(0.0) as usize;
            let y0 = ((min.y - r - origin.y) / options.resolution)
                .floor()
                .max(0.0) as usize;
            let x1 = ((max.x + r - origin.x) / options.resolution).ceil() as usize;
            let y1 = ((max.y + r - origin.y) / options.resolution).ceil() as usize;
            for y in y0..=y1.min(height.saturating_sub(1)) {
                for x in x0..=x1.min(width.saturating_sub(1)) {
                    let p = Vec2::new(
                        origin.x + x as f32 * options.resolution,
                        origin.y + y as f32 * options.resolution,
                    );
                    if obstacle.dist2d(p) < r {
                        blocked[y * width + x] = true;
                    }
                }
            }
        }

        for p in dynamic {
            let x0 = ((p.x - r - origin.x) / options.resolution).floor().max(0.0) as usize;
            let y0 = ((p.y - r - origin.y) / options.resolution).floor().max(0.0) as usize;
            let x1 = ((p.x + r - origin.x) / options.resolution).ceil() as usize;
            let y1 = ((p.y + r - origin.y) / options.resolution).ceil() as usize;
            for y in y0..=y1.min(height.saturating_sub(1)) {
                for x in x0..=x1.min(width.saturating_sub(1)) {
                    let cx = origin.x + x as f32 * options.resolution;
                    let cy = origin.y + y as f32 * options.resolution;
                    if (cx - p.x).powi(2) + (cy - p.y).powi(2) < r * r {
                        blocked[y * width + x] = true;
                    }
                }
            }
        }

        // Phone keep-out circle.
        let x0 = ((phone_pos.x - phone_r - origin.x) / options.resolution)
            .floor()
            .max(0.0) as usize;
        let y0 = ((phone_pos.y - phone_r - origin.y) / options.resolution)
            .floor()
            .max(0.0) as usize;
        let x1 = ((phone_pos.x + phone_r - origin.x) / options.resolution).ceil() as usize;
        let y1 = ((phone_pos.y + phone_r - origin.y) / options.resolution).ceil() as usize;
        for y in y0..=y1.min(height.saturating_sub(1)) {
            for x in x0..=x1.min(width.saturating_sub(1)) {
                let cx = origin.x + x as f32 * options.resolution;
                let cy = origin.y + y as f32 * options.resolution;
                if (cx - phone_pos.x).powi(2) + (cy - phone_pos.y).powi(2) < phone_r * phone_r {
                    blocked[y * width + x] = true;
                }
            }
        }

        Grid {
            origin,
            resolution: options.resolution,
            width,
            height,
            blocked,
        }
    }

    pub fn index(&self, p: Vec2) -> Option<usize> {
        if p.x < self.origin.x || p.y < self.origin.y {
            return None;
        }
        let x = ((p.x - self.origin.x) / self.resolution).floor() as usize;
        let y = ((p.y - self.origin.y) / self.resolution).floor() as usize;
        if x >= self.width || y >= self.height {
            return None;
        }
        Some(y * self.width + x)
    }

    pub fn is_blocked(&self, p: Vec2) -> bool {
        self.index(p).map(|i| self.blocked[i]).unwrap_or(true)
    }

    pub fn point(&self, index: usize) -> Vec2 {
        Vec2::new(
            self.origin.x + (index % self.width) as f32 * self.resolution,
            self.origin.y + (index / self.width) as f32 * self.resolution,
        )
    }
}

struct OpenEntry {
    index: usize,
    f: f32,
}

impl Copy for OpenEntry {}
impl Clone for OpenEntry {
    fn clone(&self) -> Self {
        *self
    }
}

struct BinaryHeap {
    items: Vec<OpenEntry>,
}

impl BinaryHeap {
    fn new() -> Self {
        Self { items: Vec::new() }
    }

    fn push(&mut self, entry: OpenEntry) {
        self.items.push(entry);
        let mut child = self.items.len() - 1;
        while child > 0 {
            let parent = (child - 1) / 2;
            if self.items[parent].f <= self.items[child].f {
                break;
            }
            self.items.swap(parent, child);
            child = parent;
        }
    }

    fn pop(&mut self) -> Option<OpenEntry> {
        if self.items.is_empty() {
            return None;
        }
        let top = self.items[0];
        let last = self.items.pop().unwrap();
        if !self.items.is_empty() {
            self.items[0] = last;
            let mut root = 0;
            loop {
                let left = root * 2 + 1;
                let right = left + 1;
                let mut smallest = root;
                if left < self.items.len() && self.items[left].f < self.items[smallest].f {
                    smallest = left;
                }
                if right < self.items.len() && self.items[right].f < self.items[smallest].f {
                    smallest = right;
                }
                if smallest == root {
                    break;
                }
                self.items.swap(root, smallest);
                root = smallest;
            }
        }
        Some(top)
    }
}

fn heuristic(a: Vec2, b: Vec2) -> f32 {
    a.distance(b)
}

/// A* over the grid. Returns cell centres from start to goal, or None.
pub fn astar(grid: &Grid, start: Vec2, goal: Vec2) -> Option<Vec<Vec2>> {
    let start_idx = grid.index(start)?;
    let goal_idx = grid.index(goal)?;
    if grid.blocked[start_idx] || grid.blocked[goal_idx] {
        return None;
    }

    let mut g = vec![f32::INFINITY; grid.width * grid.height];
    let mut parent = vec![usize::MAX; grid.width * grid.height];
    let mut closed = vec![false; grid.width * grid.height];
    let mut open = BinaryHeap::new();

    g[start_idx] = 0.0;
    open.push(OpenEntry {
        index: start_idx,
        f: heuristic(grid.point(start_idx), grid.point(goal_idx)),
    });

    let moves: [(i32, i32, f32); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, 1.41421356),
        (1, -1, 1.41421356),
        (-1, 1, 1.41421356),
        (-1, -1, 1.41421356),
    ];

    while let Some(current) = open.pop() {
        if closed[current.index] {
            continue;
        }
        closed[current.index] = true;
        if current.index == goal_idx {
            let mut path = Vec::new();
            let mut node = goal_idx;
            while node != usize::MAX {
                path.push(grid.point(node));
                if node == start_idx {
                    break;
                }
                node = parent[node];
            }
            path.reverse();
            return Some(path);
        }

        let cx = (current.index % grid.width) as i32;
        let cy = (current.index / grid.width) as i32;
        for (dx, dy, cost) in moves {
            let nx = cx + dx;
            let ny = cy + dy;
            if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                continue;
            }
            let neighbour = (ny as usize) * grid.width + (nx as usize);
            if closed[neighbour] || grid.blocked[neighbour] {
                continue;
            }
            if dx != 0 && dy != 0 {
                let side_a = (cy as usize) * grid.width + (nx as usize);
                let side_b = (ny as usize) * grid.width + (cx as usize);
                if grid.blocked[side_a] || grid.blocked[side_b] {
                    continue;
                }
            }
            let tentative = g[current.index] + cost;
            if tentative < g[neighbour] {
                g[neighbour] = tentative;
                parent[neighbour] = current.index;
                let f = tentative + heuristic(grid.point(neighbour), grid.point(goal_idx));
                open.push(OpenEntry {
                    index: neighbour,
                    f,
                });
            }
        }
    }

    None
}

/// Line-of-sight check against the inflated grid. Sampling is dense enough
/// for the 0.25 m grid and the 0.8 m inflation radius.
fn segment_clear(grid: &Grid, a: Vec2, b: Vec2, radius_cells: f32) -> bool {
    let dist = a.distance(b);
    if dist < 1e-6 {
        return !grid.is_blocked(a);
    }
    let steps = (dist / 0.15).ceil() as usize;
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let p = a.lerp(b, t);
        if grid.is_blocked(p) {
            return false;
        }
        let _ = radius_cells;
    }
    true
}

/// Shortcut the path as far as the inflated grid allows.
pub fn smooth_path(grid: &Grid, path: &[Vec2]) -> Vec<Vec2> {
    if path.len() <= 2 {
        return path.to_vec();
    }
    let mut out = Vec::with_capacity(path.len());
    let mut anchor = 0;
    out.push(path[0]);
    while anchor < path.len() - 1 {
        let mut farthest = anchor + 1;
        for candidate in (anchor + 2)..path.len() {
            if segment_clear(grid, path[anchor], path[candidate], 0.0) {
                farthest = candidate;
            } else {
                break;
            }
        }
        out.push(path[farthest]);
        anchor = farthest;
    }
    out
}

/// Plan a 2D path from `start` to `goal`. `dynamic` are additional blocked
/// points (the person, for example) in world metres.
pub fn plan_path(
    world: &World,
    start: Vec2,
    goal: Vec2,
    dynamic: &[Vec2],
    options: &PlanOptions,
    phone_pos: Vec3,
) -> Option<Vec<Vec2>> {
    let grid = Grid::new(world, options, phone_pos, dynamic);
    let raw = astar(&grid, start, goal)?;
    Some(smooth_path(&grid, &raw))
}

/// Full 3D feasibility for a point, including altitude and the phone keep-out.
pub fn point_clear(world: &World, p: Vec3, options: &PlanOptions, phone_pos: Vec3) -> bool {
    let r = options.drone_radius + options.safety;
    if p.z < 0.05 || p.z > 2.8 {
        return false;
    }
    let phone_dist = (p.x - phone_pos.x).hypot(p.y - phone_pos.y);
    if phone_dist < options.phone_keepout + r {
        return false;
    }
    for obstacle in &world.obstacles {
        if obstacle.dist2d(Vec2::new(p.x, p.y)) < r {
            return false;
        }
    }
    true
}
