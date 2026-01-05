use macroquad::prelude::*;
use rayon::prelude::*;
use std::time::Instant;

// ALL CONSTANT VALUES ARE IMPORTANT AND SOON WILL BE DERIVED FROM SOME
// SLIDERS WHICH SHOULD GENERATE ON START FOR IO shenanigans

// how far boids can percieve other boids (notice me)
const PERCEPTION_RADIUS: f32 = 50.0;
const PERCEPTION_RADIUS2: f32 = PERCEPTION_RADIUS * PERCEPTION_RADIUS;

// separation factor (personal space)
const SEPARATION_RADIUS: f32 = 12.0;
const SEPARATION_RADIUS2: f32 = SEPARATION_RADIUS * SEPARATION_RADIUS;

// cell size for grid calcs. a cell should be just as big as
// perception radius or just a little bigger?
const CELL_SIZE: f32 = PERCEPTION_RADIUS;

// speed limit (subject to change)
const MAX_SPEED: f32 = 120.0; // px/sec
// steering strength
const MAX_FORCE: f32 = 120.0; // px/sec^2 (steering strength)

// used to steer toward neighbors center
const W_COHESION: f32 = 0.4;
// used to align with neighbors speed
const W_ALIGNMENT: f32 = 1.6;
// used to steer away from close neighbors
const W_SEPARATION: f32 = 2.0;

const MIN_SPEED: f32 = 90.0;
const FOV_COS: f32 = -0.7;

const MAX_TURN_RATE: f32 = 2.0; // radians/sec (2.0 - 4.0 mainly)

fn rotate_towards(current: Vec2, desired: Vec2, max_angle: f32) -> Vec2 {
    let current_len = current.length();
    let desired_len = desired.length();

    if current_len == 0.0 {
        return desired;
    }
    if desired_len == 0.0 {
        return current;
    }

    let c = current / current_len;
    let d = desired / desired_len;

    let dot = c.dot(d).clamp(-1.0, 1.0);
    let angle = dot.acos();

    if angle <= max_angle {
        return d * desired_len; // can reach desired this frame
    }

    // 2D cross (z-component) tells us which way to rotate
    let cross = c.x * d.y - c.y * d.x;
    let sign = if cross < 0.0 { -1.0 } else { 1.0 };
    let step = max_angle * sign;

    let (s, co) = step.sin_cos();
    let rotated_dir = vec2(c.x * co - c.y * s, c.x * s + c.y * co);

    rotated_dir * desired_len
}

fn clamp_speed(v: Vec2) -> Vec2 {
    let s = v.length();
    if s == 0.0 {
        vec2(MIN_SPEED, 0.0)
    } else if s < MIN_SPEED {
        v * (MIN_SPEED / s)
    } else if s > MAX_SPEED {
        v * (MAX_SPEED / s)
    } else {
        v
    }
}

// computes the length of vec
// if length of v is greater than max and less than 0
// returns v * quotient of max len & len
// else v
fn limit(v: Vec2, max_len: f32) -> Vec2 {
    let len2 = v.length_squared();
    let max2 = max_len * max_len;
    if len2 > max2 && len2 > 0.0 {
        v * (max_len / len2.sqrt())
    } else {
        v
    }
}

// flock function -> subject to calibration, relies heavily on static values for now
//
//
fn flock(i: usize, boids: &[Boid], grid: &Grid) -> Vec2 {
    let b = boids[i];

    let mut weight_sum: f32 = 0.0;
    let mut center = Vec2::ZERO; // for cohesion
    let mut avg_vel = Vec2::ZERO; // for alignment

    let mut sep_count: u32 = 0;
    let mut sep = Vec2::ZERO; // for separation

    let fwd = b.vel.normalize_or_zero();

    let (cx, cy) = grid.cell_xy(b.pos);

    for dy in -1..=1 {
        for dx in -1..=1 {
            for &j in grid.bucket(cx + dx, cy + dy) {
                if j == i {
                    continue;
                }
                let other = boids[j];
                let offset = other.pos - b.pos;
                let dist2 = offset.length_squared();

                if dist2 == 0.0 {
                    continue;
                }

                if dist2 < PERCEPTION_RADIUS2 {
                    let dir_to = offset.normalize_or_zero();
                    let in_view = fwd == Vec2::ZERO || fwd.dot(dir_to) > FOV_COS;

                    if in_view {
                        let weight = (1.0 - dist2 / PERCEPTION_RADIUS2).max(0.0); // 1 near, 0 at edge
                        weight_sum += weight;
                        center += other.pos * weight;
                        avg_vel += other.vel * weight;
                    }
                }

                if dist2 < SEPARATION_RADIUS2 {
                    sep_count += 1;
                    // strong push when close; avoid divide by zero
                    sep += (-offset) / dist2.max(1e-6);
                }
            }
        }
    }

    let mut acc = Vec2::ZERO;

    // Cohesion: steer toward neighbors' center
    // and
    // Alignment: steer toward neighbors' average velocity
    if weight_sum > 0.0 {
        let inv = 1.0 / weight_sum;
        center *= inv;
        avg_vel *= inv;

        let desired_cohesion = (center - b.pos).normalize_or_zero() * MAX_SPEED;
        acc += limit(desired_cohesion - b.vel, MAX_FORCE) * W_COHESION;

        let desired_align = avg_vel.normalize_or_zero() * MAX_SPEED;
        acc += limit(desired_align - b.vel, MAX_FORCE) * W_ALIGNMENT;
    }

    // Separation: steer away from close neighbors
    if sep_count > 0 {
        sep *= 1.0 / (sep_count as f32);

        let desired_sep = sep.normalize_or_zero() * MAX_SPEED;
        let steer = limit(desired_sep - b.vel, MAX_FORCE);
        acc += steer * W_SEPARATION;
    }

    acc
}

// new_b here
#[derive(Debug, Clone, Copy)]
struct Boid {
    pos: Vec2,
    vel: Vec2,
}

struct Grid {
    cell_size: f32,
    cols: i32,
    rows: i32,
    buckets: Vec<Vec<usize>>,
}

// How we divde
impl Grid {
    fn new(cell_size: f32) -> Self {
        let cols = (screen_width() / cell_size).ceil() as i32;
        let rows = (screen_height() / cell_size).ceil() as i32;

        let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); (cols * rows) as usize];
        for b in buckets.iter_mut() {
            b.reserve(8);
        }

        Self {
            cell_size,
            cols,
            rows,
            buckets,
        }
    }

    fn clear(&mut self) {
        for b in self.buckets.iter_mut() {
            b.clear();
        }
    }

    fn cell_xy(&self, pos: Vec2) -> (i32, i32) {
        let mut cx = (pos.x / self.cell_size).floor() as i32;
        let mut cy = (pos.y / self.cell_size).floor() as i32;

        // wrap cell coords so edges play nice on wraparound
        cx = cx.rem_euclid(self.cols);
        cy = cy.rem_euclid(self.rows);
        (cx, cy)
    }

    fn idx(&self, cx: i32, cy: i32) -> usize {
        (cy * self.cols + cx) as usize
    }

    fn insert(&mut self, boid_index: usize, pos: Vec2) {
        let (cx, cy) = self.cell_xy(pos);
        let id = self.idx(cx, cy);
        self.buckets[id].push(boid_index);
    }

    fn build(&mut self, boids: &[Boid]) {
        self.clear();
        for (i, b) in boids.iter().enumerate() {
            self.insert(i, b.pos);
        }
    }

    fn _candidates_3x3<'a>(&'a self, pos: Vec2) -> impl Iterator<Item = usize> + 'a {
        let (cx, cy) = self.cell_xy(pos);

        (-1..=1).flat_map(move |dy| {
            (-1..=1).flat_map(move |dx| {
                let nx = (cx + dx).rem_euclid(self.cols);
                let ny = (cy + dy).rem_euclid(self.rows);
                let id = self.idx(nx, ny);
                self.buckets[id].iter().copied()
            })
        })
    }

    fn bucket(&self, cx: i32, cy: i32) -> &[usize] {
        let cx = cx.rem_euclid(self.cols);
        let cy = cy.rem_euclid(self.rows);
        let id = self.idx(cx, cy);
        &self.buckets[id]
    }
}

#[macroquad::main("boids")]
async fn main() {
    // initial state
    let mut boids: Vec<Boid> = (0..2000).map(|_| random_boid()).collect();
    let mut next = boids.clone(); // same length, overwritten on next frame

    let mut grid = Grid::new(CELL_SIZE);

    let mut overlay = String::new();
    let mut overlay_timer = 0.0f32;

    loop {
        let frame_start = Instant::now();

        // frame parameters (main thread only)
        let dt = get_frame_time();
        let w = screen_width();
        let h = screen_height();

        // build grid
        let t0 = Instant::now();
        grid.build(&boids);
        let grid_ms = t0.elapsed().as_secs_f64() * 1000.0;

        // update (parallel)
        let t1 = Instant::now();
        next.par_iter_mut().enumerate().for_each(|(i, out)| {
            let b = boids[i];
            let acc = flock(i, &boids, &grid);

            let mut new_b = b;

            let desired_vel = b.vel + acc * dt;
            let max_step = MAX_TURN_RATE * dt;

            let turned_vel = rotate_towards(b.vel, desired_vel, max_step);

            new_b.vel = clamp_speed(turned_vel);
            new_b.pos += new_b.vel * dt;

            // do wrapping without need for &mut borrow outside this closure
            let mut p = new_b.pos;
            wrap_with_bounds(&mut p, w, h);
            new_b.pos = p;

            *out = new_b;
        });
        let update_ms = t1.elapsed().as_secs_f64() * 1000.0;

        // swap
        std::mem::swap(&mut boids, &mut next);

        // draw
        let t2 = Instant::now();
        clear_background(BLACK);
        for b in boids.iter() {
            draw_boid_triangle(b.pos, b.vel);
        }

        let draw_ms = t2.elapsed().as_secs_f64() * 1000.0;

        // overlay debugging text
        let total_ms = frame_start.elapsed().as_secs_f64() * 1000.0;

        overlay_timer += dt;
        if overlay_timer >= 0.2 {
            overlay_timer = 0.0;
            overlay = format!(
                "FPS: {} | total {:.2}ms | grid {:.2}ms | update {:.2}ms | draw {:.2}ms | boids {}",
                get_fps(),
                total_ms,
                grid_ms,
                update_ms,
                draw_ms,
                boids.len(),
            );
        }
        draw_text(&overlay, 20.0, 30.0, 20.0, WHITE);
        next_frame().await;
    }
}

fn random_boid() -> Boid {
    let w = screen_width();
    let h = screen_height();

    let pos = vec2(rand::gen_range(0.0, w), rand::gen_range(0.0, h));

    // rand direction, slow speed
    let dir = vec2(rand::gen_range(-1.0, 1.0), rand::gen_range(-1.0, 1.0));
    let vel = dir.normalize_or_zero() * rand::gen_range(30.0, 80.0);

    Boid { pos, vel }
}

fn wrap_with_bounds(pos: &mut Vec2, w: f32, h: f32) {
    if pos.x < 0.0 {
        pos.x += w;
    }
    if pos.x >= w {
        pos.x -= w;
    }
    if pos.y < 0.0 {
        pos.y += h;
    }
    if pos.y >= h {
        pos.y -= h;
    }
}

/// drawing boids as triangles
/// takes 2 parameters - position and velocity (2 dimensional Vecs)
fn draw_boid_triangle(pos: Vec2, vel: Vec2) {
    //
    let mut fwd = vel.normalize_or_zero();

    if fwd.length() == 0.0 {
        fwd = vec2(1.0, 0.0); // fallback direction if 0
    }
    let side = vec2(-fwd.y, fwd.x);

    let l = 10.0; // triangle height
    let w = l / 3.0_f32.sqrt(); // equilateral half-base width (~ l * 0.577)

    let tip = pos + fwd * l;
    let base_center = pos - fwd * (l * 0.5);
    let left = base_center + side * w;
    let right = base_center - side * w;

    draw_triangle(tip, left, right, PINK);
}
