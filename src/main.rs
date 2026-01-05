use macroquad::prelude::*;

// ALL CONSTANT VALUES ARE IMPORTANT AND SOON WILL BE DERIVED FROM SOME
// SLIDERS WHICH SHOULD GENERATE ON START FOR IO shenanigans

// how far boids can percieve other boids (notice me)
const PERCEPTION_RADIUS: f32 = 60.0;

// separation factor (personal space)
const SEPARATION_RADIUS: f32 = 20.0;

// cell size for grid calcs. a cell should be just as big as
// perception radius or just a little bigger?
const CELL_SIZE: f32 = PERCEPTION_RADIUS;

// speed limit (subject to change)
const MAX_SPEED: f32 = 120.0; // px/sec
// steering strength
const MAX_FORCE: f32 = 200.0; // px/sec^2 (steering strength)

// used to steer toward neighbors center
const W_COHESION: f32 = 0.8;
// used to align with neighbors speed
const W_ALIGNMENT: f32 = 1.0;
// used to steer away from close neighbors
const W_SEPARATION: f32 = 1.4;

// computes the length of vec
// if length of v is greater than max and less than 0
// returns v * quotient of max len & len
// else v
fn limit(v: Vec2, max_len: f32) -> Vec2 {
    let len = v.length();
    if len > max_len && len > 0.0 {
        v * (max_len / len)
    } else {
        v
    }
}

// flock function -> subject to calibration, relies heavily on static values for now
//
//
fn flock(i: usize, boids: &[Boid], grid: &Grid) -> Vec2 {
    let b = boids[i];

    let mut count = 0.0;
    let mut center = Vec2::ZERO; // for cohesion
    let mut avg_vel = Vec2::ZERO; // for alignment

    let mut sep_count = 0.0;
    let mut sep = Vec2::ZERO; // for separation

    for j in grid.candidates_3x3(b.pos) {
        if j == i {
            continue;
        }
        let other = boids[j];

        let offset = other.pos - b.pos;
        let dist = offset.length();

        if dist > 0.0 && dist < PERCEPTION_RADIUS {
            count += 1.0;
            center += other.pos;
            avg_vel += other.vel;
        }

        if dist > 0.0 && dist < SEPARATION_RADIUS {
            // push away more strongly when very close
            sep_count += 1.0;
            let away = (b.pos - other.pos) / (dist * dist);
            sep += away;
        }
    }

    let mut acc = Vec2::ZERO;

    // Cohesion: steer toward neighbors' center
    if count > 0.0 {
        center /= count;
        let desired = (center - b.pos).normalize_or_zero() * MAX_SPEED;
        let steer = limit(desired - b.vel, MAX_FORCE);
        acc += steer * W_COHESION;
    }

    // Alignment: steer toward neighbors' average velocity
    if count > 0.0 {
        avg_vel /= count;
        let desired = avg_vel.normalize_or_zero() * MAX_SPEED;
        let steer = limit(desired - b.vel, MAX_FORCE);
        acc += steer * W_ALIGNMENT;
    }

    // Separation: steer away from close neighbors
    if sep_count > 0.0 {
        sep /= sep_count;
        let desired = sep.normalize_or_zero() * MAX_SPEED;
        let steer = limit(desired - b.vel, MAX_FORCE);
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

impl Grid {
    fn new(cell_size: f32) -> Self {
        let cols = (screen_width() / cell_size).ceil() as i32;
        let rows = (screen_height() / cell_size).ceil() as i32;
        let buckets = vec![Vec::new(); (cols * rows) as usize];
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
        cx = cy.rem_euclid(self.cols);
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

    fn candidates_3x3<'a>(&'a self, pos: Vec2) -> impl Iterator<Item = usize> + 'a {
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
}

#[macroquad::main("boids")]
async fn main() {
    // initial state
    let mut boids: Vec<Boid> = (0..200).map(|_| random_boid()).collect();
    let mut next = boids.clone(); // same length, overwritten on next frame

    let mut grid = Grid::new(CELL_SIZE);

    loop {
        let dt = get_frame_time();

        grid.build(&boids);

        for i in 0..boids.len() {
            let b = boids[i];

            let acc = flock(i, &boids, &grid);

            let mut new_b = b;
            new_b.vel = limit(new_b.vel + acc * dt, MAX_SPEED);
            new_b.pos += new_b.vel * dt;
            wrap(&mut new_b.pos);

            next[i] = new_b;
        }

        std::mem::swap(&mut boids, &mut next);

        // draws background as black (in space i guess)
        clear_background(BLACK);

        for b in boids.iter() {
            draw_boid_triangle(b.pos, b.vel);
        }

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

/// handles wrapping of boids when crossing x and y boundaries
fn wrap(pos: &mut Vec2) {
    let w = screen_width();
    let h = screen_height();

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

    draw_triangle(tip, left, right, RED);
}
