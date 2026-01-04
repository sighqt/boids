use macroquad::prelude::*;
// new_b here
#[derive(Debug, Clone, Copy)]
struct Boid {
    pos: Vec2,
    vel: Vec2,
}

#[macroquad::main("boids")]
async fn main() {
    // initial state
    let mut boids: Vec<Boid> = (0..200).map(|_| random_boid()).collect();
    let mut next = boids.clone(); // same length, overwritten on next frame

    loop {
        let dt = get_frame_time();

        // update: read from 'boids', write into 'next'
        for (i, b) in boids.iter().enumerate() {
            let mut new_b = *b;
            new_b.pos += new_b.vel * dt;
            wrap(&mut new_b.pos);
            next[i] = new_b;
        }

        // swap bufs
        std::mem::swap(&mut boids, &mut next);

        // draw
        clear_background(BLACK);
        for b in boids.iter() {
            draw_circle(b.pos.x, b.pos.y, 3.0, WHITE);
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
