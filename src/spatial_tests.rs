//! Runs identical random worlds with the spatial hash and with brute force, and
//! requires them to behave exactly alike.

use crate::*;

const WALL: u32 = 1;
const ACTOR: u32 = 2;
const GHOST: u32 = 4;
const STEPS: usize = 600;

struct Rng(u64);

impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }

    fn unit(&mut self) -> f32 {
        self.below(10_000) as f32 / 10_000.0
    }

    fn pick<T: Copy>(&mut self, items: &[T]) -> T {
        items[self.below(items.len())]
    }

    fn point(&mut self, width: u32, height: u32) -> Vec2 {
        vec2(self.unit() * width as f32, self.unit() * height as f32)
    }

    fn input(&mut self) -> Vec2 {
        if self.below(6) == 0 {
            Vec2::ZERO
        } else {
            vec2(self.unit() * 2.0 - 1.0, self.unit() * 2.0 - 1.0)
        }
    }
}

fn config(rng: &mut Rng) -> EntityConfig {
    let motion = match rng.below(6) {
        0 => Motion::Direct { max_speed: 2.0 + rng.unit() * 20.0 },
        1 => Motion::Inertial { max_speed: 9.0, accel: 20.0, drag: 3.0, turn_rate: None },
        2 => Motion::Steer {
            max_speed: 7.0,
            reverse_speed: 3.0,
            accel: 15.0,
            drag: 5.0,
            turn_rate: 4.0,
        },
        3 => Motion::Grid { speed: 2.0 + rng.unit() * 8.0, turn_delay: 0.05 },
        4 => Motion::Lane { speed: 5.0, keep_going: rng.below(2) == 0 },
        _ => Motion::Aligned { speed: 5.0, spacing: 0.5, instant: rng.below(2) == 0 },
    };
    let cell_mover = matches!(motion, Motion::Grid { .. } | Motion::Lane { .. });
    // Mostly small, with a few that span several buckets.
    let size = if rng.below(15) == 0 {
        rng.pick(&[vec2(3.0, 3.0), vec2(6.0, 2.0), vec2(9.0, 9.0)])
    } else if cell_mover {
        vec2(1.0, 1.0)
    } else {
        rng.pick(&[vec2(0.4, 0.4), vec2(0.8, 0.8), vec2(1.0, 1.0), vec2(1.5, 0.7)])
    };
    EntityConfig {
        size,
        motion,
        response: rng.pick(&[
            Response::Stop,
            Response::Slide { corner_assist: 0.3 },
            Response::Bounce { restitution: 0.8 },
        ]),
        layers: rng.pick(&[ACTOR, ACTOR, GHOST]),
        solid_mask: rng.pick(&[WALL | ACTOR, WALL | ACTOR, WALL, 0]),
        contact_mask: rng.pick(&[0, ACTOR, ACTOR | GHOST, WALL]),
        contact_mode: rng.pick(&[
            ContactMode::Transitions,
            ContactMode::EveryTick,
            ContactMode::Once,
        ]),
        ..Default::default()
    }
}

/// Runs one scenario and returns how many events it compared.
fn compare(seed: u64, width: u32, height: u32, count: usize, loop_x: bool, loop_y: bool) -> usize {
    let mut rng = Rng(seed);
    let mut grid = Grid::new(width, height);
    grid.loop_x = loop_x;
    grid.loop_y = loop_y;
    grid.out_of_bounds = if rng.below(2) == 0 { u32::MAX } else { 0 };
    for y in 0..height as i32 {
        for x in 0..width as i32 {
            if rng.below(100) < 5 {
                grid.set(x, y, WALL);
            }
        }
    }
    let mut hashed = World::new(grid.clone());
    let mut brute = World::new(grid);
    brute.brute_force = true;

    let mut ids = Vec::new();
    for _ in 0..count {
        let (c, at) = (config(&mut rng), rng.point(width, height));
        let id = hashed.spawn(c.clone(), at);
        assert_eq!(id, brute.spawn(c, at));
        ids.push(id);
    }

    let mut compared = 0;
    for step in 0..STEPS {
        let context = format!("seed {seed}, {width}x{height}, loop {loop_x}/{loop_y}, step {step}");
        for _ in 0..(count / 10).max(1) {
            let (id, input) = (rng.pick(&ids), rng.input());
            hashed.set_input(id, input);
            brute.set_input(id, input);
        }
        // Everything else that can move or change an entity, now and then.
        let slot = rng.below(ids.len());
        let id = ids[slot];
        match rng.below(12) {
            0 => {
                let (push, lockout) = (rng.input() * 15.0, rng.unit() * 0.2);
                hashed.apply_impulse(id, push, lockout);
                brute.apply_impulse(id, push, lockout);
            }
            1 => {
                let at = rng.point(width, height);
                hashed.set_position(id, at);
                brute.set_position(id, at);
            }
            2 => {
                let c = config(&mut rng);
                assert_eq!(hashed.set_config(id, c.clone()), brute.set_config(id, c), "{context}");
            }
            3 => {
                assert_eq!(hashed.despawn(id), brute.despawn(id), "{context}");
                let (c, at) = (config(&mut rng), rng.point(width, height));
                ids[slot] = hashed.spawn(c.clone(), at);
                assert_eq!(ids[slot], brute.spawn(c, at));
            }
            // Reshaping the grid forces the hash to be rebuilt.
            4 if rng.below(20) == 0 => {
                hashed.grid.loop_x = !hashed.grid.loop_x;
                brute.grid.loop_x = !brute.grid.loop_x;
            }
            _ => {}
        }

        let events = hashed.step(1.0 / 60.0);
        assert_eq!(events, brute.step(1.0 / 60.0), "events differ: {context}");
        compared += events.len();
        for ((a_id, a), (b_id, b)) in hashed.entities().zip(brute.entities()) {
            assert_eq!(a_id, b_id, "{context}");
            assert_eq!(a.position(), b.position(), "position of {a_id:?}: {context}");
        }

        for _ in 0..4 {
            let id = rng.pick(&ids);
            let reach = rng.unit() * 12.0;
            assert_eq!(
                hashed.entity_ahead(id, ACTOR | GHOST, reach),
                brute.entity_ahead(id, ACTOR | GHOST, reach),
                "entity_ahead: {context}"
            );
            let corner = rng.point(width, height) - Vec2::splat(3.0);
            let area = Rect { min: corner, size: vec2(rng.unit() * 10.0, rng.unit() * 10.0) };
            assert_eq!(
                hashed.entities_in_rect(area, ACTOR | GHOST),
                brute.entities_in_rect(area, ACTOR | GHOST),
                "entities_in_rect: {context}"
            );
        }
    }
    compared
}

#[test]
fn spatial_hash_matches_brute_force() {
    // Map sizes include non-multiples of the bucket size and maps tiny enough
    // for entities to reach round a looping edge.
    let maps = [(64, 64, 150), (23, 17, 60), (13, 31, 80), (5, 7, 8), (3, 3, 4), (40, 9, 90)];
    let mut total = 0;
    let mut runs = 0;
    for (width, height, count) in maps {
        for loops in 0..4 {
            for _ in 0..5 {
                let seed = 0x9E37_79B9_7F4A_7C15u64.wrapping_mul(runs as u64 + 1) | 1;
                total += compare(seed, width, height, count, loops & 1 != 0, loops & 2 != 0);
                runs += 1;
            }
        }
    }
    println!("{runs} runs of {STEPS} steps matched over {total} events");
}
