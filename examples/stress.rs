//! Headless stress test: how many entities fit in one 60 Hz frame?
//!
//! `cargo run --release --example stress`
//!
//! Optionally pass the time budget per step in milliseconds (default 16.67):
//! `cargo run --release --example stress -- 4`
//!
//! Each scenario doubles the entity count until a step costs more than the
//! budget. Density stays the same as the count grows (one entity per
//! `CELLS_PER_ENTITY` cells).

use bl_topdown_entity::*;
use std::time::{Duration, Instant};

const WALL: u32 = 1;
const ACTOR: u32 = 2;
const CELLS_PER_ENTITY: usize = 8;
const WALL_PERCENT: usize = 5;
const DT: f32 = 1.0 / 60.0;
const WARMUP_STEPS: usize = 30;
const MAX_STEPS: usize = 300;
const MAX_TIME: Duration = Duration::from_secs(2);
const MAX_ENTITIES: usize = 102_400;

/// A small deterministic generator, so runs can be compared.
struct Rng(u64);

impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }

    fn direction(&mut self) -> Vec2 {
        [vec2(1.0, 0.0), vec2(0.0, 1.0), vec2(-1.0, 0.0), vec2(0.0, -1.0)][self.below(4)]
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Scenario {
    /// Only walls are solid. The library still scans past every other entity.
    WallsOnly,
    Direct,
    Grid,
    /// Direct movement with entity contact events as well.
    DirectContacts,
    /// `Direct`, plus one `entity_ahead` and one `entities_in_rect` per entity.
    Queries,
}

impl Scenario {
    fn name(self) -> &'static str {
        match self {
            Scenario::WallsOnly => "walls only",
            Scenario::Direct => "direct",
            Scenario::Grid => "grid",
            Scenario::DirectContacts => "direct + contacts",
            Scenario::Queries => "direct + queries",
        }
    }

    fn config(self) -> EntityConfig {
        let mut c = EntityConfig {
            layers: ACTOR,
            solid_mask: WALL | ACTOR,
            motion: Motion::Direct { max_speed: 4.0 },
            ..Default::default()
        };
        match self {
            Scenario::WallsOnly => c.solid_mask = WALL,
            Scenario::Grid => {
                c.size = vec2(1.0, 1.0);
                c.shaping.directions = Directions::Four;
                c.motion = Motion::Grid { speed: 4.0, turn_delay: 0.0 };
            }
            Scenario::DirectContacts => {
                // Not solid to each other, so that they can overlap.
                c.solid_mask = WALL;
                c.contact_mask = ACTOR;
            }
            Scenario::Direct | Scenario::Queries => {}
        }
        c
    }
}

fn build(scenario: Scenario, count: usize, rng: &mut Rng) -> (World, Vec<EntityId>) {
    let cells = count * CELLS_PER_ENTITY;
    let side = (cells as f64).sqrt().ceil() as u32;
    let mut grid = Grid::new(side, side);
    let mut open = Vec::new();
    for y in 0..side as i32 {
        for x in 0..side as i32 {
            if rng.below(100) < WALL_PERCENT {
                grid.set(x, y, WALL);
            } else {
                open.push(vec2(x as f32 + 0.5, y as f32 + 0.5));
            }
        }
    }
    let mut world = World::new(grid);
    let ids = (0..count)
        .map(|_| {
            let at = open.swap_remove(rng.below(open.len()));
            let id = world.spawn(scenario.config(), at);
            world.set_input(id, rng.direction());
            id
        })
        .collect();
    (world, ids)
}

struct Sample {
    average: Duration,
    worst: Duration,
    events_per_step: usize,
    interrupted: usize,
}

fn measure(scenario: Scenario, count: usize) -> Sample {
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    let (mut world, ids) = build(scenario, count, &mut rng);
    let (mut total, mut worst) = (Duration::ZERO, Duration::ZERO);
    let (mut steps, mut events, mut interrupted) = (0, 0, 0);
    let started = Instant::now();
    let mut tick = 0;

    while steps < MAX_STEPS && (steps == 0 || started.elapsed() < MAX_TIME) {
        // About 2% of the crowd changes direction each step.
        for _ in 0..(count / 50).max(1) {
            let id = ids[rng.below(ids.len())];
            world.set_input(id, rng.direction());
        }

        let before = Instant::now();
        let happened = world.step(DT);
        if scenario == Scenario::Queries {
            for &id in &ids {
                let Some(at) = world.get(id).map(Entity::position) else { continue };
                std::hint::black_box(world.entity_ahead(id, ACTOR, 3.0));
                let area = Rect::from_center(at, vec2(3.0, 3.0));
                std::hint::black_box(world.entities_in_rect(area, ACTOR));
            }
        }
        let took = before.elapsed();

        interrupted += happened
            .iter()
            .filter(|e| matches!(e, Event::TileArrived { from, to, .. } if from == to))
            .count();
        tick += 1;
        // Slow cases would never get past a fixed warmup, so it is time limited.
        if tick <= WARMUP_STEPS && started.elapsed() < MAX_TIME / 4 {
            continue;
        }
        total += took;
        worst = worst.max(took);
        events += happened.len();
        steps += 1;
    }

    Sample {
        average: total / steps as u32,
        worst,
        events_per_step: events / steps,
        interrupted,
    }
}

fn millis(d: Duration) -> f64 {
    d.as_secs_f64() * 1000.0
}

fn main() {
    if cfg!(debug_assertions) {
        println!("WARNING: debug build. Use `--release` for meaningful numbers.\n");
    }
    let budget = std::env::args()
        .nth(1)
        .and_then(|a| a.parse::<f64>().ok())
        .filter(|&b| b > 0.0)
        .unwrap_or(1000.0 / 60.0);
    println!("Budget per step: {budget:.2} ms\n");

    let mut summary = Vec::new();
    for scenario in [
        Scenario::WallsOnly,
        Scenario::Direct,
        Scenario::Grid,
        Scenario::DirectContacts,
        Scenario::Queries,
    ] {
        println!("{}", scenario.name());
        println!("  entities     avg ms   worst ms  events/step");
        let mut count = 100;
        // The largest count within budget and what it cost.
        let mut fit: Option<(usize, f64)> = None;
        let mut over: Option<(usize, f64)> = None;
        while count <= MAX_ENTITIES {
            let s = measure(scenario, count);
            let average = millis(s.average);
            println!(
                "  {count:>8}  {average:>9.3}  {:>9.3}  {:>11}",
                millis(s.worst),
                s.events_per_step
            );
            if s.interrupted > 0 && scenario == Scenario::Grid {
                println!("  !! {} grid steps were interrupted", s.interrupted);
            }
            if average > budget {
                over = Some((count, average));
                break;
            }
            fit = Some((count, average));
            count *= 2;
        }

        // Interpolate on a log-log scale between the two counts around the budget.
        let estimate = match (fit, over) {
            (Some((n0, t0)), Some((n1, t1))) if t0 > 0.0 => {
                let f = (budget / t0).ln() / (t1 / t0).ln();
                format!("about {:.0}", n0 as f64 * (n1 as f64 / n0 as f64).powf(f))
            }
            (Some((n, _)), _) => format!("at least {n}"),
            _ => "fewer than 100".to_string(),
        };
        println!("  -> {estimate} entities\n");
        summary.push((scenario.name(), estimate));
    }

    println!("Summary ({budget:.2} ms per step)");
    for (name, estimate) in summary {
        println!("  {name:<20} {estimate}");
    }
}
