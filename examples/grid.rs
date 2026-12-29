//! Everyone on four-way grid movement: `cargo run --example grid`
//!
//! WASD or arrows: move. Shaded tiles are the ones being stepped into.

use bl_topdown_entity as ent;
use ent::{Directions, EntityConfig, EntityId, Event, Facings, Motion, Shaping, World};
use macroquad::prelude::*;
use macroquad::rand::{gen_range, srand};
use std::collections::HashMap;

const CELL: f32 = 32.0;
const WALL: u32 = 1;
const ACTOR: u32 = 2;
const WANDERERS: usize = 30;

const MAP: [&str; 15] = [
    "####################",
    "#..................#",
    "#..###....#....##..#",
    "#..#......#........#",
    "#..#......#........#",
    "#.........#####....#",
    "#......##..........#",
    "#......##......#...#",
    "#..............#...#",
    "#...####.......#...#",
    "#..............#...#",
    "#........###.......#",
    "#..##..............#",
    "#..##..............#",
    "####################",
];

fn actor(speed: f32, turn_delay: f32) -> EntityConfig {
    EntityConfig {
        size: ent::vec2(1.0, 1.0),
        shaping: Shaping { dead_zone: 0.2, directions: Directions::Four },
        motion: Motion::Grid { speed, turn_delay },
        facings: Facings::Four,
        layers: ACTOR,
        solid_mask: WALL | ACTOR,
        ..Default::default()
    }
}

fn random_input() -> ent::Vec2 {
    // One in five chance of standing still.
    match gen_range(0, 5) {
        0 => ent::vec2(1.0, 0.0),
        1 => ent::vec2(0.0, 1.0),
        2 => ent::vec2(-1.0, 0.0),
        3 => ent::vec2(0.0, -1.0),
        _ => ent::Vec2::ZERO,
    }
}

fn window() -> Conf {
    Conf {
        window_title: "bl-topdown-entity: grid".into(),
        window_width: 640,
        window_height: 520,
        ..Default::default()
    }
}

#[macroquad::main(window)]
async fn main() {
    srand(miniquad::date::now() as u64);

    let mut grid = ent::Grid::new(20, 15);
    let mut open = Vec::new();
    for (y, row) in MAP.iter().enumerate() {
        for (x, c) in row.chars().enumerate() {
            if c == '#' {
                grid.set(x as i32, y as i32, WALL);
            } else {
                open.push(ent::vec2(x as f32 + 0.5, y as f32 + 0.5));
            }
        }
    }
    let mut world = World::new(grid);

    // The first open tile is the player's; wanderers get distinct random ones.
    let player = world.spawn(actor(5.0, 0.1), open.remove(0));
    let mut wanderers: Vec<(EntityId, f32)> = Vec::new();
    for _ in 0..WANDERERS {
        let at = open.swap_remove(gen_range(0, open.len()));
        let id = world.spawn(actor(gen_range(2.0, 4.0), 0.0), at);
        wanderers.push((id, gen_range(0.0, 1.0)));
    }

    // Destination of every step in progress, built from the tile events.
    let mut stepping: HashMap<EntityId, (i32, i32)> = HashMap::new();
    let mut steps = 0u32;
    let mut interrupted = 0u32;
    let mut last_player_event = String::new();

    loop {
        let dt = get_frame_time().min(0.05);

        // With two keys held, Four snapping picks one of the directions.
        let down = |a: KeyCode, b: KeyCode| (is_key_down(a) || is_key_down(b)) as i32;
        let x = down(KeyCode::D, KeyCode::Right) - down(KeyCode::A, KeyCode::Left);
        let y = down(KeyCode::S, KeyCode::Down) - down(KeyCode::W, KeyCode::Up);
        world.set_input(player, ent::vec2(x as f32, y as f32));

        for (id, timer) in &mut wanderers {
            *timer -= dt;
            if *timer <= 0.0 {
                *timer = gen_range(0.4, 2.0);
                world.set_input(*id, random_input());
            }
        }

        for event in world.step(dt) {
            match event {
                Event::TileLeft { id, to, .. } => {
                    stepping.insert(id, to);
                }
                Event::TileArrived { id, from, to } => {
                    stepping.remove(&id);
                    steps += 1;
                    if from == to {
                        interrupted += 1;
                    }
                }
                // Wanderers try another way as soon as they bump into something.
                Event::BlockedStarted { id, .. } if id != player => {
                    world.set_input(id, random_input());
                }
                _ => {}
            }
            if matches!(event,
                Event::TileLeft { id, .. } | Event::TileArrived { id, .. } if id == player)
            {
                last_player_event = format!("{event:?}");
            }
        }

        clear_background(Color::from_rgba(24, 26, 32, 255));
        for (y, row) in MAP.iter().enumerate() {
            for (x, c) in row.chars().enumerate() {
                if c == '#' {
                    draw_rectangle(x as f32 * CELL, y as f32 * CELL, CELL, CELL, DARKGRAY);
                }
            }
        }
        for &(x, y) in stepping.values() {
            let shade = Color::from_rgba(255, 255, 255, 40);
            draw_rectangle(x as f32 * CELL, y as f32 * CELL, CELL, CELL, shade);
        }
        for (id, e) in world.entities() {
            let size = e.config().size * CELL - ent::vec2(6.0, 6.0);
            let at = e.position() * CELL - size * 0.5;
            let color = if id == player { SKYBLUE } else { GREEN };
            draw_rectangle(at.x, at.y, size.x, size.y, color);
            let dot = (e.position() + e.facing().vector() * 0.25) * CELL;
            draw_circle(dot.x, dot.y, 4.0, BLACK);
        }

        let status = format!("steps finished: {steps}   interrupted: {interrupted}");
        draw_text(&status, 8.0, 500.0, 20.0, WHITE);
        draw_text(&last_player_event, 8.0, 516.0, 16.0, LIGHTGRAY);
        next_frame().await
    }
}
