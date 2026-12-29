//! Colored-rectangle demo: `cargo run --example rects`
//!
//! WASD or arrows: move. 1-6: motion model. Space: knockback.

use bl_topdown_entity as ent;
use ent::{ContactMode, EntityConfig, Event, Facings, Motion, Obstacle, Response, World};
use macroquad::prelude::*;

const CELL: f32 = 32.0;
const WALL: u32 = 1;
const ACTOR: u32 = 2;
const PICKUP: u32 = 4;

const MAP: [&str; 15] = [
    "####################",
    "#........#.........#",
    "#.####.#.#.###.###.#",
    "#.#....#...#.....#.#",
    "#.#.##.#####.###.#.#",
    "#......#.....#.....#",
    "####.#.#.###.#.###.#",
    "#....#.....#.....#.#",
    "#.########.#####.#.#",
    "#..................#",
    "#..................#",
    "#......##..##......#",
    "#..................#",
    "#..................#",
    "####################",
];

/// Motion, shaping directions and response for each number key.
fn preset(n: usize) -> (&'static str, Motion, ent::Directions, Response) {
    use ent::Directions::*;
    let slide = Response::Slide { corner_assist: 0.35 };
    match n {
        0 => ("Direct", Motion::Direct { max_speed: 5.0 }, Eight, slide),
        1 => (
            "Inertial",
            Motion::Inertial { max_speed: 7.0, accel: 14.0, drag: 6.0, turn_rate: None },
            Analog,
            Response::Bounce { restitution: 0.5 },
        ),
        2 => (
            "Steer",
            Motion::Steer { max_speed: 6.0, reverse_speed: 2.0, accel: 10.0, drag: 8.0, turn_rate: 3.5 },
            Analog,
            slide,
        ),
        3 => ("Grid", Motion::Grid { speed: 4.5, turn_delay: 0.1 }, Four, Response::Stop),
        4 => ("Lane", Motion::Lane { speed: 5.0, keep_going: true }, Four, Response::Stop),
        _ => (
            "Aligned",
            Motion::Aligned { speed: 4.5, spacing: 0.5, instant: false },
            Eight,
            Response::Stop,
        ),
    }
}

fn window() -> Conf {
    Conf {
        window_title: "bl-topdown-entity".into(),
        window_width: 640,
        window_height: 600,
        ..Default::default()
    }
}

#[macroquad::main(window)]
async fn main() {
    let mut grid = ent::Grid::new(20, 15);
    for (y, row) in MAP.iter().enumerate() {
        for (x, c) in row.chars().enumerate() {
            if c == '#' {
                grid.set(x as i32, y as i32, WALL);
            }
        }
    }
    let mut world = World::new(grid);

    let player_config = EntityConfig {
        facings: Facings::Eight,
        layers: ACTOR,
        solid_mask: WALL | ACTOR,
        contact_mask: PICKUP,
        contact_mode: ContactMode::Transitions,
        ..Default::default()
    };
    let player = world.spawn(player_config, ent::vec2(1.5, 1.5));
    // Wanderers: the "AI" is just this example choosing input vectors.
    let wanderers: Vec<_> = [(3.5, 10.5), (10.5, 12.5), (16.5, 10.5)]
        .iter()
        .map(|&(x, y)| {
            world.spawn(
                EntityConfig {
                    motion: Motion::Direct { max_speed: 2.0 },
                    layers: ACTOR,
                    solid_mask: WALL | ACTOR,
                    ..Default::default()
                },
                ent::vec2(x, y),
            )
        })
        .collect();
    for x in [5.5, 9.5, 14.5] {
        world.spawn(
            EntityConfig { layers: PICKUP, solid_mask: 0, ..Default::default() },
            ent::vec2(x, 9.5),
        );
    }

    let mut mode = 0;
    let mut log: Vec<String> = Vec::new();
    let mut timer = 0.0;
    let mut turn = 0usize;

    loop {
        let dt = get_frame_time().min(0.05);

        let keys = [KeyCode::Key1, KeyCode::Key2, KeyCode::Key3, KeyCode::Key4, KeyCode::Key5, KeyCode::Key6];
        if let Some(n) = keys.iter().position(|&k| is_key_pressed(k)) {
            mode = n;
            let (_, motion, directions, response) = preset(n);
            if let Some(mut config) = world.get(player).map(|e| e.config().clone()) {
                config.motion = motion;
                config.shaping.directions = directions;
                config.response = response;
                world.set_config(player, config);
            }
        }

        let axis = |neg: [KeyCode; 2], pos: [KeyCode; 2]| {
            let down = |k: [KeyCode; 2]| k.iter().any(|&k| is_key_down(k)) as i32;
            (down(pos) - down(neg)) as f32
        };
        let input = ent::vec2(
            axis([KeyCode::A, KeyCode::Left], [KeyCode::D, KeyCode::Right]),
            axis([KeyCode::W, KeyCode::Up], [KeyCode::S, KeyCode::Down]),
        );
        world.set_input(player, input);
        if is_key_pressed(KeyCode::Space) {
            if let Some(e) = world.get(player) {
                let back = -e.facing().vector();
                world.apply_impulse(player, back * 12.0, 0.2);
            }
        }

        timer -= dt;
        if timer <= 0.0 {
            timer = 1.2;
            turn += 1;
            let choices = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0), (0.0, 0.0)];
            for (i, &id) in wanderers.iter().enumerate() {
                let (x, y) = choices[(turn * (i + 2) + i) % choices.len()];
                world.set_input(id, ent::vec2(x, y));
            }
        }

        for event in world.step(dt) {
            if let Event::ContactStarted { other: Obstacle::Entity(item), .. } = event {
                world.despawn(item);
            }
            let about_player = matches!(event,
                Event::GaitChanged { id, .. } | Event::FacingChanged { id, .. }
                | Event::BlockedStarted { id, .. } | Event::BlockedEnded { id }
                | Event::TileLeft { id, .. } | Event::TileArrived { id, .. }
                | Event::CellChanged { id, .. }
                | Event::Bounced { id, .. } | Event::ContactStarted { id, .. }
                | Event::ContactStayed { id, .. } | Event::ContactEnded { id, .. } if id == player);
            if about_player {
                log.push(format!("{event:?}"));
                if log.len() > 6 {
                    log.remove(0);
                }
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
        for (id, e) in world.entities() {
            let size = e.config().size * CELL;
            let at = e.position() * CELL - size * 0.5;
            // Brightness shows the gait, the white dot shows the facing.
            let color = if e.config().layers == PICKUP {
                YELLOW
            } else if e.is_blocked() {
                RED
            } else if id == player {
                match e.gait().map(|g| g.name.as_str()) {
                    None => DARKBLUE,
                    Some("walk") => BLUE,
                    _ => SKYBLUE,
                }
            } else if e.gait().is_some() {
                GREEN
            } else {
                DARKGREEN
            };
            draw_rectangle(at.x, at.y, size.x, size.y, color);
            if e.config().layers != PICKUP {
                let dot = (e.position() + e.facing().vector() * 0.3) * CELL;
                draw_circle(dot.x, dot.y, 4.0, WHITE);
            }
        }

        let status = format!("{}  (1-6 to change, Space: knockback)", preset(mode).0);
        draw_text(&status, 8.0, 20.0, 22.0, WHITE);
        for (i, line) in log.iter().enumerate() {
            draw_text(line, 8.0, 500.0 + i as f32 * 16.0, 16.0, LIGHTGRAY);
        }
        next_frame().await
    }
}
