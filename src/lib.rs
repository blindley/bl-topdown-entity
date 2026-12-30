//! Top-down entity movement and collision, independent of graphics.
//!
//! Every entity is driven by a 2D input vector, like an analog stick. Who
//! produces that vector (player, AI, replay) is up to the host.
//!
//! Units are obstruction grid cells and seconds. `+x` is east and `+y` is
//! south. Positions are the center of the entity's hitbox.
//!
//! ```
//! use bl_topdown_entity::*;
//!
//! let mut world = World::new(Grid::new(16, 16));
//! let id = world.spawn(EntityConfig::default(), vec2(2.5, 2.5));
//! world.set_input(id, vec2(1.0, 0.0));
//! for event in world.step(1.0 / 60.0) {
//!     println!("{event:?}");
//! }
//! ```

mod config;
mod grid;
mod motion;
mod spatial;
#[cfg(test)]
mod spatial_tests;
mod world;

pub use config::*;
pub use glam::{vec2, Vec2};
pub use grid::Grid;
pub use world::{Entity, EntityId, Event, Obstacle, Rect, World};
