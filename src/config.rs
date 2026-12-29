//! Everything that describes how an entity behaves. All of it can be changed
//! at runtime through [`crate::World::config_mut`].

use glam::{vec2, Vec2};
use std::f32::consts::TAU;

/// How raw input is cleaned up before the motion model sees it.
#[derive(Clone, Copy, Debug)]
pub struct Shaping {
    /// Input shorter than this counts as zero; the rest is rescaled to 0..1.
    pub dead_zone: f32,
    pub directions: Directions,
}

/// Which directions the input may point in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Directions {
    Analog,
    Four,
    Eight,
    Horizontal,
    Vertical,
}

impl Shaping {
    /// Applies the dead zone, clamps to length 1 and snaps the direction.
    pub fn apply(&self, raw: Vec2) -> Vec2 {
        let len = raw.length();
        if !len.is_finite() || len <= self.dead_zone || len == 0.0 {
            return Vec2::ZERO;
        }
        let strength = ((len.min(1.0) - self.dead_zone) / (1.0 - self.dead_zone).max(1e-3)).min(1.0);
        let snap = |count: f32| {
            let step = TAU / count;
            let angle = (raw.y.atan2(raw.x) / step).round() * step;
            let v = vec2(angle.cos(), angle.sin());
            // Remove float noise so cardinal directions are exact.
            vec2(
                if v.x.abs() < 1e-4 { 0.0 } else { v.x },
                if v.y.abs() < 1e-4 { 0.0 } else { v.y },
            )
        };
        let dir = match self.directions {
            Directions::Analog => raw / len,
            Directions::Four => snap(4.0),
            Directions::Eight => snap(8.0),
            Directions::Horizontal => vec2(sign(raw.x), 0.0),
            Directions::Vertical => vec2(0.0, sign(raw.y)),
        };
        dir * strength
    }
}

/// Like `signum`, but zero stays zero.
pub(crate) fn sign(v: f32) -> f32 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// How shaped input becomes movement. Speeds are in cells per second.
#[derive(Clone, Copy, Debug)]
pub enum Motion {
    /// Velocity is input times `max_speed`.
    Direct { max_speed: f32 },
    /// Momentum. `accel` applies while there is input, `drag` while there is
    /// none. `turn_rate` (radians per second) limits how fast the velocity can
    /// change direction.
    Inertial {
        max_speed: f32,
        accel: f32,
        drag: f32,
        turn_rate: Option<f32>,
    },
    /// Tank or car. Input x turns, input y (up is negative) drives along the
    /// heading. Use [`Directions::Analog`] with this.
    Steer {
        max_speed: f32,
        reverse_speed: f32,
        accel: f32,
        drag: f32,
        turn_rate: f32,
    },
    /// Cell to cell; a started step always finishes. `turn_delay` is how long
    /// a standing entity faces a new direction before stepping (turn in place).
    /// Diagonal steps happen if the shaping allows diagonals.
    Grid { speed: f32, turn_delay: f32 },
    /// Maze movement along cell centers, cardinal only, with buffered turns.
    /// With `keep_going` the entity continues without input, as in Pac-Man.
    Lane { speed: f32, keep_going: bool },
    /// Cardinal movement that pulls the entity onto the nearest lane for the
    /// direction of travel, as in the original The Legend of Zelda. Turns
    /// happen at once, obstructions simply stop the entity, and it can halt
    /// anywhere along a lane.
    ///
    /// `spacing` is the distance between lanes in cells and should divide 1
    /// evenly (Zelda uses 0.5). With `instant` the entity jumps onto the lane;
    /// otherwise it walks there before heading in the new direction.
    Aligned { speed: f32, spacing: f32, instant: bool },
}

/// What happens when movement hits something solid. To pass through things,
/// leave them out of `solid_mask` instead.
#[derive(Clone, Copy, Debug)]
pub enum Response {
    Stop,
    /// Keep moving along the free axis. `corner_assist` is how far (in cells)
    /// the entity may be nudged sideways to get around a corner.
    Slide { corner_assist: f32 },
    /// Reflect momentum. Meaningful for `Inertial`, `Steer` and impulses.
    Bounce { restitution: f32 },
}

/// How many sectors the facing direction is divided into.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Facings {
    Four,
    Eight,
    Sixteen,
}

impl Facings {
    pub fn count(self) -> u8 {
        match self {
            Facings::Four => 4,
            Facings::Eight => 8,
            Facings::Sixteen => 16,
        }
    }
}

/// A facing sector. Sector 0 is east and sectors increase clockwise on screen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Direction {
    pub sector: u8,
    pub count: u8,
}

impl Direction {
    pub fn angle(self) -> f32 {
        self.sector as f32 * TAU / self.count as f32
    }

    pub fn vector(self) -> Vec2 {
        vec2(self.angle().cos(), self.angle().sin())
    }

    /// The sector for `v`, staying on `self` until `v` is clearly outside it.
    pub(crate) fn toward(self, v: Vec2, count: u8) -> Direction {
        let step = TAU / count as f32;
        let angle = v.y.atan2(v.x);
        if count == self.count {
            let diff = (angle - self.angle() + TAU / 2.0).rem_euclid(TAU) - TAU / 2.0;
            if diff.abs() <= step / 2.0 + 0.06 {
                return self;
            }
        }
        let sector = (angle / step).round().rem_euclid(count as f32) as u8 % count;
        Direction { sector, count }
    }
}

/// A named speed band, such as "walk" or "run".
#[derive(Clone, Debug)]
pub struct Gait {
    pub name: String,
    /// The band starts at this speed in cells per second.
    pub min_speed: f32,
}

impl Gait {
    pub fn new(name: impl Into<String>, min_speed: f32) -> Self {
        Gait { name: name.into(), min_speed }
    }
}

/// How often overlaps are reported.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactMode {
    /// `ContactStarted` and `ContactEnded`.
    Transitions,
    /// As above, plus `ContactStayed` on every later step of the overlap.
    EveryTick,
    /// Only the first `ContactStarted` for each thing, for this entity's lifetime.
    Once,
}

/// The full description of an entity.
///
/// Layer bits mean whatever the game wants them to mean.
#[derive(Clone, Debug)]
pub struct EntityConfig {
    /// Hitbox width and height in cells.
    pub size: Vec2,
    pub shaping: Shaping,
    pub motion: Motion,
    pub response: Response,
    pub facings: Facings,
    /// Speed bands in ascending order. Slower than the first one is idle.
    pub gaits: Vec<Gait>,
    /// The layers this entity is on.
    pub layers: u32,
    /// Cells and entities on these layers block this entity.
    pub solid_mask: u32,
    /// Cells and entities on these layers produce contact events.
    pub contact_mask: u32,
    pub contact_mode: ContactMode,
    /// How fast impulses die away, in cells per second squared.
    pub impulse_drag: f32,
}

impl Default for EntityConfig {
    fn default() -> Self {
        EntityConfig {
            size: vec2(0.8, 0.8),
            shaping: Shaping { dead_zone: 0.2, directions: Directions::Eight },
            motion: Motion::Direct { max_speed: 5.0 },
            response: Response::Slide { corner_assist: 0.3 },
            facings: Facings::Four,
            gaits: vec![Gait::new("walk", 0.1), Gait::new("run", 4.0)],
            layers: 1,
            solid_mask: 1,
            contact_mask: 0,
            contact_mode: ContactMode::Transitions,
            impulse_drag: 30.0,
        }
    }
}
