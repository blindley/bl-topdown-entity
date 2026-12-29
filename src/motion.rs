//! The motion models and impulses.

use crate::config::*;
use crate::world::{Entity, Moved, Obstacle, Shove, World};
use glam::{vec2, Vec2};
use std::f32::consts::{PI, TAU};

/// What the motion model did in one step.
#[derive(Default)]
pub(crate) struct MotionResult {
    pub(crate) intended: Vec2,
    pub(crate) moved: Vec2,
    pub(crate) hit: Option<Obstacle>,
    /// Overrides which way the entity faces.
    pub(crate) look: Option<Vec2>,
    /// Overrides the speed used to pick the gait.
    pub(crate) speed: Option<f32>,
    /// Tile events, in order.
    pub(crate) tiles: Vec<TileStep>,
}

/// A `Grid` step starting or ending, as (from, to) tiles.
pub(crate) enum TileStep {
    Left((i32, i32), (i32, i32)),
    Arrived((i32, i32), (i32, i32)),
}

fn approach(v: Vec2, target: Vec2, step: f32) -> Vec2 {
    let d = target - v;
    if d.length() <= step {
        target
    } else {
        v + d.normalize() * step
    }
}

fn approach_f(v: f32, target: f32, step: f32) -> f32 {
    v + (target - v).clamp(-step, step)
}

/// The nearest position where a box of this size sits squarely on the cells.
fn lattice(pos: Vec2, size: Vec2) -> Vec2 {
    let axis = |p: f32, s: f32| {
        let off = if (s.ceil() as i32) % 2 == 0 { 0.0 } else { 0.5 };
        (p - off).round() + off
    };
    vec2(axis(pos.x, size.x), axis(pos.y, size.y))
}

fn cardinal(v: Vec2) -> Vec2 {
    if v == Vec2::ZERO {
        v
    } else if v.x.abs() >= v.y.abs() {
        vec2(sign(v.x), 0.0)
    } else {
        vec2(0.0, sign(v.y))
    }
}

impl World {
    pub(crate) fn run_motion(&self, e: &mut Entity, dt: f32) -> MotionResult {
        let input = if e.lockout > 0.0 { Vec2::ZERO } else { e.config.shaping.apply(e.input) };
        e.lockout = (e.lockout - dt).max(0.0);
        match e.config.motion {
            Motion::Grid { speed, turn_delay } => self.grid_motion(e, input, speed, turn_delay, dt),
            Motion::Lane { speed, keep_going } => self.lane_motion(e, input, speed, keep_going, dt),
            Motion::Aligned { speed, spacing, instant } => {
                self.aligned_motion(e, input, speed, spacing, instant, dt)
            }
            _ => self.free_motion(e, input, dt),
        }
    }

    fn free_motion(&self, e: &mut Entity, input: Vec2, dt: f32) -> MotionResult {
        // Forget cell-movement state left over from a change of model.
        e.remaining = Vec2::ZERO;
        e.done = Vec2::ZERO;
        e.step_from = None;
        e.shove = None;
        let mut look = None;
        match e.config.motion {
            Motion::Direct { max_speed } => e.velocity = input * max_speed,
            Motion::Inertial { max_speed, accel, drag, turn_rate } => {
                if input == Vec2::ZERO {
                    e.velocity = approach(e.velocity, Vec2::ZERO, drag * dt);
                } else {
                    let target = input * max_speed;
                    let speed = e.velocity.length();
                    e.velocity = match turn_rate {
                        Some(rate) if speed > 1e-3 => {
                            let angle = e.velocity.y.atan2(e.velocity.x);
                            let want = target.y.atan2(target.x);
                            let diff = (want - angle + PI).rem_euclid(TAU) - PI;
                            let turned = angle + diff.clamp(-rate * dt, rate * dt);
                            let speed = approach_f(speed, target.length(), accel * dt);
                            vec2(turned.cos(), turned.sin()) * speed
                        }
                        _ => approach(e.velocity, target, accel * dt),
                    };
                }
            }
            Motion::Steer { max_speed, reverse_speed, accel, drag, turn_rate } => {
                e.heading = (e.heading + input.x * turn_rate * dt).rem_euclid(TAU);
                let forward = vec2(e.heading.cos(), e.heading.sin());
                let throttle = -input.y;
                let current = e.velocity.dot(forward);
                let (target, rate) = if throttle > 0.0 {
                    (throttle * max_speed, accel)
                } else if throttle < 0.0 {
                    (throttle * reverse_speed, accel)
                } else {
                    (0.0, drag)
                };
                e.velocity = forward * approach_f(current, target, rate * dt);
                // Facing follows the heading, so reversing does not flip it.
                look = Some(forward);
            }
            Motion::Grid { .. } | Motion::Lane { .. } | Motion::Aligned { .. } => {}
        }

        let intended = e.velocity * dt;
        let start = e.pos;
        let mut moved: Moved = self.move_by(e, intended);

        if let Response::Slide { corner_assist } = e.config.response {
            self.assist_corner(e, intended, corner_assist, &mut moved);
        }
        match e.config.response {
            Response::Stop => {
                if moved.hit().is_some() {
                    // Stop dead: do not slide along the free axis.
                    if moved.hit_x.is_some() && moved.hit_y.is_none() {
                        e.pos.y = start.y;
                        moved.delta.y = 0.0;
                    } else if moved.hit_y.is_some() && moved.hit_x.is_none() {
                        e.pos.x = start.x;
                        moved.delta.x = 0.0;
                    }
                    e.velocity = Vec2::ZERO;
                }
            }
            Response::Slide { .. } => {
                if moved.hit_x.is_some() {
                    e.velocity.x = 0.0;
                }
                if moved.hit_y.is_some() {
                    e.velocity.y = 0.0;
                }
            }
            Response::Bounce { restitution } => {
                if moved.hit_x.is_some() {
                    e.velocity.x *= -restitution;
                    e.heading = (PI - e.heading).rem_euclid(TAU);
                }
                if moved.hit_y.is_some() {
                    e.velocity.y *= -restitution;
                    e.heading = (-e.heading).rem_euclid(TAU);
                }
            }
        }
        MotionResult { intended, moved: moved.delta, hit: moved.hit(), look, ..Default::default() }
    }

    /// When pushing straight into a corner, nudges the entity around it.
    fn assist_corner(&self, e: &mut Entity, intended: Vec2, assist: f32, moved: &mut Moved) {
        let axis = if intended.y == 0.0 && moved.hit_x.is_some() {
            0
        } else if intended.x == 0.0 && moved.hit_y.is_some() {
            1
        } else {
            return;
        };
        let side = 1 - axis;
        let length = intended[axis].abs();
        let mut offset = 0.05;
        while offset <= assist + 1e-4 {
            for direction in [1.0, -1.0] {
                let mut probe = e.pos;
                probe[side] += direction * offset;
                let mut ahead = probe;
                ahead[axis] += intended[axis].signum() * 0.05;
                if self.free(e, probe) && self.free(e, ahead) {
                    let mut nudge = Vec2::ZERO;
                    nudge[side] = direction * length.min(offset);
                    moved.delta += self.move_by(e, nudge).delta;
                    return;
                }
            }
            offset += 0.05;
        }
    }

    /// Advances the current cell step by at most `budget`, returning the result.
    fn follow_step(&self, e: &mut Entity, budget: f32) -> Moved {
        let length = e.remaining.length();
        let delta = if length <= budget { e.remaining } else { e.remaining / length * budget };
        let moved = self.move_by(e, delta);
        e.remaining -= moved.delta;
        e.done += moved.delta;
        if moved.hit().is_some() {
            // Something got in the way: go back where the step started.
            e.remaining = -e.done;
            e.done = Vec2::ZERO;
        } else if e.remaining.length() < 1e-3 {
            e.pos = self.wrap(lattice(e.pos + e.remaining, e.config.size));
            e.remaining = Vec2::ZERO;
            e.done = Vec2::ZERO;
        }
        moved
    }

    /// Records the start of the step just begun.
    fn leave_tile(&self, e: &mut Entity, result: &mut MotionResult) {
        let from = self.tile(e.pos, e.config.size);
        e.step_from = Some(from);
        let to = self.tile(e.pos + e.remaining, e.config.size);
        result.tiles.push(TileStep::Left(from, to));
    }

    fn begin_step(e: &mut Entity, step: Vec2) {
        e.remaining = step;
        e.done = Vec2::ZERO;
    }

    /// If the entity is between cells with no step under way, start one to the
    /// nearest cell. Returns false if it has to wait for that cell.
    fn align(&self, e: &mut Entity) -> bool {
        if e.remaining == Vec2::ZERO {
            let d = lattice(e.pos, e.config.size) - e.pos;
            if d.length() > 1e-3 {
                if !self.can_step(e, d) {
                    return false;
                }
                Self::begin_step(e, d);
            }
        }
        true
    }

    fn grid_motion(&self, e: &mut Entity, input: Vec2, speed: f32, turn_delay: f32, dt: f32) -> MotionResult {
        let mut result = MotionResult::default();
        if !self.align(e) {
            e.velocity = Vec2::ZERO;
            return result;
        }
        if e.shove.is_some() {
            let idle = e.remaining == Vec2::ZERO;
            self.start_shove_step(e);
            if idle && e.remaining != Vec2::ZERO {
                self.leave_tile(e, &mut result);
            }
        }
        let speed = e.shove.map_or(speed, |s| s.speed);
        let step = vec2(
            if input.x.abs() > 0.38 * input.length() { sign(input.x) } else { 0.0 },
            if input.y.abs() > 0.38 * input.length() { sign(input.y) } else { 0.0 },
        );
        let mut budget = speed * dt;

        if e.remaining == Vec2::ZERO && step != Vec2::ZERO && e.shove.is_none() {
            let turned = e.facing.vector().dot(step.normalize()) < 0.9;
            if turned && turn_delay > 0.0 && e.turn_timer <= 0.0 && e.velocity == Vec2::ZERO {
                e.turn_timer = turn_delay;
            }
        }
        if e.turn_timer > 0.0 {
            e.turn_timer -= dt;
            if step != Vec2::ZERO && e.turn_timer > 0.0 {
                e.velocity = Vec2::ZERO;
                result.look = Some(step);
                return result;
            }
            if step == Vec2::ZERO {
                e.turn_timer = 0.0;
            }
        }

        // Twice, so that leftover movement carries into the next cell.
        for _ in 0..2 {
            if e.remaining == Vec2::ZERO {
                if step == Vec2::ZERO || e.shove.is_some() || budget <= 1e-4 {
                    break;
                }
                if !self.can_step(e, step) {
                    if result.moved == Vec2::ZERO {
                        result.intended = step * budget;
                        result.hit = self
                            .move_probe(e, step)
                            .or_else(|| self.claimant(e, step).map(Obstacle::Entity));
                        result.look = Some(step);
                    }
                    break;
                }
                Self::begin_step(e, step);
                self.leave_tile(e, &mut result);
            }
            let moved = self.follow_step(e, budget);
            result.intended += moved.delta;
            result.moved += moved.delta;
            budget -= moved.delta.length();
            if e.remaining != Vec2::ZERO {
                break;
            }
            if let Some(from) = e.step_from.take() {
                result.tiles.push(TileStep::Arrived(from, self.tile(e.pos, e.config.size)));
            }
            if moved.hit().is_some() {
                break;
            }
        }
        if e.shove.is_some() {
            // Being shoved is not walking and does not turn the entity.
            result = MotionResult { tiles: result.tiles, ..Default::default() };
        } else if result.moved != Vec2::ZERO {
            // The shorter last tick of a step must not look like slowing down.
            result.speed = Some(speed);
        }
        e.velocity = result.moved / dt;
        result
    }

    fn lane_motion(&self, e: &mut Entity, input: Vec2, speed: f32, keep_going: bool, dt: f32) -> MotionResult {
        let mut result = MotionResult::default();
        e.step_from = None;
        if !self.align(e) {
            e.velocity = Vec2::ZERO;
            return result;
        }
        if e.shove.is_some() {
            self.start_shove_step(e);
        }
        let shoved = e.shove.is_some();
        let speed = e.shove.map_or(speed, |s| s.speed);
        let pressed = cardinal(input);
        if pressed != Vec2::ZERO {
            e.lane_want = pressed;
        }
        let active = shoved || keep_going || pressed != Vec2::ZERO;

        // Turning straight back is allowed in the middle of a step.
        if !shoved
            && pressed != Vec2::ZERO
            && e.remaining.dot(pressed) < 0.0
            && cardinal(e.remaining) == -pressed
            && self.can_step(e, -e.done)
        {
            std::mem::swap(&mut e.remaining, &mut e.done);
            e.remaining = -e.remaining;
            e.done = -e.done;
            e.lane_dir = pressed;
        }

        let mut budget = if active { speed * dt } else { 0.0 };
        for _ in 0..2 {
            if budget <= 1e-4 {
                break;
            }
            if e.remaining == Vec2::ZERO {
                if shoved {
                    break;
                }
                if e.lane_want != Vec2::ZERO && self.can_step(e, e.lane_want) {
                    e.lane_dir = e.lane_want;
                } else if e.lane_dir == Vec2::ZERO || !self.can_step(e, e.lane_dir) {
                    let want = if e.lane_want != Vec2::ZERO { e.lane_want } else { e.lane_dir };
                    if result.moved == Vec2::ZERO && want != Vec2::ZERO {
                        result.intended = want * budget;
                        result.hit = self
                            .move_probe(e, want)
                            .or_else(|| self.claimant(e, want).map(Obstacle::Entity));
                        result.look = Some(want);
                    }
                    break;
                }
                Self::begin_step(e, e.lane_dir);
            }
            let moved = self.follow_step(e, budget);
            result.intended += moved.delta;
            result.moved += moved.delta;
            budget -= moved.delta.length();
            if e.remaining != Vec2::ZERO {
                break;
            }
        }
        if shoved {
            result = MotionResult::default();
        } else if result.moved != Vec2::ZERO {
            result.speed = Some(speed);
        }
        e.velocity = result.moved / dt;
        result
    }

    fn aligned_motion(
        &self,
        e: &mut Entity,
        input: Vec2,
        speed: f32,
        spacing: f32,
        instant: bool,
        dt: f32,
    ) -> MotionResult {
        // Forget cell-movement state left over from a change of model.
        e.remaining = Vec2::ZERO;
        e.done = Vec2::ZERO;
        e.step_from = None;
        e.shove = None;

        // On a near diagonal, keep going the current way if it is still held.
        let diagonal = (input.x.abs() - input.y.abs()).abs() < 0.1 * input.length();
        let dir = if diagonal && input.dot(e.lane_dir) > 0.0 { e.lane_dir } else { cardinal(input) };
        if dir == Vec2::ZERO {
            e.velocity = Vec2::ZERO;
            return MotionResult::default();
        }
        e.lane_dir = dir;

        let mut result = MotionResult { look: Some(dir), ..Default::default() };
        let mut budget = speed * dt;
        result.intended = dir * budget;

        // The axis across the direction of travel is the one to line up.
        let side = if dir.x != 0.0 { 1 } else { 0 };
        if spacing > 0.0 {
            let target = lattice(e.pos, e.config.size)[side];
            let lane = target + ((e.pos[side] - target) / spacing).round() * spacing;
            let gap = lane - e.pos[side];
            if gap.abs() > 1e-4 {
                let mut shift = Vec2::ZERO;
                shift[side] = gap;
                // If the nearest lane is obstructed, use the one on the other side.
                if !self.free(e, e.pos + shift) {
                    shift[side] = gap - sign(gap) * spacing;
                }
                if instant {
                    // Not counted as movement, so it cannot change the gait.
                    if self.free(e, e.pos + shift) {
                        e.pos = self.wrap(e.pos + shift);
                    }
                } else {
                    let moved = self.move_by(e, shift.clamp_length_max(budget));
                    result.moved += moved.delta;
                    result.hit = moved.hit();
                    budget -= moved.delta.length();
                }
            }
        }

        // Only head off once lined up.
        let off_lane = spacing > 0.0 && !instant && {
            let target = lattice(e.pos, e.config.size)[side];
            let steps = (e.pos[side] - target) / spacing;
            (steps - steps.round()).abs() * spacing > 1e-3
        };
        if !off_lane && budget > 1e-5 {
            let moved = self.move_by(e, dir * budget);
            result.moved += moved.delta;
            result.hit = moved.hit().or(result.hit);
        }
        e.velocity = result.moved / dt;
        result
    }

    /// What is in the way of a step that could not start.
    fn move_probe(&self, e: &Entity, step: Vec2) -> Option<Obstacle> {
        let mut probe = e.clone();
        self.move_by(&mut probe, step).hit()
    }

    /// Starts the next cell of a shove, or ends the shove.
    fn start_shove_step(&self, e: &mut Entity) {
        let Some(Shove { dir, cells, speed }) = e.shove else { return };
        if e.remaining != Vec2::ZERO {
            return;
        }
        if cells > 0 && self.can_step(e, dir) {
            Self::begin_step(e, dir);
            e.shove = Some(Shove { dir, cells: cells - 1, speed });
        } else {
            e.shove = None;
        }
    }

    /// Applies impulse velocity on top of the motion. Returns what was bounced off.
    pub(crate) fn run_impulse(&self, e: &mut Entity, dt: f32) -> Option<Obstacle> {
        if e.impulse == Vec2::ZERO {
            return None;
        }
        let moved = self.move_by(e, e.impulse * dt);
        let factor = match e.config.response {
            Response::Bounce { restitution } => -restitution,
            _ => 0.0,
        };
        if moved.hit_x.is_some() {
            e.impulse.x *= factor;
        }
        if moved.hit_y.is_some() {
            e.impulse.y *= factor;
        }
        e.impulse = approach(e.impulse, Vec2::ZERO, e.config.impulse_drag * dt);
        matches!(e.config.response, Response::Bounce { .. }).then(|| moved.hit()).flatten()
    }
}
