//! The world: entities, collision and events.

use crate::config::*;
use crate::grid::Grid;
use crate::motion::TileStep;
use crate::spatial::{Span, SpatialHash};
use glam::{vec2, Vec2};
use std::collections::{BTreeMap, BTreeSet};

const EPS: f32 = 1e-4;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EntityId(u64);

/// Something that can block or be touched.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Obstacle {
    /// A grid cell (wrapped into range on looping axes).
    Cell(i32, i32),
    Entity(EntityId),
}

/// An axis-aligned area in cell units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rect {
    /// The top left corner.
    pub min: Vec2,
    pub size: Vec2,
}

impl Rect {
    pub fn new(x: f32, y: f32, width: f32, height: f32) -> Self {
        Rect { min: vec2(x, y), size: vec2(width, height) }
    }

    pub fn from_center(center: Vec2, size: Vec2) -> Self {
        Rect { min: center - size * 0.5, size }
    }
}

/// What happened during a [`World::step`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// `None` is idle; otherwise an index into the entity's `gaits`.
    GaitChanged { id: EntityId, from: Option<usize>, to: Option<usize> },
    FacingChanged { id: EntityId, from: Direction, to: Direction },
    /// Input is pushing the entity into something and it is not getting anywhere.
    BlockedStarted { id: EntityId, by: Obstacle },
    BlockedEnded { id: EntityId },
    /// A `Grid` entity has started a step. `from` is the tile it is leaving and
    /// `to` the tile it is heading for.
    TileLeft { id: EntityId, from: (i32, i32), to: (i32, i32) },
    /// A `Grid` entity has finished a step. `from` is the tile it left and `to`
    /// the tile it is now on. If something got in the way and sent it back,
    /// `from` and `to` are equal.
    TileArrived { id: EntityId, from: (i32, i32), to: (i32, i32) },
    /// The center of the hitbox moved into another cell, by walking, knockback
    /// or snapping onto a lane. A fast entity reports every cell it passes
    /// through; crossing exactly at a corner gives one diagonal change.
    CellChanged { id: EntityId, from: (i32, i32), to: (i32, i32) },
    /// A bouncing entity hit something.
    Bounced { id: EntityId, by: Obstacle },
    ContactStarted { id: EntityId, other: Obstacle },
    ContactStayed { id: EntityId, other: Obstacle },
    ContactEnded { id: EntityId, other: Obstacle },
}

/// A forced move of a `Grid` or `Lane` entity by whole cells.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Shove {
    pub(crate) dir: Vec2,
    pub(crate) cells: u32,
    pub(crate) speed: f32,
}

/// An entity's state. Read it with [`World::get`].
#[derive(Clone, Debug)]
pub struct Entity {
    pub(crate) config: EntityConfig,
    pub(crate) pos: Vec2,
    pub(crate) input: Vec2,
    /// Velocity of the motion model; impulses are separate.
    pub(crate) velocity: Vec2,
    pub(crate) impulse: Vec2,
    pub(crate) lockout: f32,
    /// Heading in radians, used by `Steer`.
    pub(crate) heading: f32,
    pub(crate) facing: Direction,
    gait: Option<usize>,
    blocked: bool,
    /// What is left of the current cell step, and what is already covered.
    pub(crate) remaining: Vec2,
    pub(crate) done: Vec2,
    /// The tile the current `Grid` step started on.
    pub(crate) step_from: Option<(i32, i32)>,
    pub(crate) lane_dir: Vec2,
    pub(crate) lane_want: Vec2,
    pub(crate) turn_timer: f32,
    pub(crate) shove: Option<Shove>,
    touched: BTreeSet<Obstacle>,
    /// The cell holding the center, and the changes not yet reported.
    cell: (i32, i32),
    /// Where the spatial hash has this entity filed.
    span: Span,
    crossed: Vec<((i32, i32), (i32, i32))>,
}

impl Entity {
    /// The area others need to find this entity in: its hitbox, stretched over
    /// whatever is left of a cell step.
    fn area(&self) -> Span {
        let center = self.pos + self.remaining * 0.5;
        Span::new(center, (self.config.size + self.remaining.abs()) * 0.5)
    }

    pub fn config(&self) -> &EntityConfig {
        &self.config
    }
    pub fn position(&self) -> Vec2 {
        self.pos
    }
    /// The raw input last given to [`World::set_input`].
    pub fn input(&self) -> Vec2 {
        self.input
    }
    pub fn velocity(&self) -> Vec2 {
        self.velocity
    }
    pub fn facing(&self) -> Direction {
        self.facing
    }
    pub fn gait(&self) -> Option<&Gait> {
        self.gait.and_then(|i| self.config.gaits.get(i))
    }
    pub fn is_blocked(&self) -> bool {
        self.blocked
    }
}

/// The result of one collision-checked move.
#[derive(Clone, Copy, Default)]
pub(crate) struct Moved {
    pub(crate) delta: Vec2,
    pub(crate) hit_x: Option<Obstacle>,
    pub(crate) hit_y: Option<Obstacle>,
}

impl Moved {
    pub(crate) fn hit(&self) -> Option<Obstacle> {
        self.hit_x.or(self.hit_y)
    }
}

/// How far a box must travel along `dir` to meet a box whose center is at `to`,
/// where `reach` is the sum of their half sizes.
fn sweep_distance(to: Vec2, reach: Vec2, dir: Vec2) -> Option<f32> {
    let (mut enter, mut exit) = (f32::NEG_INFINITY, f32::INFINITY);
    for axis in 0..2 {
        if dir[axis].abs() < 1e-4 {
            if to[axis].abs() >= reach[axis] {
                return None;
            }
        } else {
            let a = (to[axis] - reach[axis]) / dir[axis];
            let b = (to[axis] + reach[axis]) / dir[axis];
            enter = enter.max(a.min(b));
            exit = exit.min(a.max(b));
        }
    }
    if enter > exit || exit < 0.0 {
        None
    } else if enter > 0.01 {
        Some(enter)
    } else {
        // Touching or overlapping already: only counts if it is ahead.
        (to.dot(dir) > EPS).then_some(0.0)
    }
}

/// The grid and all entities in it.
pub struct World {
    pub grid: Grid,
    pub(crate) entities: BTreeMap<EntityId, Entity>,
    contacts: BTreeSet<(EntityId, Obstacle)>,
    spatial: SpatialHash,
    /// Lets the tests compare the spatial hash against checking everything.
    #[cfg(test)]
    pub(crate) brute_force: bool,
    next_id: u64,
}

impl World {
    pub fn new(grid: Grid) -> Self {
        let spatial = SpatialHash::new(&grid);
        World {
            grid,
            entities: BTreeMap::new(),
            contacts: BTreeSet::new(),
            spatial,
            #[cfg(test)]
            brute_force: false,
            next_id: 0,
        }
    }

    /// Adds an entity facing south. It is placed even if `position` is obstructed.
    pub fn spawn(&mut self, config: EntityConfig, position: Vec2) -> EntityId {
        self.next_id += 1;
        let id = EntityId(self.next_id);
        let count = config.facings.count();
        self.sync_layout();
        let mut entity = Entity {
            facing: Direction { sector: count / 4, count },
            heading: std::f32::consts::FRAC_PI_2,
            pos: self.wrap(position),
            config,
            input: Vec2::ZERO,
            velocity: Vec2::ZERO,
            impulse: Vec2::ZERO,
            lockout: 0.0,
            gait: None,
            blocked: false,
            remaining: Vec2::ZERO,
            done: Vec2::ZERO,
            step_from: None,
            lane_dir: Vec2::ZERO,
            lane_want: Vec2::ZERO,
            turn_timer: 0.0,
            shove: None,
            touched: BTreeSet::new(),
            cell: self.center_cell(position),
            span: Span::default(),
            crossed: Vec::new(),
        };
        entity.span = entity.area();
        self.spatial.insert(&self.grid, id, entity.span);
        self.entities.insert(id, entity);
        id
    }

    pub fn despawn(&mut self, id: EntityId) -> bool {
        self.sync_layout();
        let Some(e) = self.entities.remove(&id) else { return false };
        self.spatial.remove(&self.grid, id, e.span);
        true
    }

    pub fn get(&self, id: EntityId) -> Option<&Entity> {
        self.entities.get(&id)
    }

    pub fn entities(&self) -> impl Iterator<Item = (EntityId, &Entity)> {
        self.entities.iter().map(|(id, e)| (*id, e))
    }

    /// The nearest entity directly in front of `id` whose layers overlap `mask`.
    ///
    /// "In front" means touched by `id`'s hitbox if it were swept up to
    /// `max_distance` cells the way it is facing. The distance is the gap
    /// between the two hitboxes, so 0 means only touching neighbors (and
    /// overlapping entities whose center is ahead). Grid cells do not block
    /// the view. On looping axes the search carries on across the edge.
    pub fn entity_ahead(&self, id: EntityId, mask: u32, max_distance: f32) -> Option<EntityId> {
        let e = self.entities.get(&id)?;
        let dir = e.facing.vector();
        let half = e.config.size * 0.5;
        // Everything the sweep could touch.
        let sweep = dir * max_distance.clamp(0.0, 1.0e6);
        // How many laps of a looping axis the search could cover.
        let laps = |looping: bool, length: i32| {
            if looping {
                ((max_distance / length as f32).ceil() as i32).clamp(0, 8) + 1
            } else {
                0
            }
        };
        let laps_x = laps(self.grid.loop_x, self.grid.width());
        let laps_y = laps(self.grid.loop_y, self.grid.height());

        // (distance, sideways offset, entity): the more central one wins a tie.
        let mut best: Option<(f32, f32, EntityId)> = None;
        for (other_id, other) in self.near(e.pos + sweep * 0.5, half + sweep.abs() * 0.5) {
            if other_id == id || other.config.layers & mask == 0 {
                continue;
            }
            let reach = half + other.config.size * 0.5 - Vec2::splat(EPS);
            let nearest = self.offset(e.pos, other.pos);
            for lap_y in -laps_y..=laps_y {
                for lap_x in -laps_x..=laps_x {
                    let lap = vec2(
                        (lap_x * self.grid.width()) as f32,
                        (lap_y * self.grid.height()) as f32,
                    );
                    let to = nearest + lap;
                    let Some(distance) = sweep_distance(to, reach, dir) else { continue };
                    let side = to.perp_dot(dir).abs();
                    let better = best.map_or(true, |(d, s, _)| {
                        distance < d - 1e-3 || (distance < d + 1e-3 && side < s)
                    });
                    if distance <= max_distance + 1e-3 && better {
                        best = Some((distance, side, other_id));
                    }
                }
            }
        }
        best.map(|(_, _, other_id)| other_id)
    }

    /// Every entity whose layers overlap `mask` and whose hitbox overlaps
    /// `rect`, in spawn order. Merely touching an edge does not count. On
    /// looping axes the rect may extend across the edge.
    pub fn entities_in_rect(&self, rect: Rect, mask: u32) -> Vec<EntityId> {
        let half = rect.size * 0.5;
        let center = rect.min + half;
        // Whether two spans overlap, given the distance between their centers.
        let hits = |mut gap: f32, reach: f32, looping: bool, length: i32| {
            if looping {
                gap = gap.rem_euclid(length as f32);
                gap = gap.min(length as f32 - gap);
            }
            gap.abs() < reach
        };
        self.near(center, half)
            .filter(|(_, e)| {
                let gap = e.pos - center;
                let reach = half + e.config.size * 0.5 - Vec2::splat(EPS);
                e.config.layers & mask != 0
                    && hits(gap.x, reach.x, self.grid.loop_x, self.grid.width())
                    && hits(gap.y, reach.y, self.grid.loop_y, self.grid.height())
            })
            .map(|(id, _)| id)
            .collect()
    }

    /// Replaces an entity's whole config, keeping its ID, position, input,
    /// momentum and contact history.
    ///
    /// Changing to a different motion model ends any cell step or knockback in
    /// progress (no `TileArrived` follows).
    ///
    /// Returns false and changes nothing if there is no such entity, or if the
    /// new size or `solid_mask` would leave it stuck in a solid cell.
    pub fn set_config(&mut self, id: EntityId, config: EntityConfig) -> bool {
        let Some(e) = self.entities.get(&id) else { return false };
        // Cells that block the new hitbox but not the old one would trap it.
        let mut held = BTreeSet::new();
        self.for_cells(e.pos, e.config.size * 0.5, |x, y, flags| {
            if flags & e.config.solid_mask != 0 {
                held.insert((x, y));
            }
        });
        let mut trapped = false;
        self.for_cells(e.pos, config.size * 0.5, |x, y, flags| {
            trapped |= flags & config.solid_mask != 0 && !held.contains(&(x, y));
        });
        if trapped {
            return false;
        }

        let Some(e) = self.entities.get_mut(&id) else { return false };
        if std::mem::discriminant(&e.config.motion) != std::mem::discriminant(&config.motion) {
            e.remaining = Vec2::ZERO;
            e.done = Vec2::ZERO;
            e.step_from = None;
            e.shove = None;
            e.lane_dir = Vec2::ZERO;
            e.lane_want = Vec2::ZERO;
            e.turn_timer = 0.0;
            // Steering starts out the way the entity is looking.
            e.heading = e.facing.angle();
            if matches!(config.motion, Motion::Grid { .. } | Motion::Lane { .. }) {
                e.impulse = Vec2::ZERO;
            }
        }
        e.config = config;
        self.refile(id);
        true
    }

    /// Sets the stick position. It is held until set again.
    pub fn set_input(&mut self, id: EntityId, input: Vec2) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.input = if input.is_finite() { input } else { Vec2::ZERO };
        }
    }

    /// Teleports, cancelling any cell step or shove in progress.
    pub fn set_position(&mut self, id: EntityId, position: Vec2) {
        let position = self.wrap(position);
        let cell = self.center_cell(position);
        if let Some(e) = self.entities.get_mut(&id) {
            e.pos = position;
            // A teleport is not a crossing.
            e.cell = cell;
            e.remaining = Vec2::ZERO;
            e.done = Vec2::ZERO;
            e.step_from = None;
            e.shove = None;
        }
        self.refile(id);
    }

    /// Sets momentum, for example to launch something with `Inertial` motion.
    pub fn set_velocity(&mut self, id: EntityId, velocity: Vec2) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.velocity = velocity;
        }
    }

    /// Knockback, dash or recoil. Input is ignored for `lockout` seconds.
    ///
    /// Free-moving entities get `velocity` added on top of their motion, fading
    /// at `impulse_drag`. `Grid` and `Lane` entities instead move a whole
    /// number of cells in the nearest cardinal direction.
    pub fn apply_impulse(&mut self, id: EntityId, velocity: Vec2, lockout: f32) {
        let Some(e) = self.entities.get_mut(&id) else { return };
        e.lockout = e.lockout.max(lockout);
        let speed = velocity.length();
        if speed <= EPS {
            return;
        }
        if matches!(e.config.motion, Motion::Grid { .. } | Motion::Lane { .. }) {
            let dir = if velocity.x.abs() >= velocity.y.abs() {
                vec2(sign(velocity.x), 0.0)
            } else {
                vec2(0.0, sign(velocity.y))
            };
            let distance = speed * speed / (2.0 * e.config.impulse_drag.max(EPS));
            let cells = distance.round().max(1.0) as u32;
            e.shove = Some(Shove { dir, cells, speed });
        } else {
            e.impulse += velocity;
        }
    }

    /// Advances the simulation. Entities move one after another in spawn order.
    pub fn step(&mut self, dt: f32) -> Vec<Event> {
        let mut events = Vec::new();
        if !(dt > 0.0 && dt.is_finite()) {
            return events;
        }
        self.sync_layout();
        let ids: Vec<EntityId> = self.entities.keys().copied().collect();
        for id in ids {
            // Taken out so it can be changed while the others are read.
            let Some(mut e) = self.entities.remove(&id) else { continue };
            self.step_entity(id, &mut e, dt, &mut events);
            self.entities.insert(id, e);
            // Nothing looks for an entity while it is taken out, so filing it
            // once it is back is enough.
            self.refile(id);
        }
        self.update_contacts(&mut events);
        events
    }

    /// Files `id` again if its area has changed.
    fn refile(&mut self, id: EntityId) {
        self.sync_layout();
        let Some(e) = self.entities.get_mut(&id) else { return };
        let span = e.area();
        if span != e.span {
            self.spatial.remove(&self.grid, id, e.span);
            self.spatial.insert(&self.grid, id, span);
            e.span = span;
        }
    }

    /// Rebuilds the spatial hash if the host has changed the grid's shape.
    fn sync_layout(&mut self) {
        if !self.spatial.matches(&self.grid) {
            self.spatial = SpatialHash::new(&self.grid);
            for (&id, e) in &mut self.entities {
                e.span = e.area();
                self.spatial.insert(&self.grid, id, e.span);
            }
        }
    }

    /// Entities that might be in the box, in spawn order. Includes every one
    /// that is, but callers still have to test each.
    fn near(&self, center: Vec2, half: Vec2) -> impl Iterator<Item = (EntityId, &Entity)> {
        #[cfg(test)]
        let usable = !self.brute_force;
        #[cfg(not(test))]
        let usable = true;
        let found = if usable && self.spatial.matches(&self.grid) {
            let most = self.entities.len() + 16;
            self.spatial.query(&self.grid, Span::new(center, half), most)
        } else {
            None
        };
        let ids = found.unwrap_or_else(|| self.entities.keys().copied().collect());
        ids.into_iter()
            .filter_map(|id| self.entities.get(&id).map(|e| (id, e)))
    }

    fn step_entity(&self, id: EntityId, e: &mut Entity, dt: f32, events: &mut Vec<Event>) {
        let result = self.run_motion(e, dt);
        if let Some(by) = self.run_impulse(e, dt) {
            events.push(Event::Bounced { id, by });
        }

        if let (Response::Bounce { .. }, Some(by)) = (e.config.response, result.hit) {
            events.push(Event::Bounced { id, by });
        }

        // Blocked: there was intent, something was hit, and little came of it.
        let stuck = result.intended.length_squared() > EPS * EPS
            && result.moved.length() < result.intended.length() * 0.1;
        match (stuck, result.hit) {
            (true, Some(by)) if !e.blocked => {
                e.blocked = true;
                events.push(Event::BlockedStarted { id, by });
            }
            (false, _) if e.blocked => {
                e.blocked = false;
                events.push(Event::BlockedEnded { id });
            }
            _ => {}
        }

        // Facing follows actual movement, or intent when there is none.
        let look = if let Some(v) = result.look {
            v
        } else if result.moved.length() > EPS {
            result.moved
        } else {
            result.intended
        };
        let count = e.config.facings.count();
        if look.length_squared() > EPS * EPS || count != e.facing.count {
            let look = if look.length_squared() > EPS * EPS { look } else { e.facing.vector() };
            let to = e.facing.toward(look, count);
            if to != e.facing {
                events.push(Event::FacingChanged { id, from: e.facing, to });
                e.facing = to;
            }
        }

        // Gait follows the speed of the motion model only, not of impulses.
        let speed = result.speed.unwrap_or_else(|| result.moved.length() / dt);
        let mut gait = None;
        for (i, g) in e.config.gaits.iter().enumerate() {
            // Leaving a band takes a slightly lower speed than entering it.
            let threshold = if e.gait >= Some(i) { g.min_speed * 0.9 } else { g.min_speed };
            if speed >= threshold && speed > EPS {
                gait = Some(i);
            }
        }
        if gait != e.gait {
            events.push(Event::GaitChanged { id, from: e.gait, to: gait });
            e.gait = gait;
        }

        // Catches position changes made without moving, such as lane snaps.
        self.enter_cell(e, self.center_cell(e.pos));
        for (from, to) in e.crossed.drain(..) {
            events.push(Event::CellChanged { id, from, to });
        }

        for step in result.tiles {
            events.push(match step {
                TileStep::Left(from, to) => Event::TileLeft { id, from, to },
                TileStep::Arrived(from, to) => Event::TileArrived { id, from, to },
            });
        }
    }

    fn update_contacts(&mut self, events: &mut Vec<Event>) {
        let mut now = BTreeSet::new();
        for (&id, e) in &self.entities {
            let mask = e.config.contact_mask;
            if mask == 0 {
                continue;
            }
            let half = e.config.size * 0.5;
            self.for_cells(e.pos, half, |x, y, flags| {
                if flags & mask != 0 {
                    now.insert((id, self.cell(x, y)));
                }
            });
            for (other_id, other) in self.near(e.pos, half) {
                if other_id != id
                    && other.config.layers & mask != 0
                    && self.overlaps(e.pos, half, other.pos, other.config.size * 0.5)
                {
                    now.insert((id, Obstacle::Entity(other_id)));
                }
            }
        }

        for &(id, other) in &now {
            let Some(e) = self.entities.get_mut(&id) else { continue };
            let new = !self.contacts.contains(&(id, other));
            match e.config.contact_mode {
                ContactMode::Once => {
                    if e.touched.insert(other) {
                        events.push(Event::ContactStarted { id, other });
                    }
                }
                _ if new => events.push(Event::ContactStarted { id, other }),
                ContactMode::EveryTick => events.push(Event::ContactStayed { id, other }),
                ContactMode::Transitions => {}
            }
        }
        for &(id, other) in self.contacts.difference(&now) {
            if let Some(e) = self.entities.get(&id) {
                if e.config.contact_mode != ContactMode::Once {
                    events.push(Event::ContactEnded { id, other });
                }
            }
        }
        self.contacts = now;
    }

    fn cell(&self, x: i32, y: i32) -> Obstacle {
        let x = if self.grid.loop_x { x.rem_euclid(self.grid.width()) } else { x };
        let y = if self.grid.loop_y { y.rem_euclid(self.grid.height()) } else { y };
        Obstacle::Cell(x, y)
    }

    fn for_cells(&self, pos: Vec2, half: Vec2, mut f: impl FnMut(i32, i32, u32)) {
        let min = pos - half + Vec2::splat(EPS);
        let max = pos + half - Vec2::splat(EPS);
        for y in min.y.floor() as i32..=max.y.floor() as i32 {
            for x in min.x.floor() as i32..=max.x.floor() as i32 {
                f(x, y, self.grid.get(x, y));
            }
        }
    }

    /// The tile of a box of this size centered at `pos`: the cell holding its
    /// top left corner.
    pub(crate) fn tile(&self, pos: Vec2, size: Vec2) -> (i32, i32) {
        let corner = self.wrap(pos) - size * 0.5 + Vec2::splat(1e-2);
        let (mut x, mut y) = (corner.x.floor() as i32, corner.y.floor() as i32);
        if self.grid.loop_x {
            x = x.rem_euclid(self.grid.width());
        }
        if self.grid.loop_y {
            y = y.rem_euclid(self.grid.height());
        }
        (x, y)
    }

    pub(crate) fn wrap(&self, mut p: Vec2) -> Vec2 {
        if self.grid.loop_x {
            p.x = p.x.rem_euclid(self.grid.width() as f32);
        }
        if self.grid.loop_y {
            p.y = p.y.rem_euclid(self.grid.height() as f32);
        }
        p
    }

    /// `b - a`, taking the short way round on looping axes.
    fn offset(&self, a: Vec2, b: Vec2) -> Vec2 {
        let mut d = b - a;
        let (w, h) = (self.grid.width() as f32, self.grid.height() as f32);
        if self.grid.loop_x {
            d.x -= (d.x / w).round() * w;
        }
        if self.grid.loop_y {
            d.y -= (d.y / h).round() * h;
        }
        d
    }

    fn overlaps(&self, a: Vec2, half_a: Vec2, b: Vec2, half_b: Vec2) -> bool {
        let d = self.offset(a, b).abs();
        let reach = half_a + half_b - Vec2::splat(EPS);
        d.x < reach.x && d.y < reach.y
    }

    /// Everything solid to `e` that a box at `pos` would overlap, as
    /// (obstacle, center, half size). Entities that `e` already overlaps are
    /// ignored so that the two can separate.
    fn blockers(&self, e: &Entity, pos: Vec2) -> Vec<(Obstacle, Vec2, Vec2)> {
        let mask = e.config.solid_mask;
        let half = e.config.size * 0.5;
        let mut found = Vec::new();
        if mask == 0 {
            return found;
        }
        self.for_cells(pos, half, |x, y, flags| {
            if flags & mask != 0 {
                let center = vec2(x as f32 + 0.5, y as f32 + 0.5);
                found.push((self.cell(x, y), center, Vec2::splat(0.5)));
            }
        });
        for (id, other) in self.near(pos, half) {
            let other_half = other.config.size * 0.5;
            if other.config.layers & mask != 0
                && self.overlaps(pos, half, other.pos, other_half)
                && !self.overlaps(e.pos, half, other.pos, other_half)
            {
                found.push((Obstacle::Entity(id), other.pos, other_half));
            }
        }
        found
    }

    pub(crate) fn free(&self, e: &Entity, pos: Vec2) -> bool {
        self.blockers(e, pos).is_empty()
    }

    /// Can a `Grid` or `Lane` entity start the step `step`? A step that is
    /// allowed here cannot be interrupted by other cell movers.
    pub(crate) fn can_step(&self, e: &Entity, step: Vec2) -> bool {
        let sides_free = step.x == 0.0
            || step.y == 0.0
            || (self.free(e, e.pos + vec2(step.x, 0.0)) && self.free(e, e.pos + vec2(0.0, step.y)));
        sides_free && self.free(e, e.pos + step) && self.claimant(e, step).is_none()
    }

    /// The entity whose step in progress needs space that `step` would use.
    ///
    /// A step reserves the whole rectangle it has yet to sweep, which for a
    /// diagonal includes both corner tiles.
    pub(crate) fn claimant(&self, e: &Entity, step: Vec2) -> Option<EntityId> {
        let half = e.config.size * 0.5;
        let (center, reach) = (e.pos + step * 0.5, half + step.abs() * 0.5);
        self.near(center, reach).find_map(|(id, o)| {
            let other_half = o.config.size * 0.5;
            // Either one finding the other solid is enough to interrupt a step.
            let solid = o.config.layers & e.config.solid_mask != 0
                || e.config.layers & o.config.solid_mask != 0;
            let conflict = solid
                && o.remaining != Vec2::ZERO
                && !self.overlaps(e.pos, half, o.pos, other_half)
                && self.overlaps(
                    center,
                    reach,
                    o.pos + o.remaining * 0.5,
                    other_half + o.remaining.abs() * 0.5,
                );
            conflict.then_some(id)
        })
    }

    /// The cell holding the point `p`. The small bias keeps a center resting on
    /// a boundary from flickering between cells.
    fn center_cell(&self, p: Vec2) -> (i32, i32) {
        let p = self.wrap(p) + Vec2::splat(1e-3);
        let (mut x, mut y) = (p.x.floor() as i32, p.y.floor() as i32);
        if self.grid.loop_x {
            x = x.rem_euclid(self.grid.width());
        }
        if self.grid.loop_y {
            y = y.rem_euclid(self.grid.height());
        }
        (x, y)
    }

    fn enter_cell(&self, e: &mut Entity, cell: (i32, i32)) {
        if cell != e.cell {
            e.crossed.push((e.cell, cell));
            e.cell = cell;
        }
    }

    /// Records every cell the center passes through from `start` along `delta`.
    fn trace_cells(&self, e: &mut Entity, start: Vec2, delta: Vec2) {
        let length = delta.length();
        if length == 0.0 {
            return;
        }
        // Fractions of the way along at which a boundary is crossed.
        let mut cuts = vec![0.0, 1.0];
        for axis in 0..2 {
            if delta[axis] == 0.0 {
                continue;
            }
            let a = start[axis] + 1e-3;
            let b = a + delta[axis];
            for line in (a.min(b).floor() as i32 + 1)..=(a.max(b).floor() as i32) {
                cuts.push(((line as f32 - a) / delta[axis]).clamp(0.0, 1.0));
            }
        }
        cuts.sort_by(f32::total_cmp);
        for pair in cuts.windows(2) {
            // Skip slivers, so that passing through a corner is one change.
            if (pair[1] - pair[0]) * length > 2e-3 {
                let middle = start + delta * ((pair[0] + pair[1]) * 0.5);
                self.enter_cell(e, self.center_cell(middle));
            }
        }
        self.enter_cell(e, self.center_cell(start + delta));
    }

    /// Moves `e` along one axis (0 is x) until done or blocked.
    fn move_axis(&self, e: &mut Entity, axis: usize, amount: f32) -> (f32, Option<Obstacle>) {
        if amount == 0.0 {
            return (0.0, None);
        }
        let half = e.config.size * 0.5;
        // Small substeps so that fast entities do not tunnel.
        let limit = (e.config.size.min_element() * 0.5).clamp(0.05, 0.45);
        let count = (amount.abs() / limit).ceil().max(1.0);
        let piece = amount / count;
        let mut total = 0.0;
        for _ in 0..count as u32 {
            let mut target = e.pos;
            target[axis] += piece;
            let mut advance = piece;
            let mut hit = None;
            for (obstacle, center, other_half) in self.blockers(e, target) {
                // Distance to the point of touching this obstacle.
                let to = self.offset(e.pos, center)[axis];
                let gap = to - piece.signum() * (half[axis] + other_half[axis]);
                let allowed = if piece > 0.0 { gap.clamp(0.0, piece) } else { gap.clamp(piece, 0.0) };
                if hit.is_none() || allowed.abs() < advance.abs() {
                    advance = allowed;
                    hit = Some(obstacle);
                }
            }
            e.pos[axis] += advance;
            e.pos = self.wrap(e.pos);
            total += advance;
            if hit.is_some() {
                return (total, hit);
            }
        }
        (total, None)
    }

    /// Collision-checked movement. An axis that is blocked does not stop the other.
    pub(crate) fn move_by(&self, e: &mut Entity, delta: Vec2) -> Moved {
        let start = e.pos;
        let (x, hit_x) = self.move_axis(e, 0, delta.x);
        let (y, hit_y) = self.move_axis(e, 1, delta.y);
        self.trace_cells(e, start, vec2(x, y));
        Moved { delta: vec2(x, y), hit_x, hit_y }
    }
}
