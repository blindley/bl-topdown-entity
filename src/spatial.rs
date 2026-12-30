//! A spatial hash: entities filed by the square buckets of cells they cover, so
//! that only nearby ones are ever compared.
//!
//! An entity is filed under every bucket holding a cell its area touches. Two
//! areas that overlap share a cell, and therefore a bucket. Cells are wrapped on
//! looping axes before picking the bucket, so the map size need not be a
//! multiple of the bucket size.

use crate::grid::Grid;
use crate::world::EntityId;
use glam::Vec2;
use std::collections::HashMap;

/// Bucket width and height in cells.
const BUCKET: i32 = 4;
/// Areas are grown by this much, to be safely larger than any overlap test.
const PAD: f32 = 0.01;
/// Keeps enormous queries within integer range.
const LIMIT: f32 = 1.0e7;

/// The first and last cell touched on each axis, not yet wrapped.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Span {
    min: (i32, i32),
    max: (i32, i32),
}

impl Span {
    pub(crate) fn new(center: Vec2, half: Vec2) -> Span {
        let cell = |v: f32| v.clamp(-LIMIT, LIMIT).floor() as i32;
        let min = center - half - Vec2::splat(PAD);
        let max = center + half + Vec2::splat(PAD);
        Span { min: (cell(min.x), cell(min.y)), max: (cell(max.x), cell(max.y)) }
    }
}

/// The bucket ranges covering cells `lo..=hi` of an axis. There are two when the
/// cells run over a looping edge.
fn ranges(lo: i32, hi: i32, looping: bool, length: i32) -> [Option<(i32, i32)>; 2] {
    let bucket = |c: i32| c.div_euclid(BUCKET);
    if !looping {
        return [Some((bucket(lo), bucket(hi))), None];
    }
    if hi - lo + 1 >= length {
        return [Some((0, bucket(length - 1))), None];
    }
    let first = lo.rem_euclid(length);
    let last = first + (hi - lo);
    if last < length {
        [Some((bucket(first), bucket(last))), None]
    } else {
        [
            Some((bucket(first), bucket(length - 1))),
            Some((0, bucket(last - length))),
        ]
    }
}

/// What the bucket keys depend on.
type Layout = (i32, i32, bool, bool);

fn layout(grid: &Grid) -> Layout {
    (grid.width(), grid.height(), grid.loop_x, grid.loop_y)
}

#[derive(Default)]
pub(crate) struct SpatialHash {
    buckets: HashMap<(i32, i32), Vec<EntityId>>,
    layout: Layout,
}

impl SpatialHash {
    pub(crate) fn new(grid: &Grid) -> Self {
        SpatialHash { buckets: HashMap::new(), layout: layout(grid) }
    }

    /// False once the grid's size or looping has changed, which makes the
    /// contents unusable until rebuilt.
    pub(crate) fn matches(&self, grid: &Grid) -> bool {
        self.layout == layout(grid)
    }

    fn keys(grid: &Grid, span: Span, mut f: impl FnMut((i32, i32))) {
        let xs = ranges(span.min.0, span.max.0, grid.loop_x, grid.width());
        let ys = ranges(span.min.1, span.max.1, grid.loop_y, grid.height());
        for (y0, y1) in ys.into_iter().flatten() {
            for y in y0..=y1 {
                for &(x0, x1) in xs.iter().flatten() {
                    for x in x0..=x1 {
                        f((x, y));
                    }
                }
            }
        }
    }

    pub(crate) fn insert(&mut self, grid: &Grid, id: EntityId, span: Span) {
        let buckets = &mut self.buckets;
        Self::keys(grid, span, |key| {
            let list = buckets.entry(key).or_default();
            // Two ranges of a looping axis can name the same bucket.
            if !list.contains(&id) {
                list.push(id);
            }
        });
    }

    pub(crate) fn remove(&mut self, grid: &Grid, id: EntityId, span: Span) {
        let buckets = &mut self.buckets;
        Self::keys(grid, span, |key| {
            if let Some(list) = buckets.get_mut(&key) {
                list.retain(|&other| other != id);
                if list.is_empty() {
                    buckets.remove(&key);
                }
            }
        });
    }

    /// Every entity filed near `span`, in ID order without repeats. `None` if
    /// the area covers more than `most` buckets, when checking everything is
    /// cheaper.
    pub(crate) fn query(&self, grid: &Grid, span: Span, most: usize) -> Option<Vec<EntityId>> {
        let count = |ranges: [Option<(i32, i32)>; 2]| -> i64 {
            ranges.into_iter().flatten().map(|(a, b)| (b - a + 1) as i64).sum()
        };
        let across = count(ranges(span.min.0, span.max.0, grid.loop_x, grid.width()));
        let down = count(ranges(span.min.1, span.max.1, grid.loop_y, grid.height()));
        if across.saturating_mul(down) > most as i64 {
            return None;
        }
        let mut found = Vec::new();
        Self::keys(grid, span, |key| {
            if let Some(list) = self.buckets.get(&key) {
                found.extend_from_slice(list);
            }
        });
        found.sort_unstable();
        found.dedup();
        Some(found)
    }
}
