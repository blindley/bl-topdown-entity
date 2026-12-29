# bl-topdown-entity

Top-down entity movement and collision, independent of graphics.
Each entity is driven by a 2D input vector; player and AI control stay in your code.

```sh
cargo run --example rects   # one entity per motion model
cargo run --example grid    # everyone on four-way grid movement
cargo run --release --example stress   # headless: how many entities fit in a frame
```

WASD or arrows move. In `rects`, 1-6 pick the motion model and Space applies knockback.

## Units
Obstruction grid cells and seconds. +x is east, +y is south. Positions are hitbox centers.

## The three stages
1. **Shaping**: dead zone and direction snapping (analog, 4, 8, one axis).
2. **Motion**: `Direct`, `Inertial`, `Steer`, `Grid`, `Lane`, `Aligned`
   (Zelda style: lines up with the nearest lane on a turn, and walls just stop it).
3. **Response**: `Stop`, `Slide` (with corner assist), `Bounce`. To pass through, leave the layer out of `solid_mask`.

`World::set_config` replaces an entity's settings at any time. It refuses (returns false) a
size or `solid_mask` that would trap the entity in a solid cell. A new motion model ends any
step or knockback in progress.

## Queries
`World::entity_ahead(id, mask, max_distance)` returns the nearest entity on `mask` directly
in front of `id`, for talking, attacking and the like. Walls do not block it.

`World::entities_in_rect(rect, mask)` returns every entity on `mask` whose hitbox overlaps
the rectangle, for area attacks, triggers or selecting what is on screen.

## Edges
Cells beyond a non-looping edge read as `Grid::out_of_bounds` (default `u32::MAX`, a wall to
everything solid). Set it to your wall layers, or to 0 to let entities walk off the grid.

## Events
- `GaitChanged`: speed crossed a named band (`None` is idle). Impulses do not count.
- `FacingChanged`: direction crossed a 4, 8 or 16 way sector. Facing is kept when stopped.
- `BlockedStarted` / `BlockedEnded`: input pushes into something and gets nowhere.
- `TileLeft` / `TileArrived` (`Grid` only): a step starts or finishes. Both carry the
  `from` and `to` tiles. Holding a direction repeats the pair for every step. Knockback
  steps count too. A step abandoned by `set_position` or `despawn` never arrives.
- `CellChanged`: the hitbox center crossed into another cell (all motion models and
  knockback). `set_position` does not count.
- `Bounced`
- `ContactStarted` / `ContactStayed` / `ContactEnded`: overlaps with cells or entities in `contact_mask`.

A blocked entity does not overlap what blocks it, so use `BlockedStarted` for hits on
things in `solid_mask`, and contacts for things that are not solid.

## Steps are not interrupted
A `Grid` or `Lane` step only starts if everything it will sweep is free and not reserved by
another step. Among cell movers, a started step therefore always finishes. Free-moving
entities can still get in the way, as can host changes made mid-step (`spawn`,
`set_position`, `set_config` or `Grid::set`).

## Limits
- Entity collision checks are all-pairs, which suits hundreds of entities, not many thousands.
- Entities move one at a time in spawn order.
- `Grid` and `Lane` expect whole-cell sized (or smaller) hitboxes.
