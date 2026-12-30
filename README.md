# bl-topdown-entity

Entity movement and collision for top-down 2D games, independent of graphics.

Every entity is driven by a 2D input vector, like an analog stick. Where that vector comes
from (player, AI, script, replay) is up to your code. The library moves the entities,
handles collisions and reports what happened, so your renderer can decide what to draw.

Platformer features such as gravity and jumping are out of scope.

## Quick start

```rust
use bl_topdown_entity::*;

const WALL: u32 = 1;
const ACTOR: u32 = 2;

let mut grid = Grid::new(16, 16);
grid.set(5, 2, WALL);
let mut world = World::new(grid);

let player = world.spawn(
    EntityConfig {
        layers: ACTOR,
        solid_mask: WALL | ACTOR,
        ..Default::default()
    },
    vec2(2.5, 2.5),
);

// Once per frame:
world.set_input(player, vec2(1.0, 0.0)); // held until changed
for event in world.step(1.0 / 60.0) {
    println!("{event:?}");
}
let position = world.get(player).unwrap().position();
```

## Concepts

- **Units** are grid cells and seconds. `+x` is east and `+y` is south.
- **Positions** are the center of an entity's hitbox.
- **Layers** are bits in a `u32`, and you decide what they mean. An entity has the `layers`
  it is on, a `solid_mask` of what blocks it and a `contact_mask` of what it reports touching.
- **The grid** holds layer bits for each cell. It can loop on either axis. Cells beyond a
  non-looping edge read as `Grid::out_of_bounds` (default `u32::MAX`, a wall to everything
  solid; 0 lets entities walk off).

## Movement

Input passes through three stages, each set in `EntityConfig`.

**Shaping** applies a dead zone and limits the directions: `Analog`, `Four`, `Eight`,
`Horizontal` or `Vertical`.

**Motion** turns the shaped input into movement:

| Model      | Behavior                                                              |
|------------|-----------------------------------------------------------------------|
| `Direct`   | Velocity follows the input.                                           |
| `Inertial` | Momentum, with acceleration, drag and an optional turn rate.          |
| `Steer`    | Tank or car: x turns, y drives.                                       |
| `Grid`     | Cell to cell, with optional turn-in-place.                            |
| `Lane`     | Maze movement with buffered turns, optionally continuing like Pac-Man.|
| `Aligned`  | Lines up with the nearest lane on a turn, like the original Zelda.    |

**Response** decides what hitting something solid does: `Stop`, `Slide` (with corner assist)
or `Bounce`. To pass through things, leave their layers out of `solid_mask`.

`apply_impulse` adds knockback, dashes or recoil, optionally ignoring input for a while.
`Grid` and `Lane` entities are moved a whole number of cells.

`set_config` replaces an entity's settings at any time. It returns false, changing nothing,
if the new size or `solid_mask` would trap the entity in a solid cell. Changing the motion
model ends any step or knockback in progress.

## Events

`World::step` returns what happened:

| Event | Meaning |
|-------|---------|
| `GaitChanged` | Speed crossed a named band, such as walk or run. `None` is idle. |
| `FacingChanged` | Facing moved to another of 4, 8 or 16 sectors. |
| `BlockedStarted`, `BlockedEnded` | Input pushes into something and gets nowhere. |
| `Bounced` | A bouncing entity hit something. |
| `CellChanged` | The hitbox center crossed into another cell. |
| `TileLeft`, `TileArrived` | A `Grid` step started or finished, with `from` and `to` tiles. |
| `ContactStarted`, `ContactStayed`, `ContactEnded` | Overlap with a cell or entity. |

`ContactMode` picks between start and end only, every step, or once per thing.

Something in `solid_mask` blocks before it can overlap, so detect hits on it with
`BlockedStarted`, and use contacts for things that are not solid.

## Queries

- `entity_ahead(id, mask, max_distance)`: the nearest entity directly in front, for talking
  or attacking. Grid cells do not block the search.
- `entities_in_rect(rect, mask)`: every entity whose hitbox overlaps a rectangle.

## Uninterrupted grid steps

A `Grid` or `Lane` step only starts if everything it will sweep is free and not reserved by
another step. Among these cell movers, a started step therefore finishes. Free-moving
entities can still get in the way, as can changes your code makes mid-step (`spawn`,
`set_position`, `set_config` or `Grid::set`).

## Performance and limits

- A spatial hash (4×4 cell buckets) means entities are only compared with others nearby, so
  cost grows with crowding more than with the total count.
- Entities move one at a time, in spawn order. Earlier ones win ties.
- `Grid` and `Lane` expect hitboxes of whole cells, or smaller than one.

## Examples and tests

```sh
cargo run --example rects             # one player, switchable motion models
cargo run --example grid              # a crowd on four-way grid movement
cargo run --release --example stress  # headless: how many entities fit in a frame
cargo test --release --lib            # spatial hash against brute force
```

In the two graphical examples, WASD or arrows move. In `rects`, 1-6 pick the motion model
and Space applies knockback.

## License

MIT OR Apache-2.0
