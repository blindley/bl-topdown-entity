//! The obstruction grid.

/// A grid of per-cell layer flags, optionally looping on either axis.
/// Outside a non-looping edge every layer bit is set, so anything with a
/// non-zero `solid_mask` is stopped there.
#[derive(Clone, Debug)]
pub struct Grid {
    width: i32,
    height: i32,
    cells: Vec<u32>,
    pub loop_x: bool,
    pub loop_y: bool,
}

impl Grid {
    /// An empty grid. Panics if either size is zero.
    pub fn new(width: u32, height: u32) -> Self {
        assert!(width > 0 && height > 0, "grid must not be empty");
        Grid {
            width: width as i32,
            height: height as i32,
            cells: vec![0; width as usize * height as usize],
            loop_x: false,
            loop_y: false,
        }
    }

    pub fn width(&self) -> i32 {
        self.width
    }

    pub fn height(&self) -> i32 {
        self.height
    }

    fn index(&self, mut x: i32, mut y: i32) -> Option<usize> {
        if self.loop_x {
            x = x.rem_euclid(self.width);
        }
        if self.loop_y {
            y = y.rem_euclid(self.height);
        }
        let inside = x >= 0 && y >= 0 && x < self.width && y < self.height;
        inside.then(|| (y * self.width + x) as usize)
    }

    pub fn get(&self, x: i32, y: i32) -> u32 {
        self.index(x, y).map_or(u32::MAX, |i| self.cells[i])
    }

    /// Does nothing outside a non-looping edge.
    pub fn set(&mut self, x: i32, y: i32, flags: u32) {
        if let Some(i) = self.index(x, y) {
            self.cells[i] = flags;
        }
    }
}
