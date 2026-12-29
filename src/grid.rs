//! The obstruction grid.

/// A grid of per-cell layer flags, optionally looping on either axis.
/// Cells beyond a non-looping edge read as [`Grid::out_of_bounds`].
#[derive(Clone, Debug)]
pub struct Grid {
    width: i32,
    height: i32,
    cells: Vec<u32>,
    pub loop_x: bool,
    pub loop_y: bool,
    /// The flags of every cell beyond a non-looping edge. They act like any
    /// other cell's, for both collision and contacts. The default, `u32::MAX`,
    /// stops anything with a non-zero `solid_mask`; 0 lets entities leave.
    pub out_of_bounds: u32,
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
            out_of_bounds: u32::MAX,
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
        self.index(x, y).map_or(self.out_of_bounds, |i| self.cells[i])
    }

    /// Does nothing outside a non-looping edge.
    pub fn set(&mut self, x: i32, y: i32, flags: u32) {
        if let Some(i) = self.index(x, y) {
            self.cells[i] = flags;
        }
    }
}
