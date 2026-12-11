//! [`Walls::clearance_reference`]: the clearance query as first written, for checking and timing the one in use.

use super::*;

impl Walls {
    /// [`Walls::clearance`] by its first implementation: each box read through `boxes` and measured by [`measure`].
    /// The same answers.
    #[doc(hidden)]
    pub fn clearance_reference(&self, from: [f64; 3], to: [f64; 3]) -> (f64, Option<usize>) {
        let (a, b) = search_box(from, to, self.range);
        let ca: [i32; 3] = std::array::from_fn(|i| (a[i].floor() as i32).max(self.glo[i]));
        let cb: [i32; 3] =
            std::array::from_fn(|i| (b[i].floor() as i32).min(self.glo[i] + self.dims[i] as i32 - 1));
        let mut best = (self.range, None);
        let lo = [-HALF_WIDTH, 0.0, -HALF_WIDTH];
        let hi = [HALF_WIDTH, HEIGHT, HALF_WIDTH];
        let near: [f64; 3] = std::array::from_fn(|i| from[i].min(to[i]));
        let far: [f64; 3] = std::array::from_fn(|i| from[i].max(to[i]));
        if ca[0] > cb[0] {
            return best;
        }
        for y in ca[1]..=cb[1] {
            for z in ca[2]..=cb[2] {
                let first = index(self.glo, self.dims, [ca[0], y, z]);
                let last = index(self.glo, self.dims, [cb[0], y, z]);
                for &n in &self.filed[self.starts[first] as usize..self.starts[last + 1] as usize] {
                    measure(near, far, &self.boxes[n as usize], n as usize, &mut best);
                }
            }
        }
        let sa: [i32; 3] = std::array::from_fn(|i| ((near[i] + lo[i]).floor() as i32).max(self.glo[i]));
        let sb: [i32; 3] =
            std::array::from_fn(|i| ((far[i] + hi[i]).floor() as i32).min(self.glo[i] + self.dims[i] as i32 - 1));
        if (0..3).any(|i| sa[i] > sb[i]) || (best.0 > 0.0 && !bit(&self.deep, index(self.glo, self.dims, sa))) {
            return best;
        }
        for y in sa[1]..=sb[1] {
            for z in sa[2]..=sb[2] {
                for x in sa[0]..=sb[0] {
                    let k = index(self.glo, self.dims, [x, y, z]);
                    if bit(&self.deep, k) {
                        measure(near, far, &cube_at([x, y, z]), self.boxes.len() + k, &mut best);
                    }
                }
            }
        }
        best
    }
}
