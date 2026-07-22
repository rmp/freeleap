//! SAD block matching on a rectified stereo pair.

use crate::rectify::RectifiedPair;

/// Dense disparity map. `data[y*width + x]` is the horizontal disparity
/// `d = x_left − x_right` in pixels (including any `min_disparity` offset),
/// or `NaN` where no confident match was found.
#[derive(Clone, Debug)]
pub struct DisparityMap {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// Row-major disparities; `NaN` = invalid.
    pub data: Vec<f32>,
}

/// Sum-of-absolute-differences block matcher with left-right consistency
/// check, uniqueness-ratio filtering, and parabolic subpixel refinement.
///
/// Matching convention: a left pixel at column `x` with disparity `d`
/// corresponds to the right-image pixel at column `x − d` (`d ≥ 0` for
/// scene points in front of the cameras).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlockMatcher {
    /// SAD window edge length in pixels; must be odd (an even value is
    /// treated as the next odd value). Default 9.
    pub block_size: u32,
    /// Smallest disparity searched. Default 0.
    pub min_disparity: u32,
    /// Number of disparities searched, `min_disparity ..
    /// min_disparity + num_disparities`. Default 64.
    pub num_disparities: u32,
    /// Uniqueness margin in percent: the best SAD cost must beat the best
    /// cost outside ±1 disparity by this margin
    /// (`second·100 ≥ best·(100 + uniqueness_percent)`), else the pixel is
    /// invalidated. 0 disables the check. Default 10.
    pub uniqueness_percent: u32,
    /// Maximum allowed |left disparity − right disparity| in the
    /// left-right consistency check; negative disables the check.
    /// Default 1.0.
    pub lr_max_diff: f32,
}

impl Default for BlockMatcher {
    fn default() -> Self {
        BlockMatcher {
            block_size: 9,
            min_disparity: 0,
            num_disparities: 64,
            uniqueness_percent: 10,
            lr_max_diff: 1.0,
        }
    }
}

impl BlockMatcher {
    /// Compute the dense disparity map for a rectified pair.
    ///
    /// Runs in `O(width · height · num_disparities)` using integral-image
    /// box sums. Pixels whose SAD window would leave the image, that fail
    /// the uniqueness or left-right checks, or for which no disparity is
    /// searchable, are `NaN`.
    pub fn compute(&self, rect: &RectifiedPair) -> DisparityMap {
        let w = rect.width as usize;
        let h = rect.height as usize;
        let mut out = DisparityMap {
            width: rect.width,
            height: rect.height,
            data: vec![f32::NAN; w * h],
        };
        let block = {
            let b = self.block_size.max(1) as usize;
            if b % 2 == 0 {
                b + 1
            } else {
                b
            }
        };
        let nd = self.num_disparities.max(1) as usize;
        let min_d = self.min_disparity as usize;
        if w < block + min_d || h < block || rect.left.len() < w * h || rect.right.len() < w * h {
            return out;
        }

        // Cost volume: vol[(di*h + y)*w + x] = SAD of the block centred at
        // (x, y) in the left image against (x−d, y) in the right image.
        let vol = self.cost_volume(rect, block, nd);
        let idx = |di: usize, y: usize, x: usize| (di * h + y) * w + x;

        // Right-image winner-take-all (integer) for the LR check: for a
        // right pixel xr, candidate left pixels sit at xr + d.
        let lr_enabled = self.lr_max_diff >= 0.0;
        let mut right_best: Vec<i32> = Vec::new();
        if lr_enabled {
            right_best = vec![-1; w * h];
            let mut right_cost = vec![u32::MAX; w * h];
            for di in 0..nd {
                let d = min_d + di;
                if d >= w {
                    break;
                }
                for y in 0..h {
                    for xr in 0..w - d {
                        let c = vol[idx(di, y, xr + d)];
                        if c < right_cost[y * w + xr] {
                            right_cost[y * w + xr] = c;
                            right_best[y * w + xr] = (min_d + di) as i32;
                        }
                    }
                }
            }
        }

        for y in 0..h {
            for x in 0..w {
                let mut best = u32::MAX;
                let mut bdi = 0usize;
                for di in 0..nd {
                    let c = vol[idx(di, y, x)];
                    if c < best {
                        best = c;
                        bdi = di;
                    }
                }
                if best == u32::MAX {
                    continue;
                }

                // Uniqueness: best must beat the runner-up outside ±1
                // disparity by the configured margin. If there is no
                // runner-up at all (only one searchable disparity, e.g. at
                // the image edge where the search range is truncated) the
                // match is unverifiable, so it is invalidated rather than
                // trusted — otherwise a flat/ambiguous region would leak a
                // spurious disparity through the edge columns.
                if self.uniqueness_percent > 0 {
                    let mut second = u32::MAX;
                    for di in 0..nd {
                        if di + 1 >= bdi && di <= bdi + 1 {
                            continue;
                        }
                        let c = vol[idx(di, y, x)];
                        if c < second {
                            second = c;
                        }
                    }
                    let margin_ok = second != u32::MAX
                        && second > best
                        && u64::from(second) * 100
                            >= u64::from(best) * (100 + u64::from(self.uniqueness_percent));
                    if !margin_ok {
                        continue;
                    }
                }

                let d_best = min_d + bdi;

                // Left-right consistency.
                if lr_enabled {
                    let xr = x - d_best; // x ≥ d_best whenever the cost is valid
                    let dr = right_best[y * w + xr];
                    if dr < 0 || (d_best as f32 - dr as f32).abs() > self.lr_max_diff {
                        continue;
                    }
                }

                // Parabolic subpixel refinement on the cost neighbours.
                let mut disp = d_best as f32;
                if bdi > 0 && bdi + 1 < nd {
                    let c0 = vol[idx(bdi - 1, y, x)];
                    let c2 = vol[idx(bdi + 1, y, x)];
                    if c0 != u32::MAX && c2 != u32::MAX {
                        let (c0, c1, c2) = (f64::from(c0), f64::from(best), f64::from(c2));
                        let denom = c0 - 2.0 * c1 + c2;
                        if denom > 1e-9 {
                            let off = ((c0 - c2) / (2.0 * denom)).clamp(-0.5, 0.5);
                            disp += off as f32;
                        }
                    }
                }
                out.data[y * w + x] = disp;
            }
        }
        out
    }

    /// Build the SAD cost volume via one integral image per disparity.
    /// Invalid (window out of bounds) entries are `u32::MAX`.
    fn cost_volume(&self, rect: &RectifiedPair, block: usize, nd: usize) -> Vec<u32> {
        let w = rect.width as usize;
        let h = rect.height as usize;
        let half = block / 2;
        let min_d = self.min_disparity as usize;
        let left = &rect.left;
        let right = &rect.right;

        let mut vol = vec![u32::MAX; nd * w * h];
        // Integral image of absolute differences, (w+1) × (h+1).
        let mut sat = vec![0u32; (w + 1) * (h + 1)];
        for di in 0..nd {
            let d = min_d + di;
            if d + block > w {
                break; // no valid window at this or any larger disparity
            }
            for y in 0..h {
                let mut row_sum = 0u32;
                let src = y * w;
                let dst = (y + 1) * (w + 1);
                for x in 0..w {
                    if x >= d {
                        row_sum += u32::from(left[src + x].abs_diff(right[src + x - d]));
                    }
                    sat[dst + x + 1] = sat[dst - (w + 1) + x + 1] + row_sum;
                }
            }
            for y in half..h - half {
                let (y0, y1) = (y - half, y + half + 1);
                for x in (d + half)..(w - half) {
                    let (x0, x1) = (x - half, x + half + 1);
                    let s = sat[y1 * (w + 1) + x1] + sat[y0 * (w + 1) + x0]
                        - sat[y0 * (w + 1) + x1]
                        - sat[y1 * (w + 1) + x0];
                    vol[(di * h + y) * w + x] = s;
                }
            }
        }
        vol
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic smooth multi-frequency texture (in pixel units) with
    /// strong horizontal structure and no short repeat period.
    fn tex(x: f64, y: f64) -> u8 {
        let v = 128.0
            + 50.0 * (0.55 * x + 0.30 * y).sin()
            + 40.0 * (0.21 * x - 0.35 * y + 1.0).sin()
            + 30.0 * (0.09 * x + 0.15 * y + 2.0).sin();
        v.round().clamp(0.0, 255.0) as u8
    }

    /// Build a pair where right[y][x] = tex(x + shift), i.e. ground-truth
    /// disparity is exactly `shift` everywhere.
    fn shifted_pair(w: u32, h: u32, shift: f64) -> RectifiedPair {
        let mut left = Vec::with_capacity((w * h) as usize);
        let mut right = Vec::with_capacity((w * h) as usize);
        for y in 0..h {
            for x in 0..w {
                left.push(tex(f64::from(x), f64::from(y)));
                right.push(tex(f64::from(x) + shift, f64::from(y)));
            }
        }
        RectifiedPair {
            width: w,
            height: h,
            left,
            right,
        }
    }

    /// Collect disparity errors over an interior region, excluding `mx`
    /// columns at each side (must clear the truncated disparity search near
    /// the left edge) and `my` rows at top/bottom (must clear the SAD
    /// half-window). Images here are wide but short, so the two margins
    /// differ.
    fn central_errors(d: &DisparityMap, truth: f64, mx: usize, my: usize) -> (Vec<f64>, usize) {
        let (w, h) = (d.width as usize, d.height as usize);
        let mut errs = Vec::new();
        let mut total = 0usize;
        for y in my..h - my {
            for x in mx..w - mx {
                total += 1;
                let v = d.data[y * w + x];
                if v.is_finite() {
                    errs.push((f64::from(v) - truth).abs());
                }
            }
        }
        (errs, total)
    }

    fn median(mut v: Vec<f64>) -> f64 {
        v.sort_by(|a, b| a.total_cmp(b));
        v[v.len() / 2]
    }

    /// Test 3 (SPEC): known integer disparity on a textured pair.
    #[test]
    fn integer_shift_recovered() {
        let truth = 7.0;
        let pair = shifted_pair(200, 60, truth);
        let m = BlockMatcher {
            num_disparities: 32,
            ..BlockMatcher::default()
        };
        let d = m.compute(&pair);
        assert_eq!((d.width, d.height), (200, 60));
        let (errs, total) = central_errors(&d, truth, 40, 8);
        assert!(
            errs.len() * 10 >= total * 9,
            "only {}/{} central pixels valid",
            errs.len(),
            total
        );
        assert!(median(errs.clone()) < 0.15, "median {}", median(errs));
    }

    #[test]
    fn fractional_shift_recovered_subpixel() {
        let truth = 3.5;
        let pair = shifted_pair(200, 60, truth);
        let m = BlockMatcher {
            num_disparities: 16,
            ..BlockMatcher::default()
        };
        let d = m.compute(&pair);
        let (errs, total) = central_errors(&d, truth, 20, 8);
        assert!(errs.len() * 10 >= total * 8);
        let med = median(errs);
        assert!(med < 0.3, "median subpixel error {med}");
    }

    #[test]
    fn min_disparity_offset_respected() {
        let truth = 10.0;
        let pair = shifted_pair(160, 40, truth);
        let m = BlockMatcher {
            min_disparity: 5,
            num_disparities: 16,
            ..BlockMatcher::default()
        };
        let d = m.compute(&pair);
        let (errs, _) = central_errors(&d, truth, 24, 8);
        assert!(!errs.is_empty());
        assert!(median(errs) < 0.2);
    }

    /// A flat (textureless) pair is entirely ambiguous: the uniqueness
    /// check must invalidate everything.
    #[test]
    fn flat_image_is_all_invalid() {
        let pair = RectifiedPair {
            width: 100,
            height: 30,
            left: vec![77; 3000],
            right: vec![77; 3000],
        };
        let d = BlockMatcher::default().compute(&pair);
        assert!(d.data.iter().all(|v| v.is_nan()));
    }

    /// With every check disabled the matcher still recovers the shift and
    /// never panics.
    #[test]
    fn checks_disabled_still_works() {
        let truth = 4.0;
        let pair = shifted_pair(120, 40, truth);
        let m = BlockMatcher {
            num_disparities: 16,
            uniqueness_percent: 0,
            lr_max_diff: -1.0,
            ..BlockMatcher::default()
        };
        let d = m.compute(&pair);
        let (errs, _) = central_errors(&d, truth, 20, 8);
        assert!(!errs.is_empty());
        assert!(median(errs) < 0.2);
    }

    /// Degenerate inputs return an all-NaN map instead of panicking.
    #[test]
    fn degenerate_inputs() {
        let tiny = RectifiedPair {
            width: 4,
            height: 4,
            left: vec![0; 16],
            right: vec![0; 16],
        };
        let d = BlockMatcher::default().compute(&tiny);
        assert!(d.data.iter().all(|v| v.is_nan()));

        // Short buffers must not panic.
        let broken = RectifiedPair {
            width: 100,
            height: 30,
            left: vec![0; 10],
            right: vec![0; 10],
        };
        let d = BlockMatcher::default().compute(&broken);
        assert!(d.data.iter().all(|v| v.is_nan()));

        // Even block size is normalized to odd.
        let pair = shifted_pair(120, 40, 4.0);
        let m = BlockMatcher {
            block_size: 8,
            num_disparities: 16,
            ..BlockMatcher::default()
        };
        let d = m.compute(&pair);
        assert!(d.data.iter().any(|v| v.is_finite()));
    }
}
