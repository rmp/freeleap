//! Factory calibration: blob parsing and the stereo math derived from it
//! (PROTOCOL.md §5).
//!
//! The 156-byte blob read via the property knock (see
//! [`crate::controls::calib_knock`]) is little-endian
//! `u8 u8 u8 u8, u32, f32 × 36, u32`. The stored radial coefficients express
//! the **undistort** direction of the OpenCV rational model; a forward
//! (distorting) set is obtained numerically with
//! [`CameraCalib::forward_distortion`].

use crate::error::ProtoError;
use serde::{Deserialize, Serialize};

/// Byte length of the on-device calibration blob.
pub const BLOB_LEN: usize = 156;

/// Number of samples used by the distortion-inversion fit (PROTOCOL.md §5.2).
const FIT_SAMPLES: usize = 33;

/// Parsed per-camera calibration block (17 stored floats).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CameraCalib {
    /// Focal length in pixels, referenced to 640×480.
    pub focal: f32,
    /// Principal-point offset (x, y) relative to (320, 240).
    pub offset: (f32, f32),
    /// Tangential distortion (p1, p2).
    pub tangential: (f32, f32),
    /// Radial distortion k1…k6 in the **undistort** direction of the OpenCV
    /// rational model (PROTOCOL.md §5.2).
    pub radial_undistort: [f32; 6],
    /// Deprecated duplicate focal length (stored, unused).
    pub deprecated_focal: f32,
    /// Deprecated center (x0, y0) (stored, unused).
    pub deprecated_center: (f32, f32),
    /// Extrinsic rotation as Cayley/skew parameters (r1, r2, r3).
    pub cayley: [f32; 3],
}

/// The full parsed device calibration.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DeviceCalibration {
    /// Format version byte.
    pub version: u8,
    /// Factory calibration quality score.
    pub score: u8,
    /// Calibration timestamp (opaque u32).
    pub timestamp: u32,
    /// Stereo baseline in millimetres (≈ 40 on real hardware).
    pub baseline_mm: f32,
    /// Undocumented `q2init` value (stored as-is).
    pub q2_init: f32,
    /// Left camera block.
    pub left: CameraCalib,
    /// Right camera block.
    pub right: CameraCalib,
    /// Stored checksum (algorithm unknown; kept, not verified).
    pub checksum: u32,
}

fn read_f32(b: &[u8], off: usize) -> f32 {
    f32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

fn read_u32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

impl CameraCalib {
    /// Parse one 17-float (68-byte) camera block starting at `off`.
    fn parse_block(blob: &[u8], off: usize) -> Result<Self, ProtoError> {
        let f = |i: usize| read_f32(blob, off + 4 * i);
        let cam = CameraCalib {
            focal: f(0),
            offset: (f(1), f(2)),
            tangential: (f(3), f(4)),
            radial_undistort: [f(5), f(6), f(7), f(8), f(9), f(10)],
            deprecated_focal: f(11),
            deprecated_center: (f(12), f(13)),
            cayley: [f(14), f(15), f(16)],
        };
        for i in 0..17 {
            if !f(i).is_finite() {
                return Err(ProtoError::BadBlob(format!(
                    "non-finite float at blob offset {}",
                    off + 4 * i
                )));
            }
        }
        Ok(cam)
    }

    /// The 3×3 camera matrix for a capture resolution (PROTOCOL.md §5.1).
    ///
    /// Calibration is referenced to 640×480; with `aspect = height / 480`:
    /// `fx = focal`, `fy = focal·aspect`, `cx = 320 + offset.x`,
    /// `cy = (240 + offset.y)·aspect`. This is normative for **all** widths,
    /// including 752-wide modes — there is no width-dependent shift, which
    /// is why `width` is unused.
    pub fn camera_matrix(&self, width: u32, height: u32) -> [[f64; 3]; 3] {
        let _ = width; // normative: cx has no width-dependent term
        let aspect = f64::from(height) / 480.0;
        let fx = f64::from(self.focal);
        let fy = fx * aspect;
        let cx = 320.0 + f64::from(self.offset.0);
        let cy = (240.0 + f64::from(self.offset.1)) * aspect;
        [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]]
    }

    /// The rectification rotation matrix `Cayley(−cayley)` (PROTOCOL.md
    /// §5.3). Orthonormal; a map builder applying it to destination rays
    /// must use its inverse (= transpose).
    pub fn rotation_matrix(&self) -> [[f64; 3]; 3] {
        cayley_matrix([
            -f64::from(self.cayley[0]),
            -f64::from(self.cayley[1]),
            -f64::from(self.cayley[2]),
        ])
    }

    /// Numerically invert the stored undistort coefficients into a forward
    /// (distorting) 8-element OpenCV distortion vector
    /// `[k1', k2', p1, p2, k3', k4', k5', k6']` (PROTOCOL.md §5.2).
    ///
    /// Samples the monotonic warp `f(x) = x·kr(x)³` over
    /// `x = 1/t² − 1, t ∈ [−0.99, −0.35]` (33 samples) and least-squares
    /// fits the same model shape to the swapped `(y, x)` data; falls back to
    /// `x·kr(x)²` if that fit diverges. Tangential p1, p2 pass through
    /// unchanged.
    pub fn forward_distortion(&self) -> Result<[f64; 8], ProtoError> {
        let k: [f64; 6] = [
            f64::from(self.radial_undistort[0]),
            f64::from(self.radial_undistort[1]),
            f64::from(self.radial_undistort[2]),
            f64::from(self.radial_undistort[3]),
            f64::from(self.radial_undistort[4]),
            f64::from(self.radial_undistort[5]),
        ];
        let xs = fit_samples();
        for power in [3, 2] {
            let ys: Vec<f64> = xs.iter().map(|&x| monotonic_warp(x, &k, power)).collect();
            if !ys.iter().all(|y| y.is_finite()) {
                continue;
            }
            if let Ok(kf) = fit_inverse(&ys, &xs, power) {
                return Ok([
                    kf[0],
                    kf[1],
                    f64::from(self.tangential.0),
                    f64::from(self.tangential.1),
                    kf[2],
                    kf[3],
                    kf[4],
                    kf[5],
                ]);
            }
        }
        Err(ProtoError::FitDiverged)
    }
}

impl DeviceCalibration {
    /// Parse the raw 156-byte calibration blob (layout PROTOCOL.md §5).
    pub fn parse(blob: &[u8]) -> Result<Self, ProtoError> {
        if blob.len() != BLOB_LEN {
            return Err(ProtoError::BadLength {
                expected: BLOB_LEN,
                got: blob.len(),
            });
        }
        for off in [8usize, 12] {
            if !read_f32(blob, off).is_finite() {
                return Err(ProtoError::BadBlob(format!(
                    "non-finite float at blob offset {off}"
                )));
            }
        }
        Ok(DeviceCalibration {
            version: blob[2],
            score: blob[3],
            timestamp: read_u32(blob, 4),
            baseline_mm: read_f32(blob, 8),
            q2_init: read_f32(blob, 12),
            left: CameraCalib::parse_block(blob, 16)?,
            right: CameraCalib::parse_block(blob, 84)?,
            checksum: read_u32(blob, 152),
        })
    }

    /// Serialize to a JSON string (calibration export).
    pub fn to_json(&self) -> String {
        // Serialization of a plain float/int struct cannot fail;
        // non-finite floats become `null` under serde_json.
        serde_json::to_string_pretty(self).unwrap_or_default()
    }
}

/// Cayley's skew-parameter rotation formula (PROTOCOL.md §5.3):
/// `d = 1 + p·p`, matrix as written there. Always orthonormal, det +1.
fn cayley_matrix(p: [f64; 3]) -> [[f64; 3]; 3] {
    let (x, y, z) = (p[0], p[1], p[2]);
    let d = 1.0 + x * x + y * y + z * z;
    let m = [
        [
            1.0 + x * x - y * y - z * z,
            2.0 * x * y - 2.0 * z,
            2.0 * z * x + 2.0 * y,
        ],
        [
            2.0 * x * y + 2.0 * z,
            1.0 - x * x + y * y - z * z,
            2.0 * y * z - 2.0 * x,
        ],
        [
            2.0 * z * x - 2.0 * y,
            2.0 * y * z + 2.0 * x,
            1.0 - x * x - y * y + z * z,
        ],
    ];
    m.map(|row| row.map(|v| v / d))
}

/// The 33 fit sample points `x = 1/t² − 1` for `t` evenly spaced over
/// `[−0.99, −0.35]` (PROTOCOL.md §5.2).
fn fit_samples() -> Vec<f64> {
    (0..FIT_SAMPLES)
        .map(|i| {
            let t = -0.99 + (i as f64) * (0.64 / (FIT_SAMPLES as f64 - 1.0));
            1.0 / (t * t) - 1.0
        })
        .collect()
}

/// The OpenCV rational radial factor in Horner form, `s = r²`.
fn kr(s: f64, k: &[f64; 6]) -> f64 {
    (1.0 + s * (k[0] + s * (k[1] + s * k[2]))) / (1.0 + s * (k[3] + s * (k[4] + s * k[5])))
}

/// The monotonic warp used as the inversion's fitting target:
/// `s · kr(s)^power` with `power` 3 (primary) or 2 (fallback).
fn monotonic_warp(s: f64, k: &[f64; 6], power: i32) -> f64 {
    s * kr(s, k).powi(power)
}

/// Base per-sample residual weight: residuals are normalized by
/// `max(|t|, 1)` so the fit optimizes exactly the relative criterion
/// [`check_fit`] enforces.
fn base_weight(t: f64) -> f64 {
    1.0 / t.abs().max(1.0)
}

/// Weighted sum of squared residuals of
/// `(monotonic_warp(inputs; k) − targets) · weights`, or `None` if any
/// residual is non-finite.
fn residual_ssq(
    inputs: &[f64],
    targets: &[f64],
    weights: &[f64],
    k: &[f64; 6],
    power: i32,
) -> Option<f64> {
    let mut ssq = 0.0;
    for ((&s, &t), &w) in inputs.iter().zip(targets).zip(weights) {
        let r = (monotonic_warp(s, k, power) - t) * w;
        if !r.is_finite() {
            return None;
        }
        ssq += r * r;
    }
    Some(ssq)
}

/// Solve the 6×6 linear system `a·x = b` by Gaussian elimination with
/// partial pivoting. `None` if (numerically) singular.
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        // Pivot.
        let mut piv = col;
        for row in col + 1..6 {
            if a[row][col].abs() > a[piv][col].abs() {
                piv = row;
            }
        }
        if a[piv][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        // Eliminate below (the pivot row no longer changes; copy it out so
        // the row being updated can be borrowed mutably).
        let pivot_row = a[col];
        for row in col + 1..6 {
            let f = a[row][col] / pivot_row[col];
            for (av, &pv) in a[row][col..].iter_mut().zip(&pivot_row[col..]) {
                *av -= f * pv;
            }
            b[row] -= f * b[col];
        }
    }
    // Back-substitute.
    let mut x = [0.0f64; 6];
    for col in (0..6).rev() {
        let mut v = b[col];
        for c in col + 1..6 {
            v -= a[col][c] * x[c];
        }
        x[col] = v / a[col][col];
        if !x[col].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// Closed-form linear-least-squares seed for the rational fit.
///
/// The model `s·(N(s)/D(s))^p = t` rearranges (with `w = (t/s)^(1/p)`) to
/// `k1·s + k2·s² + k3·s³ − w·(k4·s + k5·s² + k6·s³) = w − 1`, which is
/// linear in the six coefficients — an excellent starting point for the
/// nonlinear polish. Returns the zero vector when the data does not admit
/// the linearization (non-positive ratios, singular normal equations).
fn linear_seed(inputs: &[f64], targets: &[f64], power: i32) -> [f64; 6] {
    let mut ata = [[0.0f64; 6]; 6];
    let mut atb = [0.0f64; 6];
    for (&s, &t) in inputs.iter().zip(targets) {
        let ratio = t / s;
        if !(ratio > 0.0 && ratio.is_finite()) {
            return [0.0; 6];
        }
        let w = ratio.powf(1.0 / f64::from(power));
        let row = [s, s * s, s * s * s, -w * s, -w * s * s, -w * s * s * s];
        let rhs = w - 1.0;
        for p in 0..6 {
            atb[p] += row[p] * rhs;
            for q in 0..6 {
                ata[p][q] += row[p] * row[q];
            }
        }
    }
    solve6(ata, atb).unwrap_or([0.0; 6])
}

/// Fit the 6 rational coefficients so that
/// `monotonic_warp(inputs[i]; k, power) ≈ targets[i]` to within the
/// [`check_fit`] tolerance.
///
/// A Lawson-style outer loop re-weights the samples toward the worst
/// offenders, steering the inner weighted least-squares ([`lm_fit`]) toward
/// the minimax solution when the plain least-squares optimum sits right at
/// the tolerance boundary.
fn fit_inverse(inputs: &[f64], targets: &[f64], power: i32) -> Result<[f64; 6], ProtoError> {
    let mut weights: Vec<f64> = targets.iter().map(|&t| base_weight(t)).collect();
    let mut best: Option<([f64; 6], f64)> = None;
    for _round in 0..8 {
        let k = lm_fit(inputs, targets, &weights, power)?;
        // Relative errors under the acceptance criterion.
        let errs: Vec<f64> = inputs
            .iter()
            .zip(targets)
            .map(|(&s, &t)| (monotonic_warp(s, &k, power) - t).abs() * base_weight(t))
            .collect();
        let worst = errs.iter().fold(0.0f64, |a, &e| a.max(e));
        if !worst.is_finite() {
            return Err(ProtoError::FitDiverged);
        }
        if best.map(|(_, w)| worst < w).unwrap_or(true) {
            best = Some((k, worst));
        }
        if worst <= 1e-3 {
            break;
        }
        // Lawson update: emphasize the currently worst-fit samples.
        for (w, &e) in weights.iter_mut().zip(&errs) {
            *w *= (0.25 + e / worst).sqrt();
        }
        let norm = weights.iter().sum::<f64>() / weights.len() as f64;
        for w in &mut weights {
            *w /= norm;
        }
    }
    match best {
        Some((k, _)) => check_fit(inputs, targets, &k, power),
        None => Err(ProtoError::FitDiverged),
    }
}

/// Levenberg–Marquardt weighted least-squares fit of the 6 rational
/// coefficients minimizing
/// `Σ ((monotonic_warp(inputs[i]; k, power) − targets[i]) · weights[i])²`.
///
/// Self-contained: linear-least-squares seed ([`linear_seed`]), numeric
/// central-difference Jacobian, Marquardt diagonal damping, Gaussian
/// elimination on the 6×6 normal equations.
fn lm_fit(
    inputs: &[f64],
    targets: &[f64],
    weights: &[f64],
    power: i32,
) -> Result<[f64; 6], ProtoError> {
    let n = inputs.len();
    let mut k = linear_seed(inputs, targets, power);
    let mut cost = match residual_ssq(inputs, targets, weights, &k, power) {
        Some(c) => c,
        None => {
            k = [0.0; 6];
            f64::INFINITY
        }
    };
    if let Some(zero_cost) = residual_ssq(inputs, targets, weights, &[0.0; 6], power) {
        // Keep whichever start is better (the seed can misfire on
        // near-identity warps where w ≈ 1 makes the system ill-conditioned).
        if zero_cost < cost {
            k = [0.0; 6];
            cost = zero_cost;
        }
    }
    if !cost.is_finite() {
        return Err(ProtoError::FitDiverged);
    }
    let mut lambda = 1e-3;

    for _outer in 0..200 {
        // Weighted residuals and numeric Jacobian at the current point.
        let resid: Vec<f64> = inputs
            .iter()
            .zip(targets)
            .zip(weights)
            .map(|((&s, &t), &w)| (monotonic_warp(s, &k, power) - t) * w)
            .collect();
        let mut jac = vec![[0.0f64; 6]; n];
        for j in 0..6 {
            let h = 1e-6 * k[j].abs().max(1.0);
            let mut kp = k;
            let mut km = k;
            kp[j] += h;
            km[j] -= h;
            for (i, (&s, &w)) in inputs.iter().zip(weights).enumerate() {
                jac[i][j] =
                    (monotonic_warp(s, &kp, power) - monotonic_warp(s, &km, power)) / (2.0 * h) * w;
            }
        }
        // Normal equations: a = JᵀJ, g = Jᵀr.
        let mut a = [[0.0f64; 6]; 6];
        let mut g = [0.0f64; 6];
        for row in jac.iter().zip(&resid) {
            let (jr, &r) = row;
            for p in 0..6 {
                g[p] += jr[p] * r;
                for q in 0..6 {
                    a[p][q] += jr[p] * jr[q];
                }
            }
        }
        if !g.iter().all(|v| v.is_finite()) {
            return Err(ProtoError::FitDiverged);
        }

        // Damped step, retrying with more damping until the cost drops.
        let mut stepped = false;
        for _attempt in 0..40 {
            let mut ad = a;
            for (d, row) in ad.iter_mut().enumerate() {
                // Marquardt scaling with an absolute floor for flat axes.
                row[d] += lambda * a[d][d].max(1e-12);
            }
            if let Some(delta) = solve6(ad, g) {
                let mut kt = k;
                for (kj, dj) in kt.iter_mut().zip(&delta) {
                    *kj -= dj;
                }
                if let Some(ct) = residual_ssq(inputs, targets, weights, &kt, power) {
                    if ct < cost {
                        let step: f64 = delta.iter().map(|d| d * d).sum();
                        let improvement = cost - ct;
                        k = kt;
                        cost = ct;
                        lambda = (lambda / 3.0).max(1e-12);
                        stepped = true;
                        if step.sqrt() < 1e-14 || improvement < 1e-18 {
                            // Converged.
                            return Ok(k);
                        }
                        break;
                    }
                }
            }
            lambda *= 10.0;
            if lambda > 1e14 {
                break;
            }
        }
        if !stepped {
            // No downhill step found: either converged or stuck.
            return Ok(k);
        }
    }
    Ok(k)
}

/// Final quality gate: the fitted warp must reproduce every target within
/// 1e-3 (relative to targets ≥ 1), else the fit counts as diverged and the
/// caller falls back / errors.
fn check_fit(
    inputs: &[f64],
    targets: &[f64],
    k: &[f64; 6],
    power: i32,
) -> Result<[f64; 6], ProtoError> {
    for (&s, &t) in inputs.iter().zip(targets) {
        let err = (monotonic_warp(s, k, power) - t).abs() / t.abs().max(1.0);
        // `!(err <= tol)` also rejects NaN residuals.
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(err <= 1e-3) {
            return Err(ProtoError::FitDiverged);
        }
    }
    Ok(*k)
}

#[cfg(test)]
// Matrix identity/orthonormality checks read most clearly with explicit
// row/column indices; the range-loop lint would only obscure them.
#[allow(clippy::needless_range_loop)]
mod tests {
    use super::*;
    use crate::testgen;

    /// Hand-build a blob with distinct recognizable values and check every
    /// field offset and the little-endian decoding.
    #[test]
    fn parse_offsets_and_endianness() {
        let mut b = vec![0u8; 156];
        b[0] = 0xAA; // signature (ignored)
        b[1] = 0x55;
        b[2] = 7; // version
        b[3] = 87; // score
        b[4..8].copy_from_slice(&0x1234_5678u32.to_le_bytes());
        b[8..12].copy_from_slice(&40.0f32.to_le_bytes()); // baseline
        b[12..16].copy_from_slice(&0.25f32.to_le_bytes()); // q2init
                                                           // Left block at 16: floats 100.0, 100.1, ..., 101.6.
        for i in 0..17 {
            let v = 100.0f32 + i as f32 * 0.1;
            b[16 + 4 * i..20 + 4 * i].copy_from_slice(&v.to_le_bytes());
        }
        // Right block at 84: floats 200.0, 200.1, ..., 201.6.
        for i in 0..17 {
            let v = 200.0f32 + i as f32 * 0.1;
            b[84 + 4 * i..88 + 4 * i].copy_from_slice(&v.to_le_bytes());
        }
        b[152..156].copy_from_slice(&0xDEAD_BEEFu32.to_le_bytes());

        let c = DeviceCalibration::parse(&b).unwrap();
        assert_eq!(c.version, 7);
        assert_eq!(c.score, 87);
        assert_eq!(c.timestamp, 0x1234_5678);
        assert_eq!(c.baseline_mm, 40.0);
        assert_eq!(c.q2_init, 0.25);
        assert_eq!(c.checksum, 0xDEAD_BEEF);

        let l = &c.left;
        let f = |i: usize| 100.0f32 + i as f32 * 0.1;
        assert_eq!(l.focal, f(0));
        assert_eq!(l.offset, (f(1), f(2)));
        assert_eq!(l.tangential, (f(3), f(4)));
        assert_eq!(l.radial_undistort, [f(5), f(6), f(7), f(8), f(9), f(10)]);
        assert_eq!(l.deprecated_focal, f(11));
        assert_eq!(l.deprecated_center, (f(12), f(13)));
        assert_eq!(l.cayley, [f(14), f(15), f(16)]);

        let r = &c.right;
        assert_eq!(r.focal, 200.0);
        assert_eq!(r.cayley[2], 201.6);
    }

    #[test]
    fn parse_rejects_wrong_length() {
        for len in [0usize, 155, 157, 312] {
            match DeviceCalibration::parse(&vec![0u8; len]) {
                Err(ProtoError::BadLength { expected, got }) => {
                    assert_eq!(expected, 156);
                    assert_eq!(got, len);
                }
                other => panic!("expected BadLength for {len}, got {other:?}"),
            }
        }
    }

    #[test]
    fn parse_rejects_non_finite_floats() {
        let mut b = vec![0u8; 156];
        b[8..12].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(matches!(
            DeviceCalibration::parse(&b),
            Err(ProtoError::BadBlob(_))
        ));
    }

    #[test]
    fn testgen_blob_round_trips() {
        let c = testgen::sample_calibration();
        let blob = testgen::calibration_blob(&c);
        assert_eq!(blob.len(), 156);
        let parsed = DeviceCalibration::parse(&blob).unwrap();
        assert_eq!(parsed, c);
    }

    #[test]
    fn camera_matrix_formula() {
        let cam = CameraCalib {
            focal: 290.5,
            offset: (5.5, -3.25),
            ..testgen::sample_calibration().left
        };
        // 640x480: aspect 1.
        let m = cam.camera_matrix(640, 480);
        assert_eq!(m[0][0], 290.5);
        assert_eq!(m[1][1], 290.5);
        assert_eq!(m[0][2], 325.5);
        assert_eq!(m[1][2], 236.75);
        assert_eq!(m[0][1], 0.0);
        assert_eq!(m[2], [0.0, 0.0, 1.0]);
        // 752x480: same cx — the no-width-shift rule (PROTOCOL.md §5.1).
        let m752 = cam.camera_matrix(752, 480);
        assert_eq!(m752, m);
        // 640x240: aspect 0.5 scales fy and cy only.
        let m240 = cam.camera_matrix(640, 240);
        assert_eq!(m240[0][0], 290.5);
        assert_eq!(m240[1][1], 145.25);
        assert_eq!(m240[0][2], 325.5);
        assert_eq!(m240[1][2], 118.375);
    }

    fn mat_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
        let mut out = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                for (l, brow) in b.iter().enumerate() {
                    out[i][j] += a[i][l] * brow[j];
                }
            }
        }
        out
    }

    fn det3(m: &[[f64; 3]; 3]) -> f64 {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    #[test]
    fn cayley_known_value() {
        // cayley = (0, 0, -1) → p = (0,0,1) → 90° rotation about z:
        // R = [[0,-1,0],[1,0,0],[0,0,1]].
        let cam = CameraCalib {
            cayley: [0.0, 0.0, -1.0],
            ..testgen::sample_calibration().left
        };
        let r = cam.rotation_matrix();
        let expect = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
        for i in 0..3 {
            for j in 0..3 {
                assert!(
                    (r[i][j] - expect[i][j]).abs() < 1e-12,
                    "R[{i}][{j}] = {}",
                    r[i][j]
                );
            }
        }
        // Zero cayley → identity.
        let cam0 = CameraCalib {
            cayley: [0.0; 3],
            ..cam
        };
        let r0 = cam0.rotation_matrix();
        for i in 0..3 {
            for j in 0..3 {
                let want = if i == j { 1.0 } else { 0.0 };
                assert!((r0[i][j] - want).abs() < 1e-15);
            }
        }
    }

    #[test]
    fn cayley_orthonormal() {
        for cay in [
            [0.001f32, -0.002, 0.0005],
            [0.3, 0.1, -0.2],
            [-1.5, 2.0, 0.7],
        ] {
            let cam = CameraCalib {
                cayley: cay,
                ..testgen::sample_calibration().left
            };
            let r = cam.rotation_matrix();
            let rt = [
                [r[0][0], r[1][0], r[2][0]],
                [r[0][1], r[1][1], r[2][1]],
                [r[0][2], r[1][2], r[2][2]],
            ];
            let i3 = mat_mul(&r, &rt);
            for a in 0..3 {
                for b in 0..3 {
                    let want = if a == b { 1.0 } else { 0.0 };
                    assert!(
                        (i3[a][b] - want).abs() < 1e-12,
                        "R·Rᵀ not identity for {cay:?}"
                    );
                }
            }
            assert!((det3(&r) - 1.0).abs() < 1e-12, "det ≠ +1 for {cay:?}");
        }
        // Negating the parameters must give the inverse (= transpose):
        // Cayley(−p) = Cayley(p)⁻¹ (PROTOCOL.md §5.3).
        let cam = CameraCalib {
            cayley: [0.05, -0.02, 0.01],
            ..testgen::sample_calibration().left
        };
        let cam_neg = CameraCalib {
            cayley: [-0.05, 0.02, -0.01],
            ..cam
        };
        let prod = mat_mul(&cam.rotation_matrix(), &cam_neg.rotation_matrix());
        for a in 0..3 {
            for b in 0..3 {
                let want = if a == b { 1.0 } else { 0.0 };
                assert!((prod[a][b] - want).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn fit_sample_range() {
        let xs = fit_samples();
        assert_eq!(xs.len(), 33);
        // t = −0.99 → 1/t²−1 ≈ 0.020304; t = −0.35 → ≈ 7.163265.
        assert!((xs[0] - 0.020304).abs() < 1e-5);
        assert!((xs[32] - 7.163265).abs() < 1e-5);
        assert!(xs.windows(2).all(|w| w[1] > w[0]));
    }

    /// Round-trip: for synthetic ground-truth undistort coefficients, the
    /// fitted forward set must reproduce the forward warp within 1e-3 over
    /// the fit range: warp_fwd(warp_und(x)) ≈ x.
    #[test]
    fn distortion_inversion_round_trip() {
        // Ground-truth sets whose warp is monotonic over the sampling range
        // (a functional inverse must exist for the round-trip to be
        // meaningful): identity, LMC-plausible, aggressive (kr up to ~3),
        // and pincushion-leaning (kr < 1, negative k1).
        for radial in [
            [0.0f32; 6],
            [0.06, -0.01, 0.002, 0.04, -0.008, 0.001],
            [0.12, 0.03, 0.0, 0.02, 0.0, 0.0],
            [-0.03, 0.006, -0.0004, 0.02, -0.0015, 0.0003],
        ] {
            let cam = CameraCalib {
                radial_undistort: radial,
                tangential: (0.0005, -0.0003),
                ..testgen::sample_calibration().left
            };
            let d = cam.forward_distortion().unwrap();
            // Tangential passes through unchanged in slots 2, 3.
            assert_eq!(d[2] as f32, 0.0005);
            assert_eq!(d[3] as f32, -0.0003);
            let k_und: [f64; 6] = radial.map(f64::from);
            let k_fwd = [d[0], d[1], d[4], d[5], d[6], d[7]];
            // Composition over the sampling range must be ≈ identity for at
            // least one of the two warp powers (mirroring the fit's own
            // power-3-then-2 policy).
            let xs = fit_samples();
            let ok = [3, 2].iter().any(|&pw| {
                xs.iter().all(|&x| {
                    let y = monotonic_warp(x, &k_und, pw);
                    let back = monotonic_warp(y, &k_fwd, pw);
                    (back - x).abs() <= 1e-3 * x.abs().max(1.0)
                })
            });
            assert!(ok, "round-trip failed for {radial:?}");
        }
    }

    #[test]
    fn forward_distortion_of_identity_is_near_zero() {
        let cam = CameraCalib {
            radial_undistort: [0.0; 6],
            tangential: (0.0, 0.0),
            ..testgen::sample_calibration().left
        };
        let d = cam.forward_distortion().unwrap();
        // kr ≡ 1 warp is its own inverse; the fitted rational must be ≈ 1,
        // which the check gate guarantees, and the trivial solution is 0.
        for (i, v) in d.iter().enumerate() {
            assert!(v.abs() < 1e-6, "d[{i}] = {v}");
        }
    }

    #[test]
    fn to_json_contains_fields() {
        let c = testgen::sample_calibration();
        let js = c.to_json();
        let v: serde_json::Value = serde_json::from_str(&js).unwrap();
        assert_eq!(v["baseline_mm"], 40.0);
        assert_eq!(v["version"], 2);
        assert!(v["left"]["focal"].is_number());
        assert!(v["right"]["cayley"].is_array());
    }
}
