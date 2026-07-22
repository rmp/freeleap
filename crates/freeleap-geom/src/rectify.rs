//! Undistortion / rectification map construction and image remapping
//! (PROTOCOL.md §5.1–§5.3).
//!
//! Map construction follows the `cv2.initUndistortRectifyMap` convention:
//! for every **destination** (rectified) pixel, unproject through the
//! rectified camera matrix, rotate the ray by `R⁻¹ = Rᵀ` (where `R` is
//! [`CameraCalib::rotation_matrix`]), apply the **forward** distortion
//! model, and project through the physical camera matrix to obtain the
//! source coordinate to sample.

use freeleap_proto::calib::{CameraCalib, DeviceCalibration};
use freeleap_proto::frame::StereoFrame;

use crate::error::GeomError;

/// Per-pixel dst→src sampling coordinates for one camera, stored as two
/// row-major `f32` planes of `width × height` entries.
///
/// Out-of-view destination pixels (rays that leave the camera's forward
/// hemisphere) carry the sentinel coordinate `(-1, -1)`, which
/// [`remap_bilinear`] renders as black.
#[derive(Clone, Debug)]
pub struct RectifyMaps {
    /// Destination (rectified) image width in pixels.
    pub width: u32,
    /// Destination (rectified) image height in pixels.
    pub height: u32,
    /// Source x coordinate for each destination pixel (row-major).
    pub map_x: Vec<f32>,
    /// Source y coordinate for each destination pixel (row-major).
    pub map_y: Vec<f32>,
}

/// Apply the forward (distorting) OpenCV rational model to a normalized
/// point (PROTOCOL.md §5.2, application convention).
///
/// `dist` is the 8-element vector `[k1, k2, p1, p2, k3, k4, k5, k6]`
/// returned by [`CameraCalib::forward_distortion`]. With `r² = x² + y²`:
///
/// ```text
/// kr = (1 + k1·r² + k2·r⁴ + k3·r⁶) / (1 + k4·r² + k5·r⁴ + k6·r⁶)
/// x' = x·kr + 2·p1·x·y + p2·(r² + 2·x²)
/// y' = y·kr + p1·(r² + 2·y²) + 2·p2·x·y
/// ```
pub fn distort_point(x: f64, y: f64, dist: &[f64; 8]) -> (f64, f64) {
    let r2 = x * x + y * y;
    let num = 1.0 + r2 * (dist[0] + r2 * (dist[1] + r2 * dist[4]));
    let den = 1.0 + r2 * (dist[5] + r2 * (dist[6] + r2 * dist[7]));
    let kr = num / den;
    let (p1, p2) = (dist[2], dist[3]);
    (
        x * kr + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
        y * kr + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
    )
}

/// Build dst→src rectification maps for one camera using the camera's own
/// matrix as the rectified projection (the single-camera "undistort only"
/// case; [`StereoRectifier`] uses a shared rectified matrix instead so the
/// two cameras end up row-aligned).
pub fn build_rectify_maps(
    cam: &CameraCalib,
    width: u32,
    height: u32,
) -> Result<RectifyMaps, GeomError> {
    let k_rect = cam.camera_matrix(width, height);
    build_maps_with_projection(cam, &k_rect, width, height)
}

/// Build dst→src maps for `cam`, unprojecting destination pixels through
/// the supplied rectified camera matrix `k_rect`.
fn build_maps_with_projection(
    cam: &CameraCalib,
    k_rect: &[[f64; 3]; 3],
    width: u32,
    height: u32,
) -> Result<RectifyMaps, GeomError> {
    if width == 0 || height == 0 {
        return Err(GeomError::BadInput(format!(
            "rectify maps require nonzero dimensions, got {width}x{height}"
        )));
    }
    let dist = cam.forward_distortion()?;
    let k_cam = cam.camera_matrix(width, height);
    let r = cam.rotation_matrix();
    // R is orthonormal, so R⁻¹ = Rᵀ (PROTOCOL.md §5.3 rotation-direction note).
    let r_inv = transpose(&r);

    let (fx_r, cx_r) = (k_rect[0][0], k_rect[0][2]);
    let (fy_r, cy_r) = (k_rect[1][1], k_rect[1][2]);
    let (fx_c, cx_c) = (k_cam[0][0], k_cam[0][2]);
    let (fy_c, cy_c) = (k_cam[1][1], k_cam[1][2]);
    if fx_r == 0.0 || fy_r == 0.0 {
        return Err(GeomError::BadInput(
            "rectified camera matrix has zero focal length".to_owned(),
        ));
    }

    let n = width as usize * height as usize;
    let mut map_x = vec![0.0f32; n];
    let mut map_y = vec![0.0f32; n];
    for v in 0..height as usize {
        for u in 0..width as usize {
            let i = v * width as usize + u;
            // Normalized rectified ray via K_rect⁻¹.
            let x = (u as f64 - cx_r) / fx_r;
            let y = (v as f64 - cy_r) / fy_r;
            // Rotate into the physical camera frame.
            let rx = r_inv[0][0] * x + r_inv[0][1] * y + r_inv[0][2];
            let ry = r_inv[1][0] * x + r_inv[1][1] * y + r_inv[1][2];
            let rz = r_inv[2][0] * x + r_inv[2][1] * y + r_inv[2][2];
            if rz <= 1e-9 {
                // Ray left the forward hemisphere: no source pixel.
                map_x[i] = -1.0;
                map_y[i] = -1.0;
                continue;
            }
            let (xd, yd) = distort_point(rx / rz, ry / rz, &dist);
            map_x[i] = (fx_c * xd + cx_c) as f32;
            map_y[i] = (fy_c * yd + cy_c) as f32;
        }
    }
    Ok(RectifyMaps {
        width,
        height,
        map_x,
        map_y,
    })
}

fn transpose(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

/// Remap an 8-bit grayscale image through `maps` with bilinear
/// interpolation.
///
/// `src` is row-major `src_w × src_h`. Destination pixels whose source
/// coordinate falls outside the source image (including the `(-1, -1)`
/// out-of-view sentinel) are written as 0. The output has
/// `maps.width × maps.height` pixels.
pub fn remap_bilinear(src: &[u8], src_w: u32, src_h: u32, maps: &RectifyMaps) -> Vec<u8> {
    let (sw, sh) = (src_w as usize, src_h as usize);
    let n = maps.width as usize * maps.height as usize;
    let mut out = vec![0u8; n];
    if sw == 0 || sh == 0 || src.len() < sw * sh {
        return out;
    }
    for (o, (&mx, &my)) in out.iter_mut().zip(maps.map_x.iter().zip(&maps.map_y)) {
        let (mx, my) = (f64::from(mx), f64::from(my));
        if !(mx.is_finite() && my.is_finite())
            || mx < 0.0
            || my < 0.0
            || mx > (sw - 1) as f64
            || my > (sh - 1) as f64
        {
            continue;
        }
        let x0 = mx.floor() as usize;
        let y0 = my.floor() as usize;
        let x1 = (x0 + 1).min(sw - 1);
        let y1 = (y0 + 1).min(sh - 1);
        let fx = mx - x0 as f64;
        let fy = my - y0 as f64;
        let p = |xx: usize, yy: usize| -> f64 {
            f64::from(src.get(yy * sw + xx).copied().unwrap_or(0))
        };
        let top = p(x0, y0) * (1.0 - fx) + p(x1, y0) * fx;
        let bot = p(x0, y1) * (1.0 - fx) + p(x1, y1) * fx;
        let val = top * (1.0 - fy) + bot * fy;
        *o = val.round().clamp(0.0, 255.0) as u8;
    }
    out
}

/// A rectified stereo pair: two row-aligned `width × height` 8-bit
/// grayscale images ready for block matching.
#[derive(Clone, Debug)]
pub struct RectifiedPair {
    /// Width in pixels of each rectified image.
    pub width: u32,
    /// Height in pixels of each rectified image.
    pub height: u32,
    /// Rectified left image (row-major).
    pub left: Vec<u8>,
    /// Rectified right image (row-major).
    pub right: Vec<u8>,
}

/// Precomputed stereo rectification for a full device calibration: one map
/// per camera plus the 4×4 disparity-to-depth reprojection matrix.
///
/// Both cameras are rectified through a **shared** rectified camera matrix
/// (element-wise mean of the two physical matrices), so corresponding scene
/// points land on the same row in both outputs and disparity relates to
/// depth as `Z = fx·baseline/d` with no principal-point correction term.
#[derive(Clone, Debug)]
pub struct StereoRectifier {
    /// dst→src maps for the left camera.
    pub left: RectifyMaps,
    /// dst→src maps for the right camera.
    pub right: RectifyMaps,
    /// Reprojection matrix: `[X, Y, Z, W]ᵀ = q · [x, y, d, 1]ᵀ` and the 3-D
    /// point is `(X/W, Y/W, Z/W)` in millimetres, left-camera space.
    ///
    /// With the shared rectified matrix `(fx, fy, cx, cy)` and baseline `B`:
    ///
    /// ```text
    /// q = [ 1     0     0     -cx        ]
    ///     [ 0   fx/fy   0     -cy·fx/fy  ]
    ///     [ 0     0     0      fx        ]
    ///     [ 0     0    1/B     0         ]
    /// ```
    ///
    /// (the `fx/fy` factor generalizes the usual OpenCV `Q` to the
    /// non-square pixels of the vertically binned 240/120-line modes).
    pub q: [[f64; 4]; 4],
}

impl StereoRectifier {
    /// Build both cameras' maps and the `q` matrix for a capture
    /// resolution.
    pub fn new(calib: &DeviceCalibration, width: u32, height: u32) -> Result<Self, GeomError> {
        let kl = calib.left.camera_matrix(width, height);
        let kr = calib.right.camera_matrix(width, height);
        // Shared rectified projection: mean of the two physical matrices.
        let fx = (kl[0][0] + kr[0][0]) / 2.0;
        let fy = (kl[1][1] + kr[1][1]) / 2.0;
        let cx = (kl[0][2] + kr[0][2]) / 2.0;
        let cy = (kl[1][2] + kr[1][2]) / 2.0;
        let k_rect = [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]];
        let baseline = f64::from(calib.baseline_mm);
        if !(baseline.is_finite() && baseline > 0.0) {
            return Err(GeomError::BadInput(format!(
                "baseline must be positive, got {baseline}"
            )));
        }
        if !(fx.is_finite() && fx > 0.0 && fy.is_finite() && fy > 0.0) {
            return Err(GeomError::BadInput(
                "focal lengths must be positive".to_owned(),
            ));
        }
        let left = build_maps_with_projection(&calib.left, &k_rect, width, height)?;
        let right = build_maps_with_projection(&calib.right, &k_rect, width, height)?;
        let a = fx / fy;
        let q = [
            [1.0, 0.0, 0.0, -cx],
            [0.0, a, 0.0, -cy * a],
            [0.0, 0.0, 0.0, fx],
            [0.0, 0.0, 1.0 / baseline, 0.0],
        ];
        Ok(StereoRectifier { left, right, q })
    }

    /// Rectify a deinterleaved stereo frame. The frame's own dimensions are
    /// used as the source size; the output size is the maps' size.
    pub fn rectify(&self, frame: &StereoFrame) -> RectifiedPair {
        RectifiedPair {
            width: self.left.width,
            height: self.left.height,
            left: remap_bilinear(&frame.left, frame.width, frame.height, &self.left),
            right: remap_bilinear(&frame.right, frame.width, frame.height, &self.right),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use freeleap_proto::testgen;

    fn zero_distortion_cam(cayley: [f32; 3]) -> CameraCalib {
        CameraCalib {
            radial_undistort: [0.0; 6],
            tangential: (0.0, 0.0),
            cayley,
            ..testgen::sample_calibration().left
        }
    }

    /// Test 1: distortion = 0 and R = I must give the identity map, and
    /// remapping through it must reproduce the image.
    #[test]
    fn identity_map_and_remap() {
        let cam = zero_distortion_cam([0.0; 3]);
        let (w, h) = (64u32, 48u32);
        let maps = build_rectify_maps(&cam, w, h).unwrap();
        assert_eq!((maps.width, maps.height), (w, h));
        assert_eq!(maps.map_x.len(), (w * h) as usize);
        for v in 0..h as usize {
            for u in 0..w as usize {
                let i = v * w as usize + u;
                assert!(
                    (f64::from(maps.map_x[i]) - u as f64).abs() < 1e-3,
                    "map_x at ({u},{v}) = {}",
                    maps.map_x[i]
                );
                assert!(
                    (f64::from(maps.map_y[i]) - v as f64).abs() < 1e-3,
                    "map_y at ({u},{v}) = {}",
                    maps.map_y[i]
                );
            }
        }
        // Remap a textured image: allow ±1 for rounding at the ~1e-6
        // residual of the fitted forward distortion of the zero model.
        let src: Vec<u8> = (0..w * h).map(|i| (i * 7 % 251) as u8).collect();
        let out = remap_bilinear(&src, w, h, &maps);
        for (i, (&a, &b)) in src.iter().zip(&out).enumerate() {
            assert!(
                (i32::from(a) - i32::from(b)).abs() <= 1,
                "pixel {i}: {a} vs {b}"
            );
        }
    }

    /// Test 2: nonzero Cayley rotation, zero distortion — expected source
    /// coordinates computed by an independent reference implementation
    /// (its own Cayley formula with the **positive** parameters, which per
    /// PROTOCOL.md §5.3 equals R⁻¹). Catches a wrong rotation direction.
    #[test]
    fn asymmetric_known_value_map() {
        let cayley = [0.02f32, -0.015, 0.01];
        let cam = zero_distortion_cam(cayley);
        let (w, h) = (640u32, 480u32);
        let maps = build_rectify_maps(&cam, w, h).unwrap();

        // Independent reference: Cayley(+p) applied to the K⁻¹ ray,
        // projected back through K (no distortion).
        let expected = |u: f64, v: f64| -> (f64, f64) {
            let (px, py, pz) = (
                f64::from(cayley[0]),
                f64::from(cayley[1]),
                f64::from(cayley[2]),
            );
            let d = 1.0 + px * px + py * py + pz * pz;
            let m = [
                [
                    1.0 + px * px - py * py - pz * pz,
                    2.0 * px * py - 2.0 * pz,
                    2.0 * pz * px + 2.0 * py,
                ],
                [
                    2.0 * px * py + 2.0 * pz,
                    1.0 - px * px + py * py - pz * pz,
                    2.0 * py * pz - 2.0 * px,
                ],
                [
                    2.0 * pz * px - 2.0 * py,
                    2.0 * py * pz + 2.0 * px,
                    1.0 - px * px - py * py + pz * pz,
                ],
            ];
            let k = cam.camera_matrix(w, h);
            let x = (u - k[0][2]) / k[0][0];
            let y = (v - k[1][2]) / k[1][1];
            let rx = (m[0][0] * x + m[0][1] * y + m[0][2]) / d;
            let ry = (m[1][0] * x + m[1][1] * y + m[1][2]) / d;
            let rz = (m[2][0] * x + m[2][1] * y + m[2][2]) / d;
            (
                k[0][0] * rx / rz + k[0][2],
                k[1][1] * ry / rz + k[1][2],
            )
        };

        for (u, v) in [
            (0u32, 0u32),
            (639, 0),
            (0, 479),
            (639, 479),
            (320, 240),
            (100, 400),
            (500, 50),
        ] {
            let i = v as usize * w as usize + u as usize;
            let (ex, ey) = expected(f64::from(u), f64::from(v));
            assert!(
                (f64::from(maps.map_x[i]) - ex).abs() < 5e-3,
                "x at ({u},{v}): map {} vs expected {ex}",
                maps.map_x[i]
            );
            assert!(
                (f64::from(maps.map_y[i]) - ey).abs() < 5e-3,
                "y at ({u},{v}): map {} vs expected {ey}",
                maps.map_y[i]
            );
        }
    }

    #[test]
    fn bad_dimensions_rejected() {
        let cam = zero_distortion_cam([0.0; 3]);
        assert!(matches!(
            build_rectify_maps(&cam, 0, 480),
            Err(GeomError::BadInput(_))
        ));
        assert!(matches!(
            build_rectify_maps(&cam, 640, 0),
            Err(GeomError::BadInput(_))
        ));
    }

    #[test]
    fn remap_bilinear_interpolates_and_zeroes_out_of_bounds() {
        // 2x2 source; map one output pixel to the exact center, one out of
        // bounds, one to a corner.
        let src = vec![10u8, 30, 50, 70];
        let maps = RectifyMaps {
            width: 3,
            height: 1,
            map_x: vec![0.5, -1.0, 1.0],
            map_y: vec![0.5, -1.0, 1.0],
        };
        let out = remap_bilinear(&src, 2, 2, &maps);
        assert_eq!(out, vec![40, 0, 70]); // (10+30+50+70)/4 = 40
    }

    #[test]
    fn remap_bilinear_handles_short_source() {
        let maps = RectifyMaps {
            width: 2,
            height: 1,
            map_x: vec![0.0, 1.0],
            map_y: vec![0.0, 0.0],
        };
        // Claimed 4x4 but only 3 bytes: must not panic, output all zero.
        let out = remap_bilinear(&[1, 2, 3], 4, 4, &maps);
        assert_eq!(out, vec![0, 0]);
    }

    #[test]
    fn distort_point_identity_and_known_value() {
        let zero = [0.0f64; 8];
        let (x, y) = distort_point(0.25, -0.5, &zero);
        assert_eq!((x, y), (0.25, -0.5));

        // Pure k1: r² = 0.25, kr = 1 + 0.1·0.25 = 1.025.
        let d = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let (x, y) = distort_point(0.3, 0.4, &d);
        assert!((x - 0.3 * 1.025).abs() < 1e-12);
        assert!((y - 0.4 * 1.025).abs() < 1e-12);

        // Tangential-only, hand-computed: x=0.2, y=0.1, r²=0.05,
        // p1=0.01, p2=-0.02.
        let d = [0.0, 0.0, 0.01, -0.02, 0.0, 0.0, 0.0, 0.0];
        let (x, y) = distort_point(0.2, 0.1, &d);
        let ex = 0.2 + 2.0 * 0.01 * 0.2 * 0.1 + (-0.02) * (0.05 + 2.0 * 0.04);
        let ey = 0.1 + 0.01 * (0.05 + 2.0 * 0.01) + 2.0 * (-0.02) * 0.2 * 0.1;
        assert!((x - ex).abs() < 1e-12);
        assert!((y - ey).abs() < 1e-12);
    }

    #[test]
    fn stereo_rectifier_q_matrix() {
        let calib = testgen::sample_calibration();
        let r = StereoRectifier::new(&calib, 640, 480).unwrap();
        let fx = (290.5 + 291.25) / 2.0;
        let cx = (320.0 + 5.5 + 320.0 - 4.75) / 2.0;
        let cy = (240.0 - 3.25 + 240.0 + 2.5) / 2.0;
        assert!((r.q[2][3] - fx).abs() < 1e-9);
        assert!((r.q[0][3] + cx).abs() < 1e-9);
        assert!((r.q[1][1] - 1.0).abs() < 1e-9); // aspect 1 at 480 lines
        assert!((r.q[1][3] + cy).abs() < 1e-9);
        assert!((r.q[3][2] - 1.0 / 40.0).abs() < 1e-12);
        assert_eq!(r.q[3][3], 0.0);
        // Depth of a hand-made disparity: Z = fx·B/d.
        let d = 29.0875;
        let w = d * r.q[3][2];
        let z = r.q[2][3] / w;
        assert!((z - fx * 40.0 / d).abs() < 1e-9);
    }

    #[test]
    fn stereo_rectifier_rejects_bad_baseline() {
        let mut calib = testgen::sample_calibration();
        calib.baseline_mm = 0.0;
        assert!(matches!(
            StereoRectifier::new(&calib, 640, 480),
            Err(GeomError::BadInput(_))
        ));
        calib.baseline_mm = -40.0;
        assert!(matches!(
            StereoRectifier::new(&calib, 640, 480),
            Err(GeomError::BadInput(_))
        ));
    }
}
