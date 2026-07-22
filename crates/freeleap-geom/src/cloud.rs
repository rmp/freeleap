//! Disparity → 3-D points, PLY export, and grayscale visualization.

use std::io::{self, Write as _};
use std::path::Path;

use crate::rectify::StereoRectifier;
use crate::stereo::DisparityMap;

/// Reproject a disparity map to 3-D points (millimetres, left rectified
/// camera space) through the rectifier's `q` matrix.
///
/// Each valid pixel yields `(X/W, Y/W, Z/W)` from
/// `[X, Y, Z, W]ᵀ = q · [x, y, d, 1]ᵀ`. Pixels with `NaN` disparity, a
/// degenerate `W`, or a non-positive / non-finite depth are skipped.
pub fn disparity_to_points(d: &DisparityMap, rectifier: &StereoRectifier) -> Vec<[f32; 3]> {
    let q = &rectifier.q;
    let w = d.width as usize;
    let mut points = Vec::new();
    for (i, &disp) in d.data.iter().enumerate() {
        if !disp.is_finite() {
            continue;
        }
        let v = [
            (i % w) as f64,
            (i / w) as f64,
            f64::from(disp),
            1.0,
        ];
        let mut o = [0.0f64; 4];
        for (or, qr) in o.iter_mut().zip(q) {
            *or = qr[0] * v[0] + qr[1] * v[1] + qr[2] * v[2] + qr[3];
        }
        if !(o[3].is_finite() && o[3].abs() > 1e-12) {
            continue;
        }
        let (x, y, z) = (o[0] / o[3], o[1] / o[3], o[2] / o[3]);
        if !(x.is_finite() && y.is_finite() && z.is_finite() && z > 0.0) {
            continue;
        }
        points.push([x as f32, y as f32, z as f32]);
    }
    points
}

/// Write points as an ASCII PLY file (`property float x/y/z`).
pub fn write_ply(points: &[[f32; 3]], path: &Path) -> io::Result<()> {
    let f = std::fs::File::create(path)?;
    let mut w = io::BufWriter::new(f);
    writeln!(w, "ply")?;
    writeln!(w, "format ascii 1.0")?;
    writeln!(w, "element vertex {}", points.len())?;
    writeln!(w, "property float x")?;
    writeln!(w, "property float y")?;
    writeln!(w, "property float z")?;
    writeln!(w, "end_header")?;
    for p in points {
        writeln!(w, "{} {} {}", p[0], p[1], p[2])?;
    }
    w.flush()
}

/// Normalize a disparity map to an 8-bit grayscale visualization.
///
/// Invalid (`NaN`) pixels map to 0; valid pixels are scaled linearly from
/// the valid min..max range into 1..=255 (a constant valid value maps to
/// 255), so invalid pixels are always distinguishable.
pub fn disparity_to_gray(d: &DisparityMap) -> Vec<u8> {
    let mut lo = f32::INFINITY;
    let mut hi = f32::NEG_INFINITY;
    for &v in &d.data {
        if v.is_finite() {
            lo = lo.min(v);
            hi = hi.max(v);
        }
    }
    if !lo.is_finite() {
        return vec![0; d.data.len()];
    }
    let span = f64::from(hi) - f64::from(lo);
    d.data
        .iter()
        .map(|&v| {
            if !v.is_finite() {
                0
            } else if span <= 0.0 {
                255
            } else {
                let t = (f64::from(v) - f64::from(lo)) / span;
                1 + (t * 254.0).round() as u8
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rectify::RectifyMaps;

    fn dummy_rectifier(q: [[f64; 4]; 4]) -> StereoRectifier {
        let maps = RectifyMaps {
            width: 0,
            height: 0,
            map_x: vec![],
            map_y: vec![],
        };
        StereoRectifier {
            left: maps.clone(),
            right: maps,
            q,
        }
    }

    /// Test 4 (SPEC): reprojection of hand-made disparities through a
    /// hand-made Q.
    #[test]
    fn q_reprojection_hand_values() {
        // fx = fy = 300, cx = 320, cy = 240, baseline 40 mm.
        let q = [
            [1.0, 0.0, 0.0, -320.0],
            [0.0, 1.0, 0.0, -240.0],
            [0.0, 0.0, 0.0, 300.0],
            [0.0, 0.0, 1.0 / 40.0, 0.0],
        ];
        let r = dummy_rectifier(q);
        let d = DisparityMap {
            width: 2,
            height: 2,
            data: vec![30.0, f32::NAN, 15.0, 30.0],
        };
        let pts = disparity_to_points(&d, &r);
        assert_eq!(pts.len(), 3);
        // Pixel (0,0), d = 30: W = 0.75 → Z = 400, X = -320/0.75,
        // Y = -240/0.75.
        assert!((f64::from(pts[0][2]) - 400.0).abs() < 1e-3);
        assert!((f64::from(pts[0][0]) + 320.0 / 0.75).abs() < 1e-3);
        assert!((f64::from(pts[0][1]) + 240.0 / 0.75).abs() < 1e-3);
        // Pixel (0,1), d = 15: Z = 300·40/15 = 800.
        assert!((f64::from(pts[1][2]) - 800.0).abs() < 1e-3);
        // Pixel (1,1), d = 30: Z = 400 again; X = (1-320)·40/30.
        assert!((f64::from(pts[2][2]) - 400.0).abs() < 1e-3);
        assert!((f64::from(pts[2][0]) - (1.0 - 320.0) * 40.0 / 30.0).abs() < 1e-3);
    }

    #[test]
    fn zero_and_negative_disparity_skipped() {
        let q = [
            [1.0, 0.0, 0.0, -320.0],
            [0.0, 1.0, 0.0, -240.0],
            [0.0, 0.0, 0.0, 300.0],
            [0.0, 0.0, 1.0 / 40.0, 0.0],
        ];
        let r = dummy_rectifier(q);
        let d = DisparityMap {
            width: 3,
            height: 1,
            data: vec![0.0, -5.0, 20.0],
        };
        let pts = disparity_to_points(&d, &r);
        // d = 0 → W = 0 (degenerate), d < 0 → Z < 0: both skipped.
        assert_eq!(pts.len(), 1);
    }

    #[test]
    fn write_ply_golden() {
        let dir = std::env::temp_dir().join("freeleap-geom-tests");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("golden.ply");
        let pts = [[1.0f32, -2.5, 300.0], [0.5, 0.25, 123.125]];
        write_ply(&pts, &path).unwrap();
        let got = std::fs::read_to_string(&path).unwrap();
        let want = "ply\n\
                    format ascii 1.0\n\
                    element vertex 2\n\
                    property float x\n\
                    property float y\n\
                    property float z\n\
                    end_header\n\
                    1 -2.5 300\n\
                    0.5 0.25 123.125\n";
        assert_eq!(got, want);
    }

    #[test]
    fn write_ply_empty() {
        let dir = std::env::temp_dir().join("freeleap-geom-tests");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("empty.ply");
        write_ply(&[], &path).unwrap();
        let got = std::fs::read_to_string(&path).unwrap();
        assert!(got.contains("element vertex 0\n"));
        assert!(got.ends_with("end_header\n"));
    }

    #[test]
    fn gray_normalization() {
        let d = DisparityMap {
            width: 4,
            height: 1,
            data: vec![f32::NAN, 1.0, 3.0, 2.0],
        };
        assert_eq!(disparity_to_gray(&d), vec![0, 1, 255, 128]);

        // All invalid → all zero.
        let d = DisparityMap {
            width: 2,
            height: 1,
            data: vec![f32::NAN, f32::NAN],
        };
        assert_eq!(disparity_to_gray(&d), vec![0, 0]);

        // Constant valid value → 255.
        let d = DisparityMap {
            width: 3,
            height: 1,
            data: vec![5.0, f32::NAN, 5.0],
        };
        assert_eq!(disparity_to_gray(&d), vec![255, 0, 255]);
    }
}
