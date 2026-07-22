//! # freeleap-geom
//!
//! V1 stereo geometry for the Leap Motion Controller: turn the factory
//! calibration ([`freeleap_proto::calib`]) plus a deinterleaved
//! [`freeleap_proto::frame::StereoFrame`] into rectified images, a disparity
//! map, and a metric point cloud — all in pure Rust, no OpenCV.
//!
//! Pipeline:
//!
//! 1. [`StereoRectifier::new`] builds per-camera undistort+rectify maps from
//!    the calibration (PROTOCOL.md §5.1–5.3: `K⁻¹` ray → rotate by the
//!    camera's Cayley rotation → forward-distort → project through a shared
//!    rectified `K`), plus the disparity-to-depth reprojection matrix `Q`.
//! 2. [`StereoRectifier::rectify`] remaps a frame's two images so
//!    corresponding points share a scanline.
//! 3. [`BlockMatcher::compute`] runs SAD block matching with a left/right
//!    consistency check and parabolic sub-pixel refinement to produce a
//!    [`DisparityMap`].
//! 4. [`disparity_to_points`] reprojects disparities to millimetre 3-D
//!    points; [`write_ply`] and [`disparity_to_gray`] export them.
//!
//! ```
//! use freeleap_proto::calib::DeviceCalibration;
//! use freeleap_geom::StereoRectifier;
//!
//! # fn demo(calib: &DeviceCalibration) -> Result<(), freeleap_geom::GeomError> {
//! let rectifier = StereoRectifier::new(calib, 640, 240)?;
//! assert_eq!(rectifier.left.width, 640);
//! # Ok(())
//! # }
//! ```
#![forbid(unsafe_code)]
#![deny(missing_docs)]

mod cloud;
mod error;
mod rectify;
mod stereo;

pub use error::GeomError;
pub use rectify::{
    build_rectify_maps, distort_point, remap_bilinear, RectifiedPair, RectifyMaps, StereoRectifier,
};
pub use stereo::{BlockMatcher, DisparityMap};

pub use cloud::{disparity_to_gray, disparity_to_points, write_ply};
