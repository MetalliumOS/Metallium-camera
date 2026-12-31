//! The camera stack: formats, frames, and the two interfaces a device supplies (a [`Sensor`] and a [`Capture`] path). Device independent, `no_std`, no dependencies.
//! Drivers depend on this crate; it never depends on a driver.
#![cfg_attr(not(test), no_std)]

mod capture;
mod format;
mod isp;
mod sensor;

pub use capture::{Capture, CaptureError, Frame};
pub use isp::{auto_gains, band_plane_len, sharpen, smooth_chroma, denoise, develop, develop_band_turned, develop_columns_turned, develop_quads, Ccm, Gains, Params, Shading, Tone};
mod tuning;
pub use tuning::{Tuning, TUNING_MAGIC, TUNING_OFFSET, TUNING_WORDS};
pub use format::{Bayer, Mode, PixelFormat};
pub use sensor::{Controls, Sensor, SensorError, SensorId, TestPattern};
