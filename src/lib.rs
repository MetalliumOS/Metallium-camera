//! The camera stack: formats, frames, and the two interfaces a device supplies (a [`Sensor`] and a [`Capture`] path). Device independent, `no_std`, no dependencies.
//! Drivers depend on this crate; it never depends on a driver.
#![no_std]

mod capture;
mod format;
mod sensor;

pub use capture::{Capture, CaptureError, Frame};
pub use format::{Bayer, Mode, PixelFormat};
pub use sensor::{Controls, Sensor, SensorError, SensorId, TestPattern};
