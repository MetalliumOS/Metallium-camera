use crate::Mode;

/// What a sensor reports about itself over its control bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SensorId {
    /// The chip's model id register (for example 0x0519).
    pub model: u16,
    pub revision: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorError {
    /// Nothing answered on the control bus.
    Absent,
    /// The control bus failed (NACK, timeout).
    Bus,
    /// The mode is not one the sensor has.
    NoSuchMode,
    /// A value outside what the sensor takes.
    Range,
    /// Not powered, or not streaming.
    State,
}

/// What the sensor can generate in place of the lens image (to test the path with no optics).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TestPattern {
    Off,
    ColourBars,
    Solid,
    Gradient,
}

/// Exposure and gain, in the sensor's own units.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Controls {
    /// Integration time in rows.
    pub exposure_rows: u32,
    /// Analogue gain in 1/256 steps (256 = 1.0x).
    pub gain: u32,
}

/// An image sensor behind a control bus. A driver implements this; it never touches the receiver side (see `Capture`).
pub trait Sensor {
    /// Power the sensor (rails, clock, reset) and read its id. Safe to call twice.
    fn power_on(&mut self) -> Result<SensorId, SensorError>;
    fn power_off(&mut self);
    fn modes(&self) -> &[Mode];
    /// Program a mode (not streaming yet).
    fn set_mode(&mut self, mode: usize) -> Result<(), SensorError>;
    fn set_controls(&mut self, c: Controls) -> Result<(), SensorError>;
    fn set_test_pattern(&mut self, p: TestPattern) -> Result<(), SensorError>;
    fn start(&mut self) -> Result<(), SensorError>;
    fn stop(&mut self) -> Result<(), SensorError>;
}
