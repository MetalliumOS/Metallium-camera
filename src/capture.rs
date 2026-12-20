use crate::Mode;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CaptureError {
    /// No receiver on this machine.
    Absent,
    /// The buffer is too small for a frame of the mode.
    Buffer,
    /// No frame arrived in time.
    Timeout,
    /// The receiver saw a CSI-2 error (CRC, ECC, overflow).
    Link,
}

/// A frame the receiver has written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Bytes written into the buffer.
    pub len: usize,
    /// The receiver's frame counter.
    pub sequence: u32,
    /// Time of the frame start, microseconds on the monotonic clock.
    pub time_us: u64,
}

/// The receiving side: CSI-2 PHY, decoder and the unit that writes frames to memory. A driver implements this for its SoC.
pub trait Capture {
    /// Configure the receiver for `mode`.
    fn configure(&mut self, mode: &Mode) -> Result<(), CaptureError>;
    /// Wait for one frame and write it to `buf` (at least `mode.frame_bytes()` long).
    fn grab(&mut self, buf: &mut [u8], timeout_us: u64) -> Result<Frame, CaptureError>;
    fn stop(&mut self);
}
