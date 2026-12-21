/// Colour filter order of a raw sensor frame (the colour of the first pixel, then the row below).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bayer {
    Rggb,
    Bggr,
    Grbg,
    Gbrg,
}

/// How a frame's pixels are stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PixelFormat {
    /// Raw sensor data, 10 bits per pixel packed in 16-bit little-endian words (the low bits used).
    Raw10(Bayer),
    /// Raw sensor data as the MIPI CSI-2 receiver writes it: 10 bits per pixel, four pixels in five bytes (the top eight bits of each pixel, then one byte holding the four pairs of low bits,
    /// pixel 0 in bits 1:0). The width must be a multiple of four.
    Raw10Packed(Bayer),
    /// 8 bits per pixel, luminance only.
    Gray8,
    /// 4 bytes per pixel: blue, green, red, alpha.
    Bgra8,
}

impl PixelFormat {
    /// Bytes in one row of `width` pixels (no padding).
    pub const fn row_bytes(&self, width: u32) -> usize {
        match self {
            PixelFormat::Raw10(_) => width as usize * 2,
            PixelFormat::Raw10Packed(_) => width as usize / 4 * 5,
            PixelFormat::Gray8 => width as usize,
            PixelFormat::Bgra8 => width as usize * 4,
        }
    }
}

/// A size and rate a sensor can run at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mode {
    pub width: u32,
    pub height: u32,
    pub format: PixelFormat,
    /// Frames per second.
    pub fps: u32,
    /// CSI-2 data lanes the mode uses.
    pub lanes: u8,
    /// Bit rate of each lane, in Mbit/s.
    pub lane_mbps: u32,
}

impl Mode {
    pub const fn frame_bytes(&self) -> usize {
        self.format.row_bytes(self.width) * self.height as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sizes() {
        let m = Mode { width: 640, height: 480, format: PixelFormat::Raw10(Bayer::Rggb), fps: 30, lanes: 2, lane_mbps: 800 };
        assert_eq!(m.frame_bytes(), 640 * 2 * 480);
        assert_eq!(PixelFormat::Bgra8.row_bytes(10), 40);
    }
}
