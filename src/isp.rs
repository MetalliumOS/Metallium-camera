//! Software image steps: a packed RAW10 frame from the receiver to a displayable BGRA image. Integer only, no allocation, no dependencies.
//!
//! The steps, in order: unpack the 10-bit pixels, subtract the black level, white balance gains, bilinear demosaic, a gamma curve (square root, close to sRGB's shape), 8 bits.
use crate::Bayer;

/// What the sensor and the scene need: per-channel gains (Q8: 256 is 1.0) and the sensor's black level (10-bit counts).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains {
    pub red: u32,
    pub green: u32,
    pub blue: u32,
}

impl Gains {
    pub const UNITY: Gains = Gains { red: 256, green: 256, blue: 256 };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Params {
    pub bayer: Bayer,
    pub black: u16,
    pub gains: Gains,
}

/// `v` mirrored back into `0..n` (one step over the edge reads the pixel one step inside, so the colour filter's parity holds at the borders).
fn reflect(v: isize, n: usize) -> usize {
    let n = n as isize;
    let v = if v < 0 { -v } else { v };
    (if v >= n { 2 * (n - 1) - v } else { v }).clamp(0, n - 1) as usize
}

/// The 10-bit pixel at (`x`, `y`) of a packed RAW10 frame (`stride` bytes a row), the edges mirrored.
fn pixel(packed: &[u8], stride: usize, width: usize, height: usize, x: isize, y: isize) -> u16 {
    let x = reflect(x, width);
    let y = reflect(y, height);
    let group = y * stride + x / 4 * 5;
    let (hi, lo) = (packed[group + x % 4] as u16, packed[group + 4] as u16);
    hi << 2 | (lo >> (2 * (x % 4))) & 3
}

/// Which colour the filter has at (`x`, `y`): 0 red, 1 green, 2 blue.
fn colour(bayer: Bayer, x: usize, y: usize) -> u8 {
    let (first_row, second_row) = match bayer {
        Bayer::Rggb => ([0, 1], [1, 2]),
        Bayer::Bggr => ([2, 1], [1, 0]),
        Bayer::Grbg => ([1, 0], [2, 1]),
        Bayer::Gbrg => ([1, 2], [0, 1]),
    };
    if y % 2 == 0 { first_row[x % 2] } else { second_row[x % 2] }
}

/// Integer square root.
fn isqrt(v: u32) -> u32 {
    let mut r = 0u32;
    let mut bit = 1u32 << 30;
    let mut n = v;
    while bit > n {
        bit >>= 2;
    }
    while bit != 0 {
        if n >= r + bit {
            n -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    r
}

/// A linear 10-bit value (after black level and gain) to 8 bits through the square-root curve.
fn to_8bit(v: u32) -> u8 {
    let v = v.min(1023);
    // sqrt(v / 1023) * 255 = sqrt(v * 255 * 255 / 1023)
    isqrt(v * 65025 / 1023).min(255) as u8
}

/// Gray-world white balance: gains that bring the average red and blue to the average green, from a sample of the frame (every third row and column, which visits all four positions of the filter).
pub fn auto_gains(packed: &[u8], width: usize, height: usize, bayer: Bayer, black: u16) -> Gains {
    let stride = width / 4 * 5;
    let mut sum = [0u64; 3];
    let mut n = [0u64; 3];
    let mut y = 0;
    while y < height {
        let mut x = 0;
        while x < width {
            let c = colour(bayer, x, y) as usize;
            let v = pixel(packed, stride, width, height, x as isize, y as isize).saturating_sub(black) as u64;
            sum[c] += v;
            n[c] += 1;
            x += 3;
        }
        y += 3;
    }
    let mean = |c: usize| if n[c] == 0 { 0 } else { sum[c] / n[c] };
    let (r, g, b) = (mean(0), mean(1), mean(2));
    let gain = |c: u64| if c == 0 { 256 } else { ((g * 256) / c).clamp(64, 1024) as u32 };
    Gains { red: gain(r), green: 256, blue: gain(b) }
}

/// Develop a packed RAW10 frame of `width` x `height` (`width` a multiple of four) into `out`, BGRA, `width * 4` bytes a row. Returns false if a buffer is too small or the size is unusable.
pub fn develop(packed: &[u8], width: usize, height: usize, p: &Params, out: &mut [u8]) -> bool {
    if width == 0 || height == 0 || width % 4 != 0 || packed.len() < width / 4 * 5 * height || out.len() < width * 4 * height {
        return false;
    }
    let stride = width / 4 * 5;
    let px = |x: isize, y: isize| pixel(packed, stride, width, height, x, y).saturating_sub(p.black) as u32;
    for y in 0..height {
        for x in 0..width {
            let (xi, yi) = (x as isize, y as isize);
            let here = colour(p.bayer, x, y);
            // the three channels at this site: the own colour as it is, the others from the neighbours
            let cross = (px(xi - 1, yi) + px(xi + 1, yi) + px(xi, yi - 1) + px(xi, yi + 1)) / 4;
            let diag = (px(xi - 1, yi - 1) + px(xi + 1, yi - 1) + px(xi - 1, yi + 1) + px(xi + 1, yi + 1)) / 4;
            let horiz = (px(xi - 1, yi) + px(xi + 1, yi)) / 2;
            let vert = (px(xi, yi - 1) + px(xi, yi + 1)) / 2;
            let me = px(xi, yi);
            let (r, g, b) = match here {
                0 => (me, cross, diag),
                2 => (diag, cross, me),
                _ => {
                    // a green site: red and blue are the horizontal and vertical neighbours, which way round depends on the row's colours
                    if colour(p.bayer, x + 1, y) == 0 { (horiz, me, vert) } else { (vert, me, horiz) }
                }
            };
            let at = (y * width + x) * 4;
            out[at] = to_8bit(b * p.gains.blue / 256);
            out[at + 1] = to_8bit(g * p.gains.green / 256);
            out[at + 2] = to_8bit(r * p.gains.red / 256);
            out[at + 3] = 255;
        }
    }
    true
}

/// A small picture for a viewfinder, straight from the Bayer quads: every `step`-th 2x2 quad of the frame (so `step` 1 is half size, 2 is a quarter) becomes one pixel, `0x00RRGGBB`,
/// from the quad's red, the mean of its greens and its blue, with black level, gains and the gamma curve. No interpolation, so it is cheap enough for every frame. Returns the picture's
/// width and height, or `None` if a buffer is too small or the size is unusable.
pub fn develop_quads(packed: &[u8], width: usize, height: usize, p: &Params, step: usize, out: &mut [u32]) -> Option<(usize, usize)> {
    if width == 0 || height == 0 || width % 4 != 0 || height % 2 != 0 || step == 0 || packed.len() < width / 4 * 5 * height {
        return None;
    }
    let (ow, oh) = (width / 2 / step, height / 2 / step);
    if ow == 0 || oh == 0 || out.len() < ow * oh {
        return None;
    }
    let stride = width / 4 * 5;
    for oy in 0..oh {
        for ox in 0..ow {
            let (x0, y0) = (ox * step * 2, oy * step * 2);
            let (mut sum, mut n) = ([0u32; 3], [0u32; 3]);
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let c = colour(p.bayer, x0 + dx, y0 + dy) as usize;
                sum[c] += pixel(packed, stride, width, height, (x0 + dx) as isize, (y0 + dy) as isize).saturating_sub(p.black) as u32;
                n[c] += 1;
            }
            let mean = |c: usize| if n[c] == 0 { 0 } else { sum[c] / n[c] };
            let r = to_8bit(mean(0) * p.gains.red / 256) as u32;
            let g = to_8bit(mean(1) * p.gains.green / 256) as u32;
            let b = to_8bit(mean(2) * p.gains.blue / 256) as u32;
            out[oy * ow + ox] = r << 16 | g << 8 | b;
        }
    }
    Some((ow, oh))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pack 10-bit values (`width` a multiple of four) the way the receiver writes them.
    fn pack(values: &[u16], width: usize) -> std::vec::Vec<u8> {
        let mut out = std::vec::Vec::new();
        for g in values.chunks(4) {
            let mut low = 0u8;
            for (i, v) in g.iter().enumerate() {
                out.push((v >> 2) as u8);
                low |= ((v & 3) as u8) << (2 * i);
            }
            out.push(low);
        }
        assert_eq!(out.len(), values.len() / 4 * 5);
        let _ = width;
        out
    }

    #[test]
    fn unpack_roundtrip() {
        let values: std::vec::Vec<u16> = (0..64u16).map(|i| i * 16 + (i % 4)).collect();
        let packed = pack(&values, 8);
        for (i, v) in values.iter().enumerate() {
            let (x, y) = (i % 8, i / 8);
            assert_eq!(pixel(&packed, 5 * 2, 8, 8, x as isize, y as isize), *v, "pixel {x},{y}");
        }
    }

    /// The test pattern the SDM845's CSID makes: four pixels' top bits, then 0xE4 (low bits 0, 1, 2, 3).
    #[test]
    fn receiver_test_pattern_low_bits() {
        let packed = [5u8, 5, 5, 5, 0xE4];
        let v: std::vec::Vec<u16> = (0..4).map(|x| pixel(&packed, 5, 4, 1, x, 0)).collect();
        assert_eq!(v, [20, 21, 22, 23]);
    }

    fn flat(width: usize, height: usize, bayer: Bayer, r: u16, g: u16, b: u16) -> std::vec::Vec<u8> {
        let mut values = std::vec::Vec::new();
        for y in 0..height {
            for x in 0..width {
                values.push([r, g, b][colour(bayer, x, y) as usize]);
            }
        }
        pack(&values, width)
    }

    #[test]
    fn flat_colour_comes_out_flat() {
        for bayer in [Bayer::Rggb, Bayer::Bggr, Bayer::Grbg, Bayer::Gbrg] {
            let packed = flat(16, 8, bayer, 800, 400, 100);
            let mut out = [0u8; 16 * 8 * 4];
            let p = Params { bayer, black: 0, gains: Gains::UNITY };
            assert!(develop(&packed, 16, 8, &p, &mut out));
            for px in out.chunks(4) {
                assert_eq!(px, [to_8bit(100), to_8bit(400), to_8bit(800), 255], "{bayer:?}");
            }
        }
    }

    #[test]
    fn gray_world_balances_a_colour_cast() {
        let packed = flat(32, 32, Bayer::Rggb, 600, 300, 150);
        let g = auto_gains(&packed, 32, 32, Bayer::Rggb, 0);
        assert_eq!(g.green, 256);
        assert_eq!(g.red, 128);
        assert_eq!(g.blue, 512);
        let mut out = [0u8; 32 * 32 * 4];
        assert!(develop(&packed, 32, 32, &Params { bayer: Bayer::Rggb, black: 0, gains: g }, &mut out));
        assert_eq!(&out[..4], [to_8bit(300), to_8bit(300), to_8bit(300), 255]);
    }

    #[test]
    fn black_level_and_size_checks() {
        let packed = flat(8, 8, Bayer::Rggb, 64, 64, 64);
        let mut out = [9u8; 8 * 8 * 4];
        assert!(develop(&packed, 8, 8, &Params { bayer: Bayer::Rggb, black: 64, gains: Gains::UNITY }, &mut out));
        assert_eq!(&out[..4], [0, 0, 0, 255]);
        let mut small = [0u8; 8];
        assert!(!develop(&packed, 8, 8, &Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY }, &mut small));
        assert!(!develop(&packed, 6, 8, &Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY }, &mut out));
    }

    #[test]
    fn quads_make_a_small_picture() {
        let packed = flat(32, 16, Bayer::Rggb, 800, 400, 100);
        let mut out = [0u32; 8 * 4];
        let p = Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY };
        assert_eq!(develop_quads(&packed, 32, 16, &p, 2, &mut out), Some((8, 4)));
        let want = (to_8bit(800) as u32) << 16 | (to_8bit(400) as u32) << 8 | to_8bit(100) as u32;
        assert!(out.iter().all(|&px| px == want));
        assert_eq!(develop_quads(&packed, 32, 16, &p, 1, &mut out), None, "16 x 8 does not fit in 8 x 4");
        assert_eq!(develop_quads(&packed, 30, 16, &p, 2, &mut out), None);
    }

    #[test]
    fn square_root_curve() {
        assert_eq!(to_8bit(0), 0);
        assert_eq!(to_8bit(1023), 255);
        assert!(to_8bit(256) > 120 && to_8bit(256) < 135);
        assert_eq!(isqrt(144), 12);
    }
}
