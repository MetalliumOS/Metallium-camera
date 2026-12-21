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

/// A colour correction matrix (Q8, rows red, green, blue of the output, columns red, green, blue of the white-balanced sensor value). Rows sum to 256 so grey stays grey.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ccm(pub [i32; 9]);

impl Ccm {
    pub const IDENTITY: Ccm = Ccm([256, 0, 0, 0, 256, 0, 0, 0, 256]);
    /// The IMX519's matrix for about 4500 K light, from the Raspberry Pi project's tuning file for the sensor (`imx519.json`, BSD-2-Clause, libcamera): 1.363 -0.196 -0.168 / -0.253 1.522 -0.270 / -0.016 -0.532 1.547.
    pub const IMX519: Ccm = Ccm([349, -50, -43, -65, 390, -69, -4, -136, 396]);
}

/// The tone curve from linear 10-bit light to 8 bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tone {
    /// A plain square root (a cheap gamma).
    Sqrt,
    /// The Raspberry Pi tuning file's gamma curve for the IMX519 (`rpi.contrast`), a filmic curve with a steep toe.
    Imx519,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Params {
    pub bayer: Bayer,
    pub black: u16,
    pub gains: Gains,
    pub ccm: Ccm,
    pub tone: Tone,
}

/// The Raspberry Pi `rpi.contrast` gamma curve of the IMX519 as (input, output) pairs of 16 bits, made into a 1024-entry table of 8-bit values by straight-line interpolation.
const IMX519_CURVE: [(u32, u32); 33] = [
    (0, 0), (1024, 5040), (2048, 9338), (3072, 12356), (4096, 15312), (5120, 18051), (6144, 20790), (7168, 23193), (8192, 25744), (9216, 27942), (10240, 30035), (11264, 32005), (12288, 33975),
    (13312, 35815), (14336, 37600), (15360, 39168), (16384, 40642), (18432, 43379), (20480, 45749), (22528, 47753), (24576, 49621), (26624, 51253), (28672, 52698), (30720, 53796),
    (32768, 54876), (36864, 57012), (40960, 58656), (45056, 59954), (49152, 61183), (53248, 62355), (57344, 63419), (61440, 64476), (65535, 65535),
];

const fn imx519_table() -> [u8; 1024] {
    let mut t = [0u8; 1024];
    let mut v = 0;
    while v < 1024 {
        let x = (v as u32) * 64 + 32;
        let mut k = 1;
        while k < 32 && IMX519_CURVE[k].0 < x {
            k += 1;
        }
        let (x0, y0) = IMX519_CURVE[k - 1];
        let (x1, y1) = IMX519_CURVE[k];
        let y = y0 + (y1 - y0) * (x - x0) / (x1 - x0);
        t[v] = (y >> 8) as u8;
        v += 1;
    }
    t
}

static IMX519_TABLE: [u8; 1024] = imx519_table();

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

/// White-balanced, black-subtracted linear 10-bit values to the output's three 8-bit channels: gains, the colour matrix, the tone curve.
fn finish(r: u32, g: u32, b: u32, p: &Params) -> (u8, u8, u8) {
    let r = (r * p.gains.red / 256).min(1023) as i32;
    let g = (g * p.gains.green / 256).min(1023) as i32;
    let b = (b * p.gains.blue / 256).min(1023) as i32;
    let m = &p.ccm.0;
    let mix = |a: i32, c: i32, d: i32| ((a * r + c * g + d * b) >> 8).clamp(0, 1023) as u32;
    let (r, g, b) = (mix(m[0], m[1], m[2]), mix(m[3], m[4], m[5]), mix(m[6], m[7], m[8]));
    // colour noise: in the dark the three channels' noise is independent and the matrix's negative terms make it coloured; below about 5 % of full scale the colour fades to grey
    let l = (r + g + b) / 3;
    let k = (l * 256 / 48).min(256) as i32;
    let fade = |c: u32| (l as i32 + ((c as i32 - l as i32) * k >> 8)) as u32;
    let (r, g, b) = (fade(r), fade(g), fade(b));
    match p.tone {
        Tone::Sqrt => (to_8bit(r), to_8bit(g), to_8bit(b)),
        Tone::Imx519 => (IMX519_TABLE[r as usize], IMX519_TABLE[g as usize], IMX519_TABLE[b as usize]),
    }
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
            let (r, g, b) = finish(r, g, b, p);
            out[at] = b;
            out[at + 1] = g;
            out[at + 2] = r;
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
            let (r, g, b) = finish(mean(0), mean(1), mean(2), p);
            out[oy * ow + ox] = (r as u32) << 16 | (g as u32) << 8 | b as u32;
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
            let p = Params { bayer, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt };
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
        assert!(develop(&packed, 32, 32, &Params { bayer: Bayer::Rggb, black: 0, gains: g, ccm: Ccm::IDENTITY, tone: Tone::Sqrt }, &mut out));
        assert_eq!(&out[..4], [to_8bit(300), to_8bit(300), to_8bit(300), 255]);
    }

    #[test]
    fn black_level_and_size_checks() {
        let packed = flat(8, 8, Bayer::Rggb, 64, 64, 64);
        let mut out = [9u8; 8 * 8 * 4];
        assert!(develop(&packed, 8, 8, &Params { bayer: Bayer::Rggb, black: 64, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt }, &mut out));
        assert_eq!(&out[..4], [0, 0, 0, 255]);
        let mut small = [0u8; 8];
        assert!(!develop(&packed, 8, 8, &Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt }, &mut small));
        assert!(!develop(&packed, 6, 8, &Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt }, &mut out));
    }

    #[test]
    fn quads_make_a_small_picture() {
        let packed = flat(32, 16, Bayer::Rggb, 800, 400, 100);
        let mut out = [0u32; 8 * 4];
        let p = Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt };
        assert_eq!(develop_quads(&packed, 32, 16, &p, 2, &mut out), Some((8, 4)));
        let want = (to_8bit(800) as u32) << 16 | (to_8bit(400) as u32) << 8 | to_8bit(100) as u32;
        assert!(out.iter().all(|&px| px == want));
        assert_eq!(develop_quads(&packed, 32, 16, &p, 1, &mut out), None, "16 x 8 does not fit in 8 x 4");
        assert_eq!(develop_quads(&packed, 30, 16, &p, 2, &mut out), None);
    }

    #[test]
    fn imx519_matrix_keeps_grey_grey_and_the_curve_is_monotonic() {
        let m = Ccm::IMX519.0;
        for row in 0..3 {
            assert_eq!(m[3 * row] + m[3 * row + 1] + m[3 * row + 2], 256);
        }
        let p = Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY, ccm: Ccm::IMX519, tone: Tone::Imx519 };
        let (r, g, b) = finish(300, 300, 300, &p);
        assert!(r == g && g == b);
        assert_eq!(IMX519_TABLE[0], 0);
        assert_eq!(IMX519_TABLE[1023], 255);
        assert!(IMX519_TABLE.windows(2).all(|w| w[0] <= w[1]));
        assert!(IMX519_TABLE[64] > 40, "the toe is steep");
    }

    #[test]
    fn square_root_curve() {
        assert_eq!(to_8bit(0), 0);
        assert_eq!(to_8bit(1023), 255);
        assert!(to_8bit(256) > 120 && to_8bit(256) < 135);
        assert_eq!(isqrt(144), 12);
    }
}
