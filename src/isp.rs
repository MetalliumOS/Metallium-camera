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
}

/// The tone curve from linear 10-bit light to 8 bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tone {
    /// A plain square root (a cheap gamma).
    Sqrt,
    /// A module's own curve as a table (see `Tuning::tone_table`).
    Table(&'static [u8; 1024]),
}

/// Lens shading (vignetting) correction: a gain per colour channel that grows toward the edges of the sensor, as a polynomial in x and y (each from -1 at the sensor's edge to 1, Q12):
/// `1 + a x^2 + b x^4 + c y^2 + d y^4 + e x^2 y^2` for red, green and blue, where the frame shows the part of the sensor up to `half_w` and `half_h` (Q12 fractions of that edge) away from the centre.
/// The coefficients come from the module's tuning (see `Tuning::shading_for`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shading {
    pub coef: [[i32; 5]; 3],
    pub half_w: i32,
    pub half_h: i32,
}

impl Shading {
    pub const NONE: Shading = Shading { coef: [[0; 5]; 3], half_w: 0, half_h: 0 };

    /// The three channels' gains (Q12) at a position of the frame, `fx` and `fy` in -4096..=4096 (the frame's edges).
    pub(crate) fn gains(&self, fx: i32, fy: i32) -> [i32; 3] {
        if self.half_w == 0 {
            return [4096; 3];
        }
        let (x, y) = (fx * self.half_w >> 12, fy * self.half_h >> 12);
        let (x2, y2) = (x * x >> 12, y * y >> 12);
        let (x4, y4, xy) = (x2 * x2 >> 12, y2 * y2 >> 12, x2 * y2 >> 12);
        let mut out = [0i32; 3];
        for c in 0..3 {
            let k = &self.coef[c];
            out[c] = 4096 + ((k[0] as i64 * x2 as i64 + k[1] as i64 * x4 as i64 + k[2] as i64 * y2 as i64 + k[3] as i64 * y4 as i64 + k[4] as i64 * xy as i64) >> 12) as i32;
        }
        out
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Params {
    pub bayer: Bayer,
    pub black: u16,
    pub gains: Gains,
    pub ccm: Ccm,
    pub tone: Tone,
    pub shading: Shading,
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

/// White-balanced, black-subtracted linear 10-bit values to the output's three 8-bit channels: gains, the colour matrix, the tone curve.
fn finish(r: u32, g: u32, b: u32, shade: [i32; 3], p: &Params) -> (u8, u8, u8) {
    let (r, g, b) = ((r as i64 * shade[0] as i64 >> 12) as u32, (g as i64 * shade[1] as i64 >> 12) as u32, (b as i64 * shade[2] as i64 >> 12) as u32);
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
        Tone::Table(t) => (t[r as usize], t[g as usize], t[b as usize]),
    }
}

/// Edge-preserving spatial noise reduction of a `width` x `height` picture of `0x00RRGGBB` pixels, in place. Each pixel becomes the mean of the pixels of its 3x3 neighbourhood whose brightness is
/// within `threshold` (0 to 255; `scratch` is room for three rows of it) of its own, itself included, so a flat patch is smoothed and an edge stays an edge. `threshold` wants to be about the noise: bigger for a picture made with more gain.
pub fn denoise(pixels: &mut [u32], scratch: &mut [u32], width: usize, height: usize, threshold: u32) {
    if width < 3 || height < 3 || pixels.len() < width * height || scratch.len() < 3 * width {
        return;
    }
    let luma = |p: u32| ((p >> 16 & 0xFF) * 77 + (p >> 8 & 0xFF) * 151 + (p & 0xFF) * 28) >> 8;
    // three rows of the original pixels, in a ring: the row above, this row and the row below, so that smoothing in place does not feed on its own output
    let (a, rest) = scratch.split_at_mut(width);
    let (b, c) = rest.split_at_mut(width);
    let mut rows: [&mut [u32]; 3] = [a, b, &mut c[..width]];
    rows[0].copy_from_slice(&pixels[..width]);
    rows[1].copy_from_slice(&pixels[width..2 * width]);
    for y in 1..height - 1 {
        rows[2].copy_from_slice(&pixels[(y + 1) * width..(y + 2) * width]);
        for x in 1..width - 1 {
            let cpx = rows[1][x];
            let lc = luma(cpx) as i32;
            let (mut r, mut g, mut bl, mut n) = (0u32, 0u32, 0u32, 0u32);
            for row in rows.iter() {
                for q in &row[x - 1..x + 2] {
                    if (luma(*q) as i32 - lc).unsigned_abs() <= threshold {
                        r += q >> 16 & 0xFF;
                        g += q >> 8 & 0xFF;
                        bl += q & 0xFF;
                        n += 1;
                    }
                }
            }
            // (n is at least 1: the pixel itself)
            pixels[y * width + x] = (r / n) << 16 | (g / n) << 8 | bl / n;
        }
        // the ring turns: this row's original becomes the row above
        let [r0, r1, r2] = &mut rows;
        core::mem::swap(r0, r1);
        core::mem::swap(r1, r2);
    }
}

/// Gray-world white balance: gains that bring the average red and blue to the average green, from a sample of the frame (every third row and column, which visits all four positions of the filter).
/// Sharpen `pixels` (`0x00RRGGBB`, `width` x `height`) in place: an unsharp mask on the brightness. The detail is the pixel's brightness less the brightness of its 3x3 neighbourhood (weights 1 2 1 / 2 4 2 / 1 2 1,
/// a blur of about a pixel's radius); detail smaller than `core` (8-bit brightness) is left alone, so that noise is not made louder, and larger detail is cut by `core` (so there is no step at the
/// threshold); `amount` (Q8, 256 = 1.0) times what is left goes onto all three channels, which keeps the colour. The outermost ring of pixels is not changed. `scratch` holds three rows (3 * width).
pub fn sharpen(pixels: &mut [u32], scratch: &mut [u32], width: usize, height: usize, amount: u32, core: u32) {
    if width < 3 || height < 3 || pixels.len() < width * height || scratch.len() < 3 * width {
        return;
    }
    let luma = |p: u32| ((p >> 16 & 0xFF) * 77 + (p >> 8 & 0xFF) * 151 + (p & 0xFF) * 28) >> 8;
    let (a, rest) = scratch.split_at_mut(width);
    let (b, c) = rest.split_at_mut(width);
    let mut rows: [&mut [u32]; 3] = [a, b, &mut c[..width]];
    rows[0].copy_from_slice(&pixels[..width]);
    rows[1].copy_from_slice(&pixels[width..2 * width]);
    for y in 1..height - 1 {
        rows[2].copy_from_slice(&pixels[(y + 1) * width..(y + 2) * width]);
        for x in 1..width - 1 {
            let (u, m, d) = (&rows[0], &rows[1], &rows[2]);
            let blur = (luma(u[x - 1]) + 2 * luma(u[x]) + luma(u[x + 1]) + 2 * luma(m[x - 1]) + 4 * luma(m[x]) + 2 * luma(m[x + 1]) + luma(d[x - 1]) + 2 * luma(d[x]) + luma(d[x + 1])) / 16;
            let detail = luma(m[x]) as i32 - blur as i32;
            let mag = detail.unsigned_abs();
            if mag <= core {
                continue;
            }
            let cut = (mag - core) as i32 * if detail < 0 { -1 } else { 1 };
            let delta = cut * amount as i32 >> 8;
            let p = m[x];
            let ch = |shift: u32| (((p >> shift & 0xFF) as i32 + delta).clamp(0, 255)) as u32;
            pixels[y * width + x] = ch(16) << 16 | ch(8) << 8 | ch(0);
        }
        let [r0, r1, r2] = &mut rows;
        core::mem::swap(r0, r1);
        core::mem::swap(r1, r2);
    }
}

/// Smooth the colour (not the brightness) of `pixels` (`0x00RRGGBB`, `width` x `height`) in place: noise in a dim picture is mostly coloured speckle, which the eye dislikes far more than grain in the
/// brightness. Each pixel's two colour-difference values (red less brightness, blue less brightness) become the mean of those of the pixels within `radius` (a square window) whose brightness is within
/// `gate` of its own, so colour does not run across an edge; the brightness itself is kept exactly (green is recomputed to match). Rows within `radius` of the top and bottom are left as they are.
/// Only every `step`th pixel of the window is looked at (colour noise is smooth over a few pixels, so a wide window sampled sparsely costs a quarter at step 2). `planes` holds three planes of `width * height` values (brightness and the two differences), `3 * width * height` in all.
pub fn smooth_chroma(pixels: &mut [u32], planes: &mut [i16], width: usize, height: usize, radius: usize, step: usize, gate: i32) {
    let step = step.max(1);
    let n = width * height;
    if width < 2 * radius + 1 || height < 2 * radius + 1 || pixels.len() < n || planes.len() < 3 * n {
        return;
    }
    let (yp, rest) = planes.split_at_mut(n);
    let (rp, bp) = rest.split_at_mut(n);
    for (i, &p) in pixels[..n].iter().enumerate() {
        let (r, g, b) = ((p >> 16 & 0xFF) as i32, (p >> 8 & 0xFF) as i32, (p & 0xFF) as i32);
        let y = (r * 77 + g * 151 + b * 28) >> 8;
        yp[i] = y as i16;
        rp[i] = (r - y) as i16;
        bp[i] = (b - y) as i16;
    }
    for y in radius..height - radius {
        for x in 0..width {
            let (x0, x1) = (x.saturating_sub(radius), (x + radius).min(width - 1));
            let yc = yp[y * width + x] as i32;
            let (mut sr, mut sb, mut cnt) = (0i32, 0i32, 0i32);
            for yy in (y - radius..=y + radius).step_by(step) {
                let base = yy * width;
                for xx in (x0..=x1).step_by(step) {
                    if (yp[base + xx] as i32 - yc).abs() <= gate {
                        sr += rp[base + xx] as i32;
                        sb += bp[base + xx] as i32;
                        cnt += 1;
                    }
                }
            }
            // (cnt is at least 1: the pixel itself)
            let (dr, db) = (sr / cnt, sb / cnt);
            let r = (yc + dr).clamp(0, 255);
            let b = (yc + db).clamp(0, 255);
            // the brightness stays: g from y = (77 r + 151 g + 28 b) / 256
            let g = ((yc * 256 - 77 * r - 28 * b) / 151).clamp(0, 255);
            pixels[y * width + x] = (r as u32) << 16 | (g as u32) << 8 | b as u32;
        }
    }
}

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
    for y in 0..height {
        for x in 0..width {
            let (r, g, b) = developed_site(packed, width, height, p, x, y);
            let at = (y * width + x) * 4;
            out[at] = b;
            out[at + 1] = g;
            out[at + 2] = r;
            out[at + 3] = 255;
        }
    }
    true
}

/// The picture's columns `x0..x1`, developed as `develop` does and turned a quarter turn clockwise at once: for each column `x`, `height` pixels `0x00RRGGBB` go to `out[(x - x0) * height ..]`,
/// bottom of the column first (so the result is `height` pixels wide and `x1 - x0` rows high, the rows of the turned picture from row `x0`). For pictures too big to develop whole.
/// Returns false if the buffer is too small or the size unusable.
pub fn develop_columns_turned(packed: &[u8], width: usize, height: usize, p: &Params, x0: usize, x1: usize, out: &mut [u32]) -> bool {
    if width == 0 || height == 0 || width % 4 != 0 || packed.len() < width / 4 * 5 * height || x0 >= x1 || x1 > width || out.len() < (x1 - x0) * height {
        return false;
    }
    for x in x0..x1 {
        for y in 0..height {
            let (r, g, b) = developed_site(packed, width, height, p, x, y);
            out[(x - x0) * height + (height - 1 - y)] = (r as u32) << 16 | (g as u32) << 8 | b as u32;
        }
    }
    true
}

/// The scratch room [`develop_band_turned`] needs for a band of `columns` source columns of a frame `height` rows high: the unpacked columns with a one-pixel border each side (u16 values).
pub fn band_plane_len(columns: usize, height: usize) -> usize {
    (columns + 2) * (height + 2)
}

/// [`develop_columns_turned`] made quick, with the same output bit for bit: the band's pixels are unpacked once into `plane` (`band_plane_len(x1 - x0, height)` values, black level already taken
/// off), so the demosaic reads plain values instead of unpacking and mirroring nine neighbours for every pixel, and the lens shading's polynomial is split into the part that depends on the column,
/// the part that depends on the row (`rows`, `height` entries) and the one cross term, instead of being worked out whole for every pixel.
pub fn develop_band_turned(packed: &[u8], width: usize, height: usize, p: &Params, x0: usize, x1: usize, plane: &mut [u16], rows: &mut [[i32; 4]], out: &mut [u32]) -> bool {
    if width == 0 || height == 0 || width % 4 != 0 || packed.len() < width / 4 * 5 * height || x0 >= x1 || x1 > width || out.len() < (x1 - x0) * height {
        return false;
    }
    let bw = x1 - x0;
    let ph = height + 2;
    if plane.len() < (bw + 2) * ph || rows.len() < height {
        return false;
    }
    let stride = width / 4 * 5;
    // the columns x0 - 1 ..= x1 (mirrored at the frame's edges), each with a row of border above and below
    for c in 0..bw + 2 {
        let xr = reflect(x0 as isize + c as isize - 1, width);
        let (gx, k) = (xr / 4 * 5, xr % 4);
        let shift = 2 * k;
        for (i, slot) in plane[c * ph..(c + 1) * ph].iter_mut().enumerate() {
            let y = reflect(i as isize - 1, height);
            let g = y * stride + gx;
            let v = (packed[g + k] as u16) << 2 | (packed[g + 4] as u16 >> shift) & 3;
            *slot = v.saturating_sub(p.black);
        }
    }
    // the shading's row terms: for each channel `k2 y2 + k3 y4`, and y2 itself for the cross term
    let sh = &p.shading;
    for (y, row) in rows[..height].iter_mut().enumerate() {
        if sh.half_w == 0 {
            *row = [0; 4];
            continue;
        }
        let fy = ((2 * y + 1) * 4096 / height) as i32 - 4096;
        let yy = fy * sh.half_h >> 12;
        let y2 = yy * yy >> 12;
        let y4 = y2 * y2 >> 12;
        for c in 0..3 {
            row[c] = sh.coef[c][2] * y2 + sh.coef[c][3] * y4;
        }
        row[3] = y2;
    }
    for x in x0..x1 {
        let cx = x - x0 + 1;
        let (x2, x4) = if sh.half_w == 0 {
            (0, 0)
        } else {
            let fx = ((2 * x + 1) * 4096 / width) as i32 - 4096;
            let xx = fx * sh.half_w >> 12;
            let x2 = xx * xx >> 12;
            (x2, x2 * x2 >> 12)
        };
        let colterm = [sh.coef[0][0] * x2 + sh.coef[0][1] * x4, sh.coef[1][0] * x2 + sh.coef[1][1] * x4, sh.coef[2][0] * x2 + sh.coef[2][1] * x4];
        let here = [colour(p.bayer, x, 0), colour(p.bayer, x, 1)];
        let red_next = [colour(p.bayer, x + 1, 0) == 0, colour(p.bayer, x + 1, 1) == 0];
        let (left, mid, right) = (&plane[(cx - 1) * ph..cx * ph], &plane[cx * ph..(cx + 1) * ph], &plane[(cx + 1) * ph..(cx + 2) * ph]);
        let col_out = &mut out[(x - x0) * height..(x - x0 + 1) * height];
        for y in 0..height {
            let i = y + 1;
            let (me, up, dn) = (mid[i] as u32, mid[i - 1] as u32, mid[i + 1] as u32);
            let (l, r) = (left[i] as u32, right[i] as u32);
            let par = y & 1;
            let (rr, gg, bb) = match here[par] {
                0 => (me, (l + r + up + dn) / 4, (left[i - 1] as u32 + left[i + 1] as u32 + right[i - 1] as u32 + right[i + 1] as u32) / 4),
                2 => ((left[i - 1] as u32 + left[i + 1] as u32 + right[i - 1] as u32 + right[i + 1] as u32) / 4, (l + r + up + dn) / 4, me),
                _ => {
                    let (horiz, vert) = ((l + r) / 2, (up + dn) / 2);
                    if red_next[par] { (horiz, me, vert) } else { (vert, me, horiz) }
                }
            };
            let shade = if sh.half_w == 0 {
                [4096; 3]
            } else {
                let row = &rows[y];
                let xy = x2 * row[3] >> 12;
                [
                    4096 + ((colterm[0] + row[0] + sh.coef[0][4] * xy) >> 12),
                    4096 + ((colterm[1] + row[1] + sh.coef[1][4] * xy) >> 12),
                    4096 + ((colterm[2] + row[2] + sh.coef[2][4] * xy) >> 12),
                ]
            };
            let (r8, g8, b8) = finish(rr, gg, bb, shade, p);
            col_out[height - 1 - y] = (r8 as u32) << 16 | (g8 as u32) << 8 | b8 as u32;
        }
    }
    true
}

/// One site of the picture developed: the three channels (0..=255) of the pixel at `x`, `y` (the interpolation, shading, gains, colour matrix and tone curve of `develop`).
fn developed_site(packed: &[u8], width: usize, height: usize, p: &Params, x: usize, y: usize) -> (u8, u8, u8) {
    let stride = width / 4 * 5;
    let px = |x: isize, y: isize| pixel(packed, stride, width, height, x, y).saturating_sub(p.black) as u32;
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
    let shade = p.shading.gains(((2 * x + 1) * 4096 / width) as i32 - 4096, ((2 * y + 1) * 4096 / height) as i32 - 4096);
    finish(r, g, b, shade, p)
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
            let shade = p.shading.gains((((2 * ox + 1) * step * 2) * 4096 / width) as i32 - 4096, (((2 * oy + 1) * step * 2) * 4096 / height) as i32 - 4096);
            let (r, g, b) = finish(mean(0), mean(1), mean(2), shade, p);
            out[oy * ow + ox] = (r as u32) << 16 | (g as u32) << 8 | b as u32;
        }
    }
    Some((ow, oh))
}

#[cfg(test)]
mod tests {
    // (made-up numbers with everything on: a colour matrix, a tone table and lens shading)
    const SOME_CCM: Ccm = Ccm([350, -50, -44, -65, 390, -69, -4, -136, 396]);
    static SOME_TONE: [u8; 1024] = {
        let mut t = [0u8; 1024];
        let mut i = 0;
        while i < 1024 {
            t[i] = (i / 4) as u8;
            i += 1;
        }
        t
    };
    const SOME_SHADING: Shading = Shading { coef: [[5000, 500, 4000, -3000, 700]; 3], half_w: 2048, half_h: 1536 };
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
            let p = Params { bayer, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt, shading: Shading::NONE };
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
        assert!(develop(&packed, 32, 32, &Params { bayer: Bayer::Rggb, black: 0, gains: g, ccm: Ccm::IDENTITY, tone: Tone::Sqrt, shading: Shading::NONE }, &mut out));
        assert_eq!(&out[..4], [to_8bit(300), to_8bit(300), to_8bit(300), 255]);
    }

    #[test]
    fn black_level_and_size_checks() {
        let packed = flat(8, 8, Bayer::Rggb, 64, 64, 64);
        let mut out = [9u8; 8 * 8 * 4];
        assert!(develop(&packed, 8, 8, &Params { bayer: Bayer::Rggb, black: 64, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt, shading: Shading::NONE }, &mut out));
        assert_eq!(&out[..4], [0, 0, 0, 255]);
        let mut small = [0u8; 8];
        assert!(!develop(&packed, 8, 8, &Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt, shading: Shading::NONE }, &mut small));
        assert!(!develop(&packed, 6, 8, &Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt, shading: Shading::NONE }, &mut out));
    }

    #[test]
    fn quads_make_a_small_picture() {
        let packed = flat(32, 16, Bayer::Rggb, 800, 400, 100);
        let mut out = [0u32; 8 * 4];
        let p = Params { bayer: Bayer::Rggb, black: 0, gains: Gains::UNITY, ccm: Ccm::IDENTITY, tone: Tone::Sqrt, shading: Shading::NONE };
        assert_eq!(develop_quads(&packed, 32, 16, &p, 2, &mut out), Some((8, 4)));
        let want = (to_8bit(800) as u32) << 16 | (to_8bit(400) as u32) << 8 | to_8bit(100) as u32;
        assert!(out.iter().all(|&px| px == want));
        assert_eq!(develop_quads(&packed, 32, 16, &p, 1, &mut out), None, "16 x 8 does not fit in 8 x 4");
        assert_eq!(develop_quads(&packed, 30, 16, &p, 2, &mut out), None);
    }

    #[test]
    fn denoise_smooths_flat_and_keeps_edges() {
        let (w, h) = (16usize, 8usize);
        // left half dark with noise, right half bright with noise
        let mut px = std::vec![0u32; w * h];
        let mut seed = 12345u32;
        for y in 0..h {
            for x in 0..w {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                let n = (seed >> 28) as i32 - 8; // -8..7
                let base = if x < w / 2 { 40 } else { 200 };
                let v = (base + n) as u32;
                px[y * w + x] = v << 16 | v << 8 | v;
            }
        }
        let spread = |p: &[u32], x0: usize, x1: usize| {
            let v: std::vec::Vec<u32> = (2..h - 2).flat_map(|y| (x0..x1).map(move |x| (y, x))).map(|(y, x)| p[y * w + x] & 0xFF).collect();
            v.iter().max().unwrap() - v.iter().min().unwrap()
        };
        let before = spread(&px, 1, 6);
        let mut scratch = std::vec![0u32; 3 * w];
        denoise(&mut px, &mut scratch, w, h, 24);
        assert!(spread(&px, 1, 6) < before, "flat patch should get smoother");
        // the edge between 40 and 200 survives
        assert!(px[4 * w + 6] & 0xFF < 60 && px[4 * w + 9] & 0xFF > 180, "{} {}", px[4 * w + 6] & 0xFF, px[4 * w + 9] & 0xFF);
    }

    #[test]
    fn turned_columns_match_the_whole_picture() {
        let (w, h) = (16usize, 8usize);
        let mut packed = std::vec![0u8; w / 4 * 5 * h];
        let mut seed = 99u32;
        for b in packed.iter_mut() {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            *b = (seed >> 24) as u8;
        }
        let p = Params { bayer: Bayer::Rggb, black: 64, gains: Gains::UNITY, ccm: SOME_CCM, tone: Tone::Table(&SOME_TONE), shading: SOME_SHADING };
        let mut whole = std::vec![0u8; w * 4 * h];
        assert!(develop(&packed, w, h, &p, &mut whole));
        // the turned picture is h wide and w high; take it in two bands
        let mut turned = std::vec![0u32; w * h];
        let mut band = std::vec![0u32; 11 * h];
        for (x0, x1) in [(0, 5), (5, 16)] {
            assert!(develop_columns_turned(&packed, w, h, &p, x0, x1, &mut band));
            turned[x0 * h..x1 * h].copy_from_slice(&band[..(x1 - x0) * h]);
        }
        for y in 0..h {
            for x in 0..w {
                let at = (y * w + x) * 4;
                let want = (whole[at + 2] as u32) << 16 | (whole[at + 1] as u32) << 8 | whole[at] as u32;
                assert_eq!(turned[x * h + (h - 1 - y)], want, "x {x} y {y}");
            }
        }
    }

    #[test]
    fn square_root_curve() {
        assert_eq!(to_8bit(0), 0);
        assert_eq!(to_8bit(1023), 255);
        assert!(to_8bit(256) > 120 && to_8bit(256) < 135);
        assert_eq!(isqrt(144), 12);
    }

    /// The quick band developer gives exactly what the plain one does.
    #[test]
    fn band_developer_matches_the_plain_one() {
        let (w, h) = (36usize, 22usize);
        let mut seed = 12345u32;
        let values: std::vec::Vec<u16> = (0..w * h)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 22) as u16
            })
            .collect();
        let packed = pack(&values, w);
        for bayer in [Bayer::Rggb, Bayer::Bggr, Bayer::Grbg, Bayer::Gbrg] {
            for shading in [Shading::NONE, SOME_SHADING] {
                let p = Params { bayer, black: 64, gains: Gains { red: 400, green: 256, blue: 500 }, ccm: SOME_CCM, tone: Tone::Table(&SOME_TONE), shading };
                for (x0, x1) in [(0usize, 5usize), (3, 9), (30, 36), (0, 36), (17, 18)] {
                    let mut a = std::vec![0u32; (x1 - x0) * h];
                    let mut b = std::vec![0u32; (x1 - x0) * h];
                    assert!(develop_columns_turned(&packed, w, h, &p, x0, x1, &mut a));
                    let mut plane = std::vec![0u16; band_plane_len(x1 - x0, h)];
                    let mut rows = std::vec![[0i32; 4]; h];
                    assert!(develop_band_turned(&packed, w, h, &p, x0, x1, &mut plane, &mut rows, &mut b));
                    assert_eq!(a, b, "{bayer:?} band {x0}..{x1}");
                }
            }
        }
    }

    #[test]
    fn sharpen_leaves_flat_and_noise_alone_and_steepens_edges() {
        let (w, h) = (16usize, 8usize);
        let mut scratch = vec![0u32; 3 * w];
        // flat: unchanged
        let mut flat = vec![0x00808080u32; w * h];
        sharpen(&mut flat, &mut scratch, w, h, 512, 2);
        assert!(flat.iter().all(|&p| p == 0x00808080));
        // faint texture below the core: unchanged
        let mut faint: Vec<u32> = (0..w * h).map(|i| if i % 2 == 0 { 0x00808080 } else { 0x00828282 }).collect();
        let before = faint.clone();
        sharpen(&mut faint, &mut scratch, w, h, 512, 8);
        assert_eq!(faint, before);
        // a soft edge: the dark side gets darker next to it and the bright side brighter
        let mut edge: Vec<u32> = (0..w * h).map(|i| { let v = match i % w { 0..=6 => 60u32, 7 => 90, 8 => 170, _ => 200 }; v << 16 | v << 8 | v }).collect();
        sharpen(&mut edge, &mut scratch, w, h, 256, 2);
        let at = |x: usize| edge[3 * w + x] & 0xFF;
        assert!(at(7) < 90 && at(8) > 170, "the edge is steeper: {} {}", at(7), at(8));
        assert_eq!(at(2), 60, "flat parts stay");
        // too small or short buffers: no panic, no change
        sharpen(&mut [0u32; 4], &mut [0u32; 6], 2, 2, 256, 1);
    }

    #[test]
    fn chroma_smoothing_calms_colour_noise_and_keeps_brightness_and_edges() {
        let (w, h) = (24usize, 20usize);
        let mut planes = vec![0i16; 3 * w * h];
        // grey of 100 with colour speckle of constant brightness (red up and blue down, and back)
        let mut img: Vec<u32> = (0..w * h).map(|i| if (i * 7 + i / w) % 2 == 0 { 120u32 << 16 | 100 << 8 | 78 } else { 80u32 << 16 | 100 << 8 | 122 }).collect();
        let luma = |p: u32| (((p >> 16 & 0xFF) * 77 + (p >> 8 & 0xFF) * 151 + (p & 0xFF) * 28) >> 8) as i32;
        let before: Vec<i32> = img.iter().map(|&p| luma(p)).collect();
        smooth_chroma(&mut img, &mut planes, w, h, 3, 1, 20);
        let spread = |v: &[u32]| { let r: Vec<i32> = v.iter().map(|p| (p >> 16 & 0xFF) as i32).collect(); r.iter().max().unwrap() - r.iter().min().unwrap() };
        assert!(spread(&img[5 * w..15 * w]) < 20, "speckle is calmer: {}", spread(&img[5 * w..15 * w]));
        for (i, &p) in img.iter().enumerate().skip(5 * w).take(10 * w) {
            assert!((luma(p) - before[i]).abs() <= 2, "brightness kept");
        }
        // a hard edge of brightness: the red side does not bleed into the blue side
        let mut edge: Vec<u32> = (0..w * h).map(|i| if i % w < 12 { 200u32 << 16 | 60 << 8 | 60 } else { 20u32 << 16 | 20 << 8 | 200 }).collect();
        let keep = edge.clone();
        smooth_chroma(&mut edge, &mut planes, w, h, 3, 1, 20);
        assert_eq!(edge[10 * w + 11] >> 16 & 0xFF, keep[10 * w + 11] >> 16 & 0xFF, "no colour across the edge");
        // too small: untouched, no panic
        smooth_chroma(&mut [1u32; 4], &mut [0i16; 12], 2, 2, 3, 1, 20);
    }
}
