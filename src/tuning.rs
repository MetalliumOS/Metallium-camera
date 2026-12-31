//! A camera module's tuning: the numbers that belong to one sensor and lens. The image steps here are generic; the numbers are the board's, and its camera service hands them to the client
//! as a block of little-endian words at [`TUNING_OFFSET`] of the camera's frame pool. Without such a block the picture is developed with [`Tuning::NEUTRAL`].
use crate::{Bayer, Ccm, Gains, Shading};

/// Where the block is in the frame pool.
pub const TUNING_OFFSET: usize = 0x3F_0000;
/// The first word ("TUN1").
pub const TUNING_MAGIC: u32 = 0x314E_5554;
/// The block's length in words: magic, version, black, bayer, start red and blue gains, start, longest and longest viewfinder exposure (9); the line of real lights (5 pairs); the
/// colour temperature curve (5 pairs); colour matrices (4 of temperature and 9 values); the tone curve (33 pairs); shading temperatures (3), tables (3 x 3 x 5) and the frame's half size (2).
pub const TUNING_WORDS: usize = 9 + 10 + 10 + 40 + 66 + 3 + 45 + 2;

/// A sensor module's tuning. All gains are Q8 against green (256 is 1.0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tuning {
    pub black: u16,
    pub bayer: Bayer,
    /// The red and blue gains to begin with.
    pub start_red: u32,
    pub start_blue: u32,
    /// Exposures in sensor lines: to begin with, the longest of a photo, the longest of the viewfinder.
    pub start_exposure: u32,
    pub exposure_max: u32,
    pub preview_exposure_max: u32,
    /// (red, blue) gains of a grey surface under real lights, a line through five points; all zero: none.
    pub locus: [(i64, i64); 5],
    /// (256 * red gain / blue gain, kelvin), rising; all zero: none.
    pub cct_curve: [(u32, u32); 5],
    /// Colour matrices by temperature, rising; a zero temperature: none.
    pub ccm: [(u32, [i32; 9]); 4],
    /// The tone curve as (input, output) pairs of 16 bits, rising; all zero: a square root.
    pub tone: [(u32, u32); 33],
    /// The temperatures of the three shading tables, rising.
    pub shading_cct: [u32; 3],
    pub shading: [[[i32; 5]; 3]; 3],
    /// How far the frame reaches toward the sensor's edges (Q12); zero: no shading correction.
    pub half_w: i32,
    pub half_h: i32,
}

/// The colour temperature assumed when nothing says otherwise.
const DAYLIGHT: u32 = 4500;

impl Tuning {
    /// No knowledge of the sensor: plain gains, no colour matrix, a square-root curve, no shading.
    pub const NEUTRAL: Tuning = Tuning {
        black: 64,
        bayer: Bayer::Rggb,
        start_red: 256,
        start_blue: 256,
        start_exposure: 400,
        exposure_max: 4000,
        preview_exposure_max: 1700,
        locus: [(0, 0); 5],
        cct_curve: [(0, 0); 5],
        ccm: [(0, [0; 9]); 4],
        tone: [(0, 0); 33],
        shading_cct: [0; 3],
        shading: [[[0; 5]; 3]; 3],
        half_w: 0,
        half_h: 0,
    };

    /// Read a block written by a camera service; None if there is none (or it is of another version).
    pub fn from_bytes(bytes: &[u8]) -> Option<Tuning> {
        if bytes.len() < TUNING_WORDS * 4 {
            return None;
        }
        let mut words = bytes.chunks_exact(4).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
        let mut next = move || words.next().unwrap_or(0);
        if next() != TUNING_MAGIC || next() != 1 {
            return None;
        }
        let mut t = Tuning::NEUTRAL;
        t.black = next().min(1022) as u16;
        t.bayer = match next() {
            1 => Bayer::Bggr,
            2 => Bayer::Grbg,
            3 => Bayer::Gbrg,
            _ => Bayer::Rggb,
        };
        t.start_red = next().clamp(64, 4096);
        t.start_blue = next().clamp(64, 4096);
        t.start_exposure = next().clamp(1, 0xFFFF);
        t.exposure_max = next().clamp(1, 0xFFFF);
        t.preview_exposure_max = next().clamp(1, 0xFFFF);
        for p in t.locus.iter_mut() {
            *p = (next().min(0xFFFF) as i64, next().min(0xFFFF) as i64);
        }
        for p in t.cct_curve.iter_mut() {
            *p = (next().min(0xFFFF), next().min(0xFFFF));
        }
        for node in t.ccm.iter_mut() {
            node.0 = next().min(0xFFFF);
            for v in node.1.iter_mut() {
                *v = (next() as i32).clamp(-4096, 4096);
            }
        }
        for p in t.tone.iter_mut() {
            *p = (next().min(0xFFFF), next().min(0xFFFF));
        }
        for v in t.shading_cct.iter_mut() {
            *v = next().min(0xFFFF);
        }
        for v in t.shading.iter_mut().flatten().flatten() {
            *v = (next() as i32).clamp(-65536, 65536);
        }
        t.half_w = (next() as i32).clamp(0, 4096);
        t.half_h = (next() as i32).clamp(0, 4096);
        Some(t)
    }

    /// The point on the line of real lights nearest to the red and blue gains a measurement asked for. A grey-world white balance in a dark or one-coloured scene asks for gains no light
    /// can need; keeping them on the line keeps the cast natural. Without a line, the gains as they are.
    pub fn on_locus(&self, red: u32, blue: u32) -> (u32, u32) {
        if self.locus.iter().all(|&p| p == (0, 0)) {
            return (red, blue);
        }
        let (px, py) = (red as i64, blue as i64);
        let mut best = (i64::MAX, self.locus[0]);
        for w in self.locus.windows(2) {
            let ((ax, ay), (bx, by)) = (w[0], w[1]);
            let (dx, dy) = (bx - ax, by - ay);
            let len2 = (dx * dx + dy * dy).max(1);
            let t = (((px - ax) * dx + (py - ay) * dy) * 1024 / len2).clamp(0, 1024);
            let (qx, qy) = (ax + dx * t / 1024, ay + dy * t / 1024);
            let d = (px - qx) * (px - qx) + (py - qy) * (py - qy);
            if d < best.0 {
                best = (d, (qx, qy));
            }
        }
        (best.1 .0 as u32, best.1 .1 as u32)
    }

    /// The colour temperature the white balance `gains` say the light has.
    pub fn cct_of(&self, gains: Gains) -> u32 {
        let curve = &self.cct_curve;
        if curve[0].1 == 0 {
            return DAYLIGHT;
        }
        let q = gains.red * 256 / gains.blue.max(1);
        if q <= curve[0].0 {
            return curve[0].1;
        }
        for w in curve.windows(2) {
            let ((q0, c0), (q1, c1)) = (w[0], w[1]);
            if q <= q1 && q1 > q0 {
                return (c0 as i64 + (c1 as i64 - c0 as i64) * (q - q0) as i64 / (q1 - q0) as i64) as u32;
            }
        }
        curve[4].1
    }

    /// The colour matrix for light of `cct` kelvin: the nodes blended in between and held outside.
    pub fn ccm_for(&self, cct: u32) -> Ccm {
        let nodes = &self.ccm;
        if nodes[0].0 == 0 {
            return Ccm::IDENTITY;
        }
        if cct <= nodes[0].0 {
            return Ccm(nodes[0].1);
        }
        for w in nodes.windows(2) {
            let ((c0, m0), (c1, m1)) = (w[0], w[1]);
            if cct <= c1 && c1 > c0 {
                let t = ((cct - c0) * 256 / (c1 - c0)) as i32;
                let mut out = [0i32; 9];
                for i in 0..9 {
                    out[i] = m0[i] + (m1[i] - m0[i]) * t / 256;
                }
                // (rounding must not move grey: each row sums to 256 again, the difference goes to the diagonal)
                for r in 0..3 {
                    out[4 * r] += 256 - (out[3 * r] + out[3 * r + 1] + out[3 * r + 2]);
                }
                return Ccm(out);
            }
        }
        Ccm(nodes[3].1)
    }

    /// The lens shading correction for light of `cct` kelvin: the three tables blended between their temperatures.
    pub fn shading_for(&self, cct: u32) -> Shading {
        if self.half_w == 0 {
            return Shading::NONE;
        }
        let n = self.shading_cct;
        let between = |lo: u32, hi: u32| ((cct - lo) * 256 / (hi - lo).max(1)) as i32;
        let (a, b, t) = if cct <= n[0] {
            (0, 0, 0)
        } else if cct <= n[1] {
            (0, 1, between(n[0], n[1]))
        } else if cct <= n[2] {
            (1, 2, between(n[1], n[2]))
        } else {
            (2, 2, 0)
        };
        let mut coef = [[0i32; 5]; 3];
        for c in 0..3 {
            for k in 0..5 {
                coef[c][k] = self.shading[a][c][k] + (self.shading[b][c][k] - self.shading[a][c][k]) * t / 256;
            }
        }
        Shading { coef, half_w: self.half_w, half_h: self.half_h }
    }

    /// The tone curve as a 1024-entry table (10 bits of linear light to 8 bits), by straight-line interpolation; None without a curve.
    pub fn tone_table(&self) -> Option<[u8; 1024]> {
        let curve = &self.tone;
        if curve[32].0 == 0 {
            return None;
        }
        let mut t = [0u8; 1024];
        for (v, out) in t.iter_mut().enumerate() {
            let x = (v as u32) * 64 + 32;
            let mut k = 1;
            while k < 32 && curve[k].0 < x {
                k += 1;
            }
            let ((x0, y0), (x1, y1)) = (curve[k - 1], curve[k]);
            let y = y0 as i64 + (y1 as i64 - y0 as i64) * (x as i64 - x0 as i64) / (x1 as i64 - x0 as i64).max(1);
            *out = (y.clamp(0, 65535) >> 8) as u8;
        }
        Some(t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A made-up module: round numbers, so the blends can be checked by hand.
    fn words() -> std::vec::Vec<u8> {
        let mut w: std::vec::Vec<u32> = std::vec![TUNING_MAGIC, 1, 64, 0, 400, 500, 300, 3000, 1500];
        for i in 0..5 {
            w.extend([300 + 80 * i, 700 - 80 * i]);
        }
        for i in 0..5 {
            w.extend([100 + 100 * i, 2000 + 1000 * i]);
        }
        for i in 0..4i32 {
            w.push(2000 + 1000 * i as u32);
            w.extend([256 + 40 * i, -40 * i, 0, 0, 256, 0, 0, -20 * i, 256 + 20 * i].map(|v| v as u32));
        }
        for i in 0..33 {
            w.extend([i * 2047, i * 2047]);
        }
        w.extend([3000, 4000, 5000]);
        w.extend([1000u32; 45]);
        w.extend([2048, 1536]);
        assert_eq!(w.len(), TUNING_WORDS);
        w.iter().flat_map(|v| v.to_le_bytes()).collect()
    }

    #[test]
    fn a_block_is_read_and_blended() {
        let t = Tuning::from_bytes(&words()).unwrap();
        for cct in [1000, 2000, 2500, 3300, 4999, 9000] {
            let m = t.ccm_for(cct).0;
            for row in 0..3 {
                assert_eq!(m[3 * row] + m[3 * row + 1] + m[3 * row + 2], 256, "{cct} K row {row}");
            }
        }
        assert_eq!(t.cct_of(Gains { red: 100, green: 256, blue: 256 }), 2000);
        assert_eq!(t.cct_of(Gains { red: 250, green: 256, blue: 256 }), 3500);
        assert_eq!(t.on_locus(2000, 100), (620, 380));
        let corner = t.shading_for(3500).gains(4096, 4096);
        assert!(corner.iter().all(|&g| g > 4096), "{corner:?}");
        assert_eq!(t.shading_for(3500).gains(0, 0), [4096; 3]);
        let table = t.tone_table().unwrap();
        assert!(table.windows(2).all(|w| w[0] <= w[1]));
    }

    #[test]
    fn no_block_is_neutral() {
        assert!(Tuning::from_bytes(&[0xA5; TUNING_WORDS * 4]).is_none());
        assert!(Tuning::from_bytes(&[0; 8]).is_none());
        let n = Tuning::NEUTRAL;
        assert_eq!(n.ccm_for(3000), Ccm::IDENTITY);
        assert_eq!(n.on_locus(200, 970), (200, 970));
        assert_eq!(n.shading_for(3000), Shading::NONE);
        assert!(n.tone_table().is_none());
    }
}
