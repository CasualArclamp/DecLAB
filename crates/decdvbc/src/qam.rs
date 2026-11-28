// made by CasualArclamp
//! EN 300 429 clauses 8 and 9: bytes to m-tuples, the differential code on
//! the two most significant bits, and the constellations of figures 7 and 8.
//!
//! A symbol's label is its m bits as sent: the two MSBs `Ik Qk` (after the
//! differential code) name the quadrant (table 1: 00 the first, 10 the
//! second, 11 the third, 01 the fourth), and the q = m - 2 LSBs name the
//! point inside it. The points of quadrant 1 are tabled below from the
//! figures; the others are those turned by 90, 180 or 270 degrees (table 1),
//! so a constellation turned by a multiple of 90 degrees keeps its LSBs, and
//! the differential code takes care of the MSBs.

use num_complex::Complex32 as Iq;

/// The five constellations of EN 300 429 clause 9.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Order {
    Qam16,
    Qam32,
    Qam64,
    Qam128,
    Qam256,
}

impl Order {
    pub const ALL: [Order; 5] = [
        Order::Qam16,
        Order::Qam32,
        Order::Qam64,
        Order::Qam128,
        Order::Qam256,
    ];

    /// m: bits a symbol.
    pub const fn bits(self) -> u32 {
        match self {
            Order::Qam16 => 4,
            Order::Qam32 => 5,
            Order::Qam64 => 6,
            Order::Qam128 => 7,
            Order::Qam256 => 8,
        }
    }

    pub const fn points(self) -> usize {
        1 << self.bits()
    }

    pub const fn name(self) -> &'static str {
        match self {
            Order::Qam16 => "16-QAM",
            Order::Qam32 => "32-QAM",
            Order::Qam64 => "64-QAM",
            Order::Qam128 => "128-QAM",
            Order::Qam256 => "256-QAM",
        }
    }

    /// "16", "64qam", "256-QAM"...
    pub fn parse(s: &str) -> Option<Order> {
        let digits: String = s.chars().take_while(char::is_ascii_digit).collect();
        Order::ALL
            .into_iter()
            .find(|o| o.points().to_string() == digits)
    }

    /// The lowest C/N (noise in the symbol rate's bandwidth, 0.5 dB steps)
    /// at which `dvbc_sweep` measured no lost packet after the lock (see
    /// `docs/DESIGN.md`, section 36): the gauge's "QEF" mark.
    pub const fn qef_cn_db(self) -> f32 {
        match self {
            Order::Qam16 => 17.0,
            Order::Qam32 => 20.0,
            Order::Qam64 => 23.0,
            Order::Qam128 => 26.0,
            Order::Qam256 => 29.5,
        }
    }

    /// Levels on each axis of the grid that holds the constellation (a
    /// cross constellation leaves the grid's corners empty).
    const fn side(self) -> i32 {
        match self {
            Order::Qam16 => 4,
            Order::Qam32 => 6,
            Order::Qam64 => 8,
            Order::Qam128 => 12,
            Order::Qam256 => 16,
        }
    }
}

/// 32-QAM, figure 7: quadrant 1's point (x, y) for each value of the three
/// LSBs.
const Q1_32: [(i32, i32); 8] = [
    (1, 1), // 000
    (3, 1), // 001
    (3, 5), // 010
    (5, 1), // 011
    (1, 3), // 100
    (3, 3), // 101
    (1, 5), // 110
    (5, 3), // 111
];

/// 128-QAM, figure 8: quadrant 1's labels (five LSBs), row by row from the
/// top (y = 11) down, x = 1, 3, 5... left to right. The rows y = 11 and 9
/// stop at x = 7: the corner is empty.
const Q1_128: [&[u8]; 6] = [
    &[0b11010, 0b11011, 0b01011, 0b01010],
    &[0b11000, 0b11001, 0b01001, 0b01000],
    &[0b10000, 0b10001, 0b10101, 0b10100, 0b11100, 0b11101],
    &[0b10010, 0b10011, 0b10111, 0b10110, 0b11110, 0b11111],
    &[0b00010, 0b00011, 0b00111, 0b00110, 0b01110, 0b01111],
    &[0b00000, 0b00001, 0b00101, 0b00100, 0b01100, 0b01101],
];

/// Gray code to its index: 00, 01, 11, 10 → 0, 1, 2, 3.
fn gray_index(mut g: u32) -> u32 {
    let mut i = 0;
    while g != 0 {
        i ^= g;
        g >>= 1;
    }
    i
}

/// Quadrant 1's point for `lsb` (the q LSBs), in odd grid units.
///
/// 16, 64 and 256-QAM (figures 7 and 8) follow one rule: the even bits b0,
/// b2, b4 (most significant first) are a Gray code for x's level, the odd
/// bits b1, b3, b5 one for y's. 32 and 128-QAM are tabled.
fn q1_point(order: Order, lsb: u32) -> (i32, i32) {
    match order {
        Order::Qam32 => Q1_32[lsb as usize],
        Order::Qam128 => {
            for (r, row) in Q1_128.iter().enumerate() {
                if let Some(c) = row.iter().position(|&l| u32::from(l) == lsb) {
                    return (2 * c as i32 + 1, 11 - 2 * r as i32);
                }
            }
            unreachable!("every 5-bit value is in the table")
        }
        _ => {
            let q = order.bits() - 2;
            let (mut gx, mut gy) = (0, 0);
            for k in (0..q / 2).rev() {
                gx = (gx << 1) | (lsb >> (2 * k)) & 1;
                gy = (gy << 1) | (lsb >> (2 * k + 1)) & 1;
            }
            (2 * gray_index(gx) as i32 + 1, 2 * gray_index(gy) as i32 + 1)
        }
    }
}

/// Table 1: quadrant 1's point turned to the quadrant the MSBs `iq` name.
fn to_quadrant(iq: u32, (x, y): (i32, i32)) -> (i32, i32) {
    match iq {
        0b00 => (x, y),
        0b10 => (-y, x),
        0b11 => (-x, -y),
        _ => (y, -x),
    }
}

/// One constellation: the point for each label, and a slicer.
#[derive(Debug, Clone)]
pub struct Constellation {
    pub order: Order,
    /// Points by label, scaled to a mean power of 1.
    points: Vec<Iq>,
    /// Grid units (odd integers) to unit power.
    scale: f32,
    side: i32,
    /// The nearest point's label for each grid cell, row-major (y, x).
    grid: Vec<u16>,
    /// The mean of s⁴ over the points: square QAM's is a negative real.
    pub fourth: Iq,
}

impl Constellation {
    pub fn new(order: Order) -> Constellation {
        let m = order.bits();
        let q = m - 2;
        let mut raw = vec![(0i32, 0i32); order.points()];
        for (label, p) in raw.iter_mut().enumerate() {
            let label = label as u32;
            *p = to_quadrant(label >> q, q1_point(order, label & ((1 << q) - 1)));
        }
        let power = raw
            .iter()
            .map(|&(x, y)| f64::from(x * x + y * y))
            .sum::<f64>()
            / raw.len() as f64;
        let scale = (1.0 / power.sqrt()) as f32;
        let points: Vec<Iq> = raw
            .iter()
            .map(|&(x, y)| Iq::new(x as f32, y as f32) * scale)
            .collect();
        let side = order.side();
        let mut grid = vec![0u16; (side * side) as usize];
        for iy in 0..side {
            for ix in 0..side {
                let (x, y) = (2 * ix - side + 1, 2 * iy - side + 1);
                let best = raw
                    .iter()
                    .enumerate()
                    .min_by_key(|&(_, &(px, py))| (px - x).pow(2) + (py - y).pow(2))
                    .map(|(l, _)| l)
                    .expect("points");
                grid[(iy * side + ix) as usize] = best as u16;
            }
        }
        let fourth = points.iter().map(|p| p * p * p * p).sum::<Iq>() / points.len() as f32;
        Constellation {
            order,
            points,
            scale,
            side,
            grid,
            fourth,
        }
    }

    /// The point for a label.
    #[inline]
    pub fn point(&self, label: u16) -> Iq {
        self.points[usize::from(label)]
    }

    /// The nearest point's label.
    #[inline]
    pub fn slice(&self, z: Iq) -> u16 {
        let k = 0.5 / self.scale;
        let half = 0.5 * self.side as f32;
        let level = |v: f32| {
            // Odd grid unit x lands in cell (x + side) / 2 rounded down. The
            // cast rounds toward zero, which differs from `floor()` only
            // below 0, where the clamp gives 0 anyway; `floor()` is a C
            // library call without SSE4.1.
            ((v * k + half) as i32).clamp(0, self.side - 1)
        };
        self.grid[(level(z.im) * self.side + level(z.re)) as usize]
    }

    /// The constant modulus algorithm's radius: E|s|⁴ / E|s|².
    pub fn cma_radius(&self) -> f32 {
        self.points
            .iter()
            .map(|p| p.norm_sqr().powi(2))
            .sum::<f32>()
            / self.points.len() as f32
    }
}

/// Clause 8's differential code on the two MSBs of each m-tuple.
#[derive(Debug, Clone, Copy, Default)]
pub struct DiffEncoder {
    prev: (u32, u32),
}

impl DiffEncoder {
    /// (A, B), the MSBs from the byte to m-tuple conversion, to (Ik, Qk):
    ///
    /// ```text
    /// Ik = ¬(A⊕B)·(A⊕Ik-1) + (A⊕B)·(A⊕Qk-1)
    /// Qk = ¬(A⊕B)·(B⊕Qk-1) + (A⊕B)·(B⊕Ik-1)
    /// ```
    pub fn encode(&mut self, a: u32, b: u32) -> (u32, u32) {
        let (pi, pq) = self.prev;
        let out = if a ^ b == 0 {
            (a ^ pi, b ^ pq)
        } else {
            (a ^ pq, b ^ pi)
        };
        self.prev = out;
        out
    }
}

/// The code undone. With p = Ik⊕Ik-1⊕Qk⊕Qk-1: p = 0 only when A = B, and
/// then A = Ik⊕Ik-1, B = Qk⊕Qk-1; p = 1 only when A ≠ B, and then
/// A = Ik⊕Qk-1, B = Qk⊕Ik-1. A turn of the whole constellation by 90
/// degrees changes no (A, B).
#[derive(Debug, Clone, Copy, Default)]
pub struct DiffDecoder {
    prev: (u32, u32),
}

impl DiffDecoder {
    pub fn decode(&mut self, i: u32, q: u32) -> (u32, u32) {
        let (pi, pq) = self.prev;
        self.prev = (i, q);
        if i ^ pi ^ q ^ pq == 0 {
            (i ^ pi, q ^ pq)
        } else {
            (i ^ pq, q ^ pi)
        }
    }
}

/// Bytes to symbol labels (clause 8: the MSB of each m-tuple from the MSB of
/// the byte, k bytes to n symbols with 8k = nm), then the differential code.
#[derive(Debug, Clone)]
pub struct Mapper {
    m: u32,
    acc: u32,
    have: u32,
    diff: DiffEncoder,
}

impl Mapper {
    pub fn new(order: Order) -> Mapper {
        Mapper {
            m: order.bits(),
            acc: 0,
            have: 0,
            diff: DiffEncoder::default(),
        }
    }

    pub fn push(&mut self, bytes: &[u8], out: &mut Vec<u16>) {
        let m = self.m;
        let q = m - 2;
        for &b in bytes {
            self.acc = (self.acc << 8) | u32::from(b);
            self.have += 8;
            while self.have >= m {
                self.have -= m;
                let t = (self.acc >> self.have) & ((1 << m) - 1);
                let (i, qq) = self.diff.encode(t >> (m - 1), (t >> q) & 1);
                out.push(((i << (m - 1)) | (qq << q) | (t & ((1 << q) - 1))) as u16);
            }
            self.acc &= (1 << self.have) - 1;
        }
    }
}

/// Symbol labels back to bytes: the differential code undone, the m-tuples
/// joined MSB first and cut into bytes. Where the bytes start is not known
/// here: the outer decoder finds the alignment from the sync bytes.
#[derive(Debug, Clone)]
pub struct Demapper {
    m: u32,
    acc: u32,
    have: u32,
    diff: DiffDecoder,
}

impl Demapper {
    pub fn new(order: Order) -> Demapper {
        Demapper {
            m: order.bits(),
            acc: 0,
            have: 0,
            diff: DiffDecoder::default(),
        }
    }

    #[inline]
    pub fn push(&mut self, label: u16, out: &mut Vec<u8>) {
        let m = self.m;
        let q = m - 2;
        let l = u32::from(label);
        let (a, b) = self.diff.decode(l >> (m - 1), (l >> q) & 1);
        let t = (a << (m - 1)) | (b << q) | (l & ((1 << q) - 1));
        self.acc = (self.acc << m) | t;
        self.have += m;
        if self.have >= 8 {
            self.have -= 8;
            out.push((self.acc >> self.have) as u8);
            self.acc &= (1 << self.have) - 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_constellation_has_distinct_points_of_unit_power() {
        for o in Order::ALL {
            let c = Constellation::new(o);
            let p: f32 = c.points.iter().map(|p| p.norm_sqr()).sum::<f32>() / c.points.len() as f32;
            assert!((p - 1.0).abs() < 1e-4, "{o:?}");
            for (a, pa) in c.points.iter().enumerate() {
                assert_eq!(c.slice(*pa), a as u16, "{o:?} label {a}");
                for pb in &c.points[a + 1..] {
                    assert!((pa - pb).norm() > 1e-3, "{o:?}");
                }
            }
        }
    }

    #[test]
    fn the_points_match_the_figures() {
        // Figure 7, 16-QAM: 0010 at (1, 3), 1011 at (-3, 3), 1101 at
        // (-3, -1), 0110 at (3, -1).
        let at = |o: Order, l: u16| {
            let c = Constellation::new(o);
            let p = c.point(l) / c.scale;
            (p.re.round() as i32, p.im.round() as i32)
        };
        assert_eq!(at(Order::Qam16, 0b0010), (1, 3));
        assert_eq!(at(Order::Qam16, 0b1011), (-3, 3));
        assert_eq!(at(Order::Qam16, 0b1101), (-3, -1));
        assert_eq!(at(Order::Qam16, 0b0110), (3, -1));
        // Figure 7, 32-QAM: 10111 at (-3, 5), 01110 at (5, -1).
        assert_eq!(at(Order::Qam32, 0b10111), (-3, 5));
        assert_eq!(at(Order::Qam32, 0b01110), (5, -1));
        // Figure 7, 64-QAM: 001100 at (7, 7), 101101 at (-7, 5), 011101 at
        // (7, -5), 111100 at (-7, -7).
        assert_eq!(at(Order::Qam64, 0b001100), (7, 7));
        assert_eq!(at(Order::Qam64, 0b101101), (-7, 5));
        assert_eq!(at(Order::Qam64, 0b011101), (7, -5));
        assert_eq!(at(Order::Qam64, 0b111100), (-7, -7));
        // Figure 8, 128-QAM: 11101 at (11, 7); 256-QAM: 00 0000 at (1, 1),
        // 01 0000 at (15, 1), 11 1010 at (15, 11), 10 1000 at (1, 9).
        assert_eq!(at(Order::Qam128, 0b0011101), (11, 7));
        assert_eq!(at(Order::Qam256, 0b0000_0000), (1, 1));
        assert_eq!(at(Order::Qam256, 0b0001_0000), (15, 1));
        assert_eq!(at(Order::Qam256, 0b0011_1010), (15, 11));
        assert_eq!(at(Order::Qam256, 0b0010_1000), (1, 9));
    }

    #[test]
    fn the_128_table_is_every_label_once() {
        let mut seen = [false; 32];
        for row in Q1_128 {
            for &l in row {
                assert!(!seen[l as usize]);
                seen[l as usize] = true;
            }
        }
        assert!(seen.iter().all(|&s| s));
    }

    /// Bytes through the mapper, the constellation turned by `turn` quarter
    /// turns, sliced and demapped: the same bytes (a quarter turn costs at
    /// most the first symbol).
    fn round_trip(order: Order, turn: u32) {
        let c = Constellation::new(order);
        let bytes: Vec<u8> = (0..3000u32)
            .map(|n| (n.wrapping_mul(2_654_435_761) >> 13) as u8)
            .collect();
        let mut labels = Vec::new();
        Mapper::new(order).push(&bytes, &mut labels);
        let rot = Iq::new(0.0, 1.0).powu(turn);
        let mut d = Demapper::new(order);
        let mut out = Vec::new();
        for &l in &labels {
            d.push(c.slice(c.point(l) * rot), &mut out);
        }
        // The first symbol's MSBs depend on the receiver's idea of the one
        // before: compare from the second byte on.
        assert_eq!(&out[1..], &bytes[1..out.len()], "{order:?} turned {turn}");
    }

    #[test]
    fn mapping_survives_any_quarter_turn() {
        for o in Order::ALL {
            for turn in 0..4 {
                round_trip(o, turn);
            }
        }
    }

    #[test]
    fn square_qam_has_a_fourth_power_line_and_cross_qam_too() {
        for o in Order::ALL {
            let c = Constellation::new(o);
            // 32-QAM's is the weakest: -0.19.
            assert!(c.fourth.norm() > 0.15, "{o:?}: {}", c.fourth);
            assert!(
                c.fourth.re < 0.0 && c.fourth.im.abs() < 1e-4,
                "{o:?}: {}",
                c.fourth
            );
        }
    }
}
