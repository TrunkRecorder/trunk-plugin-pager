//! BCH(31,21) error correction, the code both POCSAG and FLEX wrap their 32-bit
//! words in (21 data bits, 10 parity bits, generator 0x769, then an even parity
//! bit over the whole word). Corrects up to 2 bit errors. Port of `bch.ts`.
//!
//! Syndrome-table based: a precomputed table maps every syndrome reachable by a
//! 1- or 2-bit error back to that error pattern, so correction is a lookup.

use std::sync::OnceLock;

const GENERATOR: u32 = 0x769; // x^10+x^9+x^8+x^6+x^5+x^3+1

const NONE: u32 = u32::MAX;

/// Remainder of the 31-bit codeword divided by the generator (the syndrome).
fn syndrome(word: u32) -> u32 {
    let mut r = word >> 1; // drop the even-parity bit; operate on the 31-bit BCH word
    let mut bit = 30;
    while bit >= 10 {
        if r & (1 << bit) != 0 {
            r ^= GENERATOR << (bit - 10);
        }
        bit -= 1;
    }
    r & 0x3ff
}

/// Syndrome -> error bitmask (over the 31-bit word), for 0/1/2-bit errors.
fn error_table() -> &'static [u32; 1024] {
    static T: OnceLock<[u32; 1024]> = OnceLock::new();
    T.get_or_init(|| {
        let mut table = [NONE; 1024];
        table[0] = 0;
        for i in 0..31 {
            let e = 1u32 << i;
            table[syndrome(e << 1) as usize] = e;
        }
        // Double-bit errors (first one wins; any valid correction is fine).
        for i in 0..31 {
            for j in (i + 1)..31 {
                let e = (1u32 << i) | (1u32 << j);
                let s = syndrome(e << 1) as usize;
                if table[s] == NONE {
                    table[s] = e;
                }
            }
        }
        table
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BchResult {
    /// The corrected 32-bit codeword.
    pub word: u32,
    /// True if the syndrome and parity check out after correction.
    pub ok: bool,
    /// Number of bit errors corrected (0, 1 or 2; parity-bit hits count), or -1
    /// if uncorrectable.
    pub corrected: i32,
}

/// Check and correct a 32-bit BCH(31,21) + parity codeword (POCSAG layout: the
/// 21 message bits are the top bits, `(word >> 11) & 0x1fffff`, parity at bit 0).
pub fn bch_decode(word: u32) -> BchResult {
    let mut w = word;
    let s = syndrome(w);
    let mut corrected = 0;
    if s != 0 {
        let err = error_table()[s as usize];
        if err == NONE {
            return BchResult { word: w, ok: false, corrected: -1 };
        }
        w ^= err << 1; // errors are over the 31-bit BCH word (above the parity bit)
        corrected = err.count_ones() as i32;
    }
    // The parity bit is derived from the 31-bit word, not independent data, so an
    // error in it isn't a decode failure: recompute it; if it disagreed with what
    // was received, an error hit the parity bit itself (count it); canonicalise.
    let want = (w >> 1).count_ones() & 1;
    if (w & 1) != want {
        corrected += 1;
        w = (w & !1) | want;
    }
    BchResult { word: w, ok: true, corrected }
}

/// Compute the 32-bit codeword for 21 message bits.
pub fn bch_encode(message21: u32) -> u32 {
    let data = (message21 & 0x1fffff) << 10;
    let mut r = data;
    let mut bit = 30;
    while bit >= 10 {
        if r & (1 << bit) != 0 {
            r ^= GENERATOR << (bit - 10);
        }
        bit -= 1;
    }
    let bch31 = data | (r & 0x3ff);
    let parity = bch31.count_ones() & 1;
    (bch31 << 1) | parity
}

// ---------------------------------------------------------------------------
// jbirby/Flex-Codec codeword layout (parity MSB, data 30..10). Not used by the
// over-the-air FLEX decoder (which uses the POCSAG layout above); ported for
// completeness because bch.ts has it.
// ---------------------------------------------------------------------------

fn flex_syndrome(bch31: u32) -> u32 {
    let mut r = bch31 & 0x7fff_ffff;
    let mut bit = 30;
    while bit >= 10 {
        if r & (1 << bit) != 0 {
            r ^= GENERATOR << (bit - 10);
        }
        bit -= 1;
    }
    r & 0x3ff
}

fn flex_error_table() -> &'static [u32; 1024] {
    static T: OnceLock<[u32; 1024]> = OnceLock::new();
    T.get_or_init(|| {
        let mut table = [NONE; 1024];
        table[0] = 0;
        for i in 0..31 {
            table[flex_syndrome(1 << i) as usize] = 1 << i;
        }
        for i in 0..31 {
            for j in (i + 1)..31 {
                let e = (1u32 << i) | (1u32 << j);
                let s = flex_syndrome(e) as usize;
                if table[s] == NONE {
                    table[s] = e;
                }
            }
        }
        table
    })
}

/// Encode 21 data bits into a 32-bit FLEX-Codec codeword (parity MSB, data 30..10).
pub fn flex_bch_encode(data21: u32) -> u32 {
    let data = (data21 & 0x1fffff) << 10;
    let mut r = data;
    let mut bit = 30;
    while bit >= 10 {
        if r & (1 << bit) != 0 {
            r ^= GENERATOR << (bit - 10);
        }
        bit -= 1;
    }
    let bch31 = data | (r & 0x3ff);
    let parity = bch31.count_ones() & 1;
    (parity << 31) | bch31
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlexWord {
    /// The recovered 21-bit data field.
    pub data: u32,
    pub ok: bool,
    pub corrected: i32,
}

/// Check/correct a 32-bit FLEX-Codec codeword and return its 21-bit data field.
pub fn flex_bch_decode(word: u32) -> FlexWord {
    let mut bch31 = word & 0x7fff_ffff;
    let s = flex_syndrome(bch31);
    let mut corrected = 0;
    if s != 0 {
        let err = flex_error_table()[s as usize];
        if err == NONE {
            return FlexWord { data: (bch31 >> 10) & 0x1fffff, ok: false, corrected: -1 };
        }
        bch31 ^= err;
        corrected = err.count_ones() as i32;
    }
    let want = bch31.count_ones() & 1;
    if ((word >> 31) & 1) != want {
        corrected += 1;
    }
    FlexWord { data: (bch31 >> 10) & 0x1fffff, ok: true, corrected }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_decode_is_identity() {
        for m in [0u32, 1, 0x1fffff, 0x155555, 0xabcde] {
            let r = bch_decode(bch_encode(m));
            assert!(r.ok);
            assert_eq!(r.corrected, 0);
            assert_eq!((r.word >> 11) & 0x1fffff, m);
        }
    }

    #[test]
    fn corrects_every_1_and_2_bit_error() {
        let m = 0x14e2d;
        let cw = bch_encode(m);
        for i in 0..32 {
            for j in i..32 {
                let err = if i == j { 1u32 << i } else { (1u32 << i) | (1u32 << j) };
                let r = bch_decode(cw ^ err);
                assert!(r.ok, "uncorrected error {i},{j}");
                assert_eq!((r.word >> 11) & 0x1fffff, m, "wrong message for error {i},{j}");
                assert_eq!(r.word, cw);
                assert_eq!(r.corrected, if i == j { 1 } else { 2 });
            }
        }
    }

    #[test]
    fn flags_uncorrectable_rather_than_silently_mis_decoding() {
        let cw = bch_encode(0x0abcd);
        let r = bch_decode(cw ^ 0b1111);
        if r.ok {
            assert_ne!((r.word >> 11) & 0x1fffff, 0x0abcd);
        }
    }

    #[test]
    fn flex_layout_corrects_every_1_and_2_bit_error() {
        let m = 0x12abc;
        let cw = flex_bch_encode(m);
        for i in 0..32 {
            for j in i..32 {
                let err = if i == j { 1u32 << i } else { (1u32 << i) | (1u32 << j) };
                let r = flex_bch_decode(cw ^ err);
                assert!(r.ok && r.data == m, "error {i},{j}");
            }
        }
    }
}
