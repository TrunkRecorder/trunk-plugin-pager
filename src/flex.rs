//! Real over-the-air FLEX decoder (1600/2, 3200/2, 3200/4, 6400/4), streaming.
//! Port of argusrf's `flexOTA.ts` (itself ported from jjwbruijn/POCSAG_FLEX_Modem
//! and checked against multimon-ng). The `jbirby/Flex-Codec` simulator fallback
//! (`flex.ts`) is not ported: it is not over-the-air FLEX.
//!
//! Input is FM-discriminator audio, as for POCSAG. The chain: boxcar + Gardner
//! symbol timing at 1600 baud finds Sync 1 (A, the A6C6 AAAA marker and A's
//! complement, a few bits wrong allowed, as multimon-ng does; the A codes are
//! multimon-ng's); each frame's data is then sampled from the input at the mode's
//! symbol rate, timed from the sync, by a clock that follows the transitions a
//! little at a time; structural frame alignment on the Motorola checksum; 4-level
//! slicing at the sync's swing and a third of it; de-interleave; soft (Chase-2)
//! BCH for message words only; address/vector/message parsing with cross-frame
//! alpha reassembly.
//!
//! What real signals taught (the synthetic tests had the first two wrong too):
//! - The A codes were off by a mode (6400/4 read as 3200/4, 3200/2 missing).
//! - A data bit 1 is the higher frequency, where Sync 1 as matched has its 1s low.
//! - A second slicer at 3200 baud, re-anchoring on every crossing, walks on 4-level
//!   data (a crossing from an inner level is early): the data clock takes only
//!   crossings between opposite outer levels, and only a tenth of their error.
//! - The four levels can't be learned from the data: most phases send idle words.
//! - A soft guess at a BIW, address or vector makes pages of noise: those must
//!   decode hard.
//!
//! Streaming: a frame is decoded once its data has arrived (or at `flush`, with
//! whatever arrived); both polarities run in parallel (only one matches Sync 1);
//! identical (address, text) pages are dropped, bounded to the last `DEDUP_KEEP`;
//! incomplete alpha fragments older than `PENDING_FRAMES` frames are flushed as
//! partial pages.

use std::collections::{HashSet, VecDeque};

use crate::bch::{bch_decode, BchResult};
use crate::slicer::{Slicer, Sym};
use crate::{Page, PageKind, Protocol};

// ---- exact bit helpers, ported from bitutils.cpp ----

fn swap32(n: u32) -> u32 {
    n.reverse_bits()
}

/// FLEX field extractor: bits [off, off+bsize) of the codeword, bit-reversed.
fn get_value(off: u32, bsize: u32, v: u32) -> u32 {
    swap32(v.wrapping_shl(off)) & ((1u32 << bsize) - 1)
}

/// Reverse the 8 low bits of a byte.
fn swap8(b: u32) -> u32 {
    ((b & 0xff) as u8).reverse_bits() as u32
}

/// Motorola BIW/vector checksum (bitutils.cpp): 4-bit sum-complement in bits 31..28.
fn motchecksum(word: u32) -> u32 {
    let orig = word;
    let mut inw = word >> 4;
    let mut counter = swap8(inw & 0xff) & 0x01;
    inw >>= 4;
    counter += swap8(inw & 0xff) & 0x0f;
    inw >>= 4;
    counter += swap8(inw & 0xff) & 0x0f;
    inw >>= 4;
    counter += swap8(inw & 0xff) & 0x0f;
    inw >>= 4;
    counter += swap8(inw & 0xff) & 0x0f;
    counter = !counter & 0xff;
    counter = swap8(counter) & 0xf0;
    orig | (counter << 24)
}

/// True if the word's checksum nibble (bits 31..28) is self-consistent.
fn validate_mot_checksum(word: u32) -> bool {
    let temp = word & 0xffff_f800; // data incl. checksum nibble
    let body = word & 0x0fff_f800; // data without the checksum nibble
    motchecksum(body) == temp
}

fn num_char(x: u32) -> char {
    match x {
        0..=9 => (b'0' + x as u8) as char,
        11 => '/',
        12 => 'U',
        13 => '-',
        14 => ']',
        15 => '[',
        _ => ' ',
    }
}

const GRAY: [usize; 4] = [0, 1, 3, 2]; // level (low->high freq) -> Gray symbol

/// Sync-1 A markers -> mode params. `mux` = phase count; `fsk` = FSK order;
/// `rate` = symbol rate (Hz). The de-interleave width scales with mux.
pub(crate) struct Mode {
    a: u32,
    pub name: &'static str,
    mux: usize,
    fsk: u32,
    rate: u32,
    baud: u32,
}

pub(crate) static MODES: [Mode; 4] = [
    Mode { a: 0x870c, name: "1600/2", mux: 1, fsk: 2, rate: 1600, baud: 1600 },
    Mode { a: 0x7b18, name: "3200/2", mux: 2, fsk: 2, rate: 3200, baud: 3200 },
    Mode { a: 0xb068, name: "3200/4", mux: 2, fsk: 4, rate: 1600, baud: 3200 },
    Mode { a: 0xdea0, name: "6400/4", mux: 4, fsk: 4, rate: 3200, baud: 6400 },
];

const WORDS_PER_PHASE: usize = 88; // 11 blocks x 8 words
const BITS_PER_PHASE: usize = WORDS_PER_PHASE * 32; // 2816

/// Nominal symbol offset from the start of Sync 1 to the first data block. The
/// exact start is then refined by the BCH/checksum oracle.
const DATA_OFFSET: usize = 152;

/// Incomplete alpha fragments are flushed as partial pages after this many frames
/// (a FLEX cycle is 128 frames).
const PENDING_FRAMES: u32 = 128;
/// Remembered (address, text) keys for de-duplication.
const DEDUP_KEEP: usize = 4096;
/// Symbols after the last sync before the slicer is allowed to re-acquire.
const LOCK_SYMS: usize = 2 * 3200;
/// Bits of Sync 1's 64 (A, the A6C6AAAA marker, A's complement) that may be wrong
/// in the marker, and in A and its complement together (multimon-ng's tolerance).
const SYNC_ERRORS: u32 = 4;
/// Data symbols sampled either side of a frame's nominal start: the alignment search.
const MARGIN: usize = 64;
/// How much of a transition's timing error the data clock takes up at a time.
const CLOCK_GAIN: f64 = 0.1;
/// Sub-symbol phases of the data clock tried at a frame's start.
const PHASES: [f64; 5] = [-0.4, -0.2, 0.0, 0.2, 0.4];

// ---------------------------------------------------------------------------
// De-interleave + soft BCH.
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Phase {
    words: Vec<u32>, // 88 BCH-corrected 32-bit words (0 if uncorrectable)
    ok: Vec<bool>,   // per-word validity
    corr: Vec<i32>,  // per-word bits corrected (3 for a soft recovery)
}

impl Phase {
    fn word(&self, i: usize) -> u32 {
        self.words.get(i).copied().unwrap_or(0)
    }
    fn is_ok(&self, i: usize) -> bool {
        self.ok.get(i).copied().unwrap_or(false)
    }
    /// Decoded without a soft-decision guess: what says where a page is (the BIW,
    /// an address, a vector) must be, or a guess makes a page of noise.
    fn is_hard(&self, i: usize) -> bool {
        self.is_ok(i) && self.corr.get(i).is_some_and(|&c| (0..=2).contains(&c))
    }
    fn errs(&self, i: usize) -> u32 {
        self.corr.get(i).copied().unwrap_or(0).max(0) as u32
    }
}

/// De-interleave one frame's bit stream into `mux` phases of 88 words each. The
/// placement is derived from `flexframe::addByte`: bit `i` (bit i&7 of byte i>>3,
/// MSB first) lands in a phase/word/column that scales with mux. col -> bit
/// position 31-col in the 32-bit codeword (data high, POCSAG layout).
///
/// With `rel` (per-bit reliability), words that fail hard BCH are retried with
/// Chase-2 soft-decision decoding. Without it, plain hard-decision BCH (alignment).
fn deinterleave(bits: &[u8], mux: usize, rel: Option<&[f32]>) -> Vec<Phase> {
    let mut raw = vec![[0u32; WORDS_PER_PHASE]; mux];
    let mut relw: Vec<Vec<f32>> = if rel.is_some() { vec![vec![0.0; WORDS_PER_PHASE * 32]; mux] } else { Vec::new() };
    for (i, &bit) in bits.iter().enumerate() {
        let byte = i >> 3;
        let m = i & 7;
        let (phase, word, block, col) = match mux {
            1 => (0, m, byte >> 5, byte & 31),
            2 => (m & 1, (m >> 1) + (byte & 1) * 4, byte >> 6, (byte >> 1) & 31),
            _ => (m & 3, (m >> 2) + (byte & 3) * 2, byte >> 7, (byte >> 2) & 31),
        };
        if block >= 11 {
            continue; // beyond this frame's 11 blocks
        }
        let idx = block * 8 + word;
        let pos = 31 - col;
        if bit != 0 {
            raw[phase][idx] |= 1 << pos;
        }
        if let Some(rel) = rel {
            relw[phase][idx * 32 + pos] = rel[i];
        }
    }
    let mut phases = Vec::with_capacity(mux);
    for p in 0..mux {
        let mut words = vec![0u32; WORDS_PER_PHASE];
        let mut ok = vec![false; WORDS_PER_PHASE];
        let mut corr = vec![0i32; WORDS_PER_PHASE];
        for w in 0..WORDS_PER_PHASE {
            let dec = match rel {
                Some(_) => soft_bch_decode(raw[p][w], &relw[p][w * 32..w * 32 + 32]),
                None => bch_decode(raw[p][w]),
            };
            words[w] = if dec.ok { dec.word } else { 0 };
            ok[w] = dec.ok;
            corr[w] = dec.corrected;
        }
        phases.push(Phase { words, ok, corr });
    }
    phases
}

/// The Chase-2 test set: subsets of this many least-reliable bit positions.
const CHASE_L: usize = 8;
const CHASE_MAX_ERRORS: u32 = 5; // most bits a soft correction may flip
const CHASE_COST_FRAC: f32 = 1.0; // the reliability it sacrifices must be under this x one bit's mean

/// Soft-decision BCH: if hard decoding already succeeds (<= 2 errors) keep it;
/// otherwise flip subsets of the CHASE_L least-reliable bits and re-decode,
/// returning the valid codeword nearest the received word, gated so it never
/// fills lost words with confident-looking garbage. `rel[pos]` is the confidence
/// of bit `pos` (0=LSB .. 31=MSB); larger = more reliable.
fn soft_bch_decode(word: u32, rel: &[f32]) -> BchResult {
    let hard = bch_decode(word);
    if hard.ok {
        return hard;
    }
    let rel_sum: f32 = rel[..32].iter().sum();
    let cost_limit = (rel_sum / 32.0) * CHASE_COST_FRAC;
    // Indices of the CHASE_L least-reliable bit positions (stable sort, as JS).
    let mut order: Vec<usize> = (0..32).collect();
    order.sort_by(|&a, &b| rel[a].partial_cmp(&rel[b]).unwrap_or(std::cmp::Ordering::Equal));
    order.truncate(CHASE_L);
    let mut best_word = 0u32;
    let mut best_cost = f32::INFINITY;
    for pattern in 1u32..(1 << CHASE_L) {
        let mut w = word;
        for (k, &o) in order.iter().enumerate() {
            if pattern & (1 << k) != 0 {
                w ^= 1 << o;
            }
        }
        let d = bch_decode(w);
        if !d.ok {
            continue;
        }
        let mut cost = 0.0f32;
        let mut flips = 0;
        let diff = d.word ^ word;
        for pos in 0..32 {
            if (diff >> pos) & 1 != 0 {
                cost += rel[pos];
                flips += 1;
            }
        }
        if flips <= CHASE_MAX_ERRORS && cost < best_cost {
            best_cost = cost;
            best_word = d.word;
        }
    }
    if best_cost <= cost_limit {
        return BchResult { word: best_word, ok: true, corrected: 3 };
    }
    BchResult { word, ok: false, corrected: -1 }
}

// ---------------------------------------------------------------------------
// Frame stream windows, alignment scoring.
// ---------------------------------------------------------------------------

/// A window of one slicer's symbol stream with soft values centred. `start` is the
/// absolute symbol index of element 0.
struct Win {
    start: usize,
    bits: Vec<u8>,  // inverted 2-FSK bits
    soft: Vec<f32>, // point-sampled discriminator, centred
}

impl Win {
    fn len(&self) -> usize {
        self.start + self.bits.len()
    }
}

struct Stream {
    bits: Vec<u8>,
    rel: Vec<f32>,
}

fn nearest(v: f32, c: &[f32; 4]) -> usize {
    let mut bi = 0;
    let mut bd = f32::INFINITY;
    for k in 0..4 {
        let d = (v - c[k]).abs();
        if d < bd {
            bd = d;
            bi = k;
        }
    }
    bi
}

/// The four FSK levels of a frame whose 2-level sync swings to +-`rail`: FLEX's
/// outer levels are the sync's, its inner ones a third of them. (Learning them from
/// the data fails: most phases send idle words, all outer symbols.)
fn levels_of(rail: f32) -> [f32; 4] {
    [-rail, -rail / 3.0, rail / 3.0, rail]
}

/// Build the demodulated bit stream for one frame at symbol offset `off`, plus
/// (if `want_rel`) a parallel per-bit reliability: distance from the decision
/// boundary that sets that bit.
fn build_stream(d: &Win, off: usize, data_syms: usize, mode: &Mode, levels: Option<[f32; 4]>, want_rel: bool) -> Stream {
    if mode.fsk == 2 {
        let avail = data_syms.min(d.len().saturating_sub(off));
        let lo = off - d.start;
        let bits = d.bits[lo..lo + avail].to_vec();
        let rel = if want_rel { (0..avail).map(|k| d.soft[lo + k].abs()).collect() } else { Vec::new() };
        return Stream { bits, rel };
    }
    let avail = data_syms.min(d.len().saturating_sub(off));
    let mut bits = vec![0u8; avail * 2];
    let mut rel = if want_rel { vec![0.0f32; avail * 2] } else { Vec::new() };
    let c = levels.unwrap();
    // Gray map [0,1,3,2]: the high bit flips at the level1/level2 midpoint; the
    // low bit flips at either the level0/1 or level2/3 midpoint (nearest wins).
    let m_hi = (c[1] + c[2]) / 2.0;
    let m_lo0 = (c[0] + c[1]) / 2.0;
    let m_lo1 = (c[2] + c[3]) / 2.0;
    let lo = off - d.start;
    for j in 0..avail {
        let v = d.soft[lo + j];
        let sym = GRAY[nearest(v, &c)];
        bits[2 * j] = ((sym >> 1) & 1) as u8;
        bits[2 * j + 1] = (sym & 1) as u8;
        if want_rel {
            rel[2 * j] = (v - m_hi).abs();
            rel[2 * j + 1] = (v - m_lo0).abs().min((v - m_lo1).abs());
        }
    }
    Stream { bits, rel }
}

struct Biw {
    blocksize: usize,
    vectorstart: usize,
}

/// Read and sanity-check word[0] as a BIW; None if it isn't a usable one.
fn read_biw(p: &Phase) -> Option<Biw> {
    if !p.is_ok(0) || p.word(0) == 0 || !validate_mot_checksum(p.word(0)) {
        return None;
    }
    let blocksize = (get_value(8, 2, p.word(0)) + 1) as usize;
    let vectorstart = get_value(10, 6, p.word(0)) as usize;
    if vectorstart < blocksize {
        return None;
    }
    // The vector region mirrors the address region; both must fit in 88 words.
    if vectorstart + (vectorstart - blocksize) > WORDS_PER_PHASE {
        return None;
    }
    Some(Biw { blocksize, vectorstart })
}

#[derive(Clone, Copy)]
struct OffsetScore {
    score: i64,
    valid: i64,
}

/// De-interleave at one candidate symbol offset and score the FLEX *structure* it
/// exposes (see flexOTA.ts `scoreOffset`): credit a phase only when word[0] is a
/// sane BIW, then add the mot-valid vectors in the declared region; a small
/// all-words mot term breaks ties.
fn score_offset(d: &Win, off: usize, mode: &Mode, levels: Option<[f32; 4]>) -> OffsetScore {
    let bits_per_sym = if mode.fsk == 2 { 1 } else { 2 };
    let data_syms = BITS_PER_PHASE * mode.mux / bits_per_sym;
    let s = build_stream(d, off, data_syms, mode, levels, false);
    let phases = deinterleave(&s.bits, mode.mux, None); // hard decision: alignment only
    let mut valid = 0i64;
    let mut mot_all = 0i64;
    let mut structure = 0i64;
    for p in &phases {
        for w in 0..WORDS_PER_PHASE {
            if !p.ok[w] {
                continue;
            }
            valid += 1;
            if validate_mot_checksum(p.words[w]) {
                mot_all += 1;
            }
        }
        let Some(biw) = read_biw(p) else { continue };
        structure += 100;
        // Count mot-valid vectors in the declared vector region.
        let n_addr = biw.vectorstart - biw.blocksize;
        let mut vi = biw.vectorstart;
        while vi < biw.vectorstart + n_addr && vi < WORDS_PER_PHASE {
            if p.ok[vi] && validate_mot_checksum(p.words[vi]) {
                structure += 4;
            }
            vi += 1;
        }
    }
    OffsetScore { score: structure * 100 + mot_all, valid }
}

// ---------------------------------------------------------------------------
// Phase / message parsing (ported from flexutils.cpp).
// ---------------------------------------------------------------------------

/// An incomplete alpha message awaiting continuation fragments.
struct Pend {
    chars: Vec<i32>,
    address: u64,
    mode: &'static Mode,
    frame_last: u32,
    errors: u32,
}

struct Ctx<'a> {
    mode: &'static Mode,
    frame: u32,
    out: &'a mut Vec<Page>,
    pending: &'a mut Vec<((u64, u32), Pend)>,
}

fn emit_page(ctx: &mut Ctx, address: u64, kind: PageKind, text: String, errors: u32, partial: bool, mode: &'static Mode) {
    if text.is_empty() {
        return;
    }
    ctx.out.push(Page {
        protocol: Protocol::Flex,
        baud: mode.baud,
        address,
        function: None,
        kind,
        text,
        errors,
        mode: Some(mode.name),
        frame: Some(ctx.frame),
        partial,
    });
}

fn parse_phase(p: &Phase, ctx: &mut Ctx) {
    let Some(biw) = read_biw(p).filter(|_| p.is_hard(0)) else { return };
    let Biw { blocksize, vectorstart } = biw;

    let mut a = blocksize;
    while a < vectorstart {
        let addr = decode_address(p, a);
        let vi = vectorstart + (a - blocksize);
        a += addr.words;
        if vi >= WORDS_PER_PHASE || !p.is_hard(vi) || !(a - addr.words..a).all(|w| p.is_hard(w)) {
            continue;
        }
        let vec = p.word(vi);
        if vec == 0 || !addr.ok || !validate_mot_checksum(vec) {
            continue;
        }
        let vtype = get_value(4, 3, vec);
        if vtype == 3 {
            let (text, errs) = decode_numeric(p, vec, &addr, vi);
            if !text.is_empty() {
                let e = addr.errs + p.errs(vi) + errs;
                emit_page(ctx, addr.ric, PageKind::Numeric, text, e, false, ctx.mode);
            }
        } else if vtype == 5 {
            decode_alpha(p, vec, &addr, vi, ctx);
        }
        // vtype 1 (short instruction / temp address) and others are ignored.
    }
}

struct Addr {
    ric: u64,
    words: usize,
    ok: bool,
    errs: u32,
}

#[derive(PartialEq, Clone, Copy)]
enum St {
    Idle,
    Short,
    Long1,
    Long2,
    Long3,
    Long4,
    Special,
}

/// flexaddress::getShortType - classify a 21-bit address value.
fn short_type(v: u32) -> St {
    if v == 0x1fffff {
        St::Idle
    } else if v >= 0x1f7fff {
        St::Long2
    } else if v >= 0x1f0001 {
        St::Special // reserved/operator/temp/network/info
    } else if v >= 0x1e8001 {
        St::Long4
    } else if v >= 0x1e0001 {
        St::Long3
    } else if v >= 0x008001 {
        St::Short
    } else if v >= 0x000001 {
        St::Long1
    } else {
        St::Idle
    }
}

/// flexaddress::decodeWord - short (1 word) or long-1-2 (2 words) RIC.
fn decode_address(p: &Phase, a: usize) -> Addr {
    let v0 = swap32(p.word(a) & 0xffff_f800);
    let t0 = short_type(v0);
    if t0 == St::Long3 || t0 == St::Long4 {
        return Addr { ric: 0, words: 1, ok: false, errs: 0 };
    }
    if t0 == St::Long1 || t0 == St::Long2 {
        let v1 = swap32(p.word(a + 1) & 0xffff_f800);
        let t1 = short_type(v1);
        // Only the common long-1-2 form is fully specified by the reference
        // decoder. (jjwbruijn's decodeWord adds `v0 + 1`, but inverting its own
        // encode side, and cross-checking multimon-ng, gives `v0 - 1`.)
        if t0 == St::Long1 && t1 == St::Long2 {
            let ric = (2097151i64 - v1 as i64) * 32768 + 2068481 + v0 as i64 - 1;
            return Addr {
                ric: ric as u64,
                words: 2,
                ok: p.is_ok(a) && p.is_ok(a + 1),
                errs: p.errs(a) + p.errs(a + 1),
            };
        }
        // 1-3 / 1-4 / 2-3 consume two words but their arithmetic is unspecified.
        return Addr { ric: 0, words: 2, ok: false, errs: 0 };
    }
    let mut ric = v0 as i64;
    if t0 == St::Short {
        ric -= 32768;
    }
    Addr { ric: ric.max(0) as u64, words: 1, ok: p.is_ok(a) && ric > 0, errs: p.errs(a) }
}

/// Numeric message: 4-bit chars with the FLEX bit-carry across words.
fn decode_numeric(p: &Phase, vec: u32, addr: &Addr, vi: usize) -> (String, u32) {
    let mut blockstart = get_value(7, 7, vec) as usize;
    let mut blocklength = 1 + get_value(14, 3, vec) as usize;
    // firstnumword location depends on address length.
    let first_idx;
    if addr.words == 1 {
        first_idx = blockstart;
        blockstart += 1;
        if blocklength > 0 {
            blocklength -= 1;
        }
    } else {
        first_idx = vi + 1;
    }
    let fw = p.word(first_idx);
    let mut errs = p.errs(first_idx);
    let mut nibs: Vec<u32> = vec![get_value(2, 4, fw), get_value(6, 4, fw), get_value(10, 4, fw), get_value(14, 4, fw)];
    let mut rem = get_value(18, 3, fw);
    let mut remc: i32 = 1;
    for n in 0..blocklength {
        let idx = blockstart + n;
        if idx >= WORDS_PER_PHASE {
            break;
        }
        let tw = p.word(idx);
        errs += p.errs(idx);
        let p2 = get_value(0, remc as u32, tw);
        rem |= (p2 << (4 - remc)) & 0x0f;
        nibs.push(rem);
        let mut bc = remc;
        while bc < 18 {
            nibs.push(get_value(bc as u32, 4, tw));
            bc += 4;
        }
        rem = if bc < 21 { get_value(bc as u32, (21 - bc) as u32, tw) } else { 0 };
        remc = 4 - (21 - bc);
    }
    let s: String = nibs.iter().map(|&x| num_char(x)).collect();
    (s.trim_end().to_string(), errs)
}

/// Alpha message (flexdatablock::decodeAlpha + flexmsg::addAlphaWords). The first
/// block word carries fragment/message-number info; a fragmentno of 3 starts a
/// new message, otherwise it continues an incomplete one found by (ric,
/// messageno). Text is 3x7-bit chars/word after the info word; the very first
/// char of a first fragment is the signature and is skipped; chars <= 0x03 are
/// padding.
fn decode_alpha(p: &Phase, vec: u32, addr: &Addr, vi: usize, ctx: &mut Ctx) {
    let mut blockstart = get_value(7, 7, vec) as usize;
    let blocklength = get_value(14, 7, vec) as i32;
    // Locate the fragment-info word and the first text word.
    let info_idx;
    if addr.words == 1 {
        info_idx = blockstart;
        blockstart += 1; // text (incl. signature) begins after the info word
    } else {
        info_idx = vi + 1;
    }
    if info_idx >= WORDS_PER_PHASE || !p.is_ok(info_idx) {
        return;
    }
    let firstword = p.word(info_idx);
    let continued = get_value(10, 1, firstword);
    let fragmentno = get_value(11, 2, firstword);
    let messageno = get_value(13, 6, firstword);

    let key = (addr.ric, messageno);
    let mut chars: Vec<i32>;
    let mut errors = addr.errs + p.errs(vi) + p.errs(info_idx);
    if fragmentno == 3 {
        chars = Vec::new();
    } else {
        match ctx.pending.iter().position(|(k, _)| *k == key) {
            Some(i) => {
                let (_, prev) = ctx.pending.remove(i);
                chars = prev.chars;
                errors += prev.errors;
            }
            None => chars = Vec::new(),
        }
    }
    errors += add_alpha_words(p, fragmentno, blockstart, blocklength, &mut chars);

    if continued != 0 {
        let pend = Pend { chars, address: addr.ric, mode: ctx.mode, frame_last: ctx.frame, errors };
        match ctx.pending.iter().position(|(k, _)| *k == key) {
            Some(i) => ctx.pending[i].1 = pend, // JS Map.set keeps the slot
            None => ctx.pending.push((key, pend)),
        }
    } else {
        let text = chars_to_text(&chars);
        emit_page(ctx, addr.ric, PageKind::Alpha, text, errors, false, ctx.mode);
    }
}

/// flexmsg::addAlphaWords - append this fragment's characters to `chars`.
fn add_alpha_words(p: &Phase, fragmentno: u32, blockstart: usize, blocklength: i32, chars: &mut Vec<i32>) -> u32 {
    let count = blocklength - 1; // one word was the fragment-info word
    let mut skip_first = fragmentno == 3; // first char of a first fragment is the signature
    let mut errs = 0;
    for c in 0..count.max(0) as usize {
        let idx = blockstart + c;
        if idx >= WORDS_PER_PHASE {
            break;
        }
        if !p.is_ok(idx) {
            chars.push(-1); // lost word -> marker
            skip_first = false;
            continue;
        }
        let word = p.word(idx);
        errs += p.errs(idx);
        let triplet = [get_value(0, 7, word), get_value(7, 7, word), get_value(14, 7, word)];
        for (t, &ch) in triplet.iter().enumerate() {
            if t == 0 && skip_first {
                continue;
            }
            if ch > 0x03 {
                chars.push(ch as i32);
            }
        }
        skip_first = false;
    }
    errs
}

/// Render collected 7-bit chars; -1 is a lost-word marker.
fn chars_to_text(chars: &[i32]) -> String {
    let mut out = String::new();
    for &c in chars {
        if c == -1 {
            out.push('\u{2592}');
        } else if c == 0x0a || c == 0x0d {
            out.push('\n');
        } else if (0x20..0x7f).contains(&c) {
            out.push(c as u8 as char);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Symbol history, sync search, frames.
// ---------------------------------------------------------------------------

#[derive(Default)]
struct Hist {
    base: usize,
    bits: Vec<u8>,
    soft: Vec<f32>,
    inst: Vec<f64>,
}

impl Hist {
    fn len(&self) -> usize {
        self.base + self.bits.len()
    }
    fn push(&mut self, s: &Sym) {
        // flexOTA's demodSoft inverts the 2-FSK bits (that capture's polarity).
        self.bits.push(1 - s.bit);
        self.soft.push(s.soft);
        self.inst.push(s.instant);
    }
    fn drain_to(&mut self, abs: usize) {
        if abs > self.base + 4096 {
            let n = abs - self.base;
            self.bits.drain(..n);
            self.soft.drain(..n);
            self.inst.drain(..n);
            self.base = abs;
        }
    }
    fn read16(&self, at: usize) -> u32 {
        let mut w = 0u32;
        for k in 0..16 {
            let b = self.bits.get(at + k - self.base).copied().unwrap_or(0);
            w = (w << 1) | b as u32;
        }
        w
    }
}

/// The input (polarity applied) by absolute sample index: the data symbols are
/// sampled from it at their own rate, timed from the sync.
#[derive(Default)]
struct Raw {
    base: usize,
    v: Vec<f32>,
}

impl Raw {
    fn len(&self) -> usize {
        self.base + self.v.len()
    }

    /// The input around `t` (a sample index), over +-`half` samples; 0 outside.
    fn at(&self, t: f64, half: isize) -> f32 {
        let q = (t + 0.5).floor() as isize;
        let (mut acc, mut n) = (0.0f32, 0);
        for i in q - half..=q + half {
            if i >= self.base as isize && (i as usize) < self.len() {
                acc += self.v[i as usize - self.base];
                n += 1;
            }
        }
        if n > 0 { acc / n as f32 } else { 0.0 }
    }

    fn drain_to(&mut self, abs: usize) {
        if abs > self.base + 16384 {
            let n = (abs - self.base).min(self.v.len());
            self.v.drain(..n);
            self.base += n;
        }
    }

    /// `n` symbols of `sps` samples from `t` (the first one's centre), centred on
    /// `center`. The clock follows the signal's transitions, a little at a time,
    /// taking only those that cross mid-symbol: in 2-level FSK every one, in 4-level
    /// those between opposite outer levels (one from an inner level crosses early).
    fn symbols(&self, t: f64, sps: f64, n: usize, center: f32, rail: f32, fsk: u32) -> Vec<f32> {
        let half = ((sps * 0.2).round() as isize).max(1);
        let outer = rail * 2.0 / 3.0;
        let mut out = Vec::with_capacity(n);
        let mut t = t;
        let mut prev: Option<(f32, f64)> = None;
        for _ in 0..n {
            let v = self.at(t, half) - center;
            if let Some((pv, pt)) = prev {
                let trusted = pv.signum() != v.signum() && (fsk == 2 || (pv.abs() > outer && v.abs() > outer));
                if trusted {
                    if let Some(c) = self.crossing(pt, t, center) {
                        let err = c - (pt + t) / 2.0;
                        t += CLOCK_GAIN * err;
                    }
                }
            }
            out.push(v);
            prev = Some((v, t));
            t += sps;
        }
        out
    }

    /// Where the input crosses `center` between samples `a` and `b`, interpolated.
    fn crossing(&self, a: f64, b: f64, center: f32) -> Option<f64> {
        let (i0, i1) = ((a.ceil() as usize).max(self.base + 1), (b.floor() as usize).min(self.len().saturating_sub(1)));
        let at = |i: usize| self.v[i - self.base] - center;
        for i in i0..=i1 {
            let (x, y) = (at(i - 1), at(i));
            if x.signum() != y.signum() && x != y {
                return Some((i - 1) as f64 + (x / (x - y)) as f64);
            }
        }
        None
    }
}

struct Frame {
    pos: usize, // absolute symbol index in the 1600 stream where Sync 1 starts
    mode: usize,
    center: f32,
    /// The sync's swing either side of `center`.
    rail: f32,
    /// The sample instant of Sync 1's first symbol.
    t0: f64,
}

/// 1600-baud stream state + sync search.
struct Sync1 {
    h: Hist,
    next_i: usize,
    last_sync_len: Option<usize>,
    frames: VecDeque<Frame>,
    locked: bool,
}

impl Sync1 {
    fn on_symbol(&mut self, s: &Sym) -> bool {
        self.h.push(s);
        let n = self.h.len();
        while self.next_i + 64 <= n {
            let i = self.next_i;
            self.next_i += 1;
            // Sync 1: A, the marker A6C6 AAAA, then A's complement; the other
            // polarity reads the complements, so it doesn't match too.
            let marker = (self.h.read16(i + 16) << 16) | self.h.read16(i + 32);
            if (marker ^ 0xa6c6_aaaa).count_ones() > SYNC_ERRORS {
                continue;
            }
            let (a, not_a) = (self.h.read16(i), self.h.read16(i + 48));
            let off = |m: &Mode| (a ^ m.a).count_ones() + (not_a ^ (!m.a & 0xffff)).count_ones();
            let Some(m) = (0..MODES.len()).min_by_key(|&k| off(&MODES[k])).filter(|&k| off(&MODES[k]) <= SYNC_ERRORS) else { continue };
            // Rails of the 2-FSK sync words give the centre and the swing.
            let mut v: Vec<f32> = self.h.soft[i - self.h.base..i - self.h.base + 64].to_vec();
            v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let (lo, hi) = (v[6], v[57]);
            let t0 = self.h.inst[i - self.h.base];
            self.frames.push_back(Frame { pos: i, mode: m, center: (lo + hi) / 2.0, rail: (hi - lo) / 2.0, t0 });
            self.next_i = i + 64;
            self.last_sync_len = Some(n);
        }
        self.locked = match self.last_sync_len {
            Some(l) => n.saturating_sub(l) < LOCK_SYMS,
            None => false,
        };
        self.locked
    }
}

/// One signal polarity's receive chain.
struct Chain {
    sign: f32,
    sample_rate: f64,
    s1: Slicer,
    a: Sync1,
    raw: Raw,
    frame_no: u32,
    fed: usize,
    /// Per-mode, per-delta alignment scores summed over frames (the original's
    /// "global" delta, accumulated online). Survives `reset`.
    delta_sums: [[i64; 41]; 4],
    pending: Vec<((u64, u32), Pend)>,
    out: Vec<Page>,
}

impl Chain {
    fn new(sample_rate: f64, sign: f32) -> Self {
        let mut c = Chain {
            sign,
            sample_rate,
            s1: Slicer::new(sample_rate, 1600.0),
            a: Sync1 { h: Hist::default(), next_i: 0, last_sync_len: None, frames: VecDeque::new(), locked: false },
            raw: Raw::default(),
            frame_no: 0,
            fed: 0,
            delta_sums: [[0; 41]; 4],
            pending: Vec::new(),
            out: Vec::new(),
        };
        c.reset();
        c
    }

    fn reset(&mut self) {
        self.s1 = Slicer::new(self.sample_rate, 1600.0);
        self.a = Sync1 { h: Hist::default(), next_i: 0, last_sync_len: None, frames: VecDeque::new(), locked: false };
        self.raw = Raw::default();
        self.frame_no = 0;
        self.fed = 0;
        self.pending.clear();
    }

    fn push(&mut self, samples: &[f32]) {
        let neg: Vec<f32>;
        let input = if self.sign < 0.0 {
            neg = samples.iter().map(|v| -v).collect();
            &neg[..]
        } else {
            samples
        };
        self.raw.v.extend_from_slice(input);
        let Chain { s1, a, .. } = self;
        s1.feed(input, &mut |s| a.on_symbol(&s));
        self.fed += input.len();
        self.drain_frames(false);
    }

    fn finish(&mut self) {
        {
            let Chain { s1, a, .. } = self;
            s1.finish(&mut |s| a.on_symbol(&s));
        }
        self.drain_frames(true);
        // Flush any alpha fragments that never saw their final continuation.
        let pend = std::mem::take(&mut self.pending);
        for (_, p) in pend {
            self.emit_partial(p);
        }
    }

    fn emit_partial(&mut self, p: Pend) {
        let mut text = chars_to_text(&p.chars);
        text.push_str(" \u{22ef}");
        self.out.push(Page {
            protocol: Protocol::Flex,
            baud: p.mode.baud,
            address: p.address,
            function: None,
            kind: PageKind::Alpha,
            text,
            errors: p.errors,
            mode: Some(p.mode.name),
            frame: Some(p.frame_last),
            partial: true,
        });
    }

    /// Decode every frame whose data has arrived (all of them when `finish`).
    fn drain_frames(&mut self, finish: bool) {
        while let Some(f) = self.a.frames.front() {
            let mode: &'static Mode = &MODES[f.mode];
            let data_syms = BITS_PER_PHASE * mode.mux / if mode.fsk == 2 { 1 } else { 2 };
            // The data starts DATA_OFFSET 1600-baud symbols after Sync 1, at the mode's
            // own symbol rate: timed from the sync, not by a second slicer (whose
            // re-anchoring on every crossing walks on 4-level data).
            let (sps1, sps) = (self.sample_rate / 1600.0, self.sample_rate / mode.rate as f64);
            let t_data = f.t0 - sps1 / 2.0 + DATA_OFFSET as f64 * sps1 + sps / 2.0;
            let t_first = t_data - MARGIN as f64 * sps;
            let n = data_syms + 2 * MARGIN;
            if (self.raw.len() as f64) < t_first + (n as f64 + 1.0) * sps + sps && !finish {
                break;
            }
            let (center, rail, fmode) = (f.center, f.rail, f.mode);
            self.a.frames.pop_front();
            if rail > 0.0 {
                self.decode_frame(t_first, sps, center, rail, mode, fmode);
            }
            self.frame_no += 1;
        }
        self.trim();
    }

    fn decode_frame(&mut self, t_first: f64, sps: f64, center: f32, rail: f32, mode: &'static Mode, mode_idx: usize) {
        let levels = (mode.fsk == 4).then(|| levels_of(rail));
        // The clock's phase at the start: the one whose frame structure decodes best.
        let n = BITS_PER_PHASE * mode.mux / if mode.fsk == 2 { 1 } else { 2 } + 2 * MARGIN;
        let mut wins: Vec<(OffsetScore, Win)> = PHASES
            .iter()
            .map(|&ph| {
                let soft = self.raw.symbols(t_first + ph * sps, sps, n, center, rail, mode.fsk);
                // A data bit 1 is the higher frequency (in 4-level FSK too: GRAY), where
                // Sync 1, as matched, has its 1s low.
                let win = Win { start: 0, bits: soft.iter().map(|&v| (v > 0.0) as u8).collect(), soft };
                // (Its best over every start tried: the data may start a little off.)
                let best = (-20isize..=20).map(|d| score_offset(&win, (MARGIN as isize + d) as usize, mode, levels)).max_by_key(|o| (o.score / 100, o.valid, o.score));
                (best.unwrap_or(OffsetScore { score: 0, valid: 0 }), win)
            })
            .collect();
        // (The structure found first, then words that decode: the small tie-break term
        // in the score mustn't outvote a phase whose words all decode.)
        let rank = |o: &OffsetScore| (o.score / 100, o.valid, o.score);
        wins.sort_by(|a, b| rank(&b.0).cmp(&rank(&a.0)));
        let win = &wins[0].1;
        let base = MARGIN;
        // Score every candidate data start; the per-mode delta is the one that
        // aligns the structure across all the frames seen so far.
        let mut sc = [OffsetScore { score: 0, valid: 0 }; 41];
        for (k, delta) in (-20isize..=20).enumerate() {
            let off = base as isize + delta;
            if off < win.start as isize {
                continue;
            }
            sc[k] = score_offset(win, off as usize, mode, levels);
            self.delta_sums[mode_idx][k] += sc[k].score;
        }
        let mut g = 0isize;
        let mut best_sum = -1i64;
        for (k, delta) in (-20isize..=20).enumerate() {
            if self.delta_sums[mode_idx][k] > best_sum {
                best_sum = self.delta_sums[mode_idx][k];
                g = delta;
            }
        }
        // Refine locally (baud jitter).
        let mut best: Option<(OffsetScore, usize)> = None;
        for delta in (g - 3)..=(g + 3) {
            let off = base as isize + delta;
            if off < 0 || off < win.start as isize {
                continue;
            }
            let e = if (-20..=20).contains(&delta) { sc[(delta + 20) as usize] } else { score_offset(win, off as usize, mode, levels) };
            let better = match &best {
                None => true,
                Some((b, _)) => e.score > b.score || (e.score == b.score && e.valid > b.valid),
            };
            if better {
                best = Some((e, off as usize));
            }
        }
        if let Some((_, off)) = best {
            // Final decode at the chosen offset uses soft-decision BCH (Chase-2).
            let data_syms = BITS_PER_PHASE * mode.mux / if mode.fsk == 2 { 1 } else { 2 };
            let s = build_stream(win, off, data_syms, mode, levels, true);
            let phases = deinterleave(&s.bits, mode.mux, Some(&s.rel));
            let Chain { out, pending, frame_no, .. } = self;
            let mut ctx = Ctx { mode, frame: *frame_no, out, pending };
            for p in &phases {
                parse_phase(p, &mut ctx);
            }
            // Bounded memory: fragments that never completed.
            let now = *frame_no;
            let mut i = 0;
            let mut expired = Vec::new();
            while i < pending.len() {
                if now.saturating_sub(pending[i].1.frame_last) > PENDING_FRAMES {
                    expired.push(pending.remove(i).1);
                } else {
                    i += 1;
                }
            }
            for p in expired {
                self.emit_partial(p);
            }
        }
    }

    fn trim(&mut self) {
        let keep1 = match self.a.frames.front() {
            Some(f) => f.pos.saturating_sub(8),
            None => self.a.next_i.saturating_sub(8),
        }
        .min(self.a.next_i.saturating_sub(8));
        // The input from a little before the earliest frame still to decode (or the
        // last sync search position) on.
        let from = match self.a.frames.front() {
            Some(f) => f.t0,
            None => self.a.h.inst.get(self.a.next_i.saturating_sub(self.a.h.base)).copied().unwrap_or(self.raw.len() as f64),
        };
        self.a.h.drain_to(keep1);
        self.raw.drain_to((from - 2000.0).max(0.0) as usize);
    }
}

/// Streaming FLEX decoder.
pub struct Flex {
    chains: [Chain; 2],
    seen: HashSet<String>,
    order: VecDeque<String>,
}

impl Flex {
    pub fn new(sample_rate: f64) -> Self {
        Flex { chains: [Chain::new(sample_rate, 1.0), Chain::new(sample_rate, -1.0)], seen: HashSet::new(), order: VecDeque::new() }
    }

    /// Feed samples (FM discriminator audio, any consistent scale); decoded pages
    /// are appended to `out`.
    pub fn push(&mut self, samples: &[f32], out: &mut Vec<Page>) {
        for c in &mut self.chains {
            c.push(samples);
        }
        self.collect(out);
    }

    /// The transmission ended: decode what arrived, emit anything pending, reset.
    pub fn flush(&mut self, out: &mut Vec<Page>) {
        for c in &mut self.chains {
            c.finish();
        }
        self.collect(out);
        for c in &mut self.chains {
            c.reset();
        }
        self.seen.clear();
        self.order.clear();
    }

    fn collect(&mut self, out: &mut Vec<Page>) {
        for c in &mut self.chains {
            for p in std::mem::take(&mut c.out) {
                let key = format!("{}|{}", p.address, p.text);
                if p.text.is_empty() || !self.seen.insert(key.clone()) {
                    continue;
                }
                self.order.push_back(key);
                if self.order.len() > DEDUP_KEEP {
                    if let Some(old) = self.order.pop_front() {
                        self.seen.remove(&old);
                    }
                }
                out.push(p);
            }
        }
    }
}

#[cfg(test)]
mod tests;
