//! POCSAG pager decoder (512/1200/2400 baud 2-FSK), streaming. Port of
//! `pocsag.ts`: find the sync codeword (<= 2 bit errors), read batches of 16
//! BCH(31,21) codewords, parse address + numeric/alphanumeric content. Character
//! maps, bit orders and the sync/idle codewords follow multimon-ng, as the
//! original does.
//!
//! Streaming changes relative to the original (which takes a whole bitstream):
//! - The original tries every baud over the whole recording and keeps the one with
//!   the most records/syncs, and tries both bit polarities and keeps the one with
//!   more records. Here all three bauds run in parallel (one slicer each, two
//!   polarity decoders per slicer) and a page is emitted only from the *leading*
//!   candidate: most syncs found so far, ties broken by most BCH-valid codewords
//!   decoded, then by order. A candidate that is not leading has its pages
//!   dropped, so the same page is never emitted from two candidates.
//! - Consecutive identical pages (same address, text and kind) are dropped, as
//!   `dedupe` does; the memory of the previous page resets on `flush`.
//! - A message that runs past the end of a batch continues into the next batch
//!   when that batch's sync follows immediately. The original calls
//!   `finishPending` after *every* batch, which truncates any message longer than
//!   one batch (about 2 codewords of address plus text) and drops the rest. See
//!   `CONTINUE_ACROSS_BATCHES`.

use crate::bch::bch_decode;
use crate::slicer::Slicer;
use crate::{Page, PageKind, Protocol};

const SYNC: u32 = 0x7cd2_15d8; // batch sync codeword
const IDLE: u32 = 0x7a89_c197; // idle codeword

/// POCSAG numeric character set, indexed by the (bit-reversed) 4-bit nibble.
const NUMERIC: &[u8; 16] = b"0123456789*U -)(";

const POCSAG_BAUDS: [u32; 3] = [512, 1200, 2400];

/// The original truncates a message at every batch boundary (`finishPending`
/// after each `parseBatch`). With this true, a message continues across batches
/// when the next batch's sync is exactly where the previous batch ended. Set to
/// false for the original's behaviour.
const CONTINUE_ACROSS_BATCHES: bool = true;

/// Bits after a batch with no sync before a decoder stops asking its slicer to
/// stay locked (two batches).
const LOCK_HOLD_BITS: usize = 2 * 544;

fn hamming32(a: u32, b: u32) -> u32 {
    (a ^ b).count_ones()
}

struct Pending {
    address: u64,
    func: u8,
    bits: Vec<u8>, // the 20 data bits of each message codeword, in order
    errors: u32,
}

enum State {
    Hunt,
    /// A sync was found; the batch's codewords start at this absolute bit index.
    Batch(usize),
}

/// Decodes one polarity of one slicer's bit stream.
struct Decoder {
    baud: u32,
    invert: bool,
    bits: Vec<u8>,
    base: usize,
    scan: usize,
    state: State,
    pending: Option<Pending>,
    /// Absolute bit index where the previous batch ended (a continuation sync is
    /// expected exactly here).
    cont_end: usize,
    last_sync_end: Option<usize>,
    syncs: u32,
    ok_words: u64,
    pages: Vec<Page>,
}

impl Decoder {
    fn new(baud: u32, invert: bool) -> Self {
        Decoder {
            baud,
            invert,
            bits: Vec::new(),
            base: 0,
            scan: 0,
            state: State::Hunt,
            pending: None,
            cont_end: 0,
            last_sync_end: None,
            syncs: 0,
            ok_words: 0,
            pages: Vec::new(),
        }
    }

    fn end(&self) -> usize {
        self.base + self.bits.len()
    }

    fn read_word(&self, at: usize) -> u32 {
        let mut w = 0u32;
        for b in 0..32 {
            let bit = self.bits.get(at + b - self.base).copied().unwrap_or(0);
            w = (w << 1) | bit as u32;
        }
        w
    }

    fn wants_lock(&self) -> bool {
        match self.state {
            State::Batch(_) => true,
            State::Hunt => match self.last_sync_end {
                Some(e) => self.end().saturating_sub(e) < LOCK_HOLD_BITS,
                None => false,
            },
        }
    }

    fn push_bit(&mut self, b: u8) {
        self.bits.push(if self.invert { 1 - b } else { b });
        self.advance(false);
        // Bounded memory: nothing before the scan point / batch start is needed
        // (the continuation re-scan looks back at most 16 bits from a batch end,
        // and a batch's own codewords are read before it is dropped).
        let keep = match self.state {
            State::Hunt => self.scan,
            State::Batch(s) => s,
        };
        if keep > self.base + 4096 {
            let drop = keep - self.base - 64;
            self.bits.drain(..drop);
            self.base += drop;
        }
    }

    /// Run the state machine as far as the bits received allow. At `last` (the
    /// transmission ended) a partial batch is decoded from the whole codewords
    /// present, as the original does for a short capture.
    fn advance(&mut self, last: bool) {
        loop {
            match self.state {
                State::Hunt => {
                    let mut found = None;
                    while self.scan + 32 <= self.end() {
                        let i = self.scan;
                        if self.pending.is_some() && i > self.cont_end {
                            self.finish_pending();
                        }
                        if hamming32(self.read_word(i), SYNC) <= 2 {
                            found = Some(i);
                            break;
                        }
                        self.scan += 1;
                    }
                    match found {
                        Some(i) => {
                            self.syncs += 1;
                            if !(CONTINUE_ACROSS_BATCHES && i == self.cont_end) {
                                self.finish_pending();
                            }
                            self.state = State::Batch(i + 32);
                        }
                        None => {
                            if last {
                                self.finish_pending();
                            }
                            return;
                        }
                    }
                }
                State::Batch(start) => {
                    let avail = (self.end() - start) / 32;
                    if avail < 16 && !(last && avail >= 1) {
                        if last {
                            self.finish_pending();
                        }
                        return;
                    }
                    let count = avail.min(16);
                    let mut words = [(0u32, 0i32); 16];
                    for c in 0..count {
                        let dec = bch_decode(self.read_word(start + c * 32));
                        if dec.ok {
                            self.ok_words += 1;
                            words[c] = (dec.word, dec.corrected);
                        }
                    }
                    self.parse_batch(&words);
                    let end = start + count * 32;
                    if !CONTINUE_ACROSS_BATCHES {
                        self.finish_pending();
                    }
                    self.cont_end = end;
                    self.last_sync_end = Some(end);
                    // Next batch begins after this one; re-sync in case of a gap.
                    self.scan = (end.saturating_sub(16)).max(self.base);
                    self.state = State::Hunt;
                }
            }
        }
    }

    fn parse_batch(&mut self, words: &[(u32, i32); 16]) {
        for c in 0..16 {
            let (word, corr) = words[c];
            if word == 0 || word == IDLE {
                self.finish_pending();
                continue;
            }
            let is_message = (word >> 31) & 1 != 0;
            if !is_message {
                // Address codeword: flush the previous message and start a new one.
                self.finish_pending();
                let addr18 = ((word >> 13) & 0x3ffff) as u64;
                let func = ((word >> 11) & 3) as u8;
                let frame = (c >> 1) as u64; // two codewords per frame -> frame position 0..7
                self.pending = Some(Pending {
                    address: addr18 * 8 + frame,
                    func,
                    bits: Vec::new(),
                    errors: corr.max(0) as u32,
                });
            } else if let Some(p) = self.pending.as_mut() {
                // Message codeword: append its 20 data bits (bits 30..11).
                let data = (word >> 11) & 0xfffff;
                for b in (0..20).rev() {
                    p.bits.push(((data >> b) & 1) as u8);
                }
                p.errors += corr.max(0) as u32;
            }
        }
    }

    fn finish_pending(&mut self) {
        let Some(p) = self.pending.take() else { return };
        let mk = |kind, text: String| Page {
            protocol: Protocol::Pocsag,
            baud: self.baud,
            address: p.address,
            function: Some(p.func),
            kind,
            text,
            errors: p.errors,
            mode: None,
            frame: None,
            partial: false,
        };
        let page = if p.bits.is_empty() {
            mk(PageKind::Tone, String::new())
        } else {
            let numeric = decode_numeric(&p.bits);
            let alpha = decode_alpha(&p.bits);
            // Prefer alpha when it looks like printable text, else numeric: the
            // function bits hint at the type but aren't reliable across systems.
            let printable = alpha.bytes().filter(|&c| (0x20..=0x7e).contains(&c)).count();
            if printable as f64 >= alpha.len() as f64 * 0.8 && alpha.bytes().any(|c| c.is_ascii_alphabetic()) {
                mk(PageKind::Alpha, alpha)
            } else {
                mk(PageKind::Numeric, numeric)
            }
        };
        self.pages.push(page);
    }
}

/// Numeric: 4-bit nibbles, each bit-reversed, mapped through NUMERIC.
fn decode_numeric(bits: &[u8]) -> String {
    let mut s = String::new();
    let mut i = 0;
    while i + 4 <= bits.len() {
        let nib = (bits[i] << 3) | (bits[i + 1] << 2) | (bits[i + 2] << 1) | bits[i + 3];
        let rev = ((nib & 1) << 3) | ((nib & 2) << 1) | ((nib & 4) >> 1) | ((nib & 8) >> 3);
        s.push(NUMERIC[rev as usize] as char);
        i += 4;
    }
    s.trim_end_matches(|c: char| c.is_whitespace()).to_string()
}

/// Alpha: 7-bit characters, LSB-first within each character.
fn decode_alpha(bits: &[u8]) -> String {
    let mut s = String::new();
    let mut i = 0;
    while i + 7 <= bits.len() {
        let mut ch = 0u8;
        for b in 0..7 {
            ch |= bits[i + b] << b;
        }
        if ch == 0 {
            break; // NUL padding
        }
        s.push(ch as char);
        i += 7;
    }
    s
}

struct Cand {
    slicer: Slicer,
    normal: Decoder,
    inverted: Decoder,
}

/// Streaming POCSAG decoder.
pub struct Pocsag {
    sample_rate: f64,
    cands: Vec<Cand>,
    last: Option<(u64, String, PageKind)>,
}

impl Pocsag {
    pub fn new(sample_rate: f64) -> Self {
        let mut p = Pocsag { sample_rate, cands: Vec::new(), last: None };
        p.reset();
        p
    }

    fn reset(&mut self) {
        self.cands = POCSAG_BAUDS
            .iter()
            .filter(|&&b| self.sample_rate / b as f64 >= 2.0)
            .map(|&baud| Cand {
                slicer: Slicer::new(self.sample_rate, baud as f64),
                normal: Decoder::new(baud, false),
                inverted: Decoder::new(baud, true),
            })
            .collect();
        self.last = None;
    }

    /// Feed samples (FM discriminator audio, any consistent scale); decoded pages
    /// are appended to `out`.
    pub fn push(&mut self, samples: &[f32], out: &mut Vec<Page>) {
        for c in &mut self.cands {
            let Cand { slicer, normal, inverted } = c;
            slicer.feed(samples, &mut |s| {
                normal.push_bit(s.bit);
                inverted.push_bit(s.bit);
                normal.wants_lock() || inverted.wants_lock()
            });
        }
        self.collect(out);
    }

    /// The transmission ended: emit anything pending, reset.
    pub fn flush(&mut self, out: &mut Vec<Page>) {
        for c in &mut self.cands {
            let Cand { slicer, normal, inverted } = c;
            slicer.finish(&mut |s| {
                normal.push_bit(s.bit);
                inverted.push_bit(s.bit);
                normal.wants_lock() || inverted.wants_lock()
            });
            normal.advance(true);
            inverted.advance(true);
        }
        self.collect(out);
        self.reset();
    }

    /// The leading candidate so far as (baud, inverted polarity, batch syncs).
    pub fn lock(&self) -> Option<(u32, bool, u32)> {
        let (ci, inv) = self.leader()?;
        let d = if inv { &self.cands[ci].inverted } else { &self.cands[ci].normal };
        if d.syncs == 0 { None } else { Some((d.baud, inv, d.syncs)) }
    }

    /// Index of the leading decoder: (candidate, inverted).
    fn leader(&self) -> Option<(usize, bool)> {
        let mut best: Option<((u32, u64), (usize, bool))> = None;
        for (i, c) in self.cands.iter().enumerate() {
            for (inv, d) in [(false, &c.normal), (true, &c.inverted)] {
                let key = (d.syncs, d.ok_words);
                if best.as_ref().is_none_or(|(k, _)| key > *k) {
                    best = Some((key, (i, inv)));
                }
            }
        }
        best.map(|(_, v)| v)
    }

    fn collect(&mut self, out: &mut Vec<Page>) {
        let lead = self.leader();
        for (i, c) in self.cands.iter_mut().enumerate() {
            for (inv, d) in [(false, &mut c.normal), (true, &mut c.inverted)] {
                let pages = std::mem::take(&mut d.pages);
                if lead != Some((i, inv)) {
                    continue;
                }
                for p in pages {
                    let key = (p.address, p.text.clone(), p.kind);
                    if self.last.as_ref() == Some(&key) {
                        continue; // consecutive duplicate
                    }
                    self.last = Some(key);
                    out.push(p);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Encoder: test/loopback side only (pocsag.ts `encodePocsagAlpha`).
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests;

#[cfg(test)]
pub(crate) mod enc {
    use super::*;
    use crate::bch::bch_encode;

    /// Encode one alphanumeric message into a POCSAG bitstream (preamble + one
    /// batch).
    pub fn encode_alpha(address: u64, func: u32, text: &str) -> Vec<u8> {
        let addr18 = ((address / 8) & 0x3ffff) as u32;
        let frame = (address % 8) as usize;
        let mut words = [IDLE; 16];
        words[frame * 2] = bch_encode((addr18 << 2) | func);
        let mut mbits: Vec<u8> = Vec::new();
        for ch in text.chars() {
            for b in 0..7 {
                mbits.push(((ch as u32 >> b) & 1) as u8);
            }
        }
        let mut slot = frame * 2 + 1;
        let mut i = 0;
        while i < mbits.len() && slot < 16 {
            let mut data = 0u32;
            for b in 0..20 {
                data = (data << 1) | mbits.get(i + b).copied().unwrap_or(0) as u32;
            }
            words[slot] = bch_encode((0x100000 | data) & 0x1fffff);
            i += 20;
            slot += 1;
        }
        let mut out: Vec<u8> = (0..64).map(|k| (k & 1) as u8).collect();
        push_word(&mut out, SYNC);
        for w in words {
            push_word(&mut out, w);
        }
        out
    }

    /// A longer message spanning several batches: each batch starts with its own
    /// sync; the address sits at its frame in the first batch and the message
    /// codewords fill the rest, continuing from slot 0 of the next batch.
    pub fn encode_alpha_long(address: u64, func: u32, text: &str) -> Vec<u8> {
        let addr18 = ((address / 8) & 0x3ffff) as u32;
        let frame = (address % 8) as usize;
        let mut mbits: Vec<u8> = Vec::new();
        for ch in text.chars() {
            for b in 0..7 {
                mbits.push(((ch as u32 >> b) & 1) as u8);
            }
        }
        let mut cws: Vec<u32> = Vec::new();
        let mut i = 0;
        while i < mbits.len() {
            let mut data = 0u32;
            for b in 0..20 {
                data = (data << 1) | mbits.get(i + b).copied().unwrap_or(0) as u32;
            }
            cws.push(bch_encode((0x100000 | data) & 0x1fffff));
            i += 20;
        }
        let mut out: Vec<u8> = (0..64).map(|k| (k & 1) as u8).collect();
        let mut it = cws.into_iter().peekable();
        let mut batch = [IDLE; 16];
        batch[frame * 2] = bch_encode((addr18 << 2) | func);
        let mut slot = frame * 2 + 1;
        loop {
            while slot < 16 {
                match it.next() {
                    Some(w) => batch[slot] = w,
                    None => break,
                }
                slot += 1;
            }
            push_word(&mut out, SYNC);
            for w in batch {
                push_word(&mut out, w);
            }
            if it.peek().is_none() {
                break;
            }
            batch = [IDLE; 16];
            slot = 0;
        }
        out
    }

    pub fn push_word(out: &mut Vec<u8>, w: u32) {
        for b in (0..32).rev() {
            out.push(((w >> b) & 1) as u8);
        }
    }

    pub fn sync() -> u32 {
        SYNC
    }
}
