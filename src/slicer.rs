//! Streaming 2-level symbol slicer shared by the POCSAG and FLEX decoders.
//!
//! This is the streaming form of argusrf's `demodFsk2` (demod.ts) applied to
//! discriminator audio: a centred boxcar matched filter of one symbol, then the
//! `gardnerReal` timing recovery (acquire a phase, then step one symbol at a time,
//! re-anchoring to the half-way point after every mid-level crossing).
//!
//! What streaming changes (the originals see the whole recording at once):
//! - Phase acquisition (`bestPhase`, maximum variance of the sampled values) runs
//!   on a window of `ACQ` symbols instead of the whole buffer, and repeats every
//!   `ACQ` symbols while the caller reports the stream is not locked.
//! - The slicing centre (the original passes in the carrier offset measured over
//!   the entire capture; `gardnerReal` measures its edge midpoint from the 2%/98%
//!   percentiles of the whole buffer) is the midpoint of the two rails
//!   (`fskRails`) -- here the midpoint of the 5%/95% percentiles -- over the
//!   acquisition window; it is then held fixed while locked
//!   (as the original holds its one value for the whole capture) and re-measured
//!   whenever the stream is unlocked.

use std::cmp::Ordering;

const PHASE_STEPS: usize = 32;
/// Symbols per acquisition window.
const ACQ: usize = 32;
/// Symbols per centre-tracking block while locked.

#[derive(Clone, Copy, Debug)]
pub(crate) struct Sym {
    /// 1 when the filtered discriminator sample is above the centre.
    pub bit: u8,
    /// The raw (unfiltered, uncentred) discriminator value at the symbol instant,
    /// averaged over +-1 sample: what flexOTA's `demodSoft` point-samples.
    pub soft: f32,
    /// Absolute sample index of the symbol centre.
    pub instant: f64,
}

pub(crate) struct Slicer {
    sps: f64,
    w: usize,
    half: usize,
    raw: Vec<f32>,
    rbase: usize,
    filt: Vec<f32>,
    fbase: usize,
    total: usize,
    acc: f64,
    last: Option<f64>,
    center: f32,
    pub locked: bool,
}

fn sign(v: f32) -> f32 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        0.0
    }
}

fn cmp(a: &f32, b: &f32) -> Ordering {
    a.partial_cmp(b).unwrap_or(Ordering::Equal)
}

impl Slicer {
    pub fn new(sample_rate: f64, baud: f64) -> Self {
        let sps = sample_rate / baud;
        let w = (sps.round() as usize).max(1);
        Slicer {
            sps,
            w,
            half: w >> 1,
            raw: Vec::new(),
            rbase: 0,
            filt: Vec::new(),
            fbase: 0,
            total: 0,
            acc: 0.0,
            last: None,
            center: 0.0,
            locked: false,
        }
    }

    /// Samples currently held (for the bounded-memory tests).
    #[cfg(test)]
    pub fn buffered(&self) -> usize {
        self.raw.len() + self.filt.len()
    }

    fn nfilt(&self) -> usize {
        self.fbase + self.filt.len()
    }

    fn raw_at(&self, i: usize) -> f32 {
        self.raw[i - self.rbase]
    }

    /// One more input sample into the centred boxcar (demod.ts `boxcar`).
    fn push_raw(&mut self, x: f32) {
        let i = self.total;
        self.raw.push(x);
        self.total += 1;
        self.acc += x as f64;
        if i >= self.w {
            self.acc -= self.raw_at(i - self.w) as f64;
        }
        if i >= self.half {
            let lo = if i + 1 >= self.w { i + 1 - self.w } else { 0 };
            let count = i - lo + 1;
            self.filt.push((self.acc / count as f64) as f32);
        }
    }

    /// The end of the recording: the boxcar's trailing half-window (the original
    /// averages over the samples that exist).
    fn finish_filter(&mut self) {
        let n = self.total;
        if n == 0 {
            return;
        }
        for i in n..n + self.half {
            if i >= self.w {
                self.acc -= self.raw_at(i - self.w) as f64;
            }
            let lo = if i + 1 >= self.w { i + 1 - self.w } else { 0 };
            let count = (n as isize - 1) - lo as isize + 1;
            let v = self.acc / count.max(1) as f64;
            if i >= self.half {
                self.filt.push(v as f32);
            }
        }
    }

    pub fn feed(&mut self, samples: &[f32], sink: &mut dyn FnMut(Sym) -> bool) {
        for &s in samples {
            self.push_raw(s);
        }
        self.run(false, sink);
    }

    pub fn finish(&mut self, sink: &mut dyn FnMut(Sym) -> bool) {
        self.finish_filter();
        self.run(true, sink);
    }

    fn lerp(&self, pos: f64) -> f32 {
        let i = pos.floor();
        let n = self.nfilt();
        if i < self.fbase as f64 {
            return self.filt[0];
        }
        let i = i as usize;
        if i + 1 >= n {
            return self.filt[self.filt.len() - 1];
        }
        let f = (pos - i as f64) as f32;
        let a = self.filt[i - self.fbase];
        let b = self.filt[i + 1 - self.fbase];
        a + (b - a) * f
    }

    fn filt_at(&self, i: usize) -> f32 {
        self.filt[i - self.fbase]
    }

    fn point_sample(&self, instant: f64) -> f32 {
        let q = (instant + 0.5).floor() as isize;
        let mut acc = 0.0f32;
        let mut cnt = 0;
        for d in -1..=1 {
            let i = q + d;
            if i >= self.rbase as isize && (i as usize) < self.total {
                acc += self.raw_at(i as usize);
                cnt += 1;
            }
        }
        if cnt > 0 { acc / cnt as f32 } else { 0.0 }
    }

    fn emit(&mut self, pos: f64, sink: &mut dyn FnMut(Sym) -> bool) {
        let v = self.lerp(pos);
        let sym = Sym {
            bit: if v - self.center > 0.0 { 1 } else { 0 },
            soft: self.point_sample(pos),
            instant: pos,
        };
        self.last = Some(pos);
        self.locked = sink(sym);
    }

    fn run(&mut self, finish: bool, sink: &mut dyn FnMut(Sym) -> bool) {
        loop {
            let progressed = if self.locked && self.last.is_some() {
                self.track_one(sink)
            } else {
                self.block(finish, sink)
            };
            if !progressed {
                break;
            }
        }
        self.trim();
    }

    /// One step of `gardnerReal`: from the last symbol position, step a nominal
    /// symbol, but re-anchor on a mid-level crossing inside the gap.
    fn track_one(&mut self, sink: &mut dyn FnMut(Sym) -> bool) -> bool {
        let pos = self.last.unwrap();
        let n = self.nfilt();
        let sps = self.sps;
        if !(pos + sps + 1.0 < n as f64) {
            return false;
        }
        let guard = sps * 0.1;
        let nominal = pos + sps;
        let scan_start = ((pos + guard).floor()).max(pos.floor() + 1.0) as usize;
        let scan_end = (((nominal - guard).floor() + 1.0) as usize).min(n - 1);
        let mut edge: Option<f64> = None;
        if scan_end > scan_start {
            let mut prev = sign(self.filt_at(scan_start) - self.center);
            if prev == 0.0 {
                prev = 1.0;
            }
            for i in (scan_start + 1)..scan_end {
                let mut s = sign(self.filt_at(i) - self.center);
                if s == 0.0 {
                    s = prev;
                }
                if s != prev {
                    let a = self.filt_at(i - 1) - self.center;
                    let b = self.filt_at(i) - self.center;
                    let frac = if a == b { 0.0 } else { a / (a - b) };
                    edge = Some((i - 1) as f64 + frac.clamp(0.0, 1.0) as f64);
                    break;
                }
                prev = s;
            }
        }
        let next = match edge {
            Some(e) => e + sps / 2.0,
            None => nominal,
        };
        self.emit(next, sink);
        true
    }

    /// Unlocked: acquire a phase (`bestPhase`) over a window and emit it.
    fn block(&mut self, finish: bool, sink: &mut dyn FnMut(Sym) -> bool) -> bool {
        let sps = self.sps;
        let nf = self.nfilt() as f64;
        if self.filt.is_empty() {
            return false;
        }
        let first = match self.last {
            Some(l) => l + sps,
            None => self.fbase as f64,
        };
        let room = ((nf - 2.0 - first) / sps).floor() as isize;
        let cnt = if finish { room - 1 } else { ACQ as isize };
        if cnt < 2 || (!finish && room < ACQ as isize + 1) {
            return false;
        }
        let cnt = cnt as usize;
        let score = |p: f64| -> f64 {
            let (mut sum, mut sum_sq) = (0.0f64, 0.0f64);
            for k in 0..cnt {
                let v = self.lerp(first + p + k as f64 * sps) as f64;
                sum += v;
                sum_sq += v * v;
            }
            sum_sq / cnt as f64 - (sum / cnt as f64).powi(2)
        };
        let mut best_p = 0.0;
        let mut best_s = f64::NEG_INFINITY;
        for k in 0..PHASE_STEPS {
            let p = k as f64 / PHASE_STEPS as f64 * sps;
            let s = score(p);
            if s > best_s {
                best_s = s;
                best_p = p;
            }
        }
        let d = sps / PHASE_STEPS as f64;
        let a = score(best_p - d);
        let c = score(best_p + d);
        let denom = a - 2.0 * best_s + c;
        let delta = if denom != 0.0 { 0.5 * (a - c) / denom } else { 0.0 };
        let phase = best_p + delta.clamp(-0.5, 0.5) * d;

        // Centre: midpoint of the 5%/95% percentiles of the window's filtered
        // samples. (The original takes the rail means over the whole capture; on a
        // short window the means are biased by unequal 0/1 counts, the percentiles
        // are not.)
        let i0 = (first.floor() as usize).max(self.fbase);
        let i1 = (((first + phase + cnt as f64 * sps).floor() as usize) + 1).min(self.nfilt());
        let mut win: Vec<f32> = (i0..i1).map(|i| self.filt_at(i)).collect();
        win.sort_by(cmp);
        let lo = win[(win.len() as f64 * 0.05) as usize];
        let hi = win[((win.len() as f64 * 0.95) as usize).min(win.len() - 1)];
        self.center = (lo + hi) / 2.0;

        // Continue the previous lattice by at most half a symbol, so no symbol is
        // dropped or repeated at a block boundary.
        let shift = if self.last.is_some() && phase >= sps / 2.0 { phase - sps } else { phase };
        for k in 0..cnt {
            let pos = first + shift + k as f64 * sps;
            self.emit(pos, sink);
        }
        true
    }

    fn trim(&mut self) {
        let keep = match self.last {
            Some(l) => (l.floor() as isize - 4).max(0) as usize,
            None => 0,
        };
        let keep_f = keep.max(self.fbase);
        if keep_f - self.fbase > 8192 {
            self.filt.drain(..keep_f - self.fbase);
            self.fbase = keep_f;
        }
        let keep_r = keep.min(self.total.saturating_sub(self.w + 2)).max(self.rbase);
        if keep_r - self.rbase > 8192 {
            self.raw.drain(..keep_r - self.rbase);
            self.rbase = keep_r;
        }
    }
}
