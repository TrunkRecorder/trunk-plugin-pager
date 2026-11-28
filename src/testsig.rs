//! Test signal helpers: FM audio synthesis, an FM demodulator and resampler for
//! the real captures, and a tiny deterministic noise source.

use std::f64::consts::PI;

/// i16-scale audio units per Hz: 16384 = 5 kHz deviation.
pub const UNITS_PER_HZ: f32 = 16384.0 / 5000.0;

pub struct Rng(pub u64);
impl Rng {
    pub fn next_f32(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 33) as f32) / (1u64 << 31) as f32
    }
    /// Roughly Gaussian, unit variance.
    pub fn gauss(&mut self) -> f32 {
        let mut s = 0.0;
        for _ in 0..12 {
            s += self.next_f32();
        }
        s - 6.0
    }
}

/// Render a list of (frequency in Hz, duration in seconds) pieces into audio at
/// `fs`, in i16-scale units.
pub fn render(pieces: &[(f32, f64)], fs: f64) -> Vec<f32> {
    let total: f64 = pieces.iter().map(|p| p.1).sum();
    let n = (total * fs).round() as usize;
    let mut out = Vec::with_capacity(n);
    let mut idx = 0;
    let mut end = pieces.first().map(|p| p.1).unwrap_or(0.0);
    for i in 0..n {
        let t = (i as f64 + 0.5) / fs;
        while t >= end && idx + 1 < pieces.len() {
            idx += 1;
            end += pieces[idx].1;
        }
        out.push(pieces[idx].0 * UNITS_PER_HZ);
    }
    out
}

/// NRZ bits at `baud` as FSK: bit 1 -> +dev (or -dev when `invert`).
pub fn nrz(bits: &[u8], baud: f64, dev_hz: f32, invert: bool) -> Vec<(f32, f64)> {
    bits.iter()
        .map(|&b| {
            let one = (b != 0) != invert;
            (if one { dev_hz } else { -dev_hz }, 1.0 / baud)
        })
        .collect()
}

/// One-pole smoothing (stands in for the discriminator's low-pass) plus noise.
pub fn channel(x: &mut [f32], alpha: f32, noise: f32, seed: u64) {
    let mut rng = Rng(seed);
    let mut y = 0.0f32;
    for v in x.iter_mut() {
        y += alpha * (*v - y);
        *v = y + noise * UNITS_PER_HZ * rng.gauss();
    }
}

pub fn read_cf32(path: &str) -> Option<Vec<f32>> {
    let b = std::fs::read(path).ok()?;
    Some(b.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect())
}

/// `core:sample_rate` from a SigMF meta file.
pub fn sigmf_rate(meta_path: &str) -> Option<f64> {
    let s = std::fs::read_to_string(meta_path).ok()?;
    let i = s.find("core:sample_rate")?;
    let rest = &s[i..];
    let colon = rest.find(':')?;
    let rest = &rest[colon + 1..];
    let end = rest.find(|c: char| c == ',' || c == '}' || c == '\n')?;
    rest[..end].trim().parse().ok()
}

/// FM-discriminator audio from interleaved IQ, in Hz (the atan2 form the original
/// uses): f[i] = arg(z[i] * conj(z[i-1])) * fs / 2pi.
pub fn fm_demod(iq: &[f32], fs: f64) -> Vec<f32> {
    let n = iq.len() / 2;
    let k = fs / (2.0 * PI);
    let mut out = vec![0.0f32; n];
    let (mut pi, mut pq) = (iq[0], iq[1]);
    for i in 1..n {
        let (ci, cq) = (iq[2 * i], iq[2 * i + 1]);
        out[i] = ((cq * pi - ci * pq).atan2(ci * pi + cq * pq) as f64 * k) as f32;
        pi = ci;
        pq = cq;
    }
    out
}

/// Windowed-sinc resample from `fs_in` to `fs_out`, low-passing at `cutoff_hz`
/// (the radio side's 10 kHz audio filter). Output is in i16-scale units.
pub fn resample_hz_to_units(x: &[f32], fs_in: f64, fs_out: f64, cutoff_hz: f64) -> Vec<f32> {
    let fc = cutoff_hz.min(0.5 * fs_in).min(0.5 * fs_out * 0.98);
    let half = 24.0; // taps each side, in units of the coarser of the two rates
    let scale = fs_in.min(fs_out) / fs_in;
    let n_out = (x.len() as f64 * fs_out / fs_in) as usize;
    let mut out = Vec::with_capacity(n_out);
    let wc = 2.0 * fc / fs_in; // cutoff relative to the input rate (cycles/sample *2)
    let radius = (half / scale.min(1.0)).ceil() as isize;
    for j in 0..n_out {
        let t = j as f64 * fs_in / fs_out;
        let c = t.floor() as isize;
        let mut acc = 0.0f64;
        let mut wsum = 0.0f64;
        for k in (c - radius)..=(c + radius) {
            if k < 0 || k as usize >= x.len() {
                continue;
            }
            let d = k as f64 - t;
            let a = d * wc;
            let sinc = if a == 0.0 { 1.0 } else { (PI * a).sin() / (PI * a) };
            let win = 0.5 + 0.5 * (PI * d / radius as f64).cos();
            let w = sinc * win * wc;
            acc += w * x[k as usize] as f64;
            wsum += w;
        }
        out.push((acc / wsum.max(1e-9)) as f32 * UNITS_PER_HZ);
    }
    out
}
