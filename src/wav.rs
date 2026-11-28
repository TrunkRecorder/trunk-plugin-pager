//! Reading a saved tap: a 16-bit mono WAV, as the recorder's `taps` setting writes them.

/// (rate, samples) of a 16-bit mono PCM WAV.
pub fn read(path: &str) -> Option<(u32, Vec<i16>)> {
    let b = std::fs::read(path).ok()?;
    if b.len() < 12 || &b[0..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return None;
    }
    let (mut i, mut rate, mut data) = (12, 0, None);
    while i + 8 <= b.len() {
        let id = &b[i..i + 4];
        let len = u32::from_le_bytes(b[i + 4..i + 8].try_into().ok()?) as usize;
        let body = &b[i + 8..(i + 8 + len).min(b.len())];
        match id {
            b"fmt " if body.len() >= 16 => {
                let (channels, bits) = (u16::from_le_bytes([body[2], body[3]]), u16::from_le_bytes([body[14], body[15]]));
                if channels != 1 || bits != 16 {
                    return None;
                }
                rate = u32::from_le_bytes(body[4..8].try_into().ok()?);
            }
            b"data" => data = Some(body.as_chunks::<2>().0.iter().map(|c| i16::from_le_bytes([c[0], c[1]])).collect()),
            _ => {}
        }
        i += 8 + len + (len & 1);
    }
    Some((rate, data?)).filter(|(r, _)| *r > 0)
}
