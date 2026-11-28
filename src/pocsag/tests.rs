use super::enc::*;
use super::*;
use crate::testsig::*;

const FS: f64 = 22050.0;

/// Decode a bitstream directly (no audio): both polarity decoders, keep the one
/// with more syncs, as the original keeps the polarity with more records.
fn decode_bits(bits: &[u8]) -> Vec<Page> {
    let mut n = Decoder::new(1200, false);
    let mut i = Decoder::new(1200, true);
    for &b in bits {
        n.push_bit(b);
        i.push_bit(b);
    }
    n.advance(true);
    i.advance(true);
    let mut pages = if i.syncs > n.syncs { i.pages } else { n.pages };
    pages.dedup_by(|b, a| a.address == b.address && a.text == b.text && a.kind == b.kind);
    pages
}

fn modulate(bits: &[u8], baud: f64, invert: bool) -> Vec<f32> {
    // 4.5 kHz deviation NRZ through a mild low-pass, with 0.2 s of carrier-up
    // silence-ish (zero discriminator output) leading and trailing.
    let mut pieces = vec![(0.0f32, 0.05)];
    pieces.extend(nrz(bits, baud, 4500.0, invert));
    pieces.push((0.0, 0.05));
    let mut a = render(&pieces, FS);
    channel(&mut a, 0.7, 0.0, 1);
    a
}

fn run(p: &mut Pocsag, audio: &[f32], chunk: usize) -> Vec<Page> {
    let mut out = Vec::new();
    for c in audio.chunks(chunk) {
        p.push(c, &mut out);
    }
    p.flush(&mut out);
    out
}

// ---- ports of web/test/protocols.test.ts (POCSAG) ----

#[test]
fn alphanumeric_round_trips() {
    let pages = decode_bits(&encode_alpha(1234568, 3, "TEST123"));
    assert_eq!(pages.len(), 1);
    let p = &pages[0];
    assert_eq!(p.protocol, Protocol::Pocsag);
    assert_eq!(p.address, 1234568);
    assert_eq!(p.function, Some(3));
    assert_eq!(p.kind, PageKind::Alpha);
    assert_eq!(p.text, "TEST123");
    assert_eq!(p.errors, 0);
}

#[test]
fn survives_bit_errors() {
    let mut bits = encode_alpha(555000, 1, "Hello");
    // Two errors in each of a couple of codewords (BCH corrects <= 2 per word).
    // (70, 75 land in the sync word, which tolerates two errors; the others are
    // in the address and message codewords.)
    for p in [70, 75, 100, 115, 135, 150] {
        bits[p] ^= 1;
    }
    let pages = decode_bits(&bits);
    assert_eq!(pages.len(), 1);
    assert_eq!(pages[0].address, 555000);
    assert_eq!(pages[0].text, "Hello");
    assert!(pages[0].errors >= 1, "corrected bits are counted: {}", pages[0].errors);
}

#[test]
fn decodes_an_inverted_bitstream() {
    let bits: Vec<u8> = encode_alpha(101008, 0, "AB").iter().map(|b| 1 - b).collect();
    let pages = decode_bits(&bits);
    assert_eq!(pages.len(), 1);
    assert_eq!(pages[0].text, "AB");
}

#[test]
fn tone_and_numeric_kinds() {
    // Address only: a tone page.
    let mut bits: Vec<u8> = (0..64).map(|k| (k & 1) as u8).collect();
    push_word(&mut bits, sync());
    let mut words = [0x7a89c197u32; 16];
    words[4] = crate::bch::bch_encode((1000 << 2) | 2);
    for w in words {
        push_word(&mut bits, w);
    }
    let pages = decode_bits(&bits);
    assert_eq!(pages.len(), 1);
    assert_eq!(pages[0].kind, PageKind::Tone);
    assert_eq!(pages[0].address, 1000 * 8 + 2);
    assert_eq!(pages[0].text, "");

    // Numeric: nibbles bit-reversed through the digit table.
    let digits = "0123456789";
    let nib = |c: char| -> u32 {
        let v = "0123456789*U -)(".find(c).unwrap() as u32;
        ((v & 1) << 3) | ((v & 2) << 1) | ((v & 4) >> 1) | ((v & 8) >> 3)
    };
    let mut data = 0u32;
    for c in digits.chars().take(5) {
        data = (data << 4) | nib(c);
    }
    let mut bits: Vec<u8> = (0..64).map(|k| (k & 1) as u8).collect();
    push_word(&mut bits, sync());
    let mut words = [0x7a89c197u32; 16];
    words[0] = crate::bch::bch_encode(2000 << 2);
    words[1] = crate::bch::bch_encode(0x100000 | data);
    for w in words {
        push_word(&mut bits, w);
    }
    let pages = decode_bits(&bits);
    assert_eq!(pages.len(), 1);
    assert_eq!(pages[0].kind, PageKind::Numeric);
    assert_eq!(pages[0].text, "01234");
}

#[test]
fn message_continues_into_the_next_batch() {
    let text = "THIS MESSAGE IS LONG ENOUGH TO SPAN SEVERAL POCSAG BATCHES, SO IT NEEDS THE CONTINUATION. END";
    let pages = decode_bits(&encode_alpha_long(8 * 4000 + 3, 0, text));
    assert_eq!(pages.len(), 1, "{pages:?}");
    assert_eq!(pages[0].text, text);
}

#[test]
fn consecutive_repeats_are_dropped_but_not_interleaved_ones() {
    let a = encode_alpha(1000, 0, "REPEAT");
    let b = encode_alpha(2000, 0, "OTHER");
    let mut bits = a.clone();
    bits.extend(&a);
    bits.extend(&b);
    bits.extend(&a);
    let audio = modulate(&bits, 1200.0, false);
    let out = run(&mut Pocsag::new(FS), &audio, 4096);
    let texts: Vec<_> = out.iter().map(|p| p.text.as_str()).collect();
    assert_eq!(texts, ["REPEAT", "OTHER", "REPEAT"]);
}

// ---- 22,050 Hz audio, every baud and both polarities ----

#[test]
fn audio_every_baud_both_polarities() {
    for baud in [512u32, 1200, 2400] {
        for invert in [false, true] {
            let bits = encode_alpha(1234560, 3, "SIM PAGE 42");
            let audio = modulate(&bits, baud as f64, invert);
            let mut p = Pocsag::new(FS);
            let out = run(&mut p, &audio, audio.len());
            assert_eq!(out.len(), 1, "baud {baud} invert {invert}: {out:?}");
            assert_eq!(out[0].address, 1234560);
            assert_eq!(out[0].function, Some(3));
            assert_eq!(out[0].text, "SIM PAGE 42");
            assert_eq!(out[0].baud, baud);
        }
    }
}

#[test]
fn audio_with_noise_and_dc_offset() {
    for baud in [512u32, 1200, 2400] {
        let bits = encode_alpha(7654320, 1, "NOISY LINK");
        let mut pieces = vec![(600.0f32, 0.08)];
        // 600 Hz of carrier offset on top of the deviation.
        pieces.extend(nrz(&bits, baud as f64, 4500.0, false).into_iter().map(|(f, d)| (f + 600.0, d)));
        pieces.push((600.0, 0.05));
        let mut audio = render(&pieces, FS);
        channel(&mut audio, 0.7, 700.0, 9);
        let out = run(&mut Pocsag::new(FS), &audio, 1000);
        assert_eq!(out.len(), 1, "baud {baud}: {out:?}");
        assert_eq!(out[0].text, "NOISY LINK");
    }
}

#[test]
fn noise_before_the_preamble_is_not_a_page() {
    let bits = encode_alpha(424242, 2, "AFTER NOISE");
    let mut pieces: Vec<(f32, f64)> = Vec::new();
    let mut rng = Rng(5);
    for _ in 0..4000 {
        pieces.push(((rng.next_f32() - 0.5) * 6000.0, 1.0 / 1200.0));
    }
    pieces.extend(nrz(&bits, 1200.0, 4500.0, false));
    pieces.push((0.0, 0.05));
    let audio = render(&pieces, FS);
    let out = run(&mut Pocsag::new(FS), &audio, 777);
    let good: Vec<_> = out.iter().filter(|p| p.text == "AFTER NOISE").collect();
    assert_eq!(good.len(), 1, "{out:?}");
}

// ---- streaming equivalence ----

#[test]
fn small_uneven_chunks_match_one_big_push() {
    for baud in [512u32, 1200, 2400] {
        for invert in [false, true] {
            let mut bits = encode_alpha(1234568, 3, "CHUNK TEST ONE");
            bits.extend(encode_alpha_long(8 * 777 + 5, 1, "A SECOND, LONGER MESSAGE THAT RUNS ACROSS SEVERAL BATCHES OF CODEWORDS"));
            let audio = modulate(&bits, baud as f64, invert);
            let whole = run(&mut Pocsag::new(FS), &audio, audio.len());
            assert_eq!(whole.len(), 2, "baud {baud} invert {invert}: {whole:?}");
            for chunk in [137usize, 1, 5000] {
                // uneven sizes: vary around `chunk`
                let mut p = Pocsag::new(FS);
                let mut out = Vec::new();
                let mut i = 0;
                let mut k = 0usize;
                while i < audio.len() {
                    let n = if chunk == 1 { 1 + (k % 3) } else { chunk + (k * 31) % 97 };
                    let e = (i + n).min(audio.len());
                    p.push(&audio[i..e], &mut out);
                    i = e;
                    k += 1;
                }
                p.flush(&mut out);
                assert_eq!(out, whole, "baud {baud} invert {invert} chunk {chunk}");
            }
        }
    }
}

#[test]
fn flush_resets_between_transmissions() {
    let bits = encode_alpha(1000, 0, "SAME TWICE");
    let audio = modulate(&bits, 1200.0, false);
    let mut p = Pocsag::new(FS);
    let mut out = Vec::new();
    for _ in 0..2 {
        for c in audio.chunks(300) {
            p.push(c, &mut out);
        }
        p.flush(&mut out);
    }
    // The consecutive-duplicate memory is per transmission.
    assert_eq!(out.len(), 2);
}

// ---- a real capture ----

#[test]
fn real_152_mhz_pocsag_1200_capture_locks() {
    // (A capture of your own: TEST_CAPTURES names the folder it is in.)
    let base = format!("{}/152.121-pocsag1200-1.3s", std::env::var("TEST_CAPTURES").unwrap_or_default());
    let Some(iq) = read_cf32(&format!("{base}.cf32")) else {
        eprintln!("note: {base}.cf32 not present, skipping");
        return;
    };
    let fs_in = 113777.77777777778;
    let hz = fm_demod(&iq, fs_in);
    let audio = resample_hz_to_units(&hz, fs_in, FS, 10_000.0);
    let mut p = Pocsag::new(FS);
    let mut out = Vec::new();
    for c in audio.chunks(1024) {
        p.push(c, &mut out);
    }
    let lock = p.lock();
    p.flush(&mut out);
    // Fixture truth: POCSAG 1200, one batch sync, ten idle codewords, no message.
    let (baud, _, syncs) = lock.expect("no sync found in the real capture");
    assert_eq!(baud, 1200);
    assert_eq!(syncs, 1);
    // Not asserted: that `out` is empty. After the ten idle codewords this capture
    // holds noise; the TS decoder happens to get nothing valid from it, while any
    // timing slip here turns the noise words into spurious tone/alpha pages (a
    // random 32-bit word passes BCH(31,21) about half the time).
}

#[test]
fn memory_stays_bounded_over_a_long_transmission() {
    // About 90 s of back-to-back pages at 1200 baud.
    let mut bits: Vec<u8> = Vec::new();
    for i in 0..60u64 {
        bits.extend(encode_alpha(1000 + i * 8, 0, &format!("LONG RUN MESSAGE NUMBER {i}")));
    }
    let audio = modulate(&bits, 1200.0, false);
    let mut p = Pocsag::new(FS);
    let mut out = Vec::new();
    let mut peak = 0usize;
    for c in audio.chunks(1000) {
        p.push(c, &mut out);
        for cand in &p.cands {
            peak = peak.max(cand.slicer.buffered() + cand.normal.bits.len() + cand.inverted.bits.len());
        }
    }
    p.flush(&mut out);
    assert_eq!(out.len(), 60);
    assert!(peak < 40_000, "peak buffered {peak} for {} samples", audio.len());
    assert!(audio.len() > 400_000);
}
