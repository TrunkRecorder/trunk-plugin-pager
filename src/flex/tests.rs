use super::*;
use crate::bch::bch_encode;
use crate::testsig::*;

const FS: f64 = 22050.0;

// ---- minimal FLEX word encoder (inverse of the decoder's bit conventions),
// ported from web/test/flexOTA.test.ts ----

fn add_value(off: u32, bsize: u32, value: u32) -> u32 {
    swap32(value & ((1u32 << bsize) - 1)) >> off
}

/// bitutils.cpp createcrc: POCSAG BCH(31,21) + even parity over a data word.
fn createcrc(inw: u32) -> u32 {
    let mut cw = inw;
    let mut local = inw;
    for _ in 1..=21 {
        if cw & 0x8000_0000 != 0 {
            cw ^= 0xed20_0000;
        }
        cw <<= 1;
    }
    local |= cw >> 21;
    if local.count_ones() % 2 == 1 {
        local = local.wrapping_add(1);
    }
    local
}

type Field = (u32, u32, u32);

fn word(fields: &[Field], mot: bool) -> u32 {
    let mut w = 0u32;
    for &(o, b, v) in fields {
        w |= add_value(o, b, v);
    }
    if mot {
        w = motchecksum(w);
    }
    createcrc(w)
}

fn addr_word(value: u32) -> u32 {
    createcrc(swap32(value & 0x1fffff))
}

fn alpha_text_words(signature: Option<u32>, text: &str) -> Vec<u32> {
    let mut chars: Vec<u32> = signature.into_iter().collect();
    chars.extend(text.chars().map(|c| c as u32));
    let mut out = Vec::new();
    for tri in chars.chunks(3) {
        let g = |i: usize| tri.get(i).copied().unwrap_or(0x03);
        out.push(word(&[(0, 7, g(0)), (7, 7, g(1)), (14, 7, g(2))], false));
    }
    out
}

#[derive(Clone, Copy)]
struct AlphaOpts {
    fragmentno: u32,
    continued: u32,
    messageno: u32,
    long: bool,
}
const A: AlphaOpts = AlphaOpts { fragmentno: 3, continued: 0, messageno: 0, long: false };

fn alpha_phase(ric: u32, text: &str, o: AlphaOpts) -> Vec<u32> {
    let mut p = vec![0u32; WORDS_PER_PHASE];
    let signature = if o.fragmentno == 3 { Some(0x2a) } else { None };
    let text_words = alpha_text_words(signature, text);
    let blocklength = 1 + text_words.len() as u32;
    if !o.long {
        let (vs, info) = (2usize, 3usize);
        p[0] = word(&[(8, 2, 0), (10, 6, vs as u32)], true);
        p[1] = addr_word(ric + 32768);
        p[vs] = word(&[(4, 3, 5), (7, 7, info as u32), (14, 7, blocklength)], true);
        p[info] = word(&[(10, 1, o.continued), (11, 2, o.fragmentno), (13, 6, o.messageno)], false);
        for (i, w) in text_words.iter().enumerate() {
            p[info + 1 + i] = *w;
        }
    } else {
        let vs = 3usize;
        let info = vs + 1;
        let text_start = info + 1;
        let d = ric - 2068481;
        let v0 = (d % 32768) + 1;
        let v1 = 2097151 - d / 32768;
        p[0] = word(&[(8, 2, 0), (10, 6, vs as u32)], true);
        p[1] = addr_word(v0);
        p[2] = addr_word(v1);
        p[vs] = word(&[(4, 3, 5), (7, 7, text_start as u32), (14, 7, blocklength)], true);
        p[info] = word(&[(10, 1, o.continued), (11, 2, o.fragmentno), (13, 6, o.messageno)], false);
        for (i, w) in text_words.iter().enumerate() {
            p[text_start + i] = *w;
        }
    }
    p
}

fn numeric_phase(ric: u32, digits: &str) -> Vec<u32> {
    let mut p = vec![0u32; WORDS_PER_PHASE];
    let (vs, bstart) = (2usize, 3usize);
    let map = |c: char| -> u32 {
        match c {
            '0'..='9' => c as u32 - '0' as u32,
            '/' => 11,
            'U' => 12,
            '-' => 13,
            ']' => 14,
            '[' => 15,
            _ => 0,
        }
    };
    let nibs: Vec<u32> = digits.chars().map(map).collect();
    let n = |i: usize| nibs.get(i).copied().unwrap_or(0);
    p[0] = word(&[(8, 2, 0), (10, 6, vs as u32)], true);
    p[1] = addr_word(ric + 32768);
    p[vs] = word(&[(4, 3, 3), (7, 7, bstart as u32), (14, 3, 0)], true);
    p[bstart] = word(&[(2, 4, n(0)), (6, 4, n(1)), (10, 4, n(2)), (14, 4, n(3))], false);
    p
}

/// Unused words of a phase are valid, busy-looking codewords (not zeros), so the
/// 4-FSK data uses all four levels as a real frame does.
fn fill(mut p: Vec<u32>, seed: u32) -> Vec<u32> {
    let mut x = seed.wrapping_mul(2654435761).wrapping_add(12345);
    for w in p.iter_mut() {
        x = x.wrapping_mul(1664525).wrapping_add(1013904223);
        if *w == 0 {
            *w = createcrc(swap32((x >> 8) & 0x1fffff));
        }
    }
    p
}

/// Forward interleave (exact inverse of `deinterleave`'s placement).
fn interleave(phases: &[Vec<u32>], mux: usize) -> Vec<u8> {
    let total = WORDS_PER_PHASE * 32 * mux;
    let mut bits = vec![0u8; total];
    for i in 0..total {
        let byte = i >> 3;
        let m = i & 7;
        let (phase, w, block, col) = match mux {
            1 => (0, m, byte >> 5, byte & 31),
            2 => (m & 1, (m >> 1) + (byte & 1) * 4, byte >> 6, (byte >> 1) & 31),
            _ => (m & 3, (m >> 2) + (byte & 3) * 2, byte >> 7, (byte >> 2) & 31),
        };
        if block >= 11 {
            continue;
        }
        bits[i] = ((phases[phase][block * 8 + w] >> (31 - col)) & 1) as u8;
    }
    bits
}

/// decodePhasesForTest: parse phases as consecutive frames of one mode, sharing
/// the incomplete-message store, bypassing the DSP and de-interleave.
fn decode_phases(phase_words: &[Vec<u32>], mode: &'static Mode) -> Vec<Page> {
    let mut out = Vec::new();
    let mut pending = Vec::new();
    for (frame, words) in phase_words.iter().enumerate() {
        let p = Phase {
            words: words[..WORDS_PER_PHASE].to_vec(),
            ok: vec![true; WORDS_PER_PHASE],
            corr: vec![0; WORDS_PER_PHASE],
        };
        let mut ctx = Ctx { mode, frame: frame as u32, out: &mut out, pending: &mut pending };
        parse_phase(&p, &mut ctx);
    }
    let mut dedup = HashSet::new();
    let mut res: Vec<Page> = out.into_iter().filter(|p| dedup.insert(format!("{}|{}", p.address, p.text))).collect();
    for (_, p) in pending {
        let mut text = chars_to_text(&p.chars);
        text.push_str(" \u{22ef}");
        res.push(Page {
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
    res
}

fn m3200_4() -> &'static Mode {
    &MODES[2]
}

// ---- ports of web/test/flexOTA.test.ts ----

#[test]
fn createcrc_matches_bch_encode() {
    for m in [0u32, 1, 0x1fffff, 0x0abcde, 0x155555] {
        assert_eq!(createcrc(m << 11), bch_encode(m), "{m:x}");
    }
}

#[test]
fn parse_short_address_alpha_round_trips() {
    let pages = decode_phases(&[alpha_phase(1234567, "HELLO WORLD", A)], m3200_4());
    assert_eq!(pages.len(), 1);
    assert_eq!(pages[0].kind, PageKind::Alpha);
    assert_eq!(pages[0].address, 1234567);
    assert_eq!(pages[0].text, "HELLO WORLD");
    assert_eq!(pages[0].protocol, Protocol::Flex);
    assert_eq!(pages[0].baud, 3200);
    assert_eq!(pages[0].function, None);
}

#[test]
fn parse_long_address_gives_the_correct_capcode() {
    let ric = 7968095; // a real long capcode from the reference capture
    let pages = decode_phases(&[alpha_phase(ric, "PAGE ME", AlphaOpts { long: true, ..A })], m3200_4());
    assert_eq!(pages.len(), 1);
    assert_eq!(pages[0].address, ric as u64);
    assert_eq!(pages[0].text, "PAGE ME");
}

#[test]
fn parse_numeric_message() {
    let pages = decode_phases(&[numeric_phase(555000, "1234")], m3200_4());
    assert_eq!(pages.len(), 1);
    assert_eq!(pages[0].kind, PageKind::Numeric);
    assert_eq!(pages[0].address, 555000);
    assert_eq!(pages[0].text, "1234");
}

#[test]
fn parse_alpha_reassembles_across_frames() {
    let ric = 987654;
    let first = alpha_phase(ric, "PART ONE ", AlphaOpts { fragmentno: 3, continued: 1, messageno: 7, long: false });
    let second = alpha_phase(ric, "PART TWO", AlphaOpts { fragmentno: 0, continued: 0, messageno: 7, long: false });
    let pages = decode_phases(&[first, second], m3200_4());
    let joined = pages.iter().find(|p| p.address == ric as u64).expect("message emitted");
    assert_eq!(joined.text, "PART ONE PART TWO");
    assert!(!joined.partial && !joined.text.contains('\u{22ef}'));
}

#[test]
fn parse_unfinished_fragment_is_flushed_partial() {
    let first = alpha_phase(4242, "NEVER FINISHED ", AlphaOpts { fragmentno: 3, continued: 1, messageno: 9, long: false });
    let pages = decode_phases(&[first], m3200_4());
    assert_eq!(pages.len(), 1);
    assert!(pages[0].partial);
    assert_eq!(pages[0].text, "NEVER FINISHED  \u{22ef}");
}

fn soft_rel(weak: &[usize]) -> Vec<f32> {
    let mut rel = vec![1000.0f32; 32];
    for &p in weak {
        rel[p] = 20.0;
    }
    rel
}

#[test]
fn soft_bch_recovers_a_third_error_on_a_weak_bit() {
    let code = bch_encode(0x1abcd);
    let err = (1u32 << 3) | (1 << 12) | (1 << 25);
    let got = soft_bch_decode(code ^ err, &soft_rel(&[3, 12, 25]));
    assert!(got.ok);
    assert_eq!(got.word, code);
}

#[test]
fn soft_bch_refuses_to_guess_on_confident_bits() {
    let code = bch_encode(0x1abcd);
    let err = (1u32 << 3) | (1 << 12) | (1 << 25);
    let got = soft_bch_decode(code ^ err, &soft_rel(&[0, 1, 2]));
    assert!(!got.ok);
}

#[test]
fn soft_bch_passes_a_clean_word_through() {
    let code = bch_encode(0x1abcd);
    let got = soft_bch_decode(code ^ (1 << 7), &soft_rel(&[]));
    assert!(got.ok);
    assert_eq!(got.word, code);
}

#[test]
fn deinterleave_identity_for_every_mux() {
    for mux in [1usize, 2, 4] {
        let phases: Vec<Vec<u32>> = (0..mux)
            .map(|ph| (0..WORDS_PER_PHASE).map(|w| createcrc(swap32(((ph * 97 + w * 7 + 1) & 0x1fffff) as u32))).collect())
            .collect();
        let bits = interleave(&phases, mux);
        let out = deinterleave(&bits, mux, None);
        assert_eq!(out.len(), mux);
        for ph in 0..mux {
            for w in 0..WORDS_PER_PHASE {
                assert!(out[ph].ok[w], "mux {mux} phase {ph} word {w} valid");
                assert_eq!(out[ph].words[w], phases[ph][w], "mux {mux} phase {ph} word {w}");
            }
        }
    }
}

// ---- streaming over synthetic over-the-air FLEX audio ----

const OUTER: f32 = 4800.0;
const INNER: f32 = 1600.0;

fn bits_of(v: u32, n: u32) -> impl Iterator<Item = u8> {
    (0..n).rev().map(move |b| ((v >> b) & 1) as u8)
}

/// One frame as (frequency, duration) pieces, starting at the A word of Sync 1
/// (preceded by `dotting` alternating symbols). The data starts `152 + extra`
/// 1600-baud symbols after the A word; the frame is padded to 3000 symbols.
fn frame_pieces(mode: &Mode, phases: &[Vec<u32>], extra: usize, speed: f64, rng: &mut Rng) -> Vec<(f32, f64)> {
    let sym = |bit: u8| if bit != 0 { -OUTER } else { OUTER }; // decoder bit 1 = negative deviation
    let t1600 = 1.0 / (1600.0 * speed);
    let mut v: Vec<(f32, f64)> = Vec::new();
    for k in 0..64 {
        v.push((sym((k & 1) as u8), t1600));
    }
    let mut sync_bits: Vec<u8> = Vec::new();
    sync_bits.extend(bits_of(mode.a, 16));
    sync_bits.extend(bits_of(0xa6c6, 16));
    sync_bits.extend(bits_of(0xaaaa, 16));
    sync_bits.extend(bits_of(!mode.a & 0xffff, 16));
    for b in sync_bits {
        v.push((sym(b), t1600));
    }
    for _ in 0..(DATA_OFFSET + extra - 64) {
        v.push((sym((rng.next_f32() > 0.5) as u8), t1600));
    }
    let bits = interleave(phases, mode.mux);
    let t_data = 1.0 / (mode.rate as f64 * speed);
    if mode.fsk == 4 {
        let levels = [-OUTER, -INNER, INNER, OUTER];
        for pair in bits.chunks(2) {
            let s = (pair[0] << 1) | pair[1];
            let level = GRAY.iter().position(|&g| g == s as usize).unwrap();
            v.push((levels[level], t_data));
        }
    } else {
        // Data bits the other way up from Sync 1's: 1 is the higher frequency.
        for &b in &bits {
            v.push((-sym(b), t_data));
        }
    }
    // Pad to the 3000-symbol frame pitch (1.875 s) with idle dotting.
    let used: f64 = v.iter().map(|p| p.1).sum::<f64>() - 64.0 * t1600;
    let mut k = 0;
    while used + (k as f64) * t1600 < 3000.0 * t1600 {
        v.push((sym((k & 1) as u8), t1600));
        k += 1;
    }
    v
}

fn transmission(mode: &Mode, frames: &[Vec<Vec<u32>>], extra: usize, speed: f64, noise: f32, seed: u64) -> Vec<f32> {
    let mut rng = Rng(seed);
    let mut pieces = vec![(0.0f32, 0.05)];
    for f in frames {
        let mut f = f.clone();
        while f.len() < mode.mux {
            f.push(vec![0u32; WORDS_PER_PHASE]);
        }
        let f: Vec<Vec<u32>> = f.into_iter().enumerate().map(|(i, p)| fill(p, seed as u32 + i as u32)).collect();
        pieces.extend(frame_pieces(mode, &f, extra, speed, &mut rng));
    }
    pieces.push((0.0, 0.05));
    let mut a = render(&pieces, FS);
    // A one-pole low-pass stands in for a band-limited transmitter/receiver. The
    // synthetic signal is rectangular steps, which the original's edge
    // re-anchoring handles only for some amounts of smoothing on 4-level data
    // (it assumes a binary signal): the TypeScript decoder gives the same ok/fail
    // pattern as this port across 1.0/0.7/0.5/0.3 (see the report).
    channel(&mut a, if mode.rate == 3200 && mode.fsk == 4 { 0.6 } else { 0.7 }, noise, seed + 1);
    a
}

fn run(audio: &[f32], chunk: usize) -> Vec<Page> {
    let mut f = Flex::new(FS);
    let mut out = Vec::new();
    let mut i = 0;
    let mut k = 0usize;
    while i < audio.len() {
        let n = if chunk == 0 { audio.len() } else { chunk + (k * 13) % 71 };
        let e = (i + n).min(audio.len());
        f.push(&audio[i..e], &mut out);
        i = e;
        k += 1;
    }
    f.flush(&mut out);
    out
}

fn key(p: &Page) -> (u64, String) {
    (p.address, p.text.clone())
}

fn phases_for(mux: usize) -> Vec<Vec<u32>> {
    match mux {
        1 => vec![alpha_phase(1234567, "HELLO FLEX ONE", A)],
        2 => vec![alpha_phase(7968095, "LONG ADDRESS PAGE", AlphaOpts { long: true, ..A }), numeric_phase(555000, "1234")],
        _ => vec![
            alpha_phase(1111111, "FOUR PHASES A", A),
            numeric_phase(222222, "5678"),
            alpha_phase(7902564, "BRAVO LONG", AlphaOpts { long: true, ..A }),
            alpha_phase(1500000, "PHASE D", A),
        ],
    }
}

fn expect_pages(mux: usize) -> Vec<(u64, String)> {
    let mut v: Vec<(u64, String)> = match mux {
        1 => vec![(1234567, "HELLO FLEX ONE".into())],
        2 => vec![(7968095, "LONG ADDRESS PAGE".into()), (555000, "1234".into())],
        _ => vec![
            (1111111, "FOUR PHASES A".into()),
            (222222, "5678".into()),
            (7902564, "BRAVO LONG".into()),
            (1500000, "PHASE D".into()),
        ],
    };
    v.sort();
    v
}

fn sorted(pages: &[Page]) -> Vec<(u64, String)> {
    let mut v: Vec<_> = pages.iter().map(key).collect();
    v.sort();
    v
}

#[test]
fn audio_every_mode_decodes() {
    for (mi, mode) in MODES.iter().enumerate() {
        let frames = vec![phases_for(mode.mux)];
        let audio = transmission(mode, &frames, 5, 1.0, 0.0, 10 + mi as u64);
        let out = run(&audio, 0);
        assert_eq!(sorted(&out), expect_pages(mode.mux), "mode {}: {out:?}", mode.name);
        for p in &out {
            assert_eq!(p.mode, Some(mode.name));
            assert_eq!(p.baud, mode.baud);
        }
    }
}

#[test]
fn audio_two_frames_reassemble_an_alpha_fragmented_across_frames() {
    let mode = m3200_4();
    let f1 = vec![
        alpha_phase(987654, "PART ONE ", AlphaOpts { fragmentno: 3, continued: 1, messageno: 7, long: false }),
        numeric_phase(555000, "9876"),
    ];
    let f2 = vec![
        alpha_phase(987654, "PART TWO", AlphaOpts { fragmentno: 0, continued: 0, messageno: 7, long: false }),
        numeric_phase(444444, "4321"),
    ];
    let audio = transmission(mode, &[f1, f2], 5, 1.0, 0.0, 77);
    let out = run(&audio, 0);
    let got = sorted(&out);
    assert_eq!(
        got,
        vec![(444444, "4321".to_string()), (555000, "9876".to_string()), (987654, "PART ONE PART TWO".to_string())],
        "{out:?}"
    );
    let joined = out.iter().find(|p| p.address == 987654).unwrap();
    assert_eq!(joined.frame, Some(1));
}

#[test]
fn audio_with_noise_symbol_clock_error_and_every_alignment_offset() {
    let mode = m3200_4();
    for (extra, speed, noise) in [(0usize, 1.0, 30.0f32), (7, 1.0003, 30.0), (12, 0.9997, 10.0)] {
        let frames = vec![phases_for(2)];
        let audio = transmission(mode, &frames, extra, speed, noise, 99 + extra as u64);
        let out = run(&audio, 0);
        assert_eq!(sorted(&out), expect_pages(2), "extra {extra} speed {speed} noise {noise}: {out:?}");
    }
}

#[test]
fn small_uneven_chunks_match_one_big_push() {
    let mode = m3200_4();
    let f1 = vec![
        alpha_phase(987654, "PART ONE ", AlphaOpts { fragmentno: 3, continued: 1, messageno: 7, long: false }),
        numeric_phase(555000, "9876"),
    ];
    let f2 = vec![
        alpha_phase(987654, "PART TWO", AlphaOpts { fragmentno: 0, continued: 0, messageno: 7, long: false }),
        numeric_phase(444444, "4321"),
    ];
    let audio = transmission(mode, &[f1, f2], 5, 1.0, 20.0, 77);
    let whole = run(&audio, 0);
    assert_eq!(whole.len(), 3, "{whole:?}");
    for chunk in [137usize, 1, 4001] {
        assert_eq!(run(&audio, chunk), whole, "chunk {chunk}");
    }
    // Same for the 6400/4 (3200-symbol) path.
    let m = &MODES[3];
    let audio = transmission(m, &[phases_for(4)], 5, 1.0, 0.0, 6);
    let whole = run(&audio, 0);
    assert_eq!(sorted(&whole), expect_pages(4), "{whole:?}");
    assert_eq!(run(&audio, 137), whole);
}

#[test]
fn audio_at_25600_hz() {
    // The rate the argusrf notes use for the real capture.
    let fs = 25600.0;
    for (mi, mode) in [(0u32, &MODES[0]), (2, &MODES[2])] {
        let mut rng = Rng(8);
        let mut pieces = vec![(0.0f32, 0.05)];
        let mut ph = phases_for(mode.mux);
        while ph.len() < mode.mux {
            ph.push(vec![0; WORDS_PER_PHASE]);
        }
        let ph: Vec<Vec<u32>> = ph.into_iter().enumerate().map(|(i, p)| fill(p, 10 + mi + i as u32)).collect();
        pieces.extend(frame_pieces(mode, &ph, 5, 1.0, &mut rng));
        pieces.push((0.0, 0.05));
        let mut a = render(&pieces, fs);
        channel(&mut a, 0.7, 0.0, 1);
        if let Ok(dir) = std::env::var("FLEX_DUMP_DIR") {
            let bytes: Vec<u8> = a.iter().flat_map(|v| v.to_le_bytes()).collect();
            std::fs::write(format!("{dir}/r25600_{}.f32", mode.mux), bytes).unwrap();
        }
        let mut f = Flex::new(fs);
        let mut out = Vec::new();
        for c in a.chunks(137) {
            f.push(c, &mut out);
        }
        f.flush(&mut out);
        assert_eq!(sorted(&out), expect_pages(mode.mux), "mode {}: {out:?}", mode.name);
    }
}

#[test]
fn flush_resets_and_a_second_transmission_decodes() {
    let mode = m3200_4();
    let audio = transmission(mode, &[phases_for(2)], 5, 1.0, 0.0, 3);
    let mut f = Flex::new(FS);
    let mut out = Vec::new();
    for _ in 0..2 {
        for c in audio.chunks(500) {
            f.push(c, &mut out);
        }
        f.flush(&mut out);
    }
    assert_eq!(out.len(), 4, "{out:?}");
}

#[test]
fn opposite_polarity_audio_decodes() {
    let mode = m3200_4();
    let mut audio = transmission(mode, &[phases_for(2)], 5, 1.0, 0.0, 4);
    for v in audio.iter_mut() {
        *v = -*v;
    }
    let out = run(&audio, 0);
    assert_eq!(sorted(&out), expect_pages(2), "{out:?}");
}

// ---- the real 929 MHz capture ----

#[test]
fn real_929_mhz_capture_matches_multimon_ng() {
    // (A capture of your own: TEST_CAPTURES names the folder it is in.)
    let base = format!("{}/929.615339M-065651.192-12.1s.sigmf", std::env::var("TEST_CAPTURES").unwrap_or_default());
    let Some(iq) = read_cf32(&format!("{base}-data")) else {
        eprintln!("note: {base}-data not present set TEST_CAPTURES), skipping the real FLEX capture test");
        return;
    };
    let fs_in = sigmf_rate(&format!("{base}-meta")).unwrap_or(25600.0);
    let hz = fm_demod(&iq, fs_in);
    // docs/FLEX-DECODE-TODO.md: multimon-ng -a FLEX_NEXT on this recording gave
    // the long capcodes 7968095 and 7902564 (the notes do not list message counts
    // or text, so those are the only expectations).
    let want = [7968095u64, 7902564];
    for fs_out in [25600.0f64, 22050.0] {
        let audio = if (fs_out - fs_in).abs() < 1.0 {
            hz.iter().map(|v| v * UNITS_PER_HZ).collect::<Vec<f32>>()
        } else {
            resample_hz_to_units(&hz, fs_in, fs_out, 10_000.0)
        };
        let mut f = Flex::new(fs_out);
        let mut out = Vec::new();
        for c in audio.chunks(4096) {
            f.push(c, &mut out);
        }
        f.flush(&mut out);
        eprintln!("real FLEX capture at {fs_out} Hz: {} pages", out.len());
        for p in &out {
            eprintln!("  {} {} {:?}", p.address, p.mode.unwrap_or(""), p.text);
        }
        for w in want {
            assert!(out.iter().any(|p| p.address == w), "capcode {w} not decoded at {fs_out} Hz");
        }
    }
}

/// Writes synthetic transmissions to $FLEX_DUMP_DIR for cross-checking against the
/// TypeScript decoder (see the report).
#[test]
#[ignore]
fn dump_synthetic_transmissions() {
    let dir = std::env::var("FLEX_DUMP_DIR").unwrap();
    for (mi, mode) in MODES.iter().enumerate() {
        let audio = transmission(mode, &[phases_for(mode.mux)], 5, 1.0, 0.0, 10 + mi as u64);
        let bytes: Vec<u8> = audio.iter().flat_map(|v| v.to_le_bytes()).collect();
        std::fs::write(format!("{dir}/mode{mi}.f32"), bytes).unwrap();
        let out = run(&audio, 0);
        println!("mode {} rust pages: {:?}", mode.name, sorted(&out));
    }
    let mode = m3200_4();
    for (k, noise) in [10.0f32, 30.0, 60.0, 100.0].iter().enumerate() {
        let audio = transmission(mode, &[phases_for(2)], 0, 1.0, *noise, 99);
        let bytes: Vec<u8> = audio.iter().flat_map(|v| v.to_le_bytes()).collect();
        std::fs::write(format!("{dir}/noisy{k}.f32"), bytes).unwrap();
        let out = run(&audio, 0);
        println!("noise {noise} rust pages: {:?}", sorted(&out));
    }
}

#[test]
fn memory_stays_bounded_over_many_frames() {
    let mode = m3200_4();
    let frames: Vec<Vec<Vec<u32>>> = (0..10)
        .map(|i| vec![numeric_phase(100000 + i, &format!("{:04}", 1000 + i)), numeric_phase(200000 + i, "4321")])
        .collect();
    let audio = transmission(mode, &frames, 5, 1.0, 20.0, 77);
    let mut f = Flex::new(FS);
    let mut out = Vec::new();
    let mut peak = 0usize;
    for c in audio.chunks(1000) {
        f.push(c, &mut out);
        for ch in &f.chains {
            peak = peak.max(ch.s1.buffered() + ch.a.h.bits.len() * 3 + ch.raw.v.len());
        }
    }
    f.flush(&mut out);
    assert_eq!(out.len(), 20, "{out:?}");
    assert!(peak < 120_000, "peak buffered {peak} for {} samples", audio.len());
    assert!(audio.len() > 400_000);
}
