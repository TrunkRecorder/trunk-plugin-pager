//! Decode POCSAG and FLEX from saved `fm.discriminator` tap files: `cargo run --release --example decode -- <file.wav>…`
//! (16-bit mono WAV, as the recorder's `taps` setting saves them).

use trunk_plugin_pager::{Flex, Pocsag};

fn main() {
    for path in std::env::args().skip(1) {
        let Some((rate, samples)) = trunk_plugin_pager::wav::read(&path) else {
            eprintln!("{path}: not a 16-bit mono WAV");
            continue;
        };
        // (The decoders work on the signal's own levels: 16-bit scale as it comes.)
        let audio: Vec<f32> = samples.iter().map(|&v| v as f32).collect();
        let mut out = Vec::new();
        let (mut p, mut f) = (Pocsag::new(rate as f64), Flex::new(rate as f64));
        p.push(&audio, &mut out);
        p.flush(&mut out);
        f.push(&audio, &mut out);
        f.flush(&mut out);
        println!(
            "{path}: {} page(s){}",
            out.len(),
            p.lock().map_or(String::new(), |(baud, inv, syncs)| format!(", POCSAG {baud} locked (inverted {inv}, {syncs} syncs)"))
        );
        for g in out {
            println!(
                "  {:?} {} {} addr {} fn {:?} {:?} errs {}: {:?}",
                g.protocol,
                g.baud,
                g.mode.unwrap_or(""),
                g.address,
                g.function,
                g.kind,
                g.errors,
                g.text
            );
        }
    }
}
