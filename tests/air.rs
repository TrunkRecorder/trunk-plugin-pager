//! Taps recorded off the air (`fm.discriminator`), read from the folder `TEST_CAPTURES` names:
//! they are not kept in the repository, because pages carry people's messages.

use trunk_plugin_pager::{Flex, Page, wav};

/// The pages in tap `name`, or none when it isn't there.
fn decode(name: &str) -> Option<Vec<Page>> {
    let dir = std::env::var("TEST_CAPTURES").ok()?;
    let Some((rate, pcm)) = wav::read(&format!("{dir}/{name}")) else {
        eprintln!("note: {dir}/{name} not present, skipping");
        return None;
    };
    let audio: Vec<f32> = pcm.iter().map(|&v| v as f32).collect();
    let mut f = Flex::new(rate as f64);
    let mut out = Vec::new();
    f.push(&audio, &mut out);
    f.flush(&mut out);
    Some(out)
}

/// FLEX 6400/4 bursts at 929.6125 MHz (2–5 s, one to three frames): every one has pages.
#[test]
fn flex_bursts_decode() {
    for name in [
        "17_929612500-tap_2.fm.discriminator.wav",
        "35_929612500-tap_3.fm.discriminator.wav",
        "48_929612500-tap_4.fm.discriminator.wav",
        "54_929612500-tap_6.fm.discriminator.wav",
    ] {
        let Some(pages) = decode(name) else { continue };
        assert!(!pages.is_empty(), "{name}: no pages");
    }
}
