//! Public recordings with known pages, read from the folder `TEST_CAPTURES` names (skipped
//! when unset). They aren't kept here: multimon-ng's samples are GPL, others carry people's
//! messages. multimon-ng's are FLAC: make 16-bit mono 22,050 Hz WAVs of them with
//! `sox <name>.flac <name>.wav` (github.com/EliasOenal/multimon-ng, test/samples).

use trunk_plugin_pager::{wav, Flex, Page, Pocsag};

/// The pages in `name`, or none when it isn't there.
fn decode(name: &str) -> Option<Vec<Page>> {
    let dir = std::env::var("TEST_CAPTURES").ok()?;
    let Some((rate, pcm)) = wav::read(&format!("{dir}/{name}")) else {
        eprintln!("note: {dir}/{name} not present, skipping");
        return None;
    };
    let audio: Vec<f32> = pcm.iter().map(|&v| v as f32).collect();
    let mut out = Vec::new();
    let (mut p, mut f) = (Pocsag::new(rate as f64), Flex::new(rate as f64));
    p.push(&audio, &mut out);
    p.flush(&mut out);
    f.push(&audio, &mut out);
    f.flush(&mut out);
    Some(out)
}

fn has(pages: &[Page], address: u64, text: &str) -> bool {
    pages.iter().any(|p| p.address == address && p.text == text)
}

/// multimon-ng's POCSAG samples, one at each rate (the 1200 and 2400 ones send their text
/// twice in the one message: what its codewords hold).
#[test]
fn pocsag_samples() {
    for (name, baud, address, text) in [
        ("POCSAG_sample_-_512_bps.wav", 512, 273040, "512 B SIDE ZZZZZZ"),
        ("POCSAG_sample_-_1200_bps.wav", 1200, 273040, "+++TIME=0008300324+++TIME=0008300324"),
        ("POCSAG_sample_-_2400_bps.wav", 2400, 1022869, "+++TIME=0008300324+++TIME=0008300324"),
    ] {
        let Some(pages) = decode(name) else { continue };
        assert_eq!(pages.iter().map(|p| (p.baud, p.address, p.text.as_str())).collect::<Vec<_>>(), [(baud, address, text)], "{name}");
    }
}

/// multimon-ng's FLEX 1600/2 sample (a Dutch P2000 test alarm): the pages its own test
/// expects are among those found, and none of them has many errors.
#[test]
fn flex_1600_sample() {
    let Some(pages) = decode("FLEX_1600_2fsk_P2000_proef_alarm.wav") else { return };
    let alarm = "Test: Proefalarm Ochtend Brandweer Veiligheidsregio Rotterdam Rijnmond.";
    for (address, text) in [(1120103, "test"), (1180000, "TESTOPROEP MOB"), (1400521, alarm), (1400141, alarm), (1123201, "B2 Eindhoven Rit: 105012")] {
        assert!(has(&pages, address, text), "{address} {text:?}");
    }
    assert!(pages.iter().any(|p| p.text == "A2 (DIA: ja) AMBU 17133 G v Voorneweg 3233TM Oostvoorne OTVOOR bon 125033"), "the group call");
    assert!(pages.len() >= 30 && pages.iter().all(|p| p.errors <= 10 && p.mode == Some("1600/2")), "{} pages", pages.len());
}
