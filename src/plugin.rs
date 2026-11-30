//! The plugin: tap chunks in, pages out as products of the call on the channel.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use crate::{Flex, PageKind, Pocsag, Protocol};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use trunk_recorder_plugin::{Host, Manifest, NoConfig, Page, PageFormat, Plugin, Product, Setup, Tap, TapChunk, TapData};

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase", default)]
pub struct Config {
    /// POCSAG
    ///
    /// Decode POCSAG (512, 1200 and 2400 baud).
    pocsag: bool,
    /// FLEX
    ///
    /// Decode FLEX (1600 and 3200 symbols a second).
    flex: bool,
}

impl Default for Config {
    fn default() -> Self {
        Config { pocsag: true, flex: true }
    }
}

/// A stream nothing came on for this long ended without its last chunk.
const STALE: Duration = Duration::from_secs(120);
/// Pages kept for a stream whose call hasn't been named yet.
const HELD_MOST: usize = 256;

/// One transmission on one channel, being decoded.
struct Stream {
    pocsag: Option<Pocsag>,
    flex: Option<Flex>,
    /// The call on the channel, once a chunk has named it.
    call_id: Option<u32>,
    /// Decoded before the call was named: (when, page).
    held: Vec<(f64, Page)>,
    touched: Instant,
}

pub struct Pager {
    host: Host,
    config: Config,
    streams: HashMap<u64, Stream>,
}

impl Plugin for Pager {
    type Config = Config;
    type SystemConfig = NoConfig;

    fn manifest() -> Manifest {
        Manifest { name: "Pager".into(), subscribe: vec![Tap::FmDiscriminator.topic()], ..trunk_recorder_plugin::manifest!() }
    }

    fn start(host: Host, setup: Setup<Config, NoConfig>) -> Result<Self, String> {
        if !setup.config.pocsag && !setup.config.flex {
            return Err("Turn on POCSAG or FLEX: there's nothing to decode.".into());
        }
        Ok(Pager { host, config: setup.config, streams: HashMap::new() })
    }

    fn tap(&mut self, chunk: TapChunk) {
        if chunk.tap != Tap::FmDiscriminator {
            return;
        }
        if chunk.first {
            self.streams.retain(|_, s| s.touched.elapsed() < STALE);
        }
        let TapData::Pcm { rate, samples } = &chunk.data else { return };
        let s = self.streams.entry(chunk.stream).or_insert_with(|| Stream {
            pocsag: self.config.pocsag.then(|| Pocsag::new(*rate as f64)),
            flex: self.config.flex.then(|| Flex::new(*rate as f64)),
            call_id: None,
            held: Vec::new(),
            touched: Instant::now(),
        });
        s.touched = Instant::now();
        s.call_id = chunk.call_id.or(s.call_id);
        // (The decoders work on the signal's own levels: 16-bit scale as it comes.)
        let audio: Vec<f32> = samples.iter().map(|&v| v as f32).collect();
        let mut pages = Vec::new();
        if let Some(d) = &mut s.pocsag {
            d.push(&audio, &mut pages);
        }
        if let Some(d) = &mut s.flex {
            d.push(&audio, &mut pages);
        }
        if chunk.last {
            if let Some(d) = &mut s.pocsag {
                d.flush(&mut pages);
            }
            if let Some(d) = &mut s.flex {
                d.flush(&mut pages);
            }
        }
        s.held.extend(pages.into_iter().map(|p| (chunk.time, page(p))));
        if let Some(id) = s.call_id {
            for (time, p) in s.held.drain(..) {
                self.host.product(Product::live(id, time, p));
            }
        } else {
            let over = s.held.len().saturating_sub(HELD_MOST);
            s.held.drain(..over);
        }
        if chunk.last
            && let Some(s) = self.streams.remove(&chunk.stream).filter(|s| !s.held.is_empty())
        {
            self.host.debug(format!("{} {:.4} MHz: {} pages with no call to go with", chunk.short_name, chunk.freq_hz / 1e6, s.held.len()));
        }
    }
}

/// A decoded page as the recorder's `page` product has it.
fn page(p: crate::Page) -> Page {
    Page {
        protocol: match p.protocol {
            Protocol::Pocsag => "pocsag",
            Protocol::Flex => "flex",
        }
        .into(),
        baud: p.baud,
        address: p.address,
        function: p.function,
        format: match p.kind {
            PageKind::Alpha => PageFormat::Alpha,
            PageKind::Numeric => PageFormat::Numeric,
            PageKind::Tone => PageFormat::Tone,
        },
        text: p.text,
        errors: p.errors,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testsig::{channel, nrz, render};
    use trunk_recorder_plugin::{HostMessage, ProductData, VoiceMode, testing};

    fn chunk(stream: u64, seq: u32, n: usize, call_id: Option<u32>, samples: &[f32]) -> HostMessage {
        HostMessage::Tap(TapChunk {
            tap: Tap::FmDiscriminator,
            stream,
            seq,
            first: seq == 0,
            last: seq as usize == n - 1,
            offset: 0,
            system: 0,
            system_id: 1,
            short_name: "pagers".into(),
            freq_hz: 152.24e6,
            slot: 0,
            call_id,
            talkgroup: None,
            unit: None,
            voice_mode: Some(VoiceMode::Fm),
            decrypted: false,
            time: 1000.0 + seq as f64,
            data: TapData::Pcm { rate: 22_050, samples: samples.iter().map(|&v| v as i16).collect() },
            notes: Vec::new(),
        })
    }

    /// A POCSAG transmission as the tap gives it (half scale = 5 kHz), in chunks; the call is
    /// named from the second chunk on.
    #[test]
    fn a_page_on_the_tap_is_a_product_of_the_call_on_the_channel() {
        let bits = crate::pocsag::enc::encode_alpha(1234560, 3, "ENGINE 4 RESPOND");
        let mut pieces = vec![(0.0f32, 0.05)];
        pieces.extend(nrz(&bits, 1200.0, 4500.0, false));
        pieces.push((0.0, 0.05));
        let mut audio = render(&pieces, 22_050.0);
        channel(&mut audio, 0.7, 0.0, 1);
        let parts: Vec<&[f32]> = audio.chunks(2205).collect();
        let dir = testing::temp_dir("pager");
        let mut msgs = vec![HostMessage::Hello(testing::hello(&dir, serde_json::json!({})))];
        msgs.extend(parts.iter().enumerate().map(|(i, p)| chunk(9, i as u32, parts.len(), (i > 0).then_some(41), p)));
        let out = testing::run::<Pager>(msgs);
        assert!(out.ready());
        let made = out.products();
        assert_eq!(made.len(), 1, "{made:?}");
        assert_eq!((made[0].call_id, made[0].transmission_id.as_str(), made[0].kind()), (Some(41), "", "page"));
        let ProductData::Page(p) = &made[0].data else { panic!("{:?}", made[0].data) };
        assert_eq!(
            (p.protocol.as_str(), p.baud, p.address, p.function, p.format, p.text.as_str()),
            ("pocsag", 1200, 1234560, Some(3), PageFormat::Alpha, "ENGINE 4 RESPOND")
        );
    }

    /// With no call on the channel there is nothing for a page to be a product of.
    #[test]
    fn a_page_with_no_call_is_not_sent() {
        let bits = crate::pocsag::enc::encode_alpha(1234560, 3, "NOBODY'S");
        let mut pieces = vec![(0.0f32, 0.05)];
        pieces.extend(nrz(&bits, 1200.0, 4500.0, false));
        pieces.push((0.0, 0.05));
        let audio = render(&pieces, 22_050.0);
        let dir = testing::temp_dir("pager-no-call");
        let out = testing::run::<Pager>([HostMessage::Hello(testing::hello(&dir, serde_json::json!({}))), chunk(1, 0, 1, None, &audio)]);
        assert!(out.products().is_empty());
        assert!(testing::run::<Pager>([HostMessage::Hello(testing::hello(&dir, serde_json::json!({ "pocsag": false, "flex": false })))]).exit_code != 0);
    }
}
