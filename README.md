# Pager

A [Trunk Recorder Pro](https://github.com/TrunkRecorder/trunk-recorder-pro) plugin that decodes
POCSAG and FLEX pages from paging channels and keeps them with the call they were heard on.

It listens to the FM discriminator tap (`tap.fm.discriminator`) of every channel on the systems
it's turned on for, and sends each page back as a `page` [product](https://github.com/TrunkRecorder/trunk-recorder-pro/blob/main/docs/developer/plugins/events.md#products)
of the call. Turn on **Data only** for the system in Setup → Archive: its calls are then kept for
their pages alone, without audio, and a call with nothing decoded isn't kept.

| Setting | Default | |
|---|---|---|
| POCSAG | on | 512, 1200 and 2400 baud |
| FLEX | on | 1600/2, 3200/2, 3200/4 and 6400/4 |

## Status

Needs the recorder with call products (TrunkRecorder/trunk-recorder-pro#283); until an SDK
release has them, this builds against that branch.

- **POCSAG**: decodes synthetic signals at every baud, either polarity, with noise and offset.
  It locks on a real 1200 baud capture but hasn't decoded a real page yet: none was on the air
  here.
- **FLEX**: decodes synthetic signals in all four modes. It decodes nothing yet from real
  929.6125 MHz FLEX (`tests/air`, the ignored `flex_bursts_decode`).
- A random codeword passes BCH(31,21) about half the time, so noise after a POCSAG lock can make
  a few junk pages.

## Developing

```bash
cargo test
cargo run --release --example decode -- tap.fm.discriminator.wav …   # pages in saved taps
```

Save taps with the recorder's `taps` setting (`fm.discriminator`). Tests that read a capture of
your own look in the folder `TEST_CAPTURES` names.

The decoders are Rust ports of ArgusRF's `pocsag.ts`, `bch.ts` and `flexOTA.ts`, made streaming:
a shared slicer with Gardner timing (`src/slicer.rs`), every POCSAG baud and both polarities
tried at once with only the leader reporting, FLEX frames decoded as their symbols arrive. One
deliberate change: a POCSAG message carries on into the next batch rather than ending at each.
