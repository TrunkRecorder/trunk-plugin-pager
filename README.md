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

- **POCSAG**: decodes multimon-ng's samples at 512, 1200 and 2400 baud exactly, and synthetic
  signals with noise and offset in either polarity. No real POCSAG channel was on the air here.
- **FLEX**: decodes multimon-ng's real 1600/2 sample (a Dutch P2000 test alarm: every page its
  test expects, 35 in all) and real 6400/4 off the air at 929.6125 MHz (every burst), as well
  as synthetic signals in all four modes. No 3200/2 or 3200/4 recording has been tried.
- A random codeword passes BCH(31,21) about half the time, so noise after a POCSAG lock can make
  a few junk pages.

## Developing

```bash
cargo test                       # TEST_CAPTURES=<folder> for the recordings in tests/public.rs and tests/air.rs
cargo run --release --example decode -- tap.fm.discriminator.wav …   # pages in saved taps
```

Save taps with the recorder's `taps` setting (`fm.discriminator`). Tests that read a capture of
your own look in the folder `TEST_CAPTURES` names.

The decoders are Rust ports of ArgusRF's `pocsag.ts`, `bch.ts` and `flexOTA.ts`, made streaming:
a shared slicer with Gardner timing (`src/slicer.rs`), every POCSAG baud and both polarities
tried at once with only the leader reporting, FLEX frames decoded as their symbols arrive. One
deliberate change: a POCSAG message carries on into the next batch rather than ending at each.

## Licence

GPL-2.0-or-later (see LICENSE). The decoders are ports of ArgusRF's TypeScript ones; its FLEX
decoder came from [jjwbruijn/POCSAG_FLEX_Modem](https://github.com/jjwbruijn/POCSAG_FLEX_Modem),
checked against [multimon-ng](https://github.com/EliasOenal/multimon-ng) (GPL-2.0), whose mode
codes and sync tolerances are used here.
