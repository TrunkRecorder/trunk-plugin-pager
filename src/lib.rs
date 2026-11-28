//! Streaming POCSAG and FLEX pager decoders.
//!
//! Both decoders take FM-discriminator audio: mono samples at the rate given to
//! `new`, in 16-bit-integer scale (`16384.0` = 5 kHz deviation), fed in chunks as
//! it arrives from a radio while the carrier is up. Call `flush` when the
//! transmission ends. Pages are appended to the `out` vector as they decode.
//!
//! Ports of `bch.ts`, `pocsag.ts` and `flexOTA.ts` from argusrf (see the doc
//! comments in each module for what changed to make them streaming).

// Index loops are how these decoders read: symbol k, word w, bit b of several arrays at once.
#![allow(clippy::needless_range_loop, clippy::type_complexity)]

pub mod bch;
pub mod flex;
pub mod plugin;
pub mod pocsag;
mod slicer;
#[cfg(test)]
mod testsig;
pub mod wav;

pub use flex::Flex;
pub use pocsag::Pocsag;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    Pocsag,
    Flex,
}

/// What a page carries. POCSAG picks Alpha or Numeric by the same heuristic as
/// the original (alpha if the 7-bit text is >= 80% printable and has a letter);
/// an address with no message codewords is a Tone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PageKind {
    Alpha,
    Numeric,
    Tone,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Page {
    pub protocol: Protocol,
    /// 512/1200/2400 for POCSAG; 1600/3200/6400 for FLEX (the mode's bit rate).
    pub baud: u32,
    /// Capcode / RIC. POCSAG: 18-bit address * 8 + frame position.
    pub address: u64,
    /// POCSAG function bits 0..3; `None` for FLEX.
    pub function: Option<u8>,
    pub kind: PageKind,
    pub text: String,
    /// BCH bit errors corrected in the codewords this page was built from. The
    /// originals do not track this per page; it is summed here from each word's
    /// `corrected` count. A FLEX word recovered by soft decision counts as 3.
    pub errors: u32,
    // ---- additions over the originals ----
    /// FLEX mode name as the original labels it ("1600/2", "3200/2", "3200/4",
    /// "6400/4"); `None` for POCSAG.
    pub mode: Option<&'static str>,
    /// FLEX: index of the frame (sync found) within this transmission that
    /// completed the page; `None` for POCSAG.
    pub frame: Option<u32>,
    /// FLEX alpha fragment that never saw its continuation (the original appends
    /// " ⋯" to the text; that is kept, this flag just makes it machine-readable).
    pub partial: bool,
}
