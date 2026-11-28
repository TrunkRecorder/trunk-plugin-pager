//! pager — a Trunk Recorder Pro plugin that decodes POCSAG and FLEX pages.
//!
//! It listens to the FM discriminator tap (`tap.fm.discriminator`) of the systems it is on
//! for and sends each page it decodes back as a product of the call on the channel
//! (`call.product`, kind `page`). Mark the system **Data only** in the recorder and its
//! calls are kept for their pages, without their audio.

fn main() {
    trunk_recorder_plugin::run::<trunk_plugin_pager::plugin::Pager>();
}
