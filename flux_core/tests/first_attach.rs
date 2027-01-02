use flux_core::Channel;

/// 0 is an unattached subscription's. Alone in its file: this is the process's first channel.
#[test]
fn the_first_channel_of_a_process_is_not_numbered_as_unattached() {
    assert_ne!(Channel::new(64, 2).unwrap().attach_generation(), 0);
}
