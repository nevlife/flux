use flux_core::{Channel, Published, QoS};

/// Two loans commit in the reverse of their claim order with two older frames in the other slots.
/// The publishes after them overwrite the two oldest frames, never the newer one committed first,
/// so the frames left are the four newest.
#[test]
fn a_loan_committed_before_an_earlier_one_is_overwritten_after_every_older_frame() {
    let mut ch = Channel::new(8, 4).unwrap();
    ch.set_qos(QoS::new(4).unwrap()).unwrap();
    assert_eq!(ch.publish(b"1"), Published::Ok);
    assert_eq!(ch.publish(b"2"), Published::Ok);
    let mut a = ch.loan().unwrap();
    let mut b = ch.loan().unwrap();
    a.data_mut()[0] = b'4';
    b.data_mut()[0] = b'3';
    assert_eq!(b.commit_len(1), Published::Ok);
    assert_eq!(a.commit_len(1), Published::Ok);
    assert_eq!(ch.publish(b"5"), Published::Ok);
    assert_eq!(ch.publish(b"6"), Published::Ok);
    let mut left = Vec::new();
    while let Some(v) = ch.take() {
        left.push(v.data().to_vec());
    }
    assert_eq!(left, [b"3", b"4", b"5", b"6"]);
    assert_eq!(ch.lost(), 2);
}
