use flux_core::{Channel, DType, Published};

/// Every element type, listed by hand: a list made with `DType::from_raw` would lose any type
/// it stopped knowing.
const ALL: [DType; 12] = [
    DType::U8,
    DType::I8,
    DType::U16,
    DType::I16,
    DType::U32,
    DType::I32,
    DType::U64,
    DType::I64,
    DType::F16,
    DType::F32,
    DType::F64,
    DType::BF16,
];

/// Fails to build when a type is added and not listed in `ALL`.
const fn listed(d: DType) -> bool {
    match d {
        DType::U8
        | DType::I8
        | DType::U16
        | DType::I16
        | DType::U32
        | DType::I32
        | DType::U64
        | DType::I64
        | DType::F16
        | DType::F32
        | DType::F64
        | DType::BF16 => true,
    }
}

/// A frame of each element type is taken with its type, item size, shape and bytes.
#[test]
fn a_frame_of_every_element_type_round_trips() {
    let mut ch = Channel::new(256, 2).unwrap();
    for dt in ALL {
        assert!(listed(dt));
        let n = 3 * dt.size() as usize;
        let data: Vec<u8> = (0..n)
            .map(|i| u8::try_from(i).unwrap() ^ dt as u8)
            .collect();
        assert_eq!(ch.publish_typed(&data, dt, &[3]), Published::Ok, "{dt:?}");
        let v = ch.take().unwrap_or_else(|| panic!("{dt:?} was not taken"));
        assert_eq!(v.meta().dtype(), Some(dt));
        assert_eq!(v.meta().itemsize, dt.size(), "{dt:?}");
        assert_eq!(v.meta().shape(), &[3], "{dt:?}");
        assert_eq!(v.data(), data, "{dt:?}");
    }
    assert_eq!(ch.refused().bad_frame, 0);
}
