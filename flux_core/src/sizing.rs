//! How large and how many slots a publisher gets when its caller passes 0. Every default and every
//! rule for them is here; the bindings pass 0 through.

use crate::channel::{Alloc, Growth};
use crate::error::{Error, Result};
use crate::layout::{MIN_SLOT_COUNT, PAYLOAD_ALIGN, align_up};
use crate::qos::DEFAULT_DEPTH;

/// 0: `slot_size` decides.
pub const DEFAULT_SLOT_SIZE: u32 = 0;
/// The slot of a publisher with no generated type given no size: its payload is the whole frame.
pub const UNTYPED_SLOT_SIZE: u32 = 8 << 20;
/// Room a typed slot keeps after its scalar block for the message's own strings; its arrays go to
/// the arena.
pub const SLOT_STRING_BYTES: u32 = 4096;
pub const DEFAULT_SLOT_COUNT: u32 = 0;

/// A publisher left at count 0 starts with memory for one slot to write and a default depth to
/// read, and adds slots up to its count (`Channel::claim`).
pub const START_SLOTS: u32 = 1 + DEFAULT_DEPTH;

/// What the slots of one publisher may take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bound {
    pub budget_bytes: u64,
    pub max_slots: u32,
}

pub const HOST_BOUND: Bound = Bound {
    budget_bytes: 256 << 20,
    max_slots: 256,
};

/// The slot of a generated type with `scalar_bytes` of scalar block: that and the string room, in
/// pages. None past what a slot can be.
#[must_use]
pub const fn typed_slot_size(scalar_bytes: u32) -> Option<u32> {
    match scalar_bytes.checked_add(SLOT_STRING_BYTES) {
        #[allow(clippy::cast_possible_truncation, reason = "one page")]
        Some(n) => n.checked_next_multiple_of(PAYLOAD_ALIGN as u32),
        None => None,
    }
}

/// `asked`, or for 0 the slot of the generated type with `scalar_bytes` (None: not one).
pub fn slot_size(asked: u32, scalar_bytes: Option<u32>) -> Result<u32> {
    match (asked, scalar_bytes) {
        (0, Some(scalar)) => typed_slot_size(scalar).ok_or_else(|| {
            Error::InvalidArgument(format!(
                "a message with {scalar} bytes of fixed fields does not fit a slot"
            ))
        }),
        (0, None) => Ok(UNTYPED_SLOT_SIZE),
        (n, _) => Ok(n),
    }
}

/// `bound`'s budget over the slot, within `MIN_SLOT_COUNT..=max_slots`.
#[must_use]
pub fn max_slots(slot_size: u32, bound: Bound) -> u32 {
    let stride = align_up(slot_size as usize, PAYLOAD_ALIGN) as u64;
    let n = (bound.budget_bytes / stride.max(1))
        .clamp(u64::from(MIN_SLOT_COUNT), u64::from(bound.max_slots));
    u32::try_from(n).unwrap_or(bound.max_slots)
}

/// The slots of `count` that have memory from the start: all of them when the caller asked for a
/// count, else `START_SLOTS`.
#[must_use]
pub fn start_slots(asked: u32, count: u32) -> u32 {
    if asked != 0 {
        return count;
    }
    START_SLOTS.min(count)
}

/// The default slot of an `Alloc::Slot` publisher, sized for a frame's arrays, not its scalars: an
/// HD image (1280x720 BGRA, 3.52 MiB) fits.
pub const SLOT_ALLOC_SLOT_SIZE: u32 = 4 << 20;
pub const SLOT_ALLOC_MAX_SLOT_SIZE: u32 = 16 << 20;
/// Slots an `Alloc::Slot` publisher starts with: a subscriber holding seven frames to pair them
/// with another topic, the one being written, the newest in flight, and room to spare.
pub const SLOT_ALLOC_START_SLOTS: u32 = 12;
pub const SLOT_ALLOC_MAX_SLOTS: u32 = 16;

/// A publisher's slot size, the slots its layout reserves, and those with memory at start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    pub slot_size: u32,
    pub slot_count: u32,
    pub start: u32,
    /// Slots past `start` are added off the publish path (`channel::filler`).
    pub fixed: bool,
    /// Up to this slot size the slot grows by `growth`; 0 when it never does.
    pub grow_to: u32,
}

/// The slot a growable publisher moves to for a frame of `needed` bytes past its `current` slot:
/// None when the frame fits, when `growth` is `Static`, or when the frame is past `max`.
#[must_use]
pub fn next_slot_size(growth: Growth, current: u32, needed: u64, max: u32) -> Option<u32> {
    if needed <= u64::from(current) || needed > u64::from(max) {
        return None;
    }
    let want = match growth {
        Growth::Static => return None,
        Growth::PowerOfTwo => needed.next_power_of_two(),
        Growth::BestFit => needed.next_multiple_of(PAYLOAD_ALIGN as u64),
    };
    u32::try_from(want.min(u64::from(max))).ok()
}

/// The slots of a publisher. `Arena` as `slot_size`, `slot_count` and `start_slots`. `Slot`, and a
/// GPU memory channel (a stream, no generated type: its payload is the frame's data), take the
/// `SLOT_ALLOC_*` value for each 0, or the maximum given for it when that is less, and reserve
/// `max_count` slots, `count` of them at start; a `count` given alone is all the slots. Their
/// size left at 0 grows by `growth` up to `max_size`.
#[allow(clippy::too_many_arguments)]
pub fn plan(
    alloc: Alloc,
    size: u32,
    count: u32,
    max_size: u32,
    max_count: u32,
    scalar_bytes: Option<u32>,
    gpu_stream: bool,
    growth: Growth,
) -> Result<Plan> {
    let fixed = alloc == Alloc::Slot || (gpu_stream && scalar_bytes.is_none());
    if !fixed {
        let slot_size = slot_size(size, scalar_bytes)?;
        let slot_count = slot_count(count, slot_size);
        return Ok(Plan {
            slot_size,
            slot_count,
            start: start_slots(count, slot_count),
            fixed: false,
            grow_to: 0,
        });
    }
    let grows = size == 0 && growth != Growth::Static;
    let or = |n: u32, default: u32| if n == 0 { default } else { n };
    if max_count == 1 {
        return Err(Error::InvalidArgument(
            "max_slot_count 1 is less than the 2 slots a publisher needs".into(),
        ));
    }
    // A maximum given alone bounds the default it leaves.
    let max_size = or(max_size, SLOT_ALLOC_MAX_SLOT_SIZE);
    let size = or(size, SLOT_ALLOC_SLOT_SIZE.min(max_size));
    // A count given without a maximum is the count, as an Arena publisher's.
    let reserve = match (count, max_count) {
        (_, m) if m != 0 => m,
        (c, _) if c != 0 => c,
        _ => SLOT_ALLOC_MAX_SLOTS,
    };
    let max_count = or(max_count, SLOT_ALLOC_MAX_SLOTS);
    let count = or(count, SLOT_ALLOC_START_SLOTS.min(max_count));
    if size > max_size {
        return Err(Error::InvalidArgument(format!(
            "slot_size {size} is past max_slot_size {max_size}"
        )));
    }
    if count > max_count {
        return Err(Error::InvalidArgument(format!(
            "slot_count {count} is past max_slot_count {max_count}"
        )));
    }
    Ok(Plan {
        slot_size: size,
        slot_count: reserve,
        start: count,
        fixed: true,
        grow_to: if grows { max_size } else { 0 },
    })
}

/// `asked`, or for 0 the slots a publisher of `slot_size` gets.
#[must_use]
pub fn slot_count(asked: u32, slot_size: u32) -> u32 {
    if asked != 0 {
        return asked;
    }
    max_slots(slot_size, HOST_BOUND)
}

#[cfg(test)]
mod tests {
    use super::next_slot_size;
    use super::{
        HOST_BOUND, Plan, SLOT_ALLOC_MAX_SLOT_SIZE, SLOT_ALLOC_MAX_SLOTS, SLOT_ALLOC_SLOT_SIZE,
        SLOT_ALLOC_START_SLOTS, START_SLOTS, UNTYPED_SLOT_SIZE, max_slots, plan, slot_count,
        slot_size, start_slots, typed_slot_size,
    };
    use crate::channel::{Alloc, Growth};

    /// A maximum given without the value it bounds bounds the default: the user asked for less
    /// than flux would take. A value given past its maximum is still refused.
    #[test]
    fn a_maximum_given_alone_bounds_the_default_it_leaves() {
        let p = |size, count, max_size, max_count| {
            plan(
                Alloc::Slot,
                size,
                count,
                max_size,
                max_count,
                None,
                false,
                Growth::PowerOfTwo,
            )
        };
        let few = p(0, 0, 0, 8).unwrap();
        assert_eq!((few.start, few.slot_count), (8, 8));
        let small = p(0, 0, 1 << 20, 0).unwrap();
        assert_eq!((small.slot_size, small.grow_to), (1 << 20, 1 << 20));
        assert!(p(0, 9, 0, 8).is_err());
        assert!(p(2 << 20, 0, 1 << 20, 0).is_err());
        let one = p(0, 0, 0, 1)
            .err()
            .map(|e| e.to_string())
            .unwrap_or_default();
        assert!(one.contains("max_slot_count"), "{one}");
    }

    /// A frame past the slot moves it to its size in a power of two, or in pages, up to the most
    /// it may be; one that fits, one past the most and a `Static` publisher do not move it.
    #[test]
    fn a_frame_past_the_slot_grows_it_by_the_publishers_rule() {
        const MIB: u32 = 1 << 20;
        let max = 16 * MIB;
        let next = |g, cur, needed: u32| next_slot_size(g, cur, u64::from(needed), max);
        assert_eq!(next(Growth::PowerOfTwo, 4 * MIB, 5 * MIB), Some(8 * MIB));
        assert_eq!(next(Growth::PowerOfTwo, 4 * MIB, 9 * MIB), Some(16 * MIB));
        assert_eq!(
            next(Growth::BestFit, 4 * MIB, 5 * MIB + 1),
            Some(5 * MIB + 4096)
        );
        assert_eq!(next(Growth::PowerOfTwo, 4 * MIB, 4 * MIB), None, "fits");
        assert_eq!(
            next(Growth::PowerOfTwo, 4 * MIB, max + 1),
            None,
            "past the most"
        );
        assert_eq!(next(Growth::Static, 4 * MIB, 5 * MIB), None);
        // Rounding past the most stops at the most: the frame still fits.
        let capped = next_slot_size(Growth::PowerOfTwo, MIB, u64::from(9 * MIB), 12 * MIB);
        assert_eq!(capped, Some(12 * MIB));
    }

    /// Only a size left to flux grows: a given one, `Static` and `Arena` do not.
    #[test]
    fn only_a_slot_size_left_to_flux_grows() {
        let p = |alloc, size, growth| plan(alloc, size, 0, 0, 0, None, false, growth).unwrap();
        assert_eq!(
            p(Alloc::Slot, 0, Growth::PowerOfTwo).grow_to,
            SLOT_ALLOC_MAX_SLOT_SIZE
        );
        assert_eq!(
            p(Alloc::Slot, 0, Growth::BestFit).grow_to,
            SLOT_ALLOC_MAX_SLOT_SIZE
        );
        assert_eq!(p(Alloc::Slot, 8 << 20, Growth::PowerOfTwo).grow_to, 0);
        assert_eq!(p(Alloc::Slot, 0, Growth::Static).grow_to, 0);
        assert_eq!(p(Alloc::Arena, 0, Growth::PowerOfTwo).grow_to, 0);
        let gpu = plan(Alloc::Arena, 0, 0, 0, 0, None, true, Growth::PowerOfTwo).unwrap();
        assert_eq!(
            gpu.grow_to, SLOT_ALLOC_MAX_SLOT_SIZE,
            "a GPU memory channel"
        );
    }

    #[test]
    fn a_slot_plan_takes_its_defaults_and_keeps_within_its_maxima() {
        let defaults = plan(Alloc::Slot, 0, 0, 0, 0, Some(100), false, Growth::default()).unwrap();
        assert_eq!(
            defaults,
            Plan {
                slot_size: SLOT_ALLOC_SLOT_SIZE,
                slot_count: SLOT_ALLOC_MAX_SLOTS,
                start: SLOT_ALLOC_START_SLOTS,
                fixed: true,
                grow_to: SLOT_ALLOC_MAX_SLOT_SIZE,
            }
        );
        let asked = plan(
            Alloc::Slot,
            32 << 20,
            20,
            64 << 20,
            24,
            None,
            false,
            Growth::default(),
        )
        .unwrap();
        assert_eq!(
            (asked.slot_size, asked.slot_count, asked.start),
            (32 << 20, 24, 20)
        );
        let fixed = plan(Alloc::Slot, 0, 4, 0, 0, None, false, Growth::default()).unwrap();
        assert_eq!((fixed.slot_count, fixed.start), (4, 4));
        assert!(fixed.fixed);
        assert!(
            plan(
                Alloc::Slot,
                17 << 20,
                0,
                0,
                0,
                None,
                false,
                Growth::default()
            )
            .is_err()
        );
        assert!(plan(Alloc::Slot, 0, 17, 0, 0, None, false, Growth::default()).is_err());
        // A GPU memory channel's payload is its data: it takes the same defaults.
        assert_eq!(
            plan(Alloc::Arena, 0, 0, 0, 0, None, true, Growth::default()).unwrap(),
            defaults
        );
        // Arena keeps the type's slot and the budgeted count.
        let arena = plan(
            Alloc::Arena,
            0,
            0,
            0,
            0,
            Some(100),
            false,
            Growth::default(),
        )
        .unwrap();
        assert_eq!(arena.slot_size, slot_size(0, Some(100)).unwrap());
        assert_eq!(arena.start, START_SLOTS);
        assert!(!arena.fixed);
    }

    #[test]
    fn a_size_of_zero_is_the_types_or_the_untyped_one() {
        assert_eq!(
            slot_size(0, Some(100)).unwrap(),
            typed_slot_size(100).unwrap()
        );
        assert_eq!(slot_size(0, None).unwrap(), UNTYPED_SLOT_SIZE);
        assert_eq!(slot_size(4096, Some(100)).unwrap(), 4096);
        // The room past the fixed fields is added in u32: one that wrapped gave a small slot.
        for scalar in [u32::MAX, u32::MAX - 4096, u32::MAX - 8190] {
            assert!(slot_size(0, Some(scalar)).is_err(), "{scalar}");
        }
    }

    /// The table the defaults were chosen by: an Imu, a ZED 1920x1200 bgr8 frame, the untyped slot.
    #[test]
    fn the_bounds_give_the_counts_they_were_chosen_for() {
        assert_eq!(max_slots(8192, HOST_BOUND), 256);
        assert_eq!(max_slots(6_912_000, HOST_BOUND), 38);
        assert_eq!(max_slots(UNTYPED_SLOT_SIZE, HOST_BOUND), 32);
        assert_eq!(max_slots(u32::MAX, HOST_BOUND), 2);
    }

    #[test]
    fn a_count_of_zero_is_the_bound_over_the_slot() {
        assert_eq!(slot_count(0, 8192), 256);
        assert_eq!(slot_count(0, 200 << 20), 2);
        assert_eq!(slot_count(5, 8192), 5);
    }

    #[test]
    fn a_count_left_to_flux_starts_at_the_default_depth_and_an_asked_one_whole() {
        assert_eq!(START_SLOTS, 9);
        assert_eq!(start_slots(0, 256), 9);
        assert_eq!(start_slots(0, 2), 2);
        assert_eq!(start_slots(5, 5), 5);
    }
}
