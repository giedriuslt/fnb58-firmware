//! Software IEEE CRC-32 (reflected, poly 0xEDB88320, init/xorout
//! 0xFFFFFFFF) — bit-identical with `zlib.crc32`, which the Python host
//! flasher uses. Deliberately not the hardware CRC unit: the same value
//! must come out of the device and the host, and a software routine is
//! the same routine on both sides of the wire.

/// Reflected IEEE polynomial.
const POLY: u32 = 0xEDB8_8320;

/// 16-entry (nibble) lookup table, built at compile time: two lookups
/// per byte. bl9 trades the 1 KiB byte table for 64 bytes — the boot
/// check still CRCs a ~300 KiB app in a few tens of milliseconds.
const TABLE: [u32; 16] = build_table();

const fn build_table() -> [u32; 16] {
    let mut table = [0u32; 16];
    let mut i = 0;
    while i < 16 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 4 {
            c = if c & 1 != 0 { POLY ^ (c >> 1) } else { c >> 1 };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

/// CRC-32 of `data` as a fresh computation.
pub fn crc32(data: &[u8]) -> u32 {
    crc32_finish(crc32_feed(0xFFFF_FFFF, data))
}

/// Incremental form: feed bytes into the raw register state (start from
/// [`INIT`]), then xor the final state with 0xFFFFFFFF.
pub const INIT: u32 = 0xFFFF_FFFF;

pub fn crc32_feed(mut state: u32, data: &[u8]) -> u32 {
    for &b in data {
        state ^= u32::from(b);
        state = TABLE[(state & 0xF) as usize] ^ (state >> 4);
        state = TABLE[(state & 0xF) as usize] ^ (state >> 4);
    }
    state
}

pub fn crc32_finish(state: u32) -> u32 {
    state ^ 0xFFFF_FFFF
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The canonical check value of the IEEE CRC-32.
    #[test]
    fn check_value_123456789() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    /// The nibble table must agree with the bitwise definition on every
    /// byte value (a wrong table would still be self-consistent).
    #[test]
    fn matches_bitwise_reference() {
        fn reference(data: &[u8]) -> u32 {
            let mut c = 0xFFFF_FFFFu32;
            for &b in data {
                c ^= u32::from(b);
                for _ in 0..8 {
                    c = if c & 1 != 0 { POLY ^ (c >> 1) } else { c >> 1 };
                }
            }
            !c
        }
        let all: [u8; 256] = core::array::from_fn(|i| i as u8);
        assert_eq!(crc32(&all), reference(&all));
        for b in 0..=255u8 {
            assert_eq!(crc32(&[b]), reference(&[b]));
        }
    }

    #[test]
    fn empty_is_zero() {
        assert_eq!(crc32(b""), 0x0000_0000);
    }

    #[test]
    fn incremental_matches_oneshot() {
        let data = b"FNB58 bootloader trailer payload, arbitrarily long";
        let oneshot = crc32(data);
        let (a, b) = data.split_at(7);
        let incremental = crc32_finish(crc32_feed(crc32_feed(INIT, a), b));
        assert_eq!(oneshot, incremental);
    }
}
