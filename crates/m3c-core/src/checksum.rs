//! Continental M3C CRC-16/MODBUS descriptor checksum verifier and fixer.
//!
//! Exact port of `M3C-Flasher-2.3/firmware/checksum.h` and `FixChecksum_M3C.ps1`
//! (verified byte-for-byte identical against `KM557EU2125101.bin` and Flex).
//!
//! Descriptor layout (aligned on `0x100` boundaries, `i = 4, 0x104, ...`):
//! - `i - 4 .. i`   : `FF FF FF FF` marker
//! - `i .. i + 2`   : stored CRC-16/MODBUS (big-endian `u16`)
//! - `i + 2 .. i + 4`: range count `N` (`1..=16`, big-endian `u16`)
//! - `i + 4 .. i + 4 + N*8`: `N` pairs of `(start_addr: u32 BE, end_addr: u32 BE)`
//!
//! One running CRC-16/MODBUS (init `0xFFFF`, reflected poly `0xA001`) is computed
//! across all `N` inclusive byte ranges `[start..=end]`.

use crate::{M3cError, M3C_FLASH_SIZE, Result};

const CRC16_POLY: u16 = 0xA001;
const CRC16_INIT: u16 = 0xFFFF;
const M3C_PAGE: usize = 0x4000;
const MAX_RANGES_PER_RECORD: usize = 16;

/// Number of CRC descriptor headers found in every known stock M3C image.
/// A different count is not an error, but the UI warns about it.
pub const EXPECTED_CRC_HEADERS: usize = 4;

/// One stored CRC that [`fix_checksums`] rewrote.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedHeader {
    pub crc_offset: usize,
    pub old_crc: u16,
    pub new_crc: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChecksumBlock {
    /// Offset of the 2-byte stored CRC (4 bytes after the `FF FF FF FF` marker).
    pub crc_offset: usize,
    /// Inclusive file-offset ranges covered by this descriptor.
    pub ranges: Vec<(usize, usize)>,
    pub stored_crc: u16,
    pub computed_crc: u16,
}

impl ChecksumBlock {
    pub fn is_valid(&self) -> bool {
        self.stored_crc == self.computed_crc
    }
}

#[derive(Debug, Clone)]
pub struct ChecksumReport {
    pub blocks: Vec<ChecksumBlock>,
    pub all_valid: bool,
    pub fixed_count: usize,
    /// Every stored CRC that was rewritten, in the order it was patched.
    pub fixed: Vec<FixedHeader>,
}

/// Update a running CRC-16/MODBUS state with `data`.
pub fn crc16_modbus_update(mut crc: u16, data: &[u8]) -> u16 {
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ CRC16_POLY;
            } else {
                crc >>= 1;
            }
        }
    }
    crc
}

/// Standard CRC-16/MODBUS (reflected polynomial `0xA001`, init `0xFFFF`).
pub fn crc16_modbus(data: &[u8]) -> u16 {
    crc16_modbus_update(CRC16_INIT, data)
}

fn read_be_u16(buf: &[u8], off: usize) -> u16 {
    u16::from_be_bytes([buf[off], buf[off + 1]])
}

fn read_be_u32(buf: &[u8], off: usize) -> u32 {
    u32::from_be_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

fn write_be_u16(buf: &mut [u8], off: usize, val: u16) {
    let b = val.to_be_bytes();
    buf[off] = b[0];
    buf[off + 1] = b[1];
}

/// Convert a Continental M3C paged address (`0x00PPWWWW`) to a file byte offset.
fn paged_to_offset(addr: u32, pages: usize) -> Option<usize> {
    let top = addr >> 24;
    let page = ((addr >> 16) & 0xFF) as usize;
    let win = (addr & 0xFFFF) as usize;
    if top != 0 || page < 0xE0 || !(0x8000..=0xBFFF).contains(&win) || pages == 0 {
        return None;
    }
    Some((page % pages) * M3C_PAGE + (win - 0x8000))
}

/// Parse a descriptor whose 2-byte CRC sits at `i` (preceded by `FF FF FF FF` at `i - 4`).
fn parse_descriptor(buf: &[u8], i: usize) -> Option<ChecksumBlock> {
    if i < 4 || i + 12 > buf.len() {
        return None;
    }
    if buf[i - 4..i] != [0xFF, 0xFF, 0xFF, 0xFF] {
        return None;
    }
    let stored_crc = read_be_u16(buf, i);
    let count = read_be_u16(buf, i + 2) as usize;
    if !(1..=MAX_RANGES_PER_RECORD).contains(&count) {
        return None;
    }
    if i + 4 + count * 8 > buf.len() {
        return None;
    }

    let pages = buf.len() / M3C_PAGE;
    let mut ranges = Vec::with_capacity(count);
    for k in 0..count {
        let p = i + 4 + k * 8;
        let sa = read_be_u32(buf, p);
        let ea = read_be_u32(buf, p + 4);
        if (sa >> 16) != (ea >> 16) {
            return None;
        }
        let s = paged_to_offset(sa, pages)?;
        let e = paged_to_offset(ea, pages)?;
        if e < s || e >= buf.len() {
            return None;
        }
        // Range must not cover its own stored CRC bytes
        if s <= i + 1 && e >= i {
            return None;
        }
        ranges.push((s, e));
    }

    let mut crc = CRC16_INIT;
    for &(s, e) in &ranges {
        crc = crc16_modbus_update(crc, &buf[s..=e]);
    }

    Some(ChecksumBlock {
        crc_offset: i,
        ranges,
        stored_crc,
        computed_crc: crc,
    })
}

/// Scan a 256 KB M3C binary in `0x100` steps and verify every CRC-16/MODBUS descriptor.
pub fn verify_checksums(buf: &[u8]) -> Result<ChecksumReport> {
    if buf.len() != M3C_FLASH_SIZE {
        return Err(M3cError::BadFileSize {
            got: buf.len(),
            expected: M3C_FLASH_SIZE,
        });
    }

    let mut blocks = Vec::new();
    let mut i = 4usize;
    while i + 12 <= buf.len() {
        if let Some(blk) = parse_descriptor(buf, i) {
            blocks.push(blk);
        }
        i += 0x100;
    }

    if blocks.is_empty() {
        return Err(M3cError::Checksum(
            "No M3C CRC-16 descriptor headers found in binary".to_string(),
        ));
    }

    let all_valid = blocks.iter().all(|b| b.is_valid());
    Ok(ChecksumReport {
        blocks,
        all_valid,
        fixed_count: 0,
        fixed: Vec::new(),
    })
}

/// Verify and repair all M3C CRC-16/MODBUS descriptor headers in-place.
pub fn fix_checksums(buf: &mut [u8]) -> Result<ChecksumReport> {
    let mut fixed: Vec<FixedHeader> = Vec::new();

    // Two passes in case any outer descriptor covers an inner descriptor's CRC.
    for _pass in 0..2 {
        let report = verify_checksums(buf)?;
        if report.all_valid {
            return Ok(ChecksumReport {
                blocks: report.blocks,
                all_valid: true,
                fixed_count: fixed.len(),
                fixed,
            });
        }
        for blk in &report.blocks {
            if !blk.is_valid() {
                write_be_u16(buf, blk.crc_offset, blk.computed_crc);
                fixed.push(FixedHeader {
                    crc_offset: blk.crc_offset,
                    old_crc: blk.stored_crc,
                    new_crc: blk.computed_crc,
                });
            }
        }
    }

    let mut final_report = verify_checksums(buf)?;
    final_report.fixed_count = fixed.len();
    final_report.fixed = fixed;
    if !final_report.all_valid {
        return Err(M3cError::Checksum(
            "Checksum re-verification failed after patching".to_string(),
        ));
    }
    Ok(final_report)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_modbus_standard_vector() {
        assert_eq!(crc16_modbus(b"123456789"), 0x4B37);
    }

    #[test]
    fn synthetic_descriptor_verify_and_fix_reports_changes() {
        let mut img = crate::sample::synthetic_image();
        let rep = verify_checksums(&img).unwrap();
        assert_eq!(rep.blocks.len(), 1);
        assert!(rep.all_valid);

        let good = read_be_u16(&img, 0x104);
        img[0x10] ^= 0xFF;
        assert!(!verify_checksums(&img).unwrap().all_valid);
        let fixed = fix_checksums(&mut img).unwrap();
        assert!(fixed.all_valid);
        assert_eq!(fixed.fixed_count, 1);
        assert_eq!(fixed.fixed[0].crc_offset, 0x104);
        assert_eq!(fixed.fixed[0].old_crc, good);
        assert_eq!(fixed.fixed[0].new_crc, read_be_u16(&img, 0x104));
    }

    #[test]
    fn rejects_wrong_size() {
        assert!(verify_checksums(&[0u8; 100]).is_err());
    }

    #[test]
    fn verify_real_m3c_bin_if_present() {
        let Ok(path) = std::env::var("M3C_TEST_BIN") else {
            return;
        };
        if let Ok(mut data) = std::fs::read(path) {
            let rep = verify_checksums(&data).expect("should parse headers");
            assert_eq!(
                rep.blocks.len(),
                4,
                "expected 4 M3C CRC headers, found {}",
                rep.blocks.len()
            );
            assert!(rep.all_valid, "stock bin checksums must be valid");

            // Flip a byte in calibration region (0x7AA5) and verify fix_checksums repairs it
            data[0x7AA5] ^= 0x01;
            let broken = verify_checksums(&data).unwrap();
            assert!(!broken.all_valid);

            let fixed = fix_checksums(&mut data).unwrap();
            assert!(fixed.all_valid);
            assert_eq!(fixed.fixed_count, 1);
        }
    }
}
