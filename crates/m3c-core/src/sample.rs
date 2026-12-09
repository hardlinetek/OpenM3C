//! A synthetic 256 KB M3C image for the offline simulator and tests.
//!
//! It is not firmware: it only has the fields OpenM3C checks (VIN, one CRC
//! descriptor, and a seed/key pair), so the simulator can run a full
//! connect -> read -> write -> verify cycle without a real dump.

use crate::flasher::{compute_key_from_seed, M3C_KEY_OFFSET, M3C_SEED_OFFSET};
use crate::{BIN_VIN_OFFSET, M3C_FLASH_SIZE};

/// VIN stored in the synthetic image.
pub const SAMPLE_VIN: &str = "VBK0000000M000001";
/// Static seed stored in the synthetic image. Its key is the simulator formula.
pub const SAMPLE_SEED: [u8; 4] = [0x11, 0x22, 0x33, 0x44];

/// File offset of the stored CRC in the synthetic image's single descriptor.
pub const SAMPLE_CRC_OFFSET: usize = 0x104;

pub fn synthetic_image() -> Vec<u8> {
    let mut img = vec![0xFFu8; M3C_FLASH_SIZE];
    // Covered data: 0x0000..=0x00FF
    for (i, b) in img[..0x100].iter_mut().enumerate() {
        *b = i as u8;
    }
    // Descriptor: FF FF FF FF | CRC | count=1 | 0x00F08000..0x00F080FF
    let i = SAMPLE_CRC_OFFSET;
    img[i + 2..i + 4].copy_from_slice(&1u16.to_be_bytes());
    img[i + 4..i + 8].copy_from_slice(&0x00F0_8000u32.to_be_bytes());
    img[i + 8..i + 12].copy_from_slice(&0x00F0_80FFu32.to_be_bytes());
    let crc = crate::checksum::crc16_modbus(&img[..0x100]);
    img[i..i + 2].copy_from_slice(&crc.to_be_bytes());

    img[BIN_VIN_OFFSET..BIN_VIN_OFFSET + 17].copy_from_slice(SAMPLE_VIN.as_bytes());
    img[M3C_SEED_OFFSET..M3C_SEED_OFFSET + 4].copy_from_slice(&SAMPLE_SEED);
    img[M3C_KEY_OFFSET..M3C_KEY_OFFSET + 4].copy_from_slice(&compute_key_from_seed(SAMPLE_SEED));
    // Simulated coolant table bytes used by the old synthetic buffer
    img[0xAE19] = 85 + 40;
    img[0xAE1A] = 90 + 40;
    img[0xAE1B] = 90 + 40;
    img
}
