//! `m3c-core`: OS-independent Continental M3C (KTM/Husqvarna/GasGas TPI)
//! CAN flasher protocol, CRC-16/MODBUS checksum verifier, KWP2000/OBD-II
//! diagnostics, and the tune editor's map engine.

pub mod blocks;
pub mod checksum;
pub mod diagnostics;
pub mod editor;
pub mod flasher;
pub mod maps;
pub mod sample;
pub mod share;

use std::time::Duration;
use thiserror::Error;

/// Standard M3C flash image size (256 KB MC9S12XET256 P-Flash).
pub const M3C_FLASH_SIZE: usize = 262_144;

/// Primary VIN offset inside a 256 KB M3C dump.
pub const BIN_VIN_OFFSET: usize = 0x3A01C;
pub const VIN_LEN: usize = 17;

/// Standard 11-bit CAN IDs for Continental M3C @ 500 kbps.
pub const CAN_ID_ECU_REQ: u32 = 0x7E0;
pub const CAN_ID_ECU_RESP: u32 = 0x7E8;
pub const CAN_ID_OBD_FUNC: u32 = 0x7DF;
pub const CAN_ID_BCAST_RPM_TPS: u32 = 0x6B1;
pub const CAN_ID_BCAST_CLT_FLT: u32 = 0x6B3;

/// A single raw 11-bit CAN frame (up to 8 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanFrame {
    pub id: u32,
    pub dlc: u8,
    pub data: [u8; 8],
}

impl CanFrame {
    pub fn new(id: u32, data: [u8; 8]) -> Self {
        Self { id, dlc: 8, data }
    }

    pub fn from_slice(id: u32, slice: &[u8]) -> Self {
        let mut data = [0u8; 8];
        let n = slice.len().min(8);
        data[..n].copy_from_slice(&slice[..n]);
        Self {
            id,
            dlc: n as u8,
            data,
        }
    }
}

/// Abstract CAN bus transport implemented by OS backends (Windows J2534,
/// or the offline Simulator).
pub trait CanTransport: Send {
    /// Human-readable backend name (e.g. "Tactrix OpenPort 2.0 (J2534)").
    fn name(&self) -> String;

    /// Send a single standard 11-bit CAN frame.
    fn send_frame(&mut self, frame: &CanFrame) -> Result<()>;

    /// Receive the next CAN frame, waiting up to `timeout`.
    /// Returns `Ok(None)` on timeout.
    fn recv_frame(&mut self, timeout: Duration) -> Result<Option<CanFrame>>;

    /// Drain any pending frames from the RX queue.
    fn clear_rx(&mut self) -> Result<()> {
        while self.recv_frame(Duration::from_millis(1))?.is_some() {}
        Ok(())
    }

    /// Optional battery voltage reading (e.g. via J2534 `READ_VBATT`), if supported.
    fn read_vbatt_mv(&mut self) -> Option<u32> {
        None
    }

    /// Optional adapter firmware/DLL version string (e.g. via J2534 `PassThruReadVersion`).
    fn device_version(&mut self) -> Option<String> {
        None
    }

    /// `true` only for the offline simulator. Real backends must never be sent
    /// the simulator's made-up seed/key formula.
    fn is_simulator(&self) -> bool {
        false
    }
}

#[derive(Debug, Error)]
pub enum M3cError {
    #[error("Transport error: {0}")]
    Transport(String),
    #[error("ECU did not respond: {0}")]
    NoResponse(String),
    #[error("Protocol error: {0}")]
    Protocol(String),
    #[error("Invalid file size: got {got} bytes, expected {expected}")]
    BadFileSize { got: usize, expected: usize },
    #[error("VIN mismatch: file VIN '{file_vin}' does not match ECU VIN '{ecu_vin}'")]
    VinMismatch { file_vin: String, ecu_vin: String },
    #[error("No valid VIN found in file")]
    VinNotFound,
    #[error("Checksum error: {0}")]
    Checksum(String),
    #[error("Mode locked: {0}")]
    Locked(String),
    /// The tune editor refused an image; the text says which check failed.
    #[error("{0}")]
    NotEditable(String),
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
}

pub type Result<T> = std::result::Result<T, M3cError>;

/// Check whether a byte is a valid uppercase ASCII VIN character.
pub fn is_vin_char(b: u8) -> bool {
    b.is_ascii_digit() || b.is_ascii_uppercase()
}

/// Extract the 17-character VIN from a 256 KB M3C `.bin` image.
pub fn extract_bin_vin(bin: &[u8]) -> Option<String> {
    if bin.len() >= BIN_VIN_OFFSET + VIN_LEN {
        let slice = &bin[BIN_VIN_OFFSET..BIN_VIN_OFFSET + VIN_LEN];
        if slice.iter().all(|&b| is_vin_char(b)) {
            return Some(String::from_utf8_lossy(slice).into_owned());
        }
    }
    None
}

/// Check whether a file's VIN matches the connected ECU VIN.
/// First checks the standard M3C offset `0x3A01C`, then falls back to scanning the full file.
pub fn verify_bin_vin(bin: &[u8], ecu_vin: &str) -> Result<String> {
    let clean_ecu = ecu_vin.trim();
    if clean_ecu.len() < VIN_LEN || !clean_ecu.bytes().take(VIN_LEN).all(is_vin_char) {
        return Err(M3cError::Protocol(format!(
            "ECU did not report a valid 17-char VIN ('{}')",
            ecu_vin
        )));
    }
    let target = &clean_ecu[..VIN_LEN];

    if let Some(file_vin) = extract_bin_vin(bin) {
        if file_vin == target {
            return Ok(file_vin);
        } else {
            return Err(M3cError::VinMismatch {
                file_vin,
                ecu_vin: target.to_string(),
            });
        }
    }

    // Fallback scan across the full binary (matches M3C-Flasher-2.3 behavior).
    if bin.windows(VIN_LEN).any(|w| w == target.as_bytes()) {
        return Ok(target.to_string());
    }

    Err(M3cError::VinNotFound)
}
