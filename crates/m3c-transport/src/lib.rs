//! `m3c-transport`: CAN bus transport backends.
//!
//! - Windows: Tactrix OpenPort 2.0 via 32-bit J2534 (`op20pt32.dll`, `PROTOCOL_CAN = 0x05`)
//! - Offline M3C ECU Simulator (for safe UI testing & verification)
//!
//! OpenM3C is Windows-only: Tactrix ships the J2534 driver for Windows only.

#[cfg(target_os = "windows")]
pub mod j2534_win;

pub mod simulator;

use m3c_core::{CanTransport, M3cError, Result};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BackendKind {
    #[cfg(target_os = "windows")]
    WindowsOpenPortJ2534,
    Simulator,
}

impl BackendKind {
    pub fn display_name(&self) -> String {
        match self {
            #[cfg(target_os = "windows")]
            BackendKind::WindowsOpenPortJ2534 => "Tactrix OpenPort 2.0 (Windows J2534)".into(),
            BackendKind::Simulator => "Offline M3C ECU Simulator".into(),
        }
    }
}

/// Open the requested CAN transport backend.
pub fn open_transport(
    kind: &BackendKind,
    sim_seed_bin: Option<Vec<u8>>,
) -> Result<Box<dyn CanTransport>> {
    match kind {
        #[cfg(target_os = "windows")]
        BackendKind::WindowsOpenPortJ2534 => {
            let t = j2534_win::OpenPortJ2534::open_default()?;
            Ok(Box::new(t))
        }
        BackendKind::Simulator => Ok(Box::new(simulator::M3cSimulator::new(sim_seed_bin))),
    }
}

/// Helper to return a friendly platform error when a backend isn't available.
pub fn unsupported_error(msg: &str) -> M3cError {
    M3cError::Transport(msg.to_string())
}
