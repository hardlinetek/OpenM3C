//! `m3c-transport`: Cross-platform CAN bus transport backends.
//!
//! - Windows: Tactrix OpenPort 2.0 via 32-bit J2534 (`op20pt32.dll`, `PROTOCOL_CAN = 0x05`)
//! - Linux: Tactrix OpenPort 2.0 USB serial (`/dev/ttyACM0`) and native `SocketCAN` (`can0`)
//! - All OSes: Offline M3C ECU Simulator (for safe UI testing & verification)

#[cfg(target_os = "windows")]
pub mod j2534_win;

pub mod linux_openport;

#[cfg(target_os = "linux")]
pub mod linux_socketcan;

pub mod simulator;

use m3c_core::{CanTransport, M3cError, Result};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BackendKind {
    #[cfg(target_os = "windows")]
    WindowsOpenPortJ2534,
    OpenPortSerial(String),
    #[cfg(target_os = "linux")]
    LinuxSocketCan(String),
    Simulator,
}

impl BackendKind {
    pub fn display_name(&self) -> String {
        match self {
            #[cfg(target_os = "windows")]
            BackendKind::WindowsOpenPortJ2534 => "Tactrix OpenPort 2.0 (Windows J2534)".into(),
            BackendKind::OpenPortSerial(port) => format!("OpenPort 2.0 Serial ({})", port),
            #[cfg(target_os = "linux")]
            BackendKind::LinuxSocketCan(iface) => format!("Linux SocketCAN ({})", iface),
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
        BackendKind::OpenPortSerial(port) => {
            let t = linux_openport::OpenPortSerial::open(port)?;
            Ok(Box::new(t))
        }
        #[cfg(target_os = "linux")]
        BackendKind::LinuxSocketCan(iface) => {
            let t = linux_socketcan::SocketCanTransport::open(iface)?;
            Ok(Box::new(t))
        }
        BackendKind::Simulator => Ok(Box::new(simulator::M3cSimulator::new(sim_seed_bin))),
    }
}

/// List serial ports available on the system (useful on Linux for `/dev/ttyACM0`).
pub fn list_serial_ports() -> Vec<String> {
    serialport::available_ports()
        .map(|ports| ports.into_iter().map(|p| p.port_name).collect())
        .unwrap_or_default()
}

/// Helper to return a friendly platform error when a backend isn't available.
pub fn unsupported_error(msg: &str) -> M3cError {
    M3cError::Transport(msg.to_string())
}
