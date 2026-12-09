//! Native Linux SocketCAN backend (`can0`, `can1`, `vcan0`).
//!
//! Enables using any Linux SocketCAN adapter (CANable, Peak PCAN-USB, Kvaser, etc.)
//! at 500 kbps (`sudo ip link set can0 up type can bitrate 500000`).

use std::time::Duration;

use m3c_core::{CanFrame, CanTransport, M3cError, Result};
use socketcan::{CanSocket, EmbeddedFrame, Frame, Socket, StandardId};

pub struct SocketCanTransport {
    iface: String,
    sock: CanSocket,
}

impl SocketCanTransport {
    pub fn open(iface: &str) -> Result<Self> {
        let sock = CanSocket::open(iface).map_err(|e| {
            M3cError::Transport(format!(
                "Failed to open SocketCAN '{}': {} (did you run `sudo ip link set {} up type can bitrate 500000`?)",
                iface, e, iface
            ))
        })?;
        Ok(Self {
            iface: iface.to_string(),
            sock,
        })
    }
}

impl CanTransport for SocketCanTransport {
    fn name(&self) -> String {
        format!("Linux SocketCAN ({})", self.iface)
    }

    fn send_frame(&mut self, frame: &CanFrame) -> Result<()> {
        let std_id = StandardId::new(frame.id as u16)
            .ok_or_else(|| M3cError::Transport(format!("Invalid 11-bit CAN ID 0x{:X}", frame.id)))?;
        let dlc = (frame.dlc as usize).min(8);
        let cf = socketcan::CanFrame::new(std_id, &frame.data[..dlc])
            .ok_or_else(|| M3cError::Transport("Failed to construct SocketCAN frame".into()))?;
        self.sock
            .write_frame(&cf)
            .map_err(|e| M3cError::Transport(e.to_string()))?;
        Ok(())
    }

    fn recv_frame(&mut self, timeout: Duration) -> Result<Option<CanFrame>> {
        self.sock
            .set_read_timeout(timeout)
            .map_err(|e| M3cError::Transport(e.to_string()))?;
        match self.sock.read_frame() {
            Ok(cf) => {
                let id = match cf.id() {
                    socketcan::Id::Standard(s) => s.as_raw() as u32,
                    socketcan::Id::Extended(e) => e.as_raw(),
                };
                let d = cf.data();
                let mut data = [0u8; 8];
                let dlc = d.len().min(8);
                data[..dlc].copy_from_slice(&d[..dlc]);
                Ok(Some(CanFrame {
                    id,
                    dlc: dlc as u8,
                    data,
                }))
            }
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                Ok(None)
            }
            Err(e) => Err(M3cError::Transport(e.to_string())),
        }
    }
}
