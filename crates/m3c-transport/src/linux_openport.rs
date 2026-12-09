//! Tactrix OpenPort 2.0 USB CDC ACM serial backend (Linux `/dev/ttyACM0`).
//!
//! Uses OpenPort 2.0's built-in `at` CAN command protocol over USB serial:
//! - `ati` (version query)
//! - `ato5 0 500000 0` (open raw CAN channel `5` @ 500 kbps)
//! - `atf5 1 0 0` (pass-all 11-bit filter)
//! - `att5 <len> 0` + `<4-byte BE CAN ID><payload>` (transmit frame)
//! - `ar...` (incoming CAN frame packet)

use std::io::{Read, Write};
use std::time::{Duration, Instant};

use m3c_core::{CanFrame, CanTransport, M3cError, Result};
use serialport::SerialPort;

pub struct OpenPortSerial {
    port_name: String,
    port: Box<dyn SerialPort>,
    rx_buf: Vec<u8>,
    rx_frames: Vec<CanFrame>,
}

impl OpenPortSerial {
    pub fn open(port_name: &str) -> Result<Self> {
        let mut port = serialport::new(port_name, 115_200)
            .timeout(Duration::from_millis(20))
            .open()
            .map_err(|e| {
                M3cError::Transport(format!("Failed to open serial port '{}': {}", port_name, e))
            })?;

        // Initialize OpenPort 2.0 raw CAN @ 500 kbps
        for cmd in [
            "ati\r\n",
            "atc5\r\n",
            "ato5 0 500000 0\r\n",
            "atf5 1 0 0\r\n",
        ] {
            port.write_all(cmd.as_bytes())
                .map_err(|e| M3cError::Transport(format!("Serial write '{}': {}", cmd.trim(), e)))?;
            let _ = port.flush();
            std::thread::sleep(Duration::from_millis(30));
            let mut drain = [0u8; 256];
            let _ = port.read(&mut drain);
        }

        Ok(Self {
            port_name: port_name.to_string(),
            port,
            rx_buf: Vec::with_capacity(512),
            rx_frames: Vec::with_capacity(64),
        })
    }

    /// Parse any complete `ar5 <len> <flags>\r\n<binary>` or ASCII hex lines from `rx_buf`.
    fn parse_rx_buf(&mut self) {
        while let Some(pos) = self.rx_buf.windows(2).position(|w| w == b"\r\n") {
            let line = String::from_utf8_lossy(&self.rx_buf[..pos]).trim().to_string();
            // Check for OpenPort binary RX header: `ar5 <len> ...`
            if let Some(rest) = line.strip_prefix("ar5 ") {
                let parts: Vec<&str> = rest.split_whitespace().collect();
                if let Some(len_str) = parts.first() {
                    if let Ok(payload_len) = len_str.parse::<usize>() {
                        let data_start = pos + 2;
                        if self.rx_buf.len() < data_start + payload_len {
                            // Wait for more bytes
                            break;
                        }
                        if payload_len >= 4 {
                            let pkt = &self.rx_buf[data_start..data_start + payload_len];
                            let id = u32::from_be_bytes([pkt[0], pkt[1], pkt[2], pkt[3]]);
                            let dlc = (payload_len - 4).min(8);
                            let mut data = [0u8; 8];
                            data[..dlc].copy_from_slice(&pkt[4..4 + dlc]);
                            self.rx_frames.push(CanFrame {
                                id,
                                dlc: dlc as u8,
                                data,
                            });
                        }
                        self.rx_buf.drain(..data_start + payload_len);
                        continue;
                    }
                }
            }
            // Discard non-frame status/echo line
            self.rx_buf.drain(..pos + 2);
        }
    }
}

impl Drop for OpenPortSerial {
    fn drop(&mut self) {
        let _ = self.port.write_all(b"atc5\r\n");
    }
}

impl CanTransport for OpenPortSerial {
    fn name(&self) -> String {
        format!("OpenPort 2.0 Serial ({})", self.port_name)
    }

    fn send_frame(&mut self, frame: &CanFrame) -> Result<()> {
        let dlc = (frame.dlc as usize).min(8);
        let total_len = 4 + dlc;
        let hdr = format!("att5 {} 0\r\n", total_len);
        self.port
            .write_all(hdr.as_bytes())
            .map_err(|e| M3cError::Transport(e.to_string()))?;
        let mut payload = [0u8; 12];
        payload[0..4].copy_from_slice(&frame.id.to_be_bytes());
        payload[4..4 + dlc].copy_from_slice(&frame.data[..dlc]);
        self.port
            .write_all(&payload[..total_len])
            .map_err(|e| M3cError::Transport(e.to_string()))?;
        let _ = self.port.flush();
        Ok(())
    }

    fn recv_frame(&mut self, timeout: Duration) -> Result<Option<CanFrame>> {
        if !self.rx_frames.is_empty() {
            return Ok(Some(self.rx_frames.remove(0)));
        }
        let deadline = Instant::now() + timeout;
        let mut tmp = [0u8; 256];
        while Instant::now() < deadline {
            match self.port.read(&mut tmp) {
                Ok(n) if n > 0 => {
                    self.rx_buf.extend_from_slice(&tmp[..n]);
                    self.parse_rx_buf();
                    if !self.rx_frames.is_empty() {
                        return Ok(Some(self.rx_frames.remove(0)));
                    }
                }
                Ok(_) => {}
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(e) => return Err(M3cError::Transport(e.to_string())),
            }
        }
        Ok(None)
    }

    fn clear_rx(&mut self) -> Result<()> {
        self.rx_buf.clear();
        self.rx_frames.clear();
        let mut tmp = [0u8; 256];
        while let Ok(n) = self.port.read(&mut tmp) {
            if n == 0 {
                break;
            }
        }
        Ok(())
    }
}
