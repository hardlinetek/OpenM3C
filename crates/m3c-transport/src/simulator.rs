//! Interactive Offline Continental M3C ECU Simulator.
//!
//! Emulates a real 2021 KTM 300 XC-W TPI M3C ECU (`KM557EU2125101` / `QH251010`):
//! - Passive broadcast frames `0x6B1` (RPM, TPS) and `0x6B3` (Coolant Temp, Faults)
//! - OBD-II Mode `01` PIDs
//! - KWP2000 `0x1A` ECU IDs, `0x18`/`0x14` Fault Codes, `0x30` Actuator Tests, `0x11 0x02` Reset
//! - Full `M3C-Flasher-2.3` `CONNECT` (Seed 1, 36 RAM blocks, Seed 2), `READ` (256 KB), and `WRITE`

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use m3c_core::flasher::{addr_to_bin_offset, compute_key_from_seed, extract_bin_seed_key};
use m3c_core::sample::{synthetic_image, SAMPLE_SEED};
use m3c_core::{
    extract_bin_vin, CanFrame, CanTransport, Result, CAN_ID_BCAST_CLT_FLT, CAN_ID_BCAST_RPM_TPS,
    CAN_ID_ECU_REQ, CAN_ID_ECU_RESP, CAN_ID_OBD_FUNC, M3C_FLASH_SIZE,
};

pub struct M3cSimulator {
    flash: Vec<u8>,
    vin: String,
    cal_id: String,
    dtcs: Vec<u16>,
    rx_queue: VecDeque<CanFrame>,
    pending_isotp_cf: VecDeque<[u8; 8]>,
    in_flash_mode: bool,
    uploading_ram_remaining: usize,
    loading_write_buf: bool,
    write_buf: [u8; 256],
    write_buf_pos: usize,
    last_bcast: Instant,
    start_time: Instant,
    /// Static seed/key the simulated ECU checks (from the image, like a real M3C).
    seed: [u8; 4],
    key: [u8; 4],
    /// Supply voltage reported to `read_vbatt_mv`.
    pub vbatt_mv: u32,
    /// Report `is_simulator() == false`, to test the real-ECU code paths.
    pub pretend_real: bool,
    /// Flip one byte when this block address is written (tests verify-after-write).
    pub corrupt_write_block: Option<u16>,
    /// After the end-of-write command, ignore every request for this long,
    /// like a real ECU restarting into normal running mode.
    pub restart_after_write: Duration,
    /// Never answer `NB1` outside flash mode (`01 20`), to test the
    /// full-reconnect fallback.
    pub nb1_needs_flash_mode: bool,
    restarting_until: Option<Instant>,
    /// Refuse to clear fault codes (`7F .. 22`, conditions not correct).
    pub refuse_clear: bool,
    /// Number of times flash mode (`01 20`) was requested.
    pub flash_mode_requests: usize,
    /// Number of key frames (`05 65` / `01 FF` with a key) received.
    pub key_frames_received: usize,
    /// Block addresses erased, in order.
    pub erased: Vec<u16>,
}

impl M3cSimulator {
    pub fn new(seed_bin: Option<Vec<u8>>) -> Self {
        let flash = match seed_bin {
            Some(b) if b.len() == M3C_FLASH_SIZE => b,
            // Synthetic image: VIN, one CRC descriptor and a seed/key pair
            _ => synthetic_image(),
        };
        let (seed, key) = extract_bin_seed_key(&flash)
            .unwrap_or((SAMPLE_SEED, compute_key_from_seed(SAMPLE_SEED)));
        let vin = extract_bin_vin(&flash).unwrap_or_else(|| "VBK0000000M000001".to_string());
        let cal_id = if flash[0x68F0..0x68FE].iter().all(|&b| b.is_ascii_graphic()) {
            String::from_utf8_lossy(&flash[0x68F0..0x68FE]).into_owned()
        } else {
            "KM557EU2125101".to_string()
        };

        Self {
            flash,
            vin,
            cal_id,
            // Start with 2 realistic sample TPI codes so the user can test Read & Clear Codes
            dtcs: vec![0x0122, 0x1107],
            rx_queue: VecDeque::new(),
            pending_isotp_cf: VecDeque::new(),
            in_flash_mode: false,
            uploading_ram_remaining: 0,
            loading_write_buf: false,
            write_buf: [0xFFu8; 256],
            write_buf_pos: 0,
            last_bcast: Instant::now(),
            start_time: Instant::now(),
            seed,
            key,
            vbatt_mv: 13_400,
            pretend_real: false,
            corrupt_write_block: None,
            restart_after_write: Duration::ZERO,
            nb1_needs_flash_mode: false,
            restarting_until: None,
            refuse_clear: false,
            flash_mode_requests: 0,
            key_frames_received: 0,
            erased: Vec::new(),
        }
    }

    /// `len` bytes of an ID field from the flash image, or `fallback` when
    /// the image has no printable text there (e.g. the synthetic image).
    fn id_field(&self, offset: usize, len: usize, fallback: &[u8]) -> Vec<u8> {
        let slice = &self.flash[offset..offset + len];
        if slice.iter().all(|b| b.is_ascii_graphic()) {
            slice.to_vec()
        } else {
            fallback.to_vec()
        }
    }

    /// Current simulated flash contents.
    pub fn flash(&self) -> &[u8] {
        &self.flash
    }

    fn push_resp(&mut self, data: [u8; 8]) {
        self.rx_queue.push_back(CanFrame::new(CAN_ID_ECU_RESP, data));
    }

    fn enqueue_isotp_reply(&mut self, payload: &[u8]) {
        if payload.len() <= 7 {
            let mut f = [0u8; 8];
            f[0] = payload.len() as u8;
            f[1..1 + payload.len()].copy_from_slice(payload);
            self.push_resp(f);
        } else {
            let len = payload.len();
            let mut ff = [0u8; 8];
            ff[0] = 0x10 | (((len >> 8) & 0x0F) as u8);
            ff[1] = (len & 0xFF) as u8;
            ff[2..8].copy_from_slice(&payload[0..6]);
            self.push_resp(ff);

            self.pending_isotp_cf.clear();
            let mut idx = 6;
            let mut sn = 1u8;
            while idx < len {
                let mut cf = [0u8; 8];
                cf[0] = 0x20 | (sn & 0x0F);
                let take = (len - idx).min(7);
                cf[1..1 + take].copy_from_slice(&payload[idx..idx + take]);
                self.pending_isotp_cf.push_back(cf);
                idx += take;
                sn = sn.wrapping_add(1);
            }
        }
    }

    fn maybe_emit_broadcast(&mut self) {
        if self.in_flash_mode || self.last_bcast.elapsed() < Duration::from_millis(80) {
            return;
        }
        self.last_bcast = Instant::now();
        let t = self.start_time.elapsed().as_secs_f32();
        // Smooth simulated idle-to-midrange wave
        let rpm = (1850.0 + 1400.0 * (t * 0.7).sin().abs()) as u16;
        let thr_pct = 4.0 + 28.0 * (t * 0.7).sin().abs();
        let thr_raw = ((thr_pct / 100.0) * 147.0).round().clamp(0.0, 147.0) as u8;
        let clt = (74.0 + 4.0 * (t * 0.2).sin()) as u8;

        let rpm_be = rpm.to_be_bytes();
        self.rx_queue.push_back(CanFrame::new(
            CAN_ID_BCAST_RPM_TPS,
            [rpm_be[0], rpm_be[1], thr_raw, 0, 0, 0, 0, 0],
        ));
        self.rx_queue.push_back(CanFrame::new(
            CAN_ID_BCAST_CLT_FLT,
            [0, 0, 0, 0, 0, self.dtcs.len() as u8, clt + 40, 0],
        ));
    }

    fn handle_tx(&mut self, frame: &CanFrame) {
        let d = frame.data;

        // Restarting after a write: the ECU is deaf
        if let Some(until) = self.restarting_until {
            if Instant::now() < until {
                return;
            }
            self.restarting_until = None;
        }

        // If receiving 32 raw 8-byte frames for LoadBuffer256
        if self.loading_write_buf {
            self.write_buf[self.write_buf_pos..self.write_buf_pos + 8].copy_from_slice(&d);
            self.write_buf_pos += 8;
            if self.write_buf_pos >= 256 {
                self.loading_write_buf = false;
                self.write_buf_pos = 0;
                self.push_resp([0x02, 0x00, 0, 0, 0, 0, 0, 0]);
            }
            return;
        }

        // If receiving ISO-TP consecutive frames during RAM block upload
        if self.uploading_ram_remaining > 0 && (d[0] & 0xF0) == 0x20 {
            self.uploading_ram_remaining = self.uploading_ram_remaining.saturating_sub(7);
            if self.uploading_ram_remaining == 0 {
                self.push_resp([0x01, 0xA0, 0, 0, 0, 0, 0, 0]);
            }
            return;
        }

        // Flow control from tester -> flush queued consecutive frames
        if d[0] == 0x30 {
            while let Some(cf) = self.pending_isotp_cf.pop_front() {
                self.push_resp(cf);
            }
            return;
        }

        if frame.id != CAN_ID_ECU_REQ && frame.id != CAN_ID_OBD_FUNC {
            return;
        }

        // Flasher RAM block upload First Frame (0x10 len 0x78 ...)
        if (d[0] & 0xF0) == 0x10 && d[2] == 0x78 {
            let iso_len = ((((d[0] & 0x0F) as usize) << 8) | d[1] as usize).saturating_sub(6);
            self.uploading_ram_remaining = iso_len;
            self.push_resp([0x30, 0x00, 0x00, 0, 0, 0, 0, 0]);
            return;
        }

        // Flasher raw commands
        if d[0] == 0x52 && d[1] == 0x00 && d[4] == 0x00 && d[5] == 0x01 {
            let addr = u16::from_be_bytes([d[2], d[3]]);
            let mut blk = [0xFFu8; 256];
            if let Some(off) = addr_to_bin_offset(addr) {
                blk.copy_from_slice(&self.flash[off..off + 256]);
            }
            for chunk in blk.as_chunks::<8>().0 {
                let mut f = [0u8; 8];
                f.copy_from_slice(chunk);
                self.push_resp(f);
            }
            return;
        }
        if d[0] == 0x45 && d[1] == 0x00 {
            // Erase 4 blocks (1 KB)
            let addr = u16::from_be_bytes([d[2], d[3]]);
            if let Some(off) = addr_to_bin_offset(addr) {
                let end = (off + 1024).min(self.flash.len());
                self.flash[off..end].fill(0xFF);
            }
            self.erased.push(addr);
            self.push_resp([0x45, 0x00, 0, 0, 0, 0, 0, 0]);
            return;
        }
        if d[0] == 0x02 && d[1] == 0x01 && d[2] == 0x00 && d[3] == 0x07 {
            self.loading_write_buf = true;
            self.write_buf_pos = 0;
            return;
        }
        if d[0] == 0x57 && d[1] == 0x00 {
            let addr = u16::from_be_bytes([d[2], d[3]]);
            if let Some(off) = addr_to_bin_offset(addr) {
                self.flash[off..off + 256].copy_from_slice(&self.write_buf);
                if self.corrupt_write_block == Some(addr) {
                    self.flash[off] ^= 0x5A;
                }
            }
            self.push_resp([0x57, 0x00, 0, 0, 0, 0, 0, 0]);
            return;
        }
        if d[0] == 0x01 && d[1] == 0x00 && d[2] == 0x00 && d[3] == 0x02 && d[4] == 0x01 {
            self.in_flash_mode = false;
            self.push_resp([0x01, 0x00, 0, 0, 0, 0, 0, 0]);
            if !self.restart_after_write.is_zero() {
                self.restarting_until = Some(Instant::now() + self.restart_after_write);
            }
            return;
        }
        if d[0] == 0x00 && d[1] == 0x00 && d[2] == 0x00 && d[3] == 0x02 {
            self.push_resp([0x00, 0x00, 0x00, 0x02, 0, 0, 0, 0]);
            return;
        }
        if d[0] == 0x01 && d[1] == 0x20 {
            self.flash_mode_requests += 1;
            self.in_flash_mode = true;
            self.push_resp([0x01, 0x60, 0, 0, 0, 0, 0, 0]);
            return;
        }
        if d[0] == 0x04 && d[1] == 0x7D && d[2] == 0x4E && d[3] == 0x42 && d[4] == 0x31 {
            if self.nb1_needs_flash_mode && !self.in_flash_mode {
                return;
            }
            self.push_resp([0x01, 0xA0, 0, 0, 0, 0, 0, 0]);
            return;
        }
        if d[0] == 0x01 && d[1] == 0x54 {
            let seed = self.seed;
            self.push_resp([0x05, 0xA0, seed[0], seed[1], seed[2], seed[3], 0, 0]);
            return;
        }
        if d[0] == 0x05 && d[1] == 0x65 {
            self.key_frames_received += 1;
            if d[2..6] == self.key {
                self.push_resp([0x01, 0xA0, 0, 0, 0, 0, 0, 0]);
            } else {
                self.push_resp([0x01, 0x7F, 0, 0, 0, 0, 0, 0]);
            }
            return;
        }
        // Seed 2: the uploaded RAM driver sends the stored seed (0xFE58) and
        // compares the reply with the stored key (0xFE5C), see blocks.rs BLK_33/34.
        if d[0] == 0x01 && d[1] == 0x79 {
            let seed = self.seed;
            self.push_resp([0x01, 0xFF, seed[0], seed[1], seed[2], seed[3], 0, 0]);
            return;
        }
        if d[0] == 0x01 && d[1] == 0xFF {
            self.key_frames_received += 1;
            if d[2..6] == self.key {
                self.push_resp([0x01, 0xA0, 0, 0, 0, 0, 0, 0]);
            } else {
                self.push_resp([0x01, 0x7F, 0, 0, 0, 0, 0, 0]);
            }
            return;
        }

        // Standard ISO-TP single-frame diagnostic / OBD-II requests
        let len = (d[0] & 0x0F) as usize;
        if (d[0] & 0xF0) != 0x00 || len == 0 || len > 7 {
            return;
        }
        let req = &d[1..1 + len];
        match req[0] {
            0x3E => self.enqueue_isotp_reply(&[0x7E]),
            0x1A if req.len() >= 2 => {
                let mut rep = vec![0x5A, req[1]];
                match req[1] {
                    0x90 => rep.extend_from_slice(self.vin.as_bytes()),
                    // Same framing as the stock firmware's 1A table
                    0x84 => {
                        rep.extend_from_slice(&[0xFF, 0xFF, 0xFF]);
                        let mut sw = self.cal_id.as_bytes().to_vec();
                        sw.resize(16, 0x00);
                        rep.extend_from_slice(&sw);
                    }
                    0x93 => rep.extend_from_slice(&self.id_field(0x3EE70, 16, b"A2C00000001-----")),
                    0x92 => rep.extend_from_slice(&self.id_field(0x3FE28, 17, b"A2C0000000201---1")),
                    0x8C => rep.extend_from_slice(&self.id_field(0x3EE60, 12, b"0000000001--")),
                    0x86 => rep.extend_from_slice(&[0x15, 0x04, 0x21]), // 15.04.21 BCD
                    0x95 => rep.extend_from_slice(b"QH251010"),
                    _ => {
                        // Unsupported identifier: negative response, like the ECU
                        self.enqueue_isotp_reply(&[0x7F, 0x1A, 0x12]);
                        return;
                    }
                }
                self.enqueue_isotp_reply(&rep);
            }
            0x01 if req.len() >= 2 => {
                let t = self.start_time.elapsed().as_secs_f32();
                let pid = req[1];
                let rep: Option<Vec<u8>> = match pid {
                    0x01 => Some(vec![0x41, 0x01, (if self.dtcs.is_empty() { 0 } else { 0x80 }) | (self.dtcs.len() as u8), 0, 0, 0]),
                    0x04 => Some(vec![0x41, 0x04, 58]),
                    0x05 => Some(vec![0x41, 0x05, 76 + 40]),
                    0x0B => Some(vec![0x41, 0x0B, (92.0 + 6.0 * (t * 0.9).sin()) as u8]),
                    0x0C => {
                        let rpm4 = ((1850.0 + 1400.0 * (t * 0.7).sin().abs()) as u16) * 4;
                        Some(vec![0x41, 0x0C, (rpm4 >> 8) as u8, (rpm4 & 0xFF) as u8])
                    }
                    0x0E => {
                        let adv = ((16.5 + 4.0 * (t * 0.7).sin().abs() + 64.0) * 2.0) as u8;
                        Some(vec![0x41, 0x0E, adv])
                    }
                    0x0F => Some(vec![0x41, 0x0F, 24 + 40]),
                    0x11 => {
                        let thr = ((4.0 + 28.0 * (t * 0.7).sin().abs()) * 2.55) as u8;
                        Some(vec![0x41, 0x11, thr])
                    }
                    0x33 => Some(vec![0x41, 0x33, 101]),
                    0x42 => {
                        let mv: u16 = 13_400;
                        Some(vec![0x41, 0x42, (mv >> 8) as u8, (mv & 0xFF) as u8])
                    }
                    _ => None,
                };
                if let Some(r) = rep {
                    self.enqueue_isotp_reply(&r);
                }
            }
            // Like the firmware: only `18 00 <FF00 | 0000>` is accepted
            0x18 => {
                let ok = req.len() == 4
                    && req[1] == 0x00
                    && matches!((req[2], req[3]), (0xFF, 0x00) | (0x00, 0x00));
                if !ok {
                    self.enqueue_isotp_reply(&[0x7F, 0x18, 0x12]);
                    return;
                }
                let mut rep = vec![0x58, self.dtcs.len() as u8];
                for &c in &self.dtcs {
                    rep.push((c >> 8) as u8);
                    rep.push((c & 0xFF) as u8);
                    rep.push(0x60);
                }
                self.enqueue_isotp_reply(&rep);
            }
            // `17`: longer records (code, status, extra data). Not a DTC list.
            0x17 => {
                let mut rep = vec![0x57, self.dtcs.len() as u8];
                for &c in &self.dtcs {
                    rep.extend_from_slice(&[(c >> 8) as u8, (c & 0xFF) as u8, 0x60, 0x03, 0x51, 0x12, 0x34]);
                }
                self.enqueue_isotp_reply(&rep);
            }
            0x03 | 0x07 => {
                let mut rep = vec![req[0] + 0x40, self.dtcs.len() as u8];
                for &c in &self.dtcs {
                    rep.push((c >> 8) as u8);
                    rep.push((c & 0xFF) as u8);
                }
                self.enqueue_isotp_reply(&rep);
            }
            0x14 => {
                if self.refuse_clear {
                    self.enqueue_isotp_reply(&[0x7F, 0x14, 0x22]);
                    return;
                }
                self.dtcs.clear();
                self.enqueue_isotp_reply(&[0x54]);
            }
            0x04 => {
                if self.refuse_clear {
                    self.enqueue_isotp_reply(&[0x7F, 0x04, 0x22]);
                    return;
                }
                self.dtcs.clear();
                self.enqueue_isotp_reply(&[0x44]);
            }
            0x30 if req.len() >= 3 => {
                self.enqueue_isotp_reply(&[0x70, req[1], req[2]]);
            }
            0x11 if req.len() >= 2 => {
                self.enqueue_isotp_reply(&[0x51, req[1]]);
            }
            _ => {}
        }
    }
}

impl CanTransport for M3cSimulator {
    fn name(&self) -> String {
        format!("Offline M3C Simulator ({})", self.cal_id)
    }

    fn send_frame(&mut self, frame: &CanFrame) -> Result<()> {
        self.handle_tx(frame);
        Ok(())
    }

    fn recv_frame(&mut self, timeout: Duration) -> Result<Option<CanFrame>> {
        self.maybe_emit_broadcast();
        if let Some(f) = self.rx_queue.pop_front() {
            return Ok(Some(f));
        }
        if timeout > Duration::from_millis(2) {
            std::thread::sleep(timeout.min(Duration::from_millis(5)));
            self.maybe_emit_broadcast();
            return Ok(self.rx_queue.pop_front());
        }
        Ok(None)
    }

    fn clear_rx(&mut self) -> Result<()> {
        self.rx_queue.clear();
        self.pending_isotp_cf.clear();
        Ok(())
    }

    fn read_vbatt_mv(&mut self) -> Option<u32> {
        Some(self.vbatt_mv)
    }

    fn is_simulator(&self) -> bool {
        !self.pretend_real
    }

    fn device_version(&mut self) -> Option<String> {
        Some("FW: Sim-1.0 | DLL: Built-in | API: 04.04".into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use m3c_core::checksum::verify_checksums;
    use m3c_core::diagnostics::{clear_dtcs, read_dtcs, run_service_action, ServiceAction};
    use m3c_core::flasher::{M3cFlasher, WriteOptions};
    use m3c_core::M3cError;

    /// A flasher holding the synthetic image's seed/key, like after "Open .bin".
    fn keyed_flasher() -> M3cFlasher {
        let mut f = M3cFlasher::new();
        let (s, k) = extract_bin_seed_key(&synthetic_image()).unwrap();
        f.known_keys.insert(s, k);
        f
    }

    fn connected() -> (M3cSimulator, M3cFlasher) {
        let mut sim = M3cSimulator::new(None);
        let mut f = keyed_flasher();
        f.connect(&mut sim, |_| {}).unwrap();
        (sim, f)
    }

    /// Synthetic image with a calibration-area change (Section 1 only).
    fn tuned_image() -> Vec<u8> {
        let mut img = synthetic_image();
        img[0x0042] ^= 0xFF; // covered by the CRC descriptor
        img
    }

    #[test]
    fn simulator_end_to_end_diag_and_read_write() {
        let bin = std::env::var("M3C_TEST_BIN")
            .ok()
            .and_then(|p| std::fs::read(p).ok());
        let mut sim = M3cSimulator::new(bin.clone());

        // 1. Safe info + DTCs + Clear + Service test
        let info = M3cFlasher::read_info_only(&mut sim).unwrap();
        assert_eq!(info.vin.len(), 17);
        if bin.is_none() {
            // Padding (FF / 00 / trailing '-') is stripped from every field
            assert_eq!(info.cal_id, "KM557EU2125101");
            assert_eq!(info.hardware, "A2C00000001");
            assert_eq!(info.supplier, "A2C0000000201");
            assert_eq!(info.serial, "0000000001");
            assert_eq!(info.version, "QH251010");
            assert_eq!(info.date, "15.04.21");
        }
        let dtcs = read_dtcs(&mut sim).unwrap();
        assert_eq!(dtcs.len(), 2);
        assert_eq!(dtcs[0].pcode, "P0122");
        assert_eq!(dtcs[0].blink_code, Some(6));
        clear_dtcs(&mut sim).unwrap();
        assert!(read_dtcs(&mut sim).unwrap().is_empty());
        let svc = run_service_action(&mut sim, ServiceAction::FuelPump, false).unwrap();
        assert!(svc.contains("OK"));

        // 2. Full CONNECT -> READ -> compare against original bin
        let mut flasher = M3cFlasher::new();
        if let Some((s, k)) = extract_bin_seed_key(sim.flash()) {
            flasher.known_keys.insert(s, k);
        }
        flasher.connect(&mut sim, |_| {}).unwrap();
        assert!(flasher.connected);

        let read_res = flasher.read_full_flash(&mut sim, |_| {}).unwrap();
        assert_eq!(read_res.blocks_ok, 1024);
        assert!(read_res.blocks_failed.is_empty());
        match bin {
            Some(orig) => assert_eq!(read_res.data, orig),
            None => assert_eq!(read_res.data, synthetic_image()),
        }
    }

    #[test]
    fn dtc_read_lists_only_stored_codes() {
        // The simulated ECU also answers 17 / 03 / 07; none of that may add codes.
        let mut sim = M3cSimulator::new(None);
        let dtcs = read_dtcs(&mut sim).unwrap();
        let codes: Vec<&str> = dtcs.iter().map(|d| d.pcode.as_str()).collect();
        assert_eq!(codes, ["P0122", "P1107"]);
        assert!(dtcs.iter().all(|d| d.status == Some(0x60) && d.method == "KWP 18"));
    }

    #[test]
    fn dtc_clear_refusal_is_reported() {
        let mut sim = M3cSimulator::new(None);
        sim.refuse_clear = true;
        let err = clear_dtcs(&mut sim).unwrap_err().to_string();
        assert!(err.contains("NRC 0x22") && err.contains("Stop the engine"), "{err}");
        assert_eq!(read_dtcs(&mut sim).unwrap().len(), 2);
    }

    #[test]
    fn real_ecu_without_key_is_never_put_in_flash_mode() {
        let mut sim = M3cSimulator::new(None);
        sim.pretend_real = true;
        let mut f = M3cFlasher::new();
        let err = f.connect(&mut sim, |_| {}).unwrap_err();
        assert!(matches!(err, M3cError::Locked(_)), "{err}");
        assert_eq!(sim.flash_mode_requests, 0);
        assert_eq!(sim.key_frames_received, 0);
        assert!(!f.connected);
    }

    #[test]
    fn real_ecu_with_unknown_seed_gets_no_formula_key() {
        let mut sim = M3cSimulator::new(None);
        sim.pretend_real = true;
        let mut f = M3cFlasher::new();
        // A key for some other ECU only
        f.known_keys.insert([9, 9, 9, 9], [1, 2, 3, 4]);
        let err = f.connect(&mut sim, |_| {}).unwrap_err();
        assert!(matches!(err, M3cError::Locked(_)), "{err}");
        assert_eq!(sim.key_frames_received, 0);
    }

    #[test]
    fn wrong_manual_key_is_rejected() {
        let mut sim = M3cSimulator::new(None);
        let mut f = M3cFlasher::new();
        f.manual_key = Some([0xDE, 0xAD, 0xBE, 0xEF]);
        let err = f.connect(&mut sim, |_| {}).unwrap_err();
        assert!(err.to_string().contains("Seed1 key rejected"), "{err}");
        assert!(!err.to_string().contains("DE AD BE EF"), "key leaked: {err}");
        assert!(!f.connected);
    }

    #[test]
    fn write_skips_unchanged_boot_section_and_verifies() {
        let (mut sim, mut f) = connected();
        let img = tuned_image();
        let res = f
            .write_full_flash(&mut sim, &img, &WriteOptions::default(), |_| {})
            .unwrap();
        assert!(!res.boot_section_written);
        assert_eq!(res.blocks_written, 512);
        assert!(sim.erased.iter().all(|&a| (0x7800..=0x79FF).contains(&a)));
        assert!(res.checksum_fixed);

        let rep = f.verify_flash(&mut sim, &sim_expected(&img), |_| {}).unwrap();
        assert!(rep.ok(), "{rep:?}");
        assert!(verify_checksums(sim.flash()).unwrap().all_valid);
    }

    /// The flasher writes the CRC-repaired copy; build the same expectation.
    fn sim_expected(img: &[u8]) -> Vec<u8> {
        let mut v = img.to_vec();
        m3c_core::checksum::fix_checksums(&mut v).unwrap();
        v
    }

    #[test]
    fn write_refuses_changed_boot_section_unless_opted_in() {
        let (mut sim, mut f) = connected();
        let mut img = tuned_image();
        img[0x3A000] ^= 0xFF; // Section 2
        let err = f
            .write_full_flash(&mut sim, &img, &WriteOptions::default(), |_| {})
            .unwrap_err();
        assert!(err.to_string().contains("Section 2"), "{err}");
        assert!(sim.erased.is_empty(), "nothing may be erased");

        let opts = WriteOptions {
            include_boot_section: true,
            ..WriteOptions::default()
        };
        let res = f.write_full_flash(&mut sim, &img, &opts, |_| {}).unwrap();
        assert!(res.boot_section_written);
        assert_eq!(res.blocks_written, 1024);
        let rep = f.verify_flash(&mut sim, &sim_expected(&img), |_| {}).unwrap();
        assert!(rep.ok(), "{rep:?}");
    }

    #[test]
    fn verify_detects_a_corrupted_block() {
        let (mut sim, mut f) = connected();
        sim.corrupt_write_block = Some(0x7801);
        let img = tuned_image();
        f.write_full_flash(&mut sim, &img, &WriteOptions::default(), |_| {})
            .unwrap();
        let rep = f.verify_flash(&mut sim, &sim_expected(&img), |_| {}).unwrap();
        assert_eq!(rep.mismatched_blocks, vec![0x7801]);
        assert!(!rep.ok());
    }

    #[test]
    fn verify_waits_for_ecu_restart_after_write() {
        // Seen on hardware: right after a write the ECU did not answer NB1.
        let (mut sim, mut f) = connected();
        sim.restart_after_write = Duration::from_millis(2500);
        let img = tuned_image();
        f.write_full_flash(&mut sim, &img, &WriteOptions::default(), |_| {})
            .unwrap();
        let rep = f.verify_flash(&mut sim, &sim_expected(&img), |_| {}).unwrap();
        assert!(rep.ok(), "{rep:?}");
    }

    #[test]
    fn verify_falls_back_to_full_connect() {
        let (mut sim, mut f) = connected();
        sim.nb1_needs_flash_mode = true;
        let img = tuned_image();
        f.write_full_flash(&mut sim, &img, &WriteOptions::default(), |_| {})
            .unwrap();
        let modes_before = sim.flash_mode_requests;
        let rep = f.verify_flash(&mut sim, &sim_expected(&img), |_| {}).unwrap();
        assert!(rep.ok(), "{rep:?}");
        assert_eq!(sim.flash_mode_requests, modes_before + 1, "expected a full connect");
        assert!(f.connected);
    }

    #[test]
    fn low_voltage_blocks_write_before_erase() {
        let (mut sim, mut f) = connected();
        sim.vbatt_mv = 11_200;
        let err = f
            .write_full_flash(&mut sim, &tuned_image(), &WriteOptions::default(), |_| {})
            .unwrap_err();
        assert!(err.to_string().contains("11.20 V"), "{err}");
        assert!(sim.erased.is_empty());
    }

    #[test]
    fn wrong_vin_blocks_write_before_erase() {
        let (mut sim, mut f) = connected();
        let mut img = tuned_image();
        img[0x3A01C] = b'X';
        let err = f
            .write_full_flash(&mut sim, &img, &WriteOptions::default(), |_| {})
            .unwrap_err();
        assert!(matches!(err, M3cError::VinMismatch { .. }), "{err}");
        assert!(sim.erased.is_empty());
    }

    #[test]
    fn second_write_in_same_session_reauthenticates() {
        let (mut sim, mut f) = connected();
        let img = tuned_image();
        f.write_full_flash(&mut sim, &img, &WriteOptions::default(), |_| {})
            .unwrap();
        let mut img2 = img.clone();
        img2[0x0050] ^= 0x0F;
        let keys_before = sim.key_frames_received;
        f.write_full_flash(&mut sim, &img2, &WriteOptions::default(), |_| {})
            .unwrap();
        assert!(sim.key_frames_received > keys_before, "expected a fresh unlock");
        let rep = f.verify_flash(&mut sim, &sim_expected(&img2), |_| {}).unwrap();
        assert!(rep.ok(), "{rep:?}");
    }
}
