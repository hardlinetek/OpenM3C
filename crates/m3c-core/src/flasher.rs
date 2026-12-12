//! Continental M3C CAN flasher protocol (`CONNECT`, `READ`, `WRITE`).
//!
//! Ported directly from `M3C-Flasher-2.3/firmware/ktm_m3c_flasher.ino`
//! (hardware-verified on Continental M3C `QH251010` / `NB1`).

use std::collections::HashMap;
use std::thread;
use std::time::{Duration, Instant};

use crate::blocks::UPLOAD_BLOCKS;
use crate::checksum::{fix_checksums, ChecksumReport};
use crate::{
    verify_bin_vin, CanFrame, CanTransport, M3cError, M3C_FLASH_SIZE, Result, CAN_ID_ECU_REQ,
    CAN_ID_ECU_RESP,
};

/// File offset of the static 4-byte ECU security seed in a 256 KB M3C `.bin`.
pub const M3C_SEED_OFFSET: usize = 0x3FE58;
/// File offset of the static 4-byte ECU security key in a 256 KB M3C `.bin`.
pub const M3C_KEY_OFFSET: usize = 0x3FE5C;

/// Linear formula used ONLY by the offline simulator. It is not the
/// Continental algorithm, and it is never sent to a real ECU.
const KEY_MUL: u32 = 0xFCA5_58A3;
const KEY_ADD: u32 = 0x87FF_95C5;

/// Extract the static `(Seed, Key)` pair from `0x3FE58..0x3FE5F` of a 256 KB M3C `.bin`.
pub fn extract_bin_seed_key(image: &[u8]) -> Option<([u8; 4], [u8; 4])> {
    if image.len() < M3C_KEY_OFFSET + 4 {
        return None;
    }
    let mut seed = [0u8; 4];
    let mut key = [0u8; 4];
    seed.copy_from_slice(&image[M3C_SEED_OFFSET..M3C_SEED_OFFSET + 4]);
    key.copy_from_slice(&image[M3C_KEY_OFFSET..M3C_KEY_OFFSET + 4]);
    if seed == [0xFF; 4] || seed == [0x00; 4] || key == [0xFF; 4] || key == [0x00; 4] {
        return None;
    }
    Some((seed, key))
}

/// Format 4 bytes as uppercase space-separated hex (e.g. `"B6 2F D8 1B"`).
pub fn format_bytes4(b: [u8; 4]) -> String {
    format!("{:02X} {:02X} {:02X} {:02X}", b[0], b[1], b[2], b[3])
}

/// Parse a 4-byte hex string (accepts `"B6 2F D8 1B"`, `"B62FD81B"`, `"0xB6, 0x2F, 0xD8, 0x1B"`, etc.).
pub fn parse_bytes4(s: &str) -> Option<[u8; 4]> {
    let mut hex = String::with_capacity(8);
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '0' && matches!(chars.peek(), Some('x') | Some('X')) {
            chars.next();
            continue;
        }
        if c.is_ascii_hexdigit() {
            hex.push(c);
        } else if matches!(c, ' ' | '\t' | ',' | ':' | '-' | '_') {
            continue;
        } else {
            return None;
        }
    }
    if hex.len() != 8 {
        return None;
    }
    let mut out = [0u8; 4];
    for i in 0..4 {
        out[i] = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).ok()?;
    }
    Some(out)
}

/// Information read from the ECU via KWP service `0x1A`.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct EcuInfo {
    /// `1A 90`: VIN.
    pub vin: String,
    /// `1A 84`: software (calibration) number, e.g. `KM557EU2125101`.
    pub cal_id: String,
    /// `1A 86`: flash date (BCD).
    pub date: String,
    /// `1A 95`: part number, e.g. `QH251010`.
    pub version: String,
    /// `1A 93`: hardware number, e.g. `A2C39349401`.
    #[serde(default)]
    pub hardware: String,
    /// `1A 92`: supplier number.
    #[serde(default)]
    pub supplier: String,
    /// `1A 8C`: ECU serial number.
    #[serde(default)]
    pub serial: String,
}

/// Progress update emitted during connect / read / write operations.
#[derive(Debug, Clone)]
pub struct FlashProgress {
    pub phase: String,
    pub current: usize,
    pub total: usize,
    pub message: String,
}

impl FlashProgress {
    pub fn fraction(&self) -> f32 {
        if self.total == 0 {
            0.0
        } else {
            (self.current as f32 / self.total as f32).clamp(0.0, 1.0)
        }
    }
}

/// Result of a full 256 KB ECU flash read.
#[derive(Debug, Clone)]
pub struct ReadFlashResult {
    pub data: Vec<u8>,
    pub blocks_ok: usize,
    pub blocks_failed: Vec<u16>,
    pub checksum: Option<ChecksumReport>,
}

/// Result of a full 256 KB ECU flash write.
#[derive(Debug, Clone)]
pub struct WriteFlashResult {
    pub vin: String,
    pub checksum_fixed: bool,
    pub checksum_report: ChecksumReport,
    pub blocks_written: usize,
    /// `true` if Section 2 (pages 0x7E/0x7F, boot) was erased and rewritten.
    pub boot_section_written: bool,
}

/// Options for [`M3cFlasher::write_full_flash`].
#[derive(Debug, Clone)]
pub struct WriteOptions {
    /// Erase and rewrite Section 2 (pages 0x7E/0x7F: system code, boot code and
    /// reset vectors). When `false` (the default), Section 2 is read from the
    /// ECU first: if it already matches the image it is skipped, otherwise the
    /// write is refused before anything is erased.
    pub include_boot_section: bool,
    /// Refuse to start if the adapter reports a supply voltage below this
    /// (millivolts). `None` disables the check. Adapters that cannot read the
    /// voltage are not blocked.
    pub min_vbatt_mv: Option<u32>,
}

impl Default for WriteOptions {
    fn default() -> Self {
        Self {
            include_boot_section: false,
            min_vbatt_mv: Some(DEFAULT_MIN_VBATT_MV),
        }
    }
}

/// Minimum supply voltage for a write (12.0 V).
pub const DEFAULT_MIN_VBATT_MV: u32 = 12_000;

/// Result of comparing the ECU's flash with an expected image.
#[derive(Debug, Clone)]
pub struct VerifyReport {
    /// Blocks (16-bit block address) whose contents differ from the image.
    pub mismatched_blocks: Vec<u16>,
    /// Blocks that could not be read back.
    pub unreadable_blocks: Vec<u16>,
}

impl VerifyReport {
    pub fn ok(&self) -> bool {
        self.mismatched_blocks.is_empty() && self.unreadable_blocks.is_empty()
    }
}

/// How many times the short re-unlock is tried after a write, and the pause
/// between tries. About 9 s in total, then a full reconnect is tried.
const REAUTH_ATTEMPTS: usize = 6;
const REAUTH_RETRY_DELAY_MS: u64 = 1000;

/// Section 1 (application & calibration) block range.
const SECTION1_BLOCKS: (u16, u16) = (0x7800, 0x79FF);
/// Section 2 (system & boot) block range.
const SECTION2_BLOCKS: (u16, u16) = (0x7E00, 0x7FFF);

/// Compute 4-byte big-endian security key from 4-byte big-endian seed.
pub fn compute_key_from_seed(seed: [u8; 4]) -> [u8; 4] {
    let s = u32::from_be_bytes(seed);
    let k = s.wrapping_mul(KEY_MUL).wrapping_add(KEY_ADD);
    k.to_be_bytes()
}

/// Map an M3C 16-bit page/block address (`0x7800..0x79FF` or `0x7E00..0x7FFF`)
/// to its byte offset inside the 256 KB `.bin` image.
pub fn addr_to_bin_offset(addr: u16) -> Option<usize> {
    if (0x7800..=0x79FF).contains(&addr) {
        Some((addr - 0x7800) as usize * 256)
    } else if (0x7E00..=0x7FFF).contains(&addr) {
        Some(0x20000 + (addr - 0x7E00) as usize * 256)
    } else {
        None
    }
}

/// Stateful M3C flasher session.
///
/// Safety rule: once `connected` is true, no other KWP requests may run until the
/// flash session is released and the ECU is power-cycled.
pub struct M3cFlasher {
    pub connected: bool,
    pub needs_reauth: bool,
    pub ecu_info: EcuInfo,
    /// User-saved / loaded `(Seed -> Key)` pairs (checked first during unlock).
    pub known_keys: HashMap<[u8; 4], [u8; 4]>,
    /// Optional manually entered/saved 4-byte key used when a live ECU's seed
    /// is not yet paired in `known_keys` or `BUILTIN_KNOWN_KEYS`.
    pub manual_key: Option<[u8; 4]>,
    /// Last live ECU Seed & Key exchanged during `CONNECT`.
    pub last_seed: Option<[u8; 4]>,
    pub last_key: Option<[u8; 4]>,
}

impl Default for M3cFlasher {
    fn default() -> Self {
        Self::new()
    }
}

impl M3cFlasher {
    pub fn new() -> Self {
        Self {
            connected: false,
            needs_reauth: false,
            ecu_info: EcuInfo::default(),
            known_keys: HashMap::new(),
            manual_key: None,
            last_seed: None,
            last_key: None,
        }
    }

    /// Resolve the 4-byte security key for a live ECU `seed`.
    /// Priority:
    /// 1. User-saved / `.bin`-loaded `(Seed -> Key)` store (`self.known_keys`)
    /// 2. User-entered/saved 4-byte manual key (`self.manual_key`)
    /// 3. Simulator formula, only when `simulator` is `true`
    ///
    /// Returns `None` when no key is available, so nothing is sent to a real ECU.
    pub fn resolve_key_for_seed(
        &self,
        seed: [u8; 4],
        simulator: bool,
    ) -> Option<([u8; 4], &'static str)> {
        if let Some(&k) = self.known_keys.get(&seed) {
            return Some((k, "saved key store"));
        }
        if let Some(k) = self.manual_key {
            return Some((k, "manual 4-byte key"));
        }
        if simulator {
            return Some((compute_key_from_seed(seed), "simulator formula"));
        }
        None
    }

    fn has_any_key(&self) -> bool {
        !self.known_keys.is_empty() || self.manual_key.is_some()
    }

    fn no_key_error(seed: Option<[u8; 4]>) -> M3cError {
        let seed_txt = seed
            .map(|s| format!(" for seed {}", format_bytes4(s)))
            .unwrap_or_default();
        M3cError::Locked(format!(
            "No 4-byte security key{}. Open this ECU's own .bin or enter its key. Nothing was sent to unlock the ECU.",
            seed_txt
        ))
    }

    pub fn release(&mut self) {
        self.connected = false;
        self.needs_reauth = false;
    }

    /// Send one frame, exactly once.
    ///
    /// No retry on error: with J2534, a `PassThruWriteMsgs` that returns
    /// `ERR_TIMEOUT` may leave the frame queued in the adapter and transmit it
    /// later, so a blind retry can put the same frame on the bus twice. Inside
    /// the raw 32-frame `LoadBuffer256` burst (no sequence numbers) a duplicate
    /// would silently shift the block data while the ECU still echoes `0x57`.
    /// Failing fast is safer: the session stays up and Write can be retried.
    fn send8(transport: &mut dyn CanTransport, data: [u8; 8]) -> Result<()> {
        transport.send_frame(&CanFrame::new(CAN_ID_ECU_REQ, data))
    }

    fn wait_response(transport: &mut dyn CanTransport, timeout_ms: u64) -> Result<Option<[u8; 8]>> {
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);
        while Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            let slice = rem.min(Duration::from_millis(10));
            if let Some(frame) = transport.recv_frame(slice)? {
                if frame.id == CAN_ID_ECU_RESP {
                    return Ok(Some(frame.data));
                }
            }
        }
        Ok(None)
    }

    fn drain_rx(transport: &mut dyn CanTransport, duration_ms: u64) -> Result<()> {
        let deadline = Instant::now() + Duration::from_millis(duration_ms);
        while Instant::now() < deadline {
            let _ = transport.recv_frame(Duration::from_millis(5))?;
        }
        Ok(())
    }

    fn send_fc(transport: &mut dyn CanTransport) -> Result<()> {
        Self::send8(transport, [0x30, 0x00, 0x00, 0, 0, 0, 0, 0])
    }

    /// Read an ECU ID field via KWP service `0x1A` (handles ISO-TP SF & FF+FC+CF).
    pub fn read_ecu_id_raw(transport: &mut dyn CanTransport, ident: u8) -> Result<Vec<u8>> {
        Self::send8(transport, [0x02, 0x1A, ident, 0, 0, 0, 0, 0])?;
        let resp = Self::wait_response(transport, 500)?
            .ok_or_else(|| M3cError::NoResponse(format!("0x1A 0x{:02X}", ident)))?;

        let pci = resp[0];
        let mut out = Vec::new();
        match pci & 0xF0 {
            0x00 => {
                let len = (pci & 0x0F) as usize;
                out.extend_from_slice(&resp[1..1 + len.min(7)]);
            }
            0x10 => {
                let iso_len = ((((pci & 0x0F) as usize) << 8) | resp[1] as usize).min(64);
                let first_n = iso_len.min(6);
                out.extend_from_slice(&resp[2..2 + first_n]);
                Self::send_fc(transport)?;
                while out.len() < iso_len {
                    match Self::wait_response(transport, 300)? {
                        Some(cf) => {
                            let take = (iso_len - out.len()).min(7);
                            out.extend_from_slice(&cf[1..1 + take]);
                        }
                        None => break,
                    }
                }
            }
            _ => {
                return Err(M3cError::Protocol(format!(
                    "Unexpected ISO-TP PCI 0x{:02X} for 0x1A 0x{:02X}",
                    pci, ident
                )))
            }
        }
        Ok(out)
    }

    fn decode_id_text(buf: &[u8]) -> String {
        if buf.len() <= 2 {
            return String::new();
        }
        buf[2..]
            .iter()
            .map(|&b| if (32..127).contains(&b) { b as char } else { '.' })
            .collect()
    }

    /// Text of an ID field: printable ASCII only (drops `FF`/`00` padding),
    /// cut at the `-` fill the ECU stores after number fields.
    fn clean_id_text(buf: &[u8]) -> String {
        if buf.len() <= 2 {
            return String::new();
        }
        let s: String = buf[2..]
            .iter()
            .filter(|b| b.is_ascii_graphic())
            .map(|&b| b as char)
            .collect();
        // Number fields are padded with '-' (e.g. `A2C39349401-----`)
        s.split('-').next().unwrap_or_default().to_string()
    }

    /// Read an optional ID field. `Ok(None)` when the ECU does not answer or
    /// answers negatively (`7F 1A xx`); transport errors are returned.
    fn read_optional_id(transport: &mut dyn CanTransport, ident: u8) -> Result<Option<Vec<u8>>> {
        let _ = transport.clear_rx();
        match Self::read_ecu_id_raw(transport, ident) {
            Ok(buf) if buf.len() >= 2 && buf[0] == 0x5A && buf[1] == ident => Ok(Some(buf)),
            Ok(_) => Ok(None),
            Err(M3cError::NoResponse(_)) | Err(M3cError::Protocol(_)) => Ok(None),
            Err(e) => Err(e),
        }
    }

    fn decode_bcd_date(buf: &[u8]) -> String {
        if buf.len() < 5 {
            return "??.??.??".to_string();
        }
        let bcd = |b: u8| ((b >> 4) as u32) * 10 + ((b & 0x0F) as u32);
        format!("{:02}.{:02}.{:02}", bcd(buf[2]), bcd(buf[3]), bcd(buf[4]))
    }

    /// Safe non-invasive ECU identification (does NOT unlock flash mode).
    pub fn read_info_only(transport: &mut dyn CanTransport) -> Result<EcuInfo> {
        transport.clear_rx()?;
        Self::send8(transport, [0x02, 0x3E, 0x01, 0, 0, 0, 0, 0])?;
        let resp = Self::wait_response(transport, 500)?
            .ok_or_else(|| M3cError::NoResponse("TesterPresent 3E 01".into()))?;
        if resp[1] != 0x7E {
            return Err(M3cError::Protocol(format!(
                "Unexpected TesterPresent reply: {:02X?}",
                resp
            )));
        }

        // Identifier map, from the stock firmware's `1A` handler table
        // (KWP_1A_ReadECUId @ 0x7F1734): 90 VIN, 84 software number,
        // 93 hardware number, 92 supplier number, 95 part number,
        // 8C serial number, 86 flash date.
        let vin = Self::decode_id_text(&Self::read_ecu_id_raw(transport, 0x90)?);
        let text = |t: &mut dyn CanTransport, id: u8| -> Result<String> {
            Ok(Self::read_optional_id(t, id)?
                .map(|b| Self::clean_id_text(&b))
                .unwrap_or_default())
        };
        let hardware = text(transport, 0x93)?;
        let mut cal_id = text(transport, 0x84)?;
        if cal_id.is_empty() {
            // Older behaviour: 0.1/0.2.0 named files after the `1A 93` text.
            cal_id = hardware.clone();
        }
        let supplier = text(transport, 0x92)?;
        let version = text(transport, 0x95)?;
        let serial = text(transport, 0x8C)?;
        let date = Self::read_optional_id(transport, 0x86)?
            .map(|b| Self::decode_bcd_date(&b))
            .unwrap_or_else(|| "??.??.??".into());

        Ok(EcuInfo {
            vin,
            cal_id,
            date,
            version,
            hardware,
            supplier,
            serial,
        })
    }

    fn wait_seed1_and_answer(
        &mut self,
        transport: &mut dyn CanTransport,
        timeout_ms: u64,
    ) -> Result<()> {
        let start = Instant::now();
        let mut last_poll = Instant::now() - Duration::from_millis(200);

        while start.elapsed() < Duration::from_millis(timeout_ms) {
            if let Some(frame) = transport.recv_frame(Duration::from_millis(5))? {
                if frame.id == CAN_ID_ECU_RESP
                    && frame.data[0] == 0x05
                    && frame.data[1] == 0xA0
                {
                    let seed = [frame.data[2], frame.data[3], frame.data[4], frame.data[5]];
                    let (key, source) = self
                        .resolve_key_for_seed(seed, transport.is_simulator())
                        .ok_or_else(|| Self::no_key_error(Some(seed)))?;
                    self.last_seed = Some(seed);
                    self.last_key = Some(key);
                    thread::sleep(Duration::from_millis(10));
                    // Drop replies to earlier `01 54` polls that are still queued in the
                    // adapter, so the next 0x7E8 frame read is the reply to the key.
                    transport.clear_rx()?;
                    Self::send8(transport, [0x05, 0x65, key[0], key[1], key[2], key[3], 0, 0])?;
                    let ack = Self::wait_response(transport, 500)?
                        .ok_or_else(|| M3cError::NoResponse("Seed1 key ack".into()))?;
                    if ack[1] != 0xA0 {
                        return Err(M3cError::Protocol(format!(
                            "Seed1 key rejected (seed {}, key from {}, reply {:02X?}). Enter this ECU's 4-byte key or open its stock .bin.",
                            format_bytes4(seed),
                            source,
                            ack
                        )));
                    }
                    // Remember this verified Seed -> Key pair for the rest of the session
                    self.known_keys.insert(seed, key);
                    return Ok(());
                }
            }
            if last_poll.elapsed() >= Duration::from_millis(100) {
                Self::send8(transport, [0x01, 0x54, 0, 0, 0, 0, 0, 0])?;
                last_poll = Instant::now();
            }
        }
        Err(M3cError::NoResponse("Timed out waiting for Seed 1".into()))
    }

    fn wait_seed2_and_answer(
        &mut self,
        transport: &mut dyn CanTransport,
        timeout_ms: u64,
    ) -> Result<()> {
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(timeout_ms) {
            Self::send8(transport, [0x01, 0x79, 0, 0, 0, 0, 0, 0])?;
            if let Some(resp) = Self::wait_response(transport, 300)? {
                if resp[0] == 0x01 && resp[1] == 0xFF {
                    let seed = [resp[2], resp[3], resp[4], resp[5]];
                    let (key, source) = self
                        .resolve_key_for_seed(seed, transport.is_simulator())
                        .ok_or_else(|| Self::no_key_error(Some(seed)))?;
                    Self::send8(transport, [0x01, 0xFF, key[0], key[1], key[2], key[3], 0, 0])?;
                    // The positive reply is not documented, so only an explicit
                    // negative response (0x7F) is treated as a rejection.
                    if let Some(ack) = Self::wait_response(transport, 300)? {
                        if ack[1] == 0x7F {
                            return Err(M3cError::Protocol(format!(
                                "Seed2 key rejected (seed {}, key from {}, reply {:02X?})",
                                format_bytes4(seed),
                                source,
                                ack
                            )));
                        }
                    }
                    return Ok(());
                }
            }
            thread::sleep(Duration::from_millis(100));
        }
        Err(M3cError::NoResponse("Timed out waiting for Seed 2".into()))
    }

    fn upload_ram_block(
        transport: &mut dyn CanTransport,
        page: u8,
        group: u8,
        data: &[u8],
    ) -> Result<()> {
        let iso_len = 4 + data.len();
        let d0 = data[0];
        let d1 = if data.len() > 1 { data[1] } else { 0xFF };
        let hdr = [
            0x10 | (((iso_len >> 8) & 0x0F) as u8),
            (iso_len & 0xFF) as u8,
            page,
            0x00,
            0x00,
            group,
            d0,
            d1,
        ];
        Self::send8(transport, hdr)?;
        let fc = Self::wait_response(transport, 500)?
            .ok_or_else(|| M3cError::NoResponse("RAM block FlowControl".into()))?;
        if fc[0] != 0x30 {
            return Err(M3cError::Protocol(format!(
                "Bad RAM block FlowControl: {:02X?}",
                fc
            )));
        }

        let mut idx = 2usize;
        let mut frame_idx = 0u8;
        while idx < data.len() {
            let mut fdata = [0xFFu8; 8];
            fdata[0] = 0x20 | ((frame_idx + 1) & 0x0F);
            for b in 0..7 {
                if idx < data.len() {
                    fdata[b + 1] = data[idx];
                    idx += 1;
                }
            }
            Self::send8(transport, fdata)?;
            frame_idx = frame_idx.wrapping_add(1);
        }

        let ack = Self::wait_response(transport, 500)?
            .ok_or_else(|| M3cError::NoResponse("RAM block ACK".into()))?;
        if ack[1] != 0xA0 {
            return Err(M3cError::Protocol(format!(
                "Bad RAM block ACK: {:02X?}",
                ack
            )));
        }
        Ok(())
    }

    fn upload_all_ram_blocks(
        transport: &mut dyn CanTransport,
        progress: &mut dyn FnMut(FlashProgress),
    ) -> Result<()> {
        let total = UPLOAD_BLOCKS.len();
        for (i, blk) in UPLOAD_BLOCKS.iter().enumerate() {
            let group = (blk.addr >> 8) as u8;
            Self::upload_ram_block(transport, 0x78, group, blk.data)?;
            progress(FlashProgress {
                phase: "Upload RAM Flash Driver".into(),
                current: i + 1,
                total,
                message: format!("Uploaded block {}/{}", i + 1, total),
            });
        }
        Ok(())
    }

    /// Full `CONNECT` sequence: reads ECU info, unlocks security access ("NB1"),
    /// uploads the 36 HCS12X RAM flash-driver blocks, and completes Seed 2.
    pub fn connect(
        &mut self,
        transport: &mut dyn CanTransport,
        mut progress: impl FnMut(FlashProgress),
    ) -> Result<EcuInfo> {
        self.connected = false;
        self.needs_reauth = false;

        // Never enter flash mode on a real ECU without a key to answer the seed.
        if !transport.is_simulator() && !self.has_any_key() {
            return Err(Self::no_key_error(None));
        }

        progress(FlashProgress {
            phase: "Connect".into(),
            current: 0,
            total: 5,
            message: "Reading ECU identification...".into(),
        });
        let info = Self::read_info_only(transport)?;
        self.ecu_info = info.clone();

        progress(FlashProgress {
            phase: "Connect".into(),
            current: 1,
            total: 5,
            message: "Entering flash mode (0x20) & NB1 security...".into(),
        });
        Self::send8(transport, [0x01, 0x20, 0, 0, 0, 0, 0, 0])?;
        let resp = Self::wait_response(transport, 500)?
            .ok_or_else(|| M3cError::NoResponse("Mode 0x20".into()))?;
        if resp[1] != 0x60 {
            return Err(M3cError::Protocol(format!("Bad mode 0x20 reply: {:02X?}", resp)));
        }

        // Security access ("NB1")
        Self::send8(transport, [0x04, 0x7D, 0x4E, 0x42, 0x31, 0, 0, 0])?;
        let resp = Self::wait_response(transport, 500)?
            .ok_or_else(|| M3cError::NoResponse("SecAccess NB1".into()))?;
        if resp[1] != 0xA0 {
            return Err(M3cError::Protocol(format!("NB1 key rejected: {:02X?}", resp)));
        }

        thread::sleep(Duration::from_millis(300));
        Self::send8(transport, [0x00, 0x00, 0x00, 0x02, 0, 0, 0, 0])?;
        Self::drain_rx(transport, 100)?;
        thread::sleep(Duration::from_millis(2000));
        Self::send8(transport, [0x04, 0x7D, 0x4E, 0x42, 0x31, 0, 0, 0])?;
        let _ = Self::wait_response(transport, 500)?;

        progress(FlashProgress {
            phase: "Connect".into(),
            current: 2,
            total: 5,
            message: "Authenticating Seed 1...".into(),
        });
        self.wait_seed1_and_answer(transport, 15_000)?;

        Self::upload_all_ram_blocks(transport, &mut progress)?;

        progress(FlashProgress {
            phase: "Connect".into(),
            current: 4,
            total: 5,
            message: "Authenticating Seed 2...".into(),
        });
        self.wait_seed2_and_answer(transport, 10_000)?;

        for delay_ms in [78u64, 77, 77] {
            thread::sleep(Duration::from_millis(delay_ms));
            Self::send8(transport, [0x00, 0x00, 0x00, 0x02, 0, 0, 0, 0])?;
            Self::drain_rx(transport, 50)?;
        }

        self.connected = true;
        self.needs_reauth = false;
        progress(FlashProgress {
            phase: "Connect".into(),
            current: 5,
            total: 5,
            message: format!("Connected to {} ({})", info.cal_id, info.vin),
        });
        Ok(info)
    }

    /// Re-unlock the ECU for reading after a write.
    ///
    /// After the end-of-write command the ECU restarts into normal running
    /// mode and does not answer for a moment (seen on hardware: an immediate
    /// `NB1` request got no reply). So the short re-unlock is retried while
    /// the ECU restarts; if it never answers, a full CONNECT is tried once,
    /// which is how a normally running ECU is unlocked in the first place.
    fn reauth_for_read(
        &mut self,
        transport: &mut dyn CanTransport,
        progress: &mut dyn FnMut(FlashProgress),
    ) -> Result<()> {
        let mut answered = false;
        for attempt in 0..REAUTH_ATTEMPTS {
            progress(FlashProgress {
                phase: "Reconnecting".into(),
                current: attempt,
                total: REAUTH_ATTEMPTS,
                message: format!(
                    "Waiting for the ECU to restart ({}/{})...",
                    attempt + 1,
                    REAUTH_ATTEMPTS
                ),
            });
            if attempt > 0 {
                thread::sleep(Duration::from_millis(REAUTH_RETRY_DELAY_MS));
            }
            let _ = transport.clear_rx();
            Self::send8(transport, [0x00, 0x00, 0x00, 0x02, 0, 0, 0, 0])?;
            let _ = Self::wait_response(transport, 500)?;

            Self::send8(transport, [0x04, 0x7D, 0x4E, 0x42, 0x31, 0, 0, 0])?;
            if Self::wait_response(transport, 500)?.is_some() {
                answered = true;
                break;
            }
        }
        if !answered {
            // Fall back to the cold-start sequence (TesterPresent, flash mode,
            // NB1, seeds, RAM driver). On success the session is fully unlocked.
            self.connect(transport, &mut *progress).map_err(|e| {
                M3cError::NoResponse(format!(
                    "the ECU did not accept a re-unlock after {} tries, and a full reconnect failed ({})",
                    REAUTH_ATTEMPTS, e
                ))
            })?;
            return Ok(());
        }

        self.wait_seed1_and_answer(transport, 20_000)?;
        Self::upload_all_ram_blocks(transport, progress)?;
        self.wait_seed2_and_answer(transport, 10_000)?;

        for delay_ms in [78u64, 77, 77] {
            thread::sleep(Duration::from_millis(delay_ms));
            Self::send8(transport, [0x00, 0x00, 0x00, 0x02, 0, 0, 0, 0])?;
            Self::drain_rx(transport, 50)?;
        }
        self.needs_reauth = false;
        Ok(())
    }

    /// Read the full 256 KB P-Flash image from the connected ECU.
    pub fn read_full_flash(
        &mut self,
        transport: &mut dyn CanTransport,
        progress: impl FnMut(FlashProgress),
    ) -> Result<ReadFlashResult> {
        let mut res = self.read_regions(
            transport,
            &[SECTION1_BLOCKS, SECTION2_BLOCKS],
            "Reading Flash",
            progress,
        )?;
        res.checksum = crate::checksum::verify_checksums(&res.data).ok();
        Ok(res)
    }

    /// Read the given inclusive block-address ranges into a 256 KB buffer
    /// (blocks not read stay `0xFF`). `checksum` is left `None`.
    fn read_regions(
        &mut self,
        transport: &mut dyn CanTransport,
        regions: &[(u16, u16)],
        phase: &str,
        mut progress: impl FnMut(FlashProgress),
    ) -> Result<ReadFlashResult> {
        if !self.connected {
            return Err(M3cError::Protocol("Not connected to ECU in flash mode".into()));
        }

        if self.needs_reauth {
            self.reauth_for_read(transport, &mut progress)?;
        } else {
            Self::send8(transport, [0x00, 0x00, 0x00, 0x02, 0, 0, 0, 0])?;
            let _ = Self::wait_response(transport, 1000)?;
        }

        let mut bin = vec![0xFFu8; M3C_FLASH_SIZE];
        let total_blocks: usize = regions
            .iter()
            .map(|&(s, e)| (e - s) as usize + 1)
            .sum();
        let mut done = 0usize;
        let mut blocks_ok = 0usize;
        let mut failed = Vec::new();

        for &(start_addr, end_addr) in regions {
            for addr in start_addr..=end_addr {
                let mut block_buf = [0xFFu8; 256];
                let mut received = 0usize;

                for retry in 0..3 {
                    if retry > 0 {
                        // Let any late frames from the timed-out attempt arrive,
                        // then drop them, so they cannot shift this block's data.
                        thread::sleep(Duration::from_millis(100));
                    }
                    let _ = transport.clear_rx();
                    let hi = (addr >> 8) as u8;
                    let lo = (addr & 0xFF) as u8;
                    Self::send8(transport, [0x52, 0x00, hi, lo, 0x00, 0x01, 0x00, 0x00])?;

                    received = 0;
                    let deadline = Instant::now() + Duration::from_millis(1200);
                    while received < 32 && Instant::now() < deadline {
                        if let Some(frame) = transport.recv_frame(Duration::from_millis(15))? {
                            if frame.id == CAN_ID_ECU_RESP {
                                block_buf[received * 8..received * 8 + 8]
                                    .copy_from_slice(&frame.data);
                                received += 1;
                            }
                        }
                    }
                    if received == 32 {
                        break;
                    }
                }

                if received == 32 {
                    if let Some(off) = addr_to_bin_offset(addr) {
                        bin[off..off + 256].copy_from_slice(&block_buf);
                    }
                    blocks_ok += 1;
                } else {
                    failed.push(addr);
                }

                done += 1;
                if done.is_multiple_of(16) || done == total_blocks {
                    progress(FlashProgress {
                        phase: phase.into(),
                        current: done,
                        total: total_blocks,
                        message: format!("Read {}/{} blocks (0x{:04X})", done, total_blocks, addr),
                    });
                }
            }
        }

        Ok(ReadFlashResult {
            data: bin,
            blocks_ok,
            blocks_failed: failed,
            checksum: None,
        })
    }

    /// Read the ECU's flash back and compare it with `expected` block by block.
    /// Call after [`Self::write_full_flash`]; re-authenticates as a read would.
    pub fn verify_flash(
        &mut self,
        transport: &mut dyn CanTransport,
        expected: &[u8],
        progress: impl FnMut(FlashProgress),
    ) -> Result<VerifyReport> {
        if expected.len() != M3C_FLASH_SIZE {
            return Err(M3cError::BadFileSize {
                got: expected.len(),
                expected: M3C_FLASH_SIZE,
            });
        }
        let regions = [SECTION1_BLOCKS, SECTION2_BLOCKS];
        let res = self.read_regions(transport, &regions, "Verifying", progress)?;
        Ok(Self::compare_blocks(&res, expected, &regions))
    }

    fn compare_blocks(res: &ReadFlashResult, expected: &[u8], regions: &[(u16, u16)]) -> VerifyReport {
        let mut mismatched_blocks = Vec::new();
        for &(s, e) in regions {
            for addr in s..=e {
                if res.blocks_failed.contains(&addr) {
                    continue;
                }
                if let Some(off) = addr_to_bin_offset(addr) {
                    if res.data[off..off + 256] != expected[off..off + 256] {
                        mismatched_blocks.push(addr);
                    }
                }
            }
        }
        VerifyReport {
            mismatched_blocks,
            unreadable_blocks: res.blocks_failed.clone(),
        }
    }

    fn erase_sector(transport: &mut dyn CanTransport, page: u8, counter: u8) -> Result<()> {
        Self::send8(transport, [0x45, 0x00, page, counter, 0x00, 0x00, 0x00, 0x00])?;
        let resp = Self::wait_response(transport, 1500)?.ok_or_else(|| {
            M3cError::NoResponse(format!("Erase sector 0x{:02X}:{:02X}", page, counter))
        })?;
        if resp[0] != 0x45 {
            return Err(M3cError::Protocol(format!(
                "Bad erase response for 0x{:02X}:{:02X}: {:02X?}",
                page, counter, resp
            )));
        }
        Ok(())
    }

    fn load_buffer_256(transport: &mut dyn CanTransport, buf256: &[u8]) -> Result<()> {
        Self::send8(transport, [0x02, 0x01, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00])?;
        for chunk in buf256.as_chunks::<8>().0 {
            let mut d = [0u8; 8];
            d.copy_from_slice(chunk);
            Self::send8(transport, d)?;
        }
        let resp = Self::wait_response(transport, 1500)?
            .ok_or_else(|| M3cError::NoResponse("LoadBuffer256 ACK".into()))?;
        if resp[0] != 0x02 {
            return Err(M3cError::Protocol(format!(
                "Bad LoadBuffer256 ACK: {:02X?}",
                resp
            )));
        }
        Ok(())
    }

    fn confirm_block(transport: &mut dyn CanTransport, page: u8, counter: u8) -> Result<()> {
        Self::send8(transport, [0x57, 0x00, page, counter, 0x00, 0x01, 0x00, 0x00])?;
        let resp = Self::wait_response(transport, 1500)?.ok_or_else(|| {
            M3cError::NoResponse(format!("Confirm block 0x{:02X}:{:02X}", page, counter))
        })?;
        if resp[0] != 0x57 {
            return Err(M3cError::Protocol(format!(
                "Bad confirm response for 0x{:02X}:{:02X}: {:02X?}",
                page, counter, resp
            )));
        }
        Ok(())
    }

    /// Write a full 256 KB image to the connected ECU with full safety checks:
    /// 1. Exact size check (262,144 bytes)
    /// 2. VIN check against connected ECU VIN
    /// 3. CRC-16/MODBUS verification and repair on an internal working copy
    ///    (the UI asks the user to confirm any repair before calling this)
    /// 4. Supply voltage check (`opts.min_vbatt_mv`)
    /// 5. Section 2 (boot) guard: skipped when unchanged, refused when changed
    ///    unless `opts.include_boot_section` is set
    /// 6. Erase/write matching `M3C-Flasher-2.3`
    ///
    /// This does not read the result back: call [`Self::verify_flash`] next.
    pub fn write_full_flash(
        &mut self,
        transport: &mut dyn CanTransport,
        raw_image: &[u8],
        opts: &WriteOptions,
        mut progress: impl FnMut(FlashProgress),
    ) -> Result<WriteFlashResult> {
        if !self.connected {
            return Err(M3cError::Protocol("Not connected to ECU in flash mode".into()));
        }
        if raw_image.len() != M3C_FLASH_SIZE {
            return Err(M3cError::BadFileSize {
                got: raw_image.len(),
                expected: M3C_FLASH_SIZE,
            });
        }

        // 1. Strict VIN check before touching the ECU
        let vin = verify_bin_vin(raw_image, &self.ecu_info.vin)?;

        // 2. Verify & automatically fix CRC-16/MODBUS on a working copy
        let mut image = raw_image.to_vec();
        let checksum_report = fix_checksums(&mut image)?;
        let checksum_fixed = checksum_report.fixed_count > 0;

        // 3. Supply voltage
        if let Some(min_mv) = opts.min_vbatt_mv {
            if let Some(mv) = transport.read_vbatt_mv() {
                if mv < min_mv {
                    return Err(M3cError::Protocol(format!(
                        "Supply voltage {:.2} V is below {:.2} V. Connect a charger or bench supply (nothing was changed on ECU).",
                        mv as f32 / 1000.0,
                        min_mv as f32 / 1000.0
                    )));
                }
            }
        }

        // 4. Section 2 (boot) guard, before anything is erased
        let write_boot = opts.include_boot_section;
        if !write_boot {
            // read_regions re-authenticates first if an earlier write left
            // the session needing it.
            let current = self.read_regions(
                transport,
                &[SECTION2_BLOCKS],
                "Checking boot section",
                &mut progress,
            )?;
            let cmp = Self::compare_blocks(&current, &image, &[SECTION2_BLOCKS]);
            if !cmp.unreadable_blocks.is_empty() {
                return Err(M3cError::Protocol(format!(
                    "Could not read {} block(s) of the boot section to compare (nothing was changed on ECU).",
                    cmp.unreadable_blocks.len()
                )));
            }
            if !cmp.mismatched_blocks.is_empty() {
                return Err(M3cError::Protocol(format!(
                    "The image changes {} block(s) of Section 2 (system/boot, first at 0x{:04X}). Writing it is only recoverable with a BDM programmer if interrupted. Tick 'Rewrite boot code' to write it anyway (nothing was changed on ECU).",
                    cmp.mismatched_blocks.len(),
                    cmp.mismatched_blocks[0]
                )));
            }
        }

        let section_count = if write_boot { 2 } else { 1 };
        let total_steps = 1 + section_count * (128 + 1024) + 1;
        let mut step = 0usize;

        // Phase 0: Preamble
        progress(FlashProgress {
            phase: "Starting Write".into(),
            current: step,
            total: total_steps,
            message: "Sending write session preamble...".into(),
        });
        Self::send8(transport, [0x00, 0x00, 0x00, 0x02, 0, 0, 0, 0])?;
        if Self::wait_response(transport, 1000)?.is_none() {
            return Err(M3cError::NoResponse(
                "Write preamble (nothing was changed on ECU)".into(),
            ));
        }
        step += 1;
        self.needs_reauth = true;

        let sections: [(&str, [u8; 2], [usize; 2]); 2] = [
            ("Section 1/2 (App & Cal)", [0x78, 0x79], [0x00000, 0x10000]),
            ("Section 2/2 (Sys & Boot)", [0x7E, 0x7F], [0x20000, 0x30000]),
        ];

        let mut blocks_written = 0usize;
        for (label, pages, bases) in sections.into_iter().take(section_count) {
            // Erase 128 sectors (step by 4 blocks = 1 KB)
            for &page in &pages {
                for c in (0u16..256).step_by(4) {
                    Self::erase_sector(transport, page, c as u8)?;
                    step += 1;
                    if step.is_multiple_of(16) {
                        progress(FlashProgress {
                            phase: format!("Erasing {}", label),
                            current: step,
                            total: total_steps,
                            message: format!("Erasing page 0x{:02X} block 0x{:02X}", page, c),
                        });
                    }
                }
            }

            // Write 512 blocks of 256 bytes
            for (p_idx, &page) in pages.iter().enumerate() {
                for c in 0u16..256 {
                    let off = bases[p_idx] + (c as usize) * 256;
                    Self::load_buffer_256(transport, &image[off..off + 256])?;
                    Self::confirm_block(transport, page, c as u8)?;
                    blocks_written += 1;
                    step += 2;
                    if blocks_written.is_multiple_of(16) {
                        progress(FlashProgress {
                            phase: format!("Writing {}", label),
                            current: step,
                            total: total_steps,
                            message: format!("Writing page 0x{:02X} block 0x{:02X}", page, c),
                        });
                    }
                }
            }
        }

        // Phase 5: End session
        Self::send8(transport, [0x01, 0x00, 0x00, 0x02, 0x01, 0x00, 0x00, 0x00])?;
        let _ = Self::wait_response(transport, 1500)?;
        step = total_steps;

        progress(FlashProgress {
            phase: "Write Complete".into(),
            current: step,
            total: total_steps,
            message: "Flash write complete — cycle ignition OFF for 5s then ON.".into(),
        });

        Ok(WriteFlashResult {
            vin,
            checksum_fixed,
            checksum_report,
            blocks_written,
            boot_section_written: write_boot,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seed_key_simulator_fallback() {
        let k = compute_key_from_seed([0x11, 0x22, 0x33, 0x44]);
        assert_ne!(k, [0x00, 0x00, 0x00, 0x00]);
    }

    #[test]
    fn addr_offset_mapping() {
        assert_eq!(addr_to_bin_offset(0x7800), Some(0x00000));
        assert_eq!(addr_to_bin_offset(0x79FF), Some(0x1FF00));
        assert_eq!(addr_to_bin_offset(0x7E00), Some(0x20000));
        assert_eq!(addr_to_bin_offset(0x7FFF), Some(0x3FF00));
        assert_eq!(addr_to_bin_offset(0x7A00), None);
    }

    #[test]
    fn parse_and_format_4byte_keys() {
        assert_eq!(parse_bytes4("12 34 56 78"), Some([0x12, 0x34, 0x56, 0x78]));
        assert_eq!(parse_bytes4("12345678"), Some([0x12, 0x34, 0x56, 0x78]));
        assert_eq!(
            parse_bytes4("0x12, 0x34, 0x56, 0x78"),
            Some([0x12, 0x34, 0x56, 0x78])
        );
        assert_eq!(parse_bytes4("12-34-56-78"), Some([0x12, 0x34, 0x56, 0x78]));
        assert_eq!(parse_bytes4("12 34 56"), None);
        assert_eq!(parse_bytes4("ZZZZZZZZ"), None);
        assert_eq!(format_bytes4([0x12, 0x34, 0x56, 0x78]), "12 34 56 78");
    }

    #[test]
    fn extract_and_resolve_keys() {
        let mut img = vec![0xFFu8; M3C_FLASH_SIZE];
        assert_eq!(extract_bin_seed_key(&img), None);
        img[M3C_SEED_OFFSET..M3C_SEED_OFFSET + 4].copy_from_slice(&[0x01, 0x02, 0x03, 0x04]);
        img[M3C_KEY_OFFSET..M3C_KEY_OFFSET + 4].copy_from_slice(&[0xAA, 0xBB, 0xCC, 0xDD]);
        assert_eq!(
            extract_bin_seed_key(&img),
            Some(([0x01, 0x02, 0x03, 0x04], [0xAA, 0xBB, 0xCC, 0xDD]))
        );

        let mut fl = M3cFlasher::new();
        // Real ECU with no key: nothing to send
        assert_eq!(fl.resolve_key_for_seed([0x01, 0x02, 0x03, 0x04], false), None);
        // Only the simulator gets the formula
        let (_, src0) = fl
            .resolve_key_for_seed([0x01, 0x02, 0x03, 0x04], true)
            .unwrap();
        assert_eq!(src0, "simulator formula");

        // Manual override for an unknown seed
        fl.manual_key = Some([0x12, 0x34, 0x56, 0x78]);
        let (k2, src2) = fl
            .resolve_key_for_seed([0x01, 0x02, 0x03, 0x04], false)
            .unwrap();
        assert_eq!(k2, [0x12, 0x34, 0x56, 0x78]);
        assert_eq!(src2, "manual 4-byte key");

        // User-saved pair takes top priority
        fl.known_keys
            .insert([0x01, 0x02, 0x03, 0x04], [0xAA, 0xBB, 0xCC, 0xDD]);
        let (k3, src3) = fl
            .resolve_key_for_seed([0x01, 0x02, 0x03, 0x04], false)
            .unwrap();
        assert_eq!(k3, [0xAA, 0xBB, 0xCC, 0xDD]);
        assert_eq!(src3, "saved key store");
    }
}
