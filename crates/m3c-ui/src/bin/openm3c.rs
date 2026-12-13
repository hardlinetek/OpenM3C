//! `OpenM3C` — Continental M3C CAN Flasher for Tactrix OpenPort 2.0
//! (Windows 32-bit J2534).

// A release build is a windowed program: without this Windows opens an empty
// console window behind OpenM3C every time it starts. Nothing is printed to a
// console (the log is shown in the window and saved to the logs folder). Debug
// builds keep the console, so a panic message can still be read.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;

use eframe::egui::{
    self, Align, Color32, ColorImage, Layout, Margin, RichText, Rounding, Stroke, TextureHandle,
    TextureOptions, Vec2,
};
use m3c_core::checksum::{fix_checksums, verify_checksums, FixedHeader, EXPECTED_CRC_HEADERS};
use m3c_core::extract_bin_vin;
use m3c_core::flasher::{
    extract_bin_seed_key, format_bytes4, parse_bytes4, FlashProgress, M3cFlasher, WriteOptions,
    DEFAULT_MIN_VBATT_MV,
};
use m3c_core::editor::{open_for_editing, record_path, EditSession, OpenOutcome};
use m3c_core::share::{
    SharedAdjustment, MAX_LABEL_CHARS, MAX_NOTES_CHARS, MAX_SHARED_BYTES, SHARED_EXTENSION,
};
use m3c_core::maps::{
    advance_table, apply_cells_in, cell_load_values, factory_file_info, file_info, FileInfo, cell_map_values, cell_max_in,
    cell_rpm_values, cells_from_overlay_in, channel_info, edit_cells_in, load_row_values,
    max_adjustment_in, min_adjustment_in, rpm_col_values, snap_adjustment, snap_cell_in, spike_cells,
    spike_threshold, verified_software_list, AdjustMode, ApplyStats, CellGrid, CellOp, CellRect,
    widest_adjustment, Channel, LimitRange, GRID_COUNT, GRID_SLOTS, LOAD_LABELS,
};
use m3c_core::{CanTransport, M3cError, M3C_FLASH_SIZE};
use m3c_transport::{open_transport, BackendKind};
use serde::{Deserialize, Serialize};

const ICON_PNG: &[u8] = include_bytes!("../../assets/openm3c_icon.png");
const WORDMARK_PNG: &[u8] = include_bytes!("../../assets/openm3c_wordmark.png");
const APP_VERSION: &str = env!("CARGO_PKG_VERSION");

fn app_base_dir() -> PathBuf {
    std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(|d| d.to_path_buf()))
        .unwrap_or_else(|| PathBuf::from("."))
}

/// Per-user data folder (`%APPDATA%\OpenM3C`). Falls back to the exe folder
/// if it is not available. Keeping data out of the exe folder means saves
/// work under Program Files.
fn app_data_dir() -> PathBuf {
    let base = std::env::var_os("APPDATA").map(|d| PathBuf::from(d).join("OpenM3C"));
    match base {
        Some(d) if std::fs::create_dir_all(&d).is_ok() => d,
        _ => app_base_dir(),
    }
}

fn settings_path() -> PathBuf {
    app_data_dir().join("openm3c_settings.json")
}

fn keys_path() -> PathBuf {
    app_data_dir().join("openm3c_keys.json")
}

fn logs_dir() -> PathBuf {
    app_data_dir().join("logs")
}

/// Copy settings/keys from the 0.1 location (next to the exe) on first run of
/// 0.2. The old files are left in place. Returns log messages.
fn migrate_legacy_files() -> Vec<String> {
    let mut notes = Vec::new();
    let old_dir = app_base_dir();
    if old_dir == app_data_dir() {
        return notes;
    }
    for name in ["openm3c_settings.json", "openm3c_keys.json"] {
        let old = old_dir.join(name);
        let new = app_data_dir().join(name);
        if old.exists() && !new.exists() {
            match std::fs::copy(&old, &new) {
                Ok(_) => notes.push(format!("Copied {} to {}", old.display(), new.display())),
                Err(e) => notes.push(format!("Could not copy {}: {}", old.display(), e)),
            }
        }
    }
    notes
}

/// Write via a temporary file and rename, so a crash never leaves a half-written file.
fn write_atomic(path: &std::path::Path, bytes: &[u8]) -> std::io::Result<()> {
    let tmp = path.with_extension("json.tmp");
    {
        let mut f = File::create(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
    }
    std::fs::rename(&tmp, path)
}

/// Text for a 4-byte key in logs: hidden unless the user turned key display on.
fn key_for_log(k: [u8; 4], show: bool) -> String {
    if show {
        format_bytes4(k)
    } else {
        "** ** ** ** (hidden)".into()
    }
}

fn open_folder_in_os(dir: &PathBuf) {
    let _ = std::fs::create_dir_all(dir);
    #[cfg(target_os = "windows")]
    {
        let _ = Command::new("explorer").arg(dir).spawn();
    }
}

#[cfg(target_os = "windows")]
fn total_ram_mb() -> Option<u64> {
    #[repr(C)]
    struct MemoryStatusEx {
        dw_length: u32,
        dw_memory_load: u32,
        ull_total_phys: u64,
        ull_avail_phys: u64,
        ull_total_page_file: u64,
        ull_avail_page_file: u64,
        ull_total_virtual: u64,
        ull_avail_virtual: u64,
        ull_avail_extended_virtual: u64,
    }
    extern "system" {
        fn GlobalMemoryStatusEx(lp_buffer: *mut MemoryStatusEx) -> i32;
    }
    let mut st = MemoryStatusEx {
        dw_length: std::mem::size_of::<MemoryStatusEx>() as u32,
        dw_memory_load: 0,
        ull_total_phys: 0,
        ull_avail_phys: 0,
        ull_total_page_file: 0,
        ull_avail_page_file: 0,
        ull_total_virtual: 0,
        ull_avail_virtual: 0,
        ull_avail_extended_virtual: 0,
    };
    let ok = unsafe { GlobalMemoryStatusEx(&mut st) };
    if ok != 0 {
        Some(st.ull_total_phys / (1024 * 1024))
    } else {
        None
    }
}

#[cfg(not(target_os = "windows"))]
fn total_ram_mb() -> Option<u64> {
    None
}

/// Read a string value from HKEY_LOCAL_MACHINE (64-bit view).
#[cfg(target_os = "windows")]
fn reg_read_hklm(subkey: &str, value: &str) -> Option<String> {
    #[link(name = "advapi32")]
    extern "system" {
        fn RegGetValueW(
            hkey: isize,
            sub_key: *const u16,
            value: *const u16,
            flags: u32,
            kind: *mut u32,
            data: *mut core::ffi::c_void,
            len: *mut u32,
        ) -> i32;
    }
    const HKEY_LOCAL_MACHINE: isize = 0x8000_0002u32 as i32 as isize;
    const RRF_RT_REG_SZ: u32 = 0x2;
    const RRF_SUBKEY_WOW6464KEY: u32 = 0x0001_0000;
    let wide = |t: &str| -> Vec<u16> { t.encode_utf16().chain(std::iter::once(0)).collect() };
    let (k, v) = (wide(subkey), wide(value));
    let mut buf = [0u16; 256];
    let mut len = (buf.len() * 2) as u32;
    let rc = unsafe {
        RegGetValueW(
            HKEY_LOCAL_MACHINE,
            k.as_ptr(),
            v.as_ptr(),
            RRF_RT_REG_SZ | RRF_SUBKEY_WOW6464KEY,
            std::ptr::null_mut(),
            buf.as_mut_ptr().cast(),
            &mut len,
        )
    };
    if rc != 0 {
        return None;
    }
    let chars = (len as usize / 2).min(buf.len());
    let text = String::from_utf16_lossy(&buf[..chars]);
    let text = text.trim_end_matches('\0').trim();
    (!text.is_empty()).then(|| text.to_string())
}

#[cfg(not(target_os = "windows"))]
fn reg_read_hklm(_subkey: &str, _value: &str) -> Option<String> {
    None
}

/// CPU model name, e.g. `Intel(R) Core(TM) i5 CPU 750 @ 2.67GHz`.
fn host_cpu_label() -> String {
    if let Some(name) = reg_read_hklm(
        r"HARDWARE\DESCRIPTION\System\CentralProcessor\0",
        "ProcessorNameString",
    ) {
        return name.split_whitespace().collect::<Vec<_>>().join(" ");
    }
    std::env::var("PROCESSOR_IDENTIFIER").unwrap_or_else(|_| std::env::consts::ARCH.to_string())
}

/// Windows 11 still reports "Windows 10" as its product name; builds from
/// 22000 on are Windows 11.
fn fix_windows_product_name(product: &str, build: Option<u32>) -> String {
    if build.is_some_and(|b| b >= 22000) && product.starts_with("Windows 10") {
        product.replacen("Windows 10", "Windows 11", 1)
    } else {
        product.to_string()
    }
}

/// OS name, e.g. `Microsoft Windows 10 Pro (64bit)`.
fn host_os_label() -> String {
    const KEY: &str = r"SOFTWARE\Microsoft\Windows NT\CurrentVersion";
    let bits = if cfg!(target_pointer_width = "64") || std::env::var_os("PROCESSOR_ARCHITEW6432").is_some() {
        "64bit"
    } else {
        "32bit"
    };
    match reg_read_hklm(KEY, "ProductName") {
        Some(product) => {
            let build = reg_read_hklm(KEY, "CurrentBuildNumber").and_then(|b| b.parse().ok());
            format!("Microsoft {} ({})", fix_windows_product_name(&product, build), bits)
        }
        None => format!("{} ({})", std::env::consts::OS, bits),
    }
}

/// The ECU identification block shown by Identify, one line per field.
fn ecu_info_lines(info: &m3c_core::flasher::EcuInfo) -> Vec<String> {
    let row = |label: &str, value: &str| {
        let value = if value.is_empty() { "n/a" } else { value };
        format!("  {:<18}{}", label, value)
    };
    vec![
        row("Software number:", &info.cal_id),
        row("Hardware number:", &info.hardware),
        row("Supplier number:", &info.supplier),
        row("Part number:", &info.version),
        row("VIN:", &info.vin),
        row("Serial number:", &info.serial),
        row("Flash date:", &info.date),
    ]
}

/// Adapter version lines from a `FW: a | DLL: b | API: c` string.
fn adapter_version_lines(version: &str) -> Vec<String> {
    let mut parts: Vec<String> = version
        .split(" | ")
        .map(|p| p.trim().replacen("FW:", "Firmware:", 1))
        .collect();
    // Same order as other tools print them: API, DLL, Firmware
    parts.reverse();
    parts
}

fn load_png_rgba(bytes: &[u8]) -> Option<(Vec<u8>, u32, u32)> {
    let img = image::load_from_memory(bytes).ok()?.to_rgba8();
    let (w, h) = img.dimensions();
    Some((img.into_raw(), w, h))
}

fn load_window_icon() -> Option<egui::IconData> {
    let (rgba, width, height) = load_png_rgba(ICON_PNG)?;
    let side = width.max(height);
    let mut square = vec![255u8; (side * side * 4) as usize];
    let ox = (side - width) / 2;
    let oy = (side - height) / 2;
    for y in 0..height {
        for x in 0..width {
            let src = ((y * width + x) * 4) as usize;
            let dst = (((y + oy) * side + (x + ox)) * 4) as usize;
            let a = rgba[src + 3] as u16;
            square[dst] = ((rgba[src] as u16 * a + 255 * (255 - a)) / 255) as u8;
            square[dst + 1] = ((rgba[src + 1] as u16 * a + 255 * (255 - a)) / 255) as u8;
            square[dst + 2] = ((rgba[src + 2] as u16 * a + 255 * (255 - a)) / 255) as u8;
            square[dst + 3] = 255;
        }
    }
    Some(egui::IconData {
        rgba: square,
        width: side,
        height: side,
    })
}

fn main() -> eframe::Result<()> {
    let mut viewport = egui::ViewportBuilder::default()
        .with_title(format!("OpenM3C {} — Continental M3C CAN Flasher", APP_VERSION))
        .with_inner_size([800.0, 610.0])
        .with_min_inner_size([740.0, 520.0]);
    if let Some(icon) = load_window_icon() {
        viewport = viewport.with_icon(std::sync::Arc::new(icon));
    }
    let options = eframe::NativeOptions {
        viewport,
        ..Default::default()
    };
    eframe::run_native(
        "OpenM3C",
        options,
        Box::new(|cc| Ok(Box::new(OpenM3cApp::new(cc)))),
    )
}

/// Settings format version. 2 = 0.2.0 (device list is J2534, Simulator).
const SETTINGS_VERSION: u32 = 2;

#[derive(Debug, Clone, Serialize, Deserialize)]
struct AppSettings {
    /// Missing in 0.1 files (read as 0).
    #[serde(default)]
    settings_version: u32,
    device_configured: bool,
    backend_idx: usize,
    add_vin_to_filename: bool,
    add_datetime_to_filename: bool,
    selected_ecu_idx: usize,
    /// Show 4-byte security keys in logs and CAN traces (off by default).
    #[serde(default)]
    show_keys_in_log: bool,
}

impl AppSettings {
    fn new_default() -> Self {
        Self {
            settings_version: SETTINGS_VERSION,
            device_configured: false,
            backend_idx: 0,
            add_vin_to_filename: true,
            add_datetime_to_filename: true,
            selected_ecu_idx: 0,
            show_keys_in_log: false,
        }
    }

    fn load_or_default() -> (Self, bool) {
        let p = settings_path();
        if let Ok(text) = std::fs::read_to_string(&p) {
            if let Ok(mut cfg) = serde_json::from_str::<Self>(&text) {
                cfg.migrate();
                return (cfg, true);
            }
        }
        (Self::new_default(), false)
    }

    /// 0.1 device list was [J2534, OpenPort Serial, Simulator]; 0.2 is
    /// [J2534, Simulator]. The removed serial choice maps to J2534.
    fn migrate(&mut self) {
        if self.settings_version < 2 {
            self.backend_idx = match self.backend_idx {
                2 => 1,
                _ => 0,
            };
            self.settings_version = SETTINGS_VERSION;
        }
    }

    fn save(&self) -> std::io::Result<()> {
        let json = serde_json::to_string_pretty(self).map_err(std::io::Error::other)?;
        write_atomic(&settings_path(), json.as_bytes())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct StoredKeyEntry {
    seed: String,
    key: String,
    vin: String,
    source: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct KeyStore {
    active_key: String,
    entries: Vec<StoredKeyEntry>,
}

impl KeyStore {
    /// Load the key store. A file that cannot be parsed is renamed to
    /// `openm3c_keys.json.corrupt-<time>` (never overwritten) and a warning returned.
    fn load_or_default() -> (Self, Option<String>) {
        let p = keys_path();
        match std::fs::read_to_string(&p) {
            Ok(text) => match serde_json::from_str::<Self>(&text) {
                Ok(ks) => (ks, None),
                Err(e) => {
                    let backup = p.with_extension(format!(
                        "json.corrupt-{}",
                        chrono::Local::now().format("%Y%m%d_%H%M%S")
                    ));
                    let moved = std::fs::rename(&p, &backup);
                    let msg = match moved {
                        Ok(()) => format!(
                            "Key store could not be read ({}). It was moved to {} and an empty store was started. Your old keys are still in that file.",
                            e,
                            backup.display()
                        ),
                        Err(re) => format!(
                            "Key store could not be read ({}) or backed up ({}). Fix or move {} before saving keys.",
                            e,
                            re,
                            p.display()
                        ),
                    };
                    (Self::default(), Some(msg))
                }
            },
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => (Self::default(), None),
            Err(e) => (
                Self::default(),
                Some(format!("Key store {} could not be opened: {}", p.display(), e)),
            ),
        }
    }

    fn save(&self) -> std::io::Result<()> {
        let json = serde_json::to_string_pretty(self).map_err(std::io::Error::other)?;
        write_atomic(&keys_path(), json.as_bytes())
    }

    fn to_seed_map(&self) -> HashMap<[u8; 4], [u8; 4]> {
        let mut map = HashMap::new();
        for e in &self.entries {
            if let (Some(s), Some(k)) = (parse_bytes4(&e.seed), parse_bytes4(&e.key)) {
                map.insert(s, k);
            }
        }
        map
    }

    fn upsert(&mut self, seed: Option<[u8; 4]>, key: [u8; 4], vin: &str, source: &str) {
        let key_str = format_bytes4(key);
        self.active_key = key_str.clone();
        if let Some(s) = seed {
            let seed_str = format_bytes4(s);
            if let Some(existing) = self
                .entries
                .iter_mut()
                .find(|e| parse_bytes4(&e.seed) == Some(s))
            {
                existing.key = key_str;
                if !vin.is_empty() && vin != "NOT FOUND" {
                    existing.vin = vin.to_string();
                }
                existing.source = source.to_string();
            } else {
                self.entries.push(StoredKeyEntry {
                    seed: seed_str,
                    key: key_str,
                    vin: vin.to_string(),
                    source: source.to_string(),
                });
            }
        }
    }

    fn has_saved_pair(&self, seed: Option<[u8; 4]>, key: [u8; 4]) -> bool {
        if let Some(s) = seed {
            self.entries
                .iter()
                .any(|e| parse_bytes4(&e.seed) == Some(s) && parse_bytes4(&e.key) == Some(key))
        } else {
            parse_bytes4(&self.active_key) == Some(key)
        }
    }
}

/// Result of Check / Fix CRC on one file's bytes.
#[derive(Debug)]
enum CrcCheck {
    /// All stored CRCs already match.
    Valid { headers: usize },
    /// Some CRCs were rewritten in the buffer.
    Fixed { headers: usize, fixes: Vec<FixedHeader> },
}

impl CrcCheck {
    fn headers(&self) -> usize {
        match self {
            CrcCheck::Valid { headers } | CrcCheck::Fixed { headers, .. } => *headers,
        }
    }
}

/// Verify `bytes`, repairing them in place if needed. `Err` carries the message.
fn crc_check(bytes: &mut [u8]) -> Result<CrcCheck, String> {
    let rep = verify_checksums(bytes).map_err(|e| e.to_string())?;
    let headers = rep.blocks.len();
    if rep.all_valid {
        return Ok(CrcCheck::Valid { headers });
    }
    let fixed = fix_checksums(bytes).map_err(|e| format!("CRC repair failed: {}", e))?;
    Ok(CrcCheck::Fixed {
        headers,
        fixes: fixed.fixed,
    })
}

struct OpenedBin {
    filename: String,
    data: Vec<u8>,
    vin: String,
    cal_id: String,
    seed: Option<[u8; 4]>,
    key: Option<[u8; 4]>,
    bin_unsaved: bool,
}

fn extract_bin_cal_id(bytes: &[u8]) -> String {
    if bytes.len() >= 0x68FE && bytes[0x68F0..0x68FE].iter().all(|&b| b.is_ascii_graphic()) {
        String::from_utf8_lossy(&bytes[0x68F0..0x68FE]).into_owned()
    } else {
        String::new()
    }
}

#[derive(Debug, Clone, Copy)]
struct EcuFamily {
    fid: u16,
    module_group: &'static str,
    name: &'static str,
    can_read: bool,
    can_vr: bool,
    can_write: bool,
    can_cs: bool,
    enabled: bool,
}

const ECU_FAMILIES: &[EcuFamily] = &[
    EcuFamily {
        fid: 101,
        module_group: "Continental M3C CAN (KTM Group TPI)",
        name: "KTM / Husqvarna / GasGas 250/300 TPI — Continental M3C (256 KB) CAN",
        can_read: true,
        can_vr: false,
        can_write: true,
        can_cs: true,
        enabled: true,
    },
    EcuFamily {
        fid: 102,
        module_group: "Continental M3C CAN (KTM Group TPI)",
        name: "KTM / Husqvarna 150 TPI — Continental M3C (256 KB) CAN",
        can_read: true,
        can_vr: false,
        can_write: true,
        can_cs: true,
        enabled: true,
    },
    EcuFamily {
        fid: 201,
        module_group: "Continental M4C CAN (KTM Group 2024+ TBI — Coming Soon)",
        name: "KTM / Husqvarna / GasGas 125/250/300 TBI — Continental M4C (MPC + EEPROM)",
        can_read: true,
        can_vr: false,
        can_write: true,
        can_cs: true,
        enabled: false,
    },
];

#[derive(Debug, Clone, Copy)]
struct MotoVehicle {
    brand: &'static str,
    model: &'static str,
    engine: &'static str,
    years: &'static str,
    ecu_idx: usize,
}

const MOTO_VEHICLES: &[MotoVehicle] = &[
    MotoVehicle { brand: "KTM", model: "300 XC-W / EXC TPI", engine: "293cc 2T TPI", years: "2018–2023", ecu_idx: 0 },
    MotoVehicle { brand: "KTM", model: "250 XC-W / EXC TPI", engine: "249cc 2T TPI", years: "2018–2023", ecu_idx: 0 },
    MotoVehicle { brand: "KTM", model: "300 XC / 250 XC TPI", engine: "249/293cc 2T TPI", years: "2020–2022", ecu_idx: 0 },
    MotoVehicle { brand: "KTM", model: "150 XC-W / EXC TPI", engine: "144cc 2T TPI", years: "2020–2023", ecu_idx: 1 },
    MotoVehicle { brand: "KTM", model: "250/300 XC / XC-W TBI", engine: "249/293cc 2T TBI", years: "2023–2025", ecu_idx: 2 },
    MotoVehicle { brand: "Husqvarna", model: "TE 300i / TE 250i", engine: "249/293cc 2T TPI", years: "2018–2023", ecu_idx: 0 },
    MotoVehicle { brand: "Husqvarna", model: "TX 300i", engine: "293cc 2T TPI", years: "2020–2022", ecu_idx: 0 },
    MotoVehicle { brand: "Husqvarna", model: "TE 150i", engine: "144cc 2T TPI", years: "2020–2023", ecu_idx: 1 },
    MotoVehicle { brand: "Husqvarna", model: "TE / TX 250/300 TBI", engine: "249/293cc 2T TBI", years: "2023–2025", ecu_idx: 2 },
    MotoVehicle { brand: "GasGas", model: "EC 300 / EC 250 TPI", engine: "249/293cc 2T TPI", years: "2021–2023", ecu_idx: 0 },
    MotoVehicle { brand: "GasGas", model: "EX 300 TPI", engine: "293cc 2T TPI", years: "2021–2023", ecu_idx: 0 },
    MotoVehicle { brand: "GasGas", model: "EC / EX 250/300 TBI", engine: "249/293cc 2T TBI", years: "2024–2025", ecu_idx: 2 },
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LogLevel {
    Info,
    Highlight,
    Success,
    Error,
    /// Aligned data rows (ECU identification): monospace, highlight colour.
    Data,
}

#[derive(Debug, Clone)]
struct LogLine {
    text: String,
    level: LogLevel,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PickerTab {
    EcuFid,
    MotoExtreme,
}

enum Cmd {
    SyncKeys {
        known_keys: HashMap<[u8; 4], [u8; 4]>,
        manual_key: Option<[u8; 4]>,
        show_keys: bool,
    },
    Identify(BackendKind),
    ReadFlash(BackendKind),
    WriteFlash {
        backend: BackendKind,
        image: Vec<u8>,
        opts: WriteOptions,
        /// Seed/key stored in the file being written (used to unlock if needed).
        file_key: Option<SeedKey>,
    },
    ReleaseSession,
    Shutdown,
}

enum Evt {
    Log(LogLevel, String),
    ErrorPopup {
        title: String,
        message: String,
    },
    Progress(f32),
    Vbatt(Option<f32>),
    FlashActive(bool),
    Busy(bool),
    UnlockedKey {
        seed: [u8; 4],
        key: [u8; 4],
        vin: String,
    },
    ReadFinished {
        data: Vec<u8>,
        cal_id: String,
        vin: String,
    },
}

/// A (seed, key) pair as stored at 0x3FE58 / 0x3FE5C.
type SeedKey = ([u8; 4], [u8; 4]);

struct PendingWrite {
    path_label: String,
    image: Vec<u8>,
    file_vin: String,
    crc_status: String,
    /// CRC headers that will be rewritten before flashing (user must confirm).
    crc_fixes: Vec<FixedHeader>,
    crc_header_count: usize,
    crc_ack: bool,
    include_boot: bool,
    file_key: Option<SeedKey>,
    confirmed: bool,
}

/// Wraps a transport and writes every 0x7E0/0x7E8 frame to the session log.
/// Used only for CONNECT (a few hundred frames), not for the 1024-block
/// read/write, so the seed/key and RAM-driver handshake can be diagnosed.
struct TraceTransport<'a> {
    inner: &'a mut dyn CanTransport,
    etx: Sender<Evt>,
    ctx: egui::Context,
    show_keys: bool,
}

impl TraceTransport<'_> {
    fn trace(&self, dir: &str, f: &m3c_core::CanFrame) {
        // Key frames sent to the ECU: `05 65 k0..k3` (Seed 1), `01 FF k0..k3` (Seed 2)
        let is_key_frame = dir.starts_with("TX")
            && ((f.data[0] == 0x05 && f.data[1] == 0x65) || (f.data[0] == 0x01 && f.data[1] == 0xFF));
        let bytes: Vec<String> = f.data[..(f.dlc as usize).min(8)]
            .iter()
            .enumerate()
            .map(|(i, b)| {
                if is_key_frame && !self.show_keys && (2..6).contains(&i) {
                    "**".to_string()
                } else {
                    format!("{:02X}", b)
                }
            })
            .collect();
        let ts = chrono::Local::now().format("%H:%M:%S%.3f");
        let _ = self.etx.send(Evt::Log(
            LogLevel::Info,
            format!("[{}]:   {} {:03X}: {}", ts, dir, f.id, bytes.join(" ")),
        ));
        self.ctx.request_repaint();
    }
}

impl CanTransport for TraceTransport<'_> {
    fn name(&self) -> String {
        self.inner.name()
    }
    fn send_frame(&mut self, frame: &m3c_core::CanFrame) -> m3c_core::Result<()> {
        let r = self.inner.send_frame(frame);
        self.trace(if r.is_ok() { "TX" } else { "TX-FAIL" }, frame);
        r
    }
    fn recv_frame(
        &mut self,
        timeout: std::time::Duration,
    ) -> m3c_core::Result<Option<m3c_core::CanFrame>> {
        let r = self.inner.recv_frame(timeout)?;
        if let Some(ref f) = r {
            if f.id == m3c_core::CAN_ID_ECU_RESP {
                self.trace("RX", f);
            }
        }
        Ok(r)
    }
    fn clear_rx(&mut self) -> m3c_core::Result<()> {
        self.inner.clear_rx()
    }
    fn read_vbatt_mv(&mut self) -> Option<u32> {
        self.inner.read_vbatt_mv()
    }
    fn device_version(&mut self) -> Option<String> {
        self.inner.device_version()
    }
    fn is_simulator(&self) -> bool {
        self.inner.is_simulator()
    }
}

/// CONNECT with raw CAN tracing; progress is scaled into `0..progress_span`.
fn connect_traced(
    flasher: &mut M3cFlasher,
    t: &mut dyn CanTransport,
    etx: &Sender<Evt>,
    ctx: &egui::Context,
    progress_span: f32,
    show_keys: bool,
) -> m3c_core::Result<m3c_core::flasher::EcuInfo> {
    let mut traced = TraceTransport {
        inner: t,
        etx: etx.clone(),
        ctx: ctx.clone(),
        show_keys,
    };
    let etx_p = etx.clone();
    let ctx_p = ctx.clone();
    flasher.connect(&mut traced, move |p: FlashProgress| {
        let _ = etx_p.send(Evt::Progress(p.fraction() * progress_span));
        ctx_p.request_repaint();
    })
}

fn spawn_flash_worker(ctx: egui::Context) -> (Sender<Cmd>, Receiver<Evt>) {
    let (tx, rx) = mpsc::channel::<Cmd>();
    let (etx, erx) = mpsc::channel::<Evt>();

    thread::spawn(move || {
        let mut transport: Option<Box<dyn CanTransport>> = None;
        let mut active_backend: Option<BackendKind> = None;
        let mut flasher = M3cFlasher::new();
        let mut show_keys = false;

        let send_evt = |etx: &Sender<Evt>, ctx: &egui::Context, ev: Evt| {
            let _ = etx.send(ev);
            ctx.request_repaint();
        };

        let log = |etx: &Sender<Evt>, ctx: &egui::Context, level: LogLevel, msg: &str| {
            let ts = chrono::Local::now().format("%H:%M:%S");
            send_evt(etx, ctx, Evt::Log(level, format!("[{}]: {}", ts, msg)));
        };

        // Battery voltage, device and adapter versions, as shown before Identify.
        let log_adapter = |t: &mut dyn CanTransport,
                           device: &str,
                           etx: &Sender<Evt>,
                           ctx: &egui::Context| {
            let vb = t.read_vbatt_mv().map(|m| m as f32 / 1000.0);
            send_evt(etx, ctx, Evt::Vbatt(vb));
            match vb {
                Some(v) => log(etx, ctx, LogLevel::Highlight, &format!("Battery voltage: {:.2}V", v)),
                None => log(etx, ctx, LogLevel::Highlight, "Battery voltage: not reported by this adapter"),
            }
            log(etx, ctx, LogLevel::Highlight, &format!("Current device: {}", device));
            if let Some(ver) = t.device_version() {
                for line in adapter_version_lines(&ver) {
                    log(etx, ctx, LogLevel::Highlight, &line);
                }
            }
        };

        let ensure_open = |transport: &mut Option<Box<dyn CanTransport>>,
                           active_backend: &mut Option<BackendKind>,
                           flasher: &mut M3cFlasher,
                           want: &BackendKind,
                           etx: &Sender<Evt>,
                           ctx: &egui::Context|
         -> bool {
            if transport.is_some() && active_backend.as_ref() == Some(want) {
                if let Some(ref mut t) = transport {
                    send_evt(etx, ctx, Evt::Vbatt(t.read_vbatt_mv().map(|m| m as f32 / 1000.0)));
                }
                return true;
            }
            *transport = None;
            flasher.release();
            send_evt(etx, ctx, Evt::FlashActive(false));

            let sim_bin = if matches!(want, BackendKind::Simulator) {
                [
                    "KM557EU2125101.bin",
                    r"..\KM557EU2125101.bin",
                ]
                .iter()
                .find_map(|p| std::fs::read(p).ok().filter(|b| b.len() == M3C_FLASH_SIZE))
            } else {
                None
            };

            log(etx, ctx, LogLevel::Info, &format!("Opening {}...", want.display_name()));
            match open_transport(want, sim_bin) {
                Ok(mut t) => {
                    log_adapter(t.as_mut(), &want.display_name(), etx, ctx);
                    *transport = Some(t);
                    *active_backend = Some(want.clone());
                    true
                }
                Err(e) => {
                    let msg = e.to_string();
                    log(etx, ctx, LogLevel::Error, &format!("Device open failed: {}", msg));
                    send_evt(
                        etx,
                        ctx,
                        Evt::ErrorPopup {
                            title: "Device Not Detected".into(),
                            message: msg,
                        },
                    );
                    false
                }
            }
        };

        while let Ok(cmd) = rx.recv() {
            match cmd {
                Cmd::Shutdown => break,
                Cmd::SyncKeys {
                    known_keys,
                    manual_key,
                    show_keys: sk,
                } => {
                    flasher.known_keys = known_keys;
                    flasher.manual_key = manual_key;
                    show_keys = sk;
                }
                Cmd::ReleaseSession => {
                    flasher.release();
                    transport = None;
                    active_backend = None;
                    send_evt(&etx, &ctx, Evt::FlashActive(false));
                    send_evt(&etx, &ctx, Evt::Progress(0.0));
                    log(
                        &etx,
                        &ctx,
                        LogLevel::Highlight,
                        "ECU session released. Cycle ignition OFF for 5 seconds, then ON.",
                    );
                }
                Cmd::Identify(backend) => {
                    send_evt(&etx, &ctx, Evt::Busy(true));
                    send_evt(&etx, &ctx, Evt::Progress(0.0));
                    let print_info = |info: &m3c_core::flasher::EcuInfo| {
                        send_evt(&etx, &ctx, Evt::Log(LogLevel::Info, String::new()));
                        for line in ecu_info_lines(info) {
                            send_evt(&etx, &ctx, Evt::Log(LogLevel::Data, line));
                        }
                        send_evt(&etx, &ctx, Evt::Log(LogLevel::Info, String::new()));
                    };
                    if flasher.connected {
                        log(&etx, &ctx, LogLevel::Highlight, "ECU identification (read when this flash session started):");
                        print_info(&flasher.ecu_info);
                    } else {
                        let was_open = transport.is_some() && active_backend.as_ref() == Some(&backend);
                        if ensure_open(&mut transport, &mut active_backend, &mut flasher, &backend, &etx, &ctx) {
                            if let Some(ref mut t) = transport {
                                if was_open {
                                    // ensure_open only prints this when it opens the adapter
                                    log_adapter(t.as_mut(), &backend.display_name(), &etx, &ctx);
                                }
                                log(&etx, &ctx, LogLevel::Info, "Identifying ECU...");
                                log(&etx, &ctx, LogLevel::Info, "Starting session...");
                                log(&etx, &ctx, LogLevel::Info, "Reading id...");
                                match M3cFlasher::read_info_only(t.as_mut()) {
                                    Ok(info) => {
                                        print_info(&info);
                                        log(&etx, &ctx, LogLevel::Success, "Success!");
                                        send_evt(&etx, &ctx, Evt::Progress(1.0));
                                    }
                                    Err(e) => {
                                        let msg = format!("Identify failed: {}", e);
                                        log(&etx, &ctx, LogLevel::Error, &msg);
                                        send_evt(
                                            &etx,
                                            &ctx,
                                            Evt::ErrorPopup {
                                                title: "Identify Failed".into(),
                                                message: msg,
                                            },
                                        );
                                    }
                                }
                            }
                        }
                    }
                    send_evt(&etx, &ctx, Evt::Busy(false));
                }
                Cmd::ReadFlash(backend) => {
                    send_evt(&etx, &ctx, Evt::Busy(true));
                    send_evt(&etx, &ctx, Evt::Progress(0.0));
                    if ensure_open(&mut transport, &mut active_backend, &mut flasher, &backend, &etx, &ctx) {
                        if let Some(ref mut t) = transport {
                            let mut ok = true;
                            if !flasher.connected {
                                log(&etx, &ctx, LogLevel::Highlight, "Connecting & unlocking ECU (NB1 security + RAM driver)...");
                                match connect_traced(&mut flasher, t.as_mut(), &etx, &ctx, 0.15, show_keys) {
                                    Ok(info) => {
                                        send_evt(&etx, &ctx, Evt::FlashActive(true));
                                        if let (Some(seed), Some(key)) =
                                            (flasher.last_seed, flasher.last_key)
                                        {
                                            send_evt(
                                                &etx,
                                                &ctx,
                                                Evt::UnlockedKey {
                                                    seed,
                                                    key,
                                                    vin: info.vin.clone(),
                                                },
                                            );
                                            log(
                                                &etx,
                                                &ctx,
                                                LogLevel::Success,
                                                &format!(
                                                    "Unlocked ECU: {} (VIN: {}) | Seed: {} | Key: {}",
                                                    info.cal_id,
                                                    info.vin,
                                                    format_bytes4(seed),
                                                    key_for_log(key, show_keys)
                                                ),
                                            );
                                        } else {
                                            log(
                                                &etx,
                                                &ctx,
                                                LogLevel::Success,
                                                &format!(
                                                    "Unlocked ECU: {} (VIN: {})",
                                                    info.cal_id, info.vin
                                                ),
                                            );
                                        }
                                    }
                                    Err(e) => {
                                        let msg = format!("Connect failed: {}", e);
                                        log(&etx, &ctx, LogLevel::Error, &msg);
                                        send_evt(
                                            &etx,
                                            &ctx,
                                            Evt::ErrorPopup {
                                                title: "ECU Connect Failed".into(),
                                                message: msg,
                                            },
                                        );
                                        ok = false;
                                    }
                                }
                            }
                            if ok {
                                log(&etx, &ctx, LogLevel::Highlight, "Reading 256 KB P-Flash (1024 blocks)...");
                                let etx_p = etx.clone();
                                let ctx_p = ctx.clone();
                                match flasher.read_full_flash(t.as_mut(), move |p: FlashProgress| {
                                    let _ = etx_p.send(Evt::Progress(0.15 + p.fraction() * 0.85));
                                    ctx_p.request_repaint();
                                }) {
                                    Ok(res) => {
                                        let crc_txt = match &res.checksum {
                                            Some(r) if r.all_valid => {
                                                format!("CRC-16/MODBUS OK ({} headers)", r.blocks.len())
                                            }
                                            Some(r) => format!("CRC-16 MISMATCH ({} headers)", r.blocks.len()),
                                            None => "CRC-16 headers not detected".into(),
                                        };
                                        if res.blocks_failed.is_empty() {
                                            send_evt(&etx, &ctx, Evt::Progress(1.0));
                                            log(
                                                &etx,
                                                &ctx,
                                                LogLevel::Success,
                                                &format!("Read complete! 1024/1024 blocks OK | {}", crc_txt),
                                            );
                                            send_evt(
                                                &etx,
                                                &ctx,
                                                Evt::ReadFinished {
                                                    data: res.data,
                                                    cal_id: flasher.ecu_info.cal_id.clone(),
                                                    vin: flasher.ecu_info.vin.clone(),
                                                },
                                            );
                                        } else {
                                            let msg = format!(
                                                "Incomplete read: {} failed block(s). File NOT saved.",
                                                res.blocks_failed.len()
                                            );
                                            log(&etx, &ctx, LogLevel::Error, &msg);
                                            send_evt(
                                                &etx,
                                                &ctx,
                                                Evt::ErrorPopup {
                                                    title: "Read Incomplete".into(),
                                                    message: msg,
                                                },
                                            );
                                        }
                                    }
                                    Err(e) => {
                                        let msg = format!("Read failed: {}", e);
                                        log(&etx, &ctx, LogLevel::Error, &msg);
                                        send_evt(
                                            &etx,
                                            &ctx,
                                            Evt::ErrorPopup {
                                                title: "Read Failed".into(),
                                                message: msg,
                                            },
                                        );
                                    }
                                }
                            }
                        }
                    }
                    send_evt(&etx, &ctx, Evt::Busy(false));
                }
                Cmd::WriteFlash {
                    backend,
                    image,
                    opts,
                    file_key,
                } => {
                    send_evt(&etx, &ctx, Evt::Busy(true));
                    send_evt(&etx, &ctx, Evt::Progress(0.0));
                    if let Some((s, k)) = file_key {
                        flasher.known_keys.entry(s).or_insert(k);
                    }
                    if ensure_open(&mut transport, &mut active_backend, &mut flasher, &backend, &etx, &ctx) {
                        if let Some(ref mut t) = transport {
                            let mut ok = true;
                            if !flasher.connected {
                                log(&etx, &ctx, LogLevel::Highlight, "Connecting & unlocking ECU (NB1 security + RAM driver)...");
                                match connect_traced(&mut flasher, t.as_mut(), &etx, &ctx, 0.10, show_keys) {
                                    Ok(info) => {
                                        send_evt(&etx, &ctx, Evt::FlashActive(true));
                                        if let (Some(seed), Some(key)) =
                                            (flasher.last_seed, flasher.last_key)
                                        {
                                            send_evt(
                                                &etx,
                                                &ctx,
                                                Evt::UnlockedKey {
                                                    seed,
                                                    key,
                                                    vin: info.vin.clone(),
                                                },
                                            );
                                            log(
                                                &etx,
                                                &ctx,
                                                LogLevel::Success,
                                                &format!(
                                                    "Unlocked ECU: {} (VIN: {}) | Seed: {} | Key: {}",
                                                    info.cal_id,
                                                    info.vin,
                                                    format_bytes4(seed),
                                                    key_for_log(key, show_keys)
                                                ),
                                            );
                                        } else {
                                            log(
                                                &etx,
                                                &ctx,
                                                LogLevel::Success,
                                                &format!(
                                                    "Unlocked ECU: {} (VIN: {})",
                                                    info.cal_id, info.vin
                                                ),
                                            );
                                        }
                                    }
                                    Err(e) => {
                                        let msg = format!("Connect failed: {}", e);
                                        log(&etx, &ctx, LogLevel::Error, &msg);
                                        send_evt(
                                            &etx,
                                            &ctx,
                                            Evt::ErrorPopup {
                                                title: "ECU Connect Failed".into(),
                                                message: msg,
                                            },
                                        );
                                        ok = false;
                                    }
                                }
                            }
                            if ok {
                                log(
                                    &etx,
                                    &ctx,
                                    LogLevel::Highlight,
                                    if opts.include_boot_section {
                                        "Writing 256 KB flash (Sections 1 and 2, including the boot code) — DO NOT disconnect power!"
                                    } else {
                                        "Writing Section 1 (maps and application). The boot code is left as it is — DO NOT disconnect power!"
                                    },
                                );
                                let etx_p = etx.clone();
                                let ctx_p = ctx.clone();
                                let write_res = flasher.write_full_flash(t.as_mut(), &image, &opts, move |p: FlashProgress| {
                                    let _ = etx_p.send(Evt::Progress(0.10 + p.fraction() * 0.55));
                                    ctx_p.request_repaint();
                                });
                                match write_res {
                                    Ok(res) => {
                                        log(
                                            &etx,
                                            &ctx,
                                            LogLevel::Success,
                                            &format!(
                                                "Write finished: {} blocks written{} | VIN {} | CRC-16 {}",
                                                res.blocks_written,
                                                if res.boot_section_written { " (including the boot code)" } else { " (boot code unchanged, not rewritten)" },
                                                res.vin,
                                                if res.checksum_fixed { "repaired (confirmed by user)" } else { "OK" }
                                            ),
                                        );
                                        // The ECU flashes exactly the CRC-repaired copy; verify against that.
                                        let mut expected = image.clone();
                                        let _ = fix_checksums(&mut expected);
                                        log(&etx, &ctx, LogLevel::Highlight, "Verifying: reading the flash back and comparing...");
                                        let etx_v = etx.clone();
                                        let ctx_v = ctx.clone();
                                        match flasher.verify_flash(t.as_mut(), &expected, move |p: FlashProgress| {
                                            let _ = etx_v.send(Evt::Progress(0.65 + p.fraction() * 0.35));
                                            ctx_v.request_repaint();
                                        }) {
                                            Ok(rep) if rep.ok() => {
                                                send_evt(&etx, &ctx, Evt::Progress(1.0));
                                                log(&etx, &ctx, LogLevel::Success, "Verify OK: ECU flash matches the image byte for byte.");
                                                log(
                                                    &etx,
                                                    &ctx,
                                                    LogLevel::Highlight,
                                                    "Turn ignition OFF for 5 seconds, then back ON.",
                                                );
                                            }
                                            Ok(rep) => {
                                                let msg = format!(
                                                    "VERIFY FAILED: {} block(s) differ and {} could not be read back (first: 0x{:04X}). Do NOT turn off the ignition. Keep power connected and run Write again.",
                                                    rep.mismatched_blocks.len(),
                                                    rep.unreadable_blocks.len(),
                                                    rep.mismatched_blocks
                                                        .first()
                                                        .or(rep.unreadable_blocks.first())
                                                        .copied()
                                                        .unwrap_or(0)
                                                );
                                                log(&etx, &ctx, LogLevel::Error, &msg);
                                                send_evt(&etx, &ctx, Evt::ErrorPopup { title: "Flash Verify Failed".into(), message: msg });
                                            }
                                            Err(e) => {
                                                let msg = format!(
                                                    "The write completed (the ECU acknowledged every block), but the read-back check could not run: {}. To check the ECU: click Read and compare the file, or click Release ECU, turn the ignition off for 5 seconds and on, then click Identify.",
                                                    e
                                                );
                                                log(&etx, &ctx, LogLevel::Error, &msg);
                                                send_evt(&etx, &ctx, Evt::ErrorPopup { title: "Verify Could Not Run".into(), message: msg });
                                            }
                                        }
                                    }
                                    Err(e) => {
                                        let msg = format!("Write failed: {}", e);
                                        log(&etx, &ctx, LogLevel::Error, &msg);
                                        send_evt(
                                            &etx,
                                            &ctx,
                                            Evt::ErrorPopup {
                                                title: "Flash Write Failed".into(),
                                                message: msg,
                                            },
                                        );
                                    }
                                }
                            }
                        }
                    }
                    send_evt(&etx, &ctx, Evt::Busy(false));
                }
            }
        }
    });

    (tx, erx)
}

/// The tune editor window's state: the tune being edited and what is shown.
struct TuneEditorUi {
    session: EditSession,
    channel: Channel,
    /// Which map of the channel is shown: 0 is Map 1, 1 is Map 2.
    map: usize,
    /// The real load-axis value each grid row stands for, per channel.
    row_values: [Option<Vec<f32>>; 3],
    /// The engine speed each grid column stands for, per channel.
    col_values: [Option<Vec<f32>>; 3],
    /// The grids as they were when the tune was opened, to tell whether
    /// anything has been entered that closing would lose.
    opened_grids: [m3c_core::maps::Overlay; GRID_COUNT],
    opened_cells: [Option<CellGrid>; GRID_COUNT],
    opened_range: LimitRange,
    /// The label being typed for a shared adjustment, while that form is open.
    share_form: Option<ShareForm>,
    /// The engine speed of each column, and the load of each row, of the
    /// Detailed grid, per channel.
    cell_rpm: [Option<Vec<f32>>; 3],
    cell_load: [Option<Vec<f32>>; 3],
    /// The block of cells selected in the Detailed grid: the cell first
    /// picked and the cell at the opposite corner, each as (load, rpm), and
    /// the grid they belong to.
    selection: Option<((usize, usize), (usize, usize))>,
    selection_slot: usize,
    /// True while a block is being dragged out.
    selecting: bool,
    /// What the Detailed grid's cells show.
    cell_show: CellShow,
    /// Things about the starting tune shown for information, top right: the
    /// text of each line and whether it differs from the factory value.
    info_lines: Vec<(String, bool)>,
    /// The value in the "Set to" box.
    set_value: f32,
    /// The size of the Detailed grid the program window was last enlarged
    /// for, so that it is done once per grid and not fought over if the user
    /// then resizes the window.
    auto_sized: Option<(usize, usize)>,
}

/// What each cell of the Detailed grid shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CellShow {
    /// The adjustment entered.
    Adjustment,
    /// What the map will hold once it is applied.
    Result,
    /// What the starting tune's map holds.
    Stock,
}

/// What the user types to label a shared adjustment.
#[derive(Default)]
struct ShareForm {
    name: String,
    author: String,
    notes: String,
}

impl TuneEditorUi {
    fn new(session: EditSession) -> Self {
        let row_values =
            Channel::ALL.map(|ch| load_row_values(&session.base, session.software, ch));
        let col_values =
            Channel::ALL.map(|ch| rpm_col_values(&session.base, session.software, ch));
        let opened_grids = session.grids;
        let opened_cells = session.cells.clone();
        let opened_range = session.range;
        let info_lines = file_info_lines(&session.base);
        let cell_rpm = Channel::ALL.map(|ch| cell_rpm_values(&session.base, session.software, ch));
        let cell_load =
            Channel::ALL.map(|ch| cell_load_values(&session.base, session.software, ch));
        Self {
            session,
            channel: Channel::Fuel,
            map: 0,
            row_values,
            col_values,
            opened_grids,
            opened_cells,
            opened_range,
            share_form: None,
            cell_rpm,
            cell_load,
            selection: None,
            selection_slot: 0,
            selecting: false,
            cell_show: CellShow::Adjustment,
            info_lines,
            set_value: 0.0,
            auto_sized: None,
        }
    }

    /// The selected block of the grid in `slot`, if there is one.
    fn selected_rect(&self, slot: usize) -> Option<CellRect> {
        match self.selection {
            Some((a, b)) if self.selection_slot == slot => Some(CellRect::between(a, b)),
            _ => None,
        }
    }

    /// True if the Detailed grid of a map still holds exactly what its
    /// Simple grid gives, so going back to Simple loses nothing.
    fn cells_match_simple(&self, ch: Channel, map: usize) -> bool {
        let slot = ch.grid_index(map);
        let from_simple = cells_from_overlay_in(
            &self.session.base,
            self.session.software,
            ch,
            &self.session.grids[slot],
            self.session.range,
        );
        self.session.cells[slot] == from_simple
    }

    /// True if the grids differ from how the tune was opened, so closing now
    /// would lose what was entered. Values are compared as they would be
    /// saved (whole numbers), so a cell dragged away and back does not count.
    fn has_unsaved_changes(&self) -> bool {
        if self.session.range != self.opened_range {
            return true;
        }
        GRID_SLOTS.iter().any(|&(ch, map)| {
            let slot = ch.grid_index(map);
            // A map taken to the Detailed view and not touched is unchanged;
            // the same map with a cell edited is not.
            match (&self.session.cells[slot], &self.opened_cells[slot]) {
                (Some(now), Some(then)) => return now != then,
                (Some(_), None) => return !self.cells_match_simple(ch, map),
                (None, Some(_)) => return true,
                (None, None) => {}
            }
            let now = self.session.grids[slot].adj.iter().flatten();
            let then = self.opened_grids[slot].adj.iter().flatten();
            now.zip(then)
                .any(|(a, b)| snap_adjustment(ch, *a) != snap_adjustment(ch, *b))
        })
    }

    /// The map being shown, kept inside what the channel has (Oil has one).
    fn shown_map(&self) -> usize {
        self.map.min(self.channel.map_count() - 1)
    }
}

/// One line per map in the Detailed view that has cells standing apart from
/// the cells beside them; empty if none has.
fn detailed_spike_summary(session: &EditSession) -> String {
    let mut out = String::new();
    for (ch, map) in GRID_SLOTS {
        let Some(cells) = &session.cells[ch.grid_index(map)] else {
            continue;
        };
        let n = spike_cells(ch, cells).iter().filter(|&&s| s).count();
        if n > 0 {
            out.push_str(&format!("\n  {}: {} cell(s)", map_name(ch, map), n));
        }
    }
    out
}

/// The lines of the editor's information panel for a starting tune: engine
/// hours, rev limit, fan temperatures and cold-start oil, each with whether
/// it differs from the factory value for the file's software number. Empty
/// if the file is not verified software.
fn file_info_lines(image: &[u8]) -> Vec<(String, bool)> {
    let Some(info) = file_info(image) else {
        return Vec::new();
    };
    let factory = factory_file_info(image);
    let cold = |i: &FileInfo| match i.cold_oil_below_c {
        Some(t) => format!("{} cc/h below {t} \u{00B0}C", i.cold_oil_cc_h),
        None => "off".to_string(),
    };
    let hours = match info.engine_minutes {
        Some(m) => format!("Engine hours: {:.1}", m as f32 / 60.0),
        None => "Engine hours: not recorded in this file".to_string(),
    };
    let mut lines = vec![
        ("This file (not editable)".to_string(), false),
        (hours, false),
    ];
    let rev_changed = factory.is_some_and(|f| f.rev_limit_rpm != info.rev_limit_rpm);
    lines.push((
        match factory {
            Some(f) if rev_changed => format!(
                "Rev limit: {} RPM (factory {})",
                info.rev_limit_rpm, f.rev_limit_rpm
            ),
            _ => format!("Rev limit: {} RPM", info.rev_limit_rpm),
        },
        rev_changed,
    ));
    let fan_changed = factory
        .is_some_and(|f| (f.fan_on_c, f.fan_off_c) != (info.fan_on_c, info.fan_off_c));
    lines.push((
        match factory {
            Some(f) if fan_changed => format!(
                "Fan: on {} \u{00B0}C, off {} \u{00B0}C (factory {} / {})",
                info.fan_on_c, info.fan_off_c, f.fan_on_c, f.fan_off_c
            ),
            _ => format!(
                "Fan: on {} \u{00B0}C, off {} \u{00B0}C",
                info.fan_on_c, info.fan_off_c
            ),
        },
        fan_changed,
    ));
    let cold_changed = factory.is_some_and(|f| {
        (f.cold_oil_below_c, f.cold_oil_cc_h) != (info.cold_oil_below_c, info.cold_oil_cc_h)
    });
    lines.push((
        match factory {
            Some(f) if cold_changed => format!(
                "Cold-start oil: {} (factory {})",
                cold(&info),
                cold(&f)
            ),
            _ => format!("Cold-start oil: {}", cold(&info)),
        },
        cold_changed,
    ));
    lines
}

/// "Fuel Map 1", "Oil": a map as the editor names it.
fn map_name(ch: Channel, map: usize) -> String {
    if ch.map_count() > 1 {
        format!("{} Map {}", channel_info(ch).name, map + 1)
    } else {
        channel_info(ch).name.to_string()
    }
}

/// What a save did to each map, one line per map, and a notice if any cell
/// could not take its full adjustment because it reached the smallest or
/// largest value the map can store.
fn applied_summary(stats: &[Option<ApplyStats>; GRID_COUNT]) -> (String, Option<String>) {
    let mut applied = String::new();
    let mut limited: Vec<String> = Vec::new();
    for (ch, map) in GRID_SLOTS {
        let Some(st) = stats[ch.grid_index(map)] else {
            continue;
        };
        applied.push_str(&format!(
            "\n  {}: {}{unit} to {}{unit} ({} cells)",
            map_name(ch, map),
            format_applied(ch, st.min_applied),
            format_applied(ch, st.max_applied),
            st.changed,
            unit = unit_suffix(ch)
        ));
        if st.limited > 0 {
            applied.push_str(&format!(", {} at the storage limit", st.limited));
            limited.push(format!(
                "{} {} in {}",
                st.limited,
                if st.limited == 1 { "cell" } else { "cells" },
                map_name(ch, map)
            ));
        }
    }
    let notice = (!limited.is_empty()).then(|| {
        format!(
            "Storage limit reached: {} could not take the full adjustment, because the map \
             cannot hold a larger (or smaller) number. Those cells were set to the limit, so \
             they changed by less than was entered.",
            limited.join(", ")
        )
    });
    (applied, notice)
}

/// Shown before a file whose fuel, ignition or oil maps are not the factory
/// ones is opened in the editor.
const NOT_STOCK_WARNING: &str = "This file's fuel, ignition or oil maps are not the factory ones \
for its software number, so it has been tuned before.\n\n\
The Tune Editor adds your values to what is already in the file, and its limits are measured \
from the file. On a tuned file they stack on that tune: +8 degrees on top of 8 already added \
is 16. Engine damage can result.\n\n\
Start from a stock calibration instead.\n\n\
Open this file anyway?";

/// What to tell the user when the editor will not open a tune.
fn editor_refusal_text(e: &M3cError) -> String {
    match e {
        M3cError::NotEditable(why) => format!(
            "{}.\n\nThe editor only changes software that has been verified against a map \
             definition and a real dump:\n{}.\n\nThis tune can still be written to an ECU and \
             checked as usual.",
            why,
            verified_software_list()
        ),
        other => other.to_string(),
    }
}

/// "+5", "-9": a value as it is entered in the grid. Every channel is entered
/// in whole numbers (percent, or degrees).
fn format_adjustment(_ch: Channel, v: f32) -> String {
    format!("{:+.0}", v)
}

/// The unit as it is written straight after a number: "°" for ignition, so
/// it cannot be mistaken for a percentage, and " %" for fuel and oil.
fn unit_suffix(ch: Channel) -> &'static str {
    match channel_info(ch).mode {
        AdjustMode::Degrees => "\u{00B0}",
        _ => " %",
    }
}

/// The software number to put in a read's file name: the one stored in the
/// image itself, which is what says which map definition file fits it. The
/// ECU's own reply is used only if the image has none (it can be empty, and
/// the hardware number then stands in for it).
fn read_name_id(image: &[u8], ecu_reported: &str) -> String {
    let from_image = extract_bin_cal_id(image);
    if from_image.is_empty() {
        ecu_reported.to_string()
    } else {
        from_image
    }
}

/// "+5", "-0.94": what was actually applied to a map. Ignition is stored in
/// steps of 0.47 degrees, so the whole degrees entered land a little off.
fn format_applied(ch: Channel, v: f32) -> String {
    match channel_info(ch).mode {
        AdjustMode::Degrees => format!("{:+.2}", v),
        _ => format!("{:+.0}", v),
    }
}

/// What the user asked for in the tune editor window this frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EditorAction {
    None,
    Save,
    Close,
    /// Load a shared adjustment file into the grids.
    LoadShared,
    /// Open the form to share the values in the grids.
    Share,
}

/// What the user asked for in the "Share adjustments" form this frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ShareFormAction {
    None,
    Save,
    Cancel,
}

/// Draw the form that labels a shared adjustment.
fn draw_share_form(ctx: &egui::Context, form: &mut ShareForm) -> ShareFormAction {
    let mut open = true;
    let mut action = ShareFormAction::None;
    egui::Window::new("Share adjustments")
        .collapsible(false)
        .resizable(false)
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.set_min_width(460.0);
            let dim = Color32::from_rgb(90, 90, 90);
            ui.label(
                RichText::new(
                    "Saves the values in the editor as a file someone else can load onto their \
                     own stock read of the same software. Nothing about your bike is in it: no \
                     VIN, no key, no file names.",
                )
                .color(dim),
            );
            ui.add_space(8.0);
            egui::Grid::new("share_form_grid")
                .num_columns(2)
                .spacing([8.0, 6.0])
                .show(ui, |ui| {
                    ui.label("Name");
                    ui.add(
                        egui::TextEdit::singleline(&mut form.name)
                            .char_limit(MAX_LABEL_CHARS)
                            .desired_width(340.0),
                    );
                    ui.end_row();
                    ui.label("From");
                    ui.add(
                        egui::TextEdit::singleline(&mut form.author)
                            .char_limit(MAX_LABEL_CHARS)
                            .desired_width(340.0),
                    );
                    ui.end_row();
                    ui.label("Notes");
                    ui.add(
                        egui::TextEdit::multiline(&mut form.notes)
                            .char_limit(MAX_NOTES_CHARS)
                            .desired_rows(4)
                            .desired_width(340.0),
                    );
                    ui.end_row();
                });
            ui.add_space(6.0);
            ui.label(
                RichText::new(
                    "Whoever loads it sees these as written. Say what bike, fuel and exhaust it \
                     was made for.",
                )
                .color(dim)
                .small(),
            );
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.button("  Cancel  ").clicked() {
                        action = ShareFormAction::Cancel;
                    }
                    if ui.button("  Save shared file...  ").clicked() {
                        action = ShareFormAction::Save;
                    }
                });
            });
        });
    if !open {
        action = ShareFormAction::Cancel;
    }
    action
}

/// What is shown before a shared adjustment is loaded: what the file says
/// about itself, what it is for and how big its changes are. The labels are a
/// stranger's text and are shown as that.
fn shared_preview_text(adj: &SharedAdjustment, target_software: &str, replaces_values: bool) -> String {
    let or_blank = |s: &str| if s.is_empty() { "(not given)".to_string() } else { s.to_string() };
    let mut text = format!(
        "Name: {}\nFrom: {}\nNotes: {}\n\nThese labels are as written in the file. They do not \
         prove who made it.\n\nMade for: {}",
        or_blank(&adj.name),
        or_blank(&adj.author),
        or_blank(&adj.notes),
        adj.software
    );
    if adj.software != target_software {
        text.push_str(&format!(
            "\nYour tune is {target_software}, which has the same factory fuel, ignition and \
             oil maps, so the result is the same."
        ));
    }
    text.push_str("\n\nValues in the file:");
    for (ch, map, lo, hi) in adj.ranges() {
        text.push_str(&format!(
            "\n  {}: {}{unit} to {}{unit}",
            map_name(ch, map),
            format_adjustment(ch, lo),
            format_adjustment(ch, hi),
            unit = unit_suffix(ch)
        ));
    }
    if adj.expert {
        text.push_str(
            "\n\nVALUES PAST THE STANDARD LIMITS: this file needs the expert range. \
             You will be asked about it next.",
        );
    }
    if adj.has_cells() {
        text.push_str(
            "\n\nSome maps in this file were edited cell by cell. They open in the Detailed view.",
        );
    }
    text.push_str(
        "\n\nLoading puts these values in the editor for you to look over. Nothing is saved \
         until you save a tune.",
    );
    if replaces_values {
        text.push_str("\n\nThe values now in the editor will be replaced.");
    }
    text.push_str(
        "\n\nYou are trusting someone else's tune on your engine. Less fuel, less oil or more \
         ignition advance can damage it.\n\nLoad these values?",
    );
    text
}

/// Shown before the expert range is put in force.
const EXPERT_RANGE_WARNING: &str = "The expert range widens the limits in the directions that \
damage a two-stroke:\n\n\
  Fuel: down to -14 % (standard -10 %)\n\
  Oil: down to -28 % (standard -10 %), and up to +200 % (standard +140 %)\n\
  Ignition: up to 15 degrees of advance at low engine speed and 21 degrees between 6000 and \
7000 RPM (standard 10 and 14)\n\n\
Nothing here says these values are safe on your engine. Too little fuel or oil seizes it; too \
much advance causes detonation, which destroys pistons.\n\n\
Use the expert range?";

/// The ignition limits of a range, in one line, from its table.
fn ignition_limits_text(range: LimitRange) -> String {
    let def = channel_info(Channel::Ignition);
    let points: Vec<String> = advance_table(range)
        .iter()
        .map(|&(rpm, deg)| format!("{:.0}: +{:.0}\u{00B0}", rpm, deg))
        .collect();
    format!(
        "Limits: {}\u{00B0} retard at any speed. Advance by RPM, in straight lines between: up to {}, and above.",
        format_adjustment(Channel::Ignition, def.min_adj),
        points.join(", ")
    )
}

/// "+3", "+2.4", "0": an adjustment in a cell of the Detailed grid. Cells
/// brought over from the Simple view can hold in-between values.
fn format_cell_adjustment(v: f32) -> String {
    if v == 0.0 {
        "0".into()
    } else if (v - v.round()).abs() < 0.05 {
        format!("{:+.0}", v)
    } else {
        format!("{:+.1}", v)
    }
}

/// What a map holds in a cell: lambda to two places, ignition to one.
fn format_map_value(ch: Channel, v: f32) -> String {
    match ch {
        Channel::Fuel => format!("{:.2}", v),
        _ => format!("{:.1}", v),
    }
}

/// The height of everything in the editor window other than the Detailed
/// grid, with a little to spare: what the program window needs on top of the
/// grid for it to be shown without scrolling.
const DETAILED_VIEW_CHROME: f32 = 470.0;

/// Ask for the program window to be made at least `want` in size (in points),
/// never smaller than it is, and no larger than the monitor allows. Does
/// nothing if the window is maximized or full screen, or already big enough.
/// If the larger window would hang off the monitor it is moved back onto it.
fn grow_window_to(ctx: &egui::Context, want: Vec2) {
    let (inner, monitor, outer, fixed) = ctx.input(|i| {
        let v = i.viewport();
        (
            v.inner_rect.map_or(i.screen_rect().size(), |r| r.size()),
            v.monitor_size,
            v.outer_rect,
            v.maximized.unwrap_or(false) || v.fullscreen.unwrap_or(false),
        )
    });
    if fixed {
        return;
    }
    // Room is left for the title bar and the taskbar.
    let limit = monitor.map_or(want, |m| Vec2::new(m.x - 20.0, m.y - 80.0));
    let target = Vec2::new(
        inner.x.max(want.x.min(limit.x)),
        inner.y.max(want.y.min(limit.y)),
    );
    if target.x <= inner.x && target.y <= inner.y {
        return;
    }
    ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(target));
    // Keep it on the monitor it is on, when that is the one at the origin
    // (the size of any other is not known here).
    if let (Some(outer), Some(m)) = (outer, monitor) {
        let on_first = (0.0..m.x).contains(&outer.min.x) && (0.0..m.y).contains(&outer.min.y);
        let pos = egui::pos2(
            outer.min.x.min(m.x - target.x - 10.0).max(0.0),
            outer.min.y.min(m.y - target.y - 70.0).max(0.0),
        );
        if on_first && pos != outer.min {
            ctx.send_viewport_cmd(egui::ViewportCommand::OuterPosition(pos));
        }
    }
}

/// Draw the Detailed grid of map `map` of `ch`: one cell per cell of the
/// map, a block selection, and the buttons that act on it.
fn draw_detailed_grid(ui: &mut egui::Ui, ed: &mut TuneEditorUi, ch: Channel, map: usize) {
    let slot = ch.grid_index(map);
    let def = channel_info(ch);
    let dark = Color32::from_rgb(20, 20, 20);
    let dim = Color32::from_rgb(90, 90, 90);
    let orange = Color32::from_rgb(225, 120, 0);
    let (Some(rpm), Some(load)) = (
        ed.cell_rpm[ch.index()].clone(),
        ed.cell_load[ch.index()].clone(),
    ) else {
        ui.label(RichText::new("This map's axes cannot be read.").color(dark));
        return;
    };
    if ed.selection_slot != slot {
        ed.selection = None;
        ed.selection_slot = slot;
    }
    let Some(cells) = ed.session.cells[slot].clone() else {
        return;
    };
    let (loads, rpms) = (cells.loads, cells.rpms);
    if rpm.len() != rpms || load.len() != loads {
        return;
    }

    ui.horizontal(|ui| {
        ui.label(RichText::new("Show:").color(dim).small());
        ui.selectable_value(&mut ed.cell_show, CellShow::Adjustment, "Adjustment");
        let unit = if ch == Channel::Fuel { "lambda" } else { "degrees" };
        ui.selectable_value(&mut ed.cell_show, CellShow::Result, format!("Result ({unit})"))
            .on_hover_text("What the map will hold once the adjustments are applied.");
        ui.selectable_value(&mut ed.cell_show, CellShow::Stock, format!("Starting tune ({unit})"))
            .on_hover_text("What the map holds in the starting tune.");
    });

    // What the cells show. The colour always follows the adjustment.
    let shown: Option<CellGrid> = match ed.cell_show {
        CellShow::Adjustment => None,
        CellShow::Stock => cell_map_values(&ed.session.base, ed.session.software, ch, map),
        CellShow::Result => {
            let mut image = ed.session.base.clone();
            let _ = apply_cells_in(&mut image, ch, map, &cells, ed.session.range);
            cell_map_values(&image, ed.session.software, ch, map)
        }
    };
    let spikes = spike_cells(ch, &cells);
    let rect_sel = ed.selected_rect(slot);

    let (cw, chh, label_w) = (40.0_f32, 18.0_f32, 58.0_f32);
    let font = egui::FontId::proportional(11.0);
    let small = egui::FontId::proportional(10.0);
    let total = Vec2::new(label_w + cw * rpms as f32, chh * (loads + 1) as f32);
    let screen = ui.ctx().screen_rect();
    let shift = ui.input(|i| i.modifiers.shift);
    let pointer = ui.ctx().pointer_latest_pos();
    let primary_down = ui.input(|i| i.pointer.primary_down());
    // The first time a grid of this size is shown, the program window is
    // made large enough to show all of it, if the monitor has the room.
    if ed.auto_sized != Some((loads, rpms)) {
        ed.auto_sized = Some((loads, rpms));
        grow_window_to(
            ui.ctx(),
            Vec2::new(total.x + 16.0 + 70.0, total.y + DETAILED_VIEW_CHROME + 6.0),
        );
    }
    // The window widens to show as much of the grid as the screen allows;
    // what does not fit scrolls.
    ui.set_min_width((total.x + 16.0).min(screen.width() - 70.0).max(300.0));
    egui::ScrollArea::both()
        .id_salt("tune_editor_cells")
        .drag_to_scroll(false)
        .max_width((screen.width() - 70.0).max(300.0))
        .max_height((screen.height() - DETAILED_VIEW_CHROME).max(55.0))
        .show(ui, |ui| {
            let (area, _) = ui.allocate_exact_size(total, egui::Sense::hover());
            let painter = ui.painter_at(area);
            painter.text(
                area.min + Vec2::new(4.0, chh / 2.0),
                egui::Align2::LEFT_CENTER,
                format!("{} \\ RPM", def.load_unit),
                small.clone(),
                dim,
            );
            for (c, v) in rpm.iter().enumerate() {
                painter.text(
                    area.min + Vec2::new(label_w + cw * (c as f32 + 0.5), chh / 2.0),
                    egui::Align2::CENTER_CENTER,
                    format!("{:.0}", v),
                    small.clone(),
                    dim,
                );
            }
            for (l, lv) in load.iter().enumerate() {
                let y = area.min.y + chh * (l + 1) as f32;
                // Throttle angles below 10 degrees have halves in them.
                let text = if *lv < 10.0 && lv.fract() != 0.0 {
                    format!("{:.1}", lv)
                } else {
                    format!("{:.0}", lv)
                };
                painter.text(
                    egui::pos2(area.min.x + label_w - 6.0, y + chh / 2.0),
                    egui::Align2::RIGHT_CENTER,
                    text,
                    small.clone(),
                    dim,
                );
                for c in 0..rpms {
                    let cell = egui::Rect::from_min_size(
                        egui::pos2(area.min.x + label_w + cw * c as f32, y),
                        Vec2::new(cw, chh),
                    );
                    let resp = ui.interact(
                        cell,
                        ui.id().with(("cell", slot, l, c)),
                        egui::Sense::click_and_drag(),
                    );
                    if resp.clicked() || resp.drag_started() {
                        ed.selection = match ed.selection {
                            Some((a, _)) if shift => Some((a, (l, c))),
                            _ => Some(((l, c), (l, c))),
                        };
                        ed.selecting = resp.drag_started();
                    } else if ed.selecting && primary_down && pointer.is_some_and(|p| cell.contains(p)) {
                        if let Some((a, _)) = ed.selection {
                            ed.selection = Some((a, (l, c)));
                        }
                    }
                    let v = cells.get(l, c);
                    // Blue adds (fuel, advance), red takes away; stronger the
                    // further from zero.
                    let fill = if v > 0.0 {
                        let k = (v / def.max_adj).clamp(0.0, 1.0);
                        Color32::from_rgb(
                            (235.0 - 110.0 * k) as u8,
                            (240.0 - 70.0 * k) as u8,
                            255,
                        )
                    } else if v < 0.0 {
                        let k = (v / def.min_adj).clamp(0.0, 1.0);
                        Color32::from_rgb(
                            255,
                            (236.0 - 100.0 * k) as u8,
                            (232.0 - 100.0 * k) as u8,
                        )
                    } else {
                        Color32::from_rgb(246, 246, 246)
                    };
                    let inner = cell.shrink(0.5);
                    painter.rect_filled(inner, Rounding::same(2.0), fill);
                    if spikes[l * rpms + c] {
                        painter.rect_stroke(inner, Rounding::same(2.0), Stroke::new(1.5_f32, orange));
                    }
                    if rect_sel.is_some_and(|r| r.contains(l, c)) {
                        painter.rect_stroke(inner, Rounding::same(2.0), Stroke::new(2.0_f32, dark));
                    }
                    let text = match &shown {
                        Some(g) => format_map_value(ch, g.get(l, c)),
                        None => format_cell_adjustment(v),
                    };
                    let colour = if v == 0.0 && shown.is_none() { dim } else { dark };
                    painter.text(cell.center(), egui::Align2::CENTER_CENTER, text, font.clone(), colour);
                }
            }
        });
    if !primary_down {
        ed.selecting = false;
    }

    // What is selected, and what can be done to it.
    let rect_sel = ed.selected_rect(slot);
    let mut op: Option<(CellRect, CellOp)> = None;
    ui.add_space(4.0);
    let sel_text = match rect_sel {
        Some(r) => {
            let n = (r.load1 - r.load0 + 1) * (r.rpm1 - r.rpm0 + 1);
            if n == 1 {
                format!(
                    "Selected: {:.0} RPM at {:.0} {}: {}{}.",
                    rpm[r.rpm0],
                    load[r.load0],
                    def.load_unit,
                    format_cell_adjustment(cells.get(r.load0, r.rpm0)),
                    unit_suffix(ch)
                )
            } else {
                format!(
                    "Selected: {} cells, {:.0} to {:.0} RPM, {:.0} to {:.0} {}.",
                    n, rpm[r.rpm0], rpm[r.rpm1], load[r.load0], load[r.load1], def.load_unit
                )
            }
        }
        None => "Click a cell, or drag across a block of cells, to select it.".to_string(),
    };
    ui.label(RichText::new(sel_text).color(dark).small());
    ui.horizontal(|ui| {
        ui.add_enabled_ui(rect_sel.is_some(), |ui| {
            let Some(r) = rect_sel.or(Some(CellRect::between((0, 0), (0, 0)))) else {
                return;
            };
            for d in [-def.step_large, -def.step_small, def.step_small, def.step_large] {
                if ui.button(format!("{:+.0}", d)).clicked() {
                    op = Some((r, CellOp::Add(d)));
                }
            }
            ui.add_space(8.0);
            ui.label(RichText::new("Set to").color(dim).small());
            ui.add(
                egui::DragValue::new(&mut ed.set_value)
                    .speed(0.2)
                    .range(min_adjustment_in(ch, ed.session.range)..=widest_adjustment(ch, ed.session.range))
                    .fixed_decimals(0)
                    .suffix(unit_suffix(ch)),
            );
            if ui.button("Set").clicked() {
                op = Some((r, CellOp::Set(ed.set_value)));
            }
            ui.add_space(8.0);
            if ui
                .button("Smooth")
                .on_hover_text("Move each selected cell halfway towards the cells beside it.")
                .clicked()
            {
                op = Some((r, CellOp::Smooth));
            }
            if ui
                .button("Blend")
                .on_hover_text("Fill the block evenly between the values in its four corners.")
                .clicked()
            {
                op = Some((r, CellOp::Blend));
            }
        });
        if ui.button("Select all").clicked() {
            ed.selection = Some(((0, 0), (loads - 1, rpms - 1)));
        }
    });

    // The + and - keys change the selection by one step; the arrow keys move
    // it (with Shift, stretch it). Not while a number is being typed.
    if let Some(r) = rect_sel {
        if ui.ctx().memory(|m| m.focused().is_none()) {
            let (plus, minus, up, down, left, right) = ui.input(|i| {
                (
                    i.key_pressed(egui::Key::Plus) || i.key_pressed(egui::Key::Equals),
                    i.key_pressed(egui::Key::Minus),
                    i.key_pressed(egui::Key::ArrowUp),
                    i.key_pressed(egui::Key::ArrowDown),
                    i.key_pressed(egui::Key::ArrowLeft),
                    i.key_pressed(egui::Key::ArrowRight),
                )
            });
            if plus {
                op = Some((r, CellOp::Add(def.step_small)));
            } else if minus {
                op = Some((r, CellOp::Add(-def.step_small)));
            }
            if let Some((a, b)) = ed.selection {
                let mut to = b;
                if up && to.0 > 0 {
                    to.0 -= 1;
                }
                if down && to.0 + 1 < loads {
                    to.0 += 1;
                }
                if left && to.1 > 0 {
                    to.1 -= 1;
                }
                if right && to.1 + 1 < rpms {
                    to.1 += 1;
                }
                if to != b {
                    ed.selection = Some((if shift { a } else { to }, to));
                }
            }
        }
    }
    let range = ed.session.range;
    if let (Some((r, op)), Some(grid)) = (op, ed.session.cells[slot].as_mut()) {
        edit_cells_in(grid, ch, &rpm, r, op, range);
    }

    // Cells far from the cell beside them are marked, not refused.
    let n = spikes.iter().filter(|&&s| s).count();
    if n > 0 {
        ui.label(
            RichText::new(format!(
                "{} cell(s), outlined in orange, differ from a cell beside them by more than {:.0}{}.",
                n,
                spike_threshold(ch),
                unit_suffix(ch)
            ))
            .color(orange)
            .small(),
        );
    }
    if ch == Channel::Ignition {
        if let Some(r) = rect_sel {
            ui.label(
                RichText::new(format!(
                    "Advance limit at {:.0} RPM: {}\u{00B0}.",
                    rpm[r.rpm1],
                    format_cell_adjustment(max_adjustment_in(ch, rpm[r.rpm1], ed.session.range))
                ))
                .color(dim)
                .small(),
            );
        }
    }
}

/// Draw the tune editor window for `ed` and apply edits to its grids.
fn draw_tune_editor(ctx: &egui::Context, ed: &mut TuneEditorUi) -> EditorAction {
    let mut open = true;
    let mut save_clicked = false;
    let mut close_clicked = false;
    let mut zero_map = false;
    let mut zero_all = false;
    let mut copy_to_other = false;
    let mut load_shared_clicked = false;
    let mut share_clicked = false;
    let mut to_detailed = false;
    let mut to_simple = false;
    let mut expert_wanted: Option<bool> = None;
    egui::Window::new("Tune Editor")
        .collapsible(false)
        .resizable(false)
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.set_min_width(660.0);
            let dark = Color32::from_rgb(20, 20, 20);
            let dim = Color32::from_rgb(90, 90, 90);
            let name_of = |p: &Path| {
                p.file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default()
            };
            // The file's name on the left; on the right, things about it that
            // are shown for information and cannot be changed here.
            ui.horizontal_top(|ui| {
                ui.vertical(|ui| {
                    if ed.session.readjusting {
                        ui.label(
                            RichText::new(format!("Adjusting {}", name_of(&ed.session.opened_path)))
                                .strong()
                                .color(dark),
                        );
                        ui.label(
                            RichText::new(format!(
                                "Values are totals against the starting tune, {}.",
                                name_of(&ed.session.base_path)
                            ))
                            .color(dim),
                        );
                    } else {
                        ui.label(
                            RichText::new(format!("Editing {}", name_of(&ed.session.base_path)))
                                .strong()
                                .color(dark),
                        );
                    }
                    ui.label(
                        RichText::new(format!(
                            "{}. Saving makes a new file; this one is not changed.",
                            ed.session.software.name()
                        ))
                        .color(dim),
                    );
                });
                ui.with_layout(Layout::right_to_left(Align::Min), |ui| {
                    ui.vertical(|ui| {
                        let line = |ui: &mut egui::Ui, i: usize| {
                            let Some((text, changed)) = ed.info_lines.get(i) else {
                                return;
                            };
                            let colour = if *changed {
                                Color32::from_rgb(225, 120, 0)
                            } else if i == 0 {
                                dark
                            } else {
                                dim
                            };
                            ui.label(RichText::new(text).color(colour).small()).on_hover_text(
                                "Read from the starting tune, for information. The editor \
                                 does not change these. Orange: not the factory value for \
                                 this software number.",
                            );
                        };
                        // One to a line: the heading, engine hours, the rev
                        // limit, the fan and the cold-start oil, set close
                        // together so the panel stays short.
                        ui.spacing_mut().item_spacing.y = 0.0;
                        for i in 0..ed.info_lines.len() {
                            line(ui, i);
                        }
                    });
                });
            });
            // Stays on screen while the wider ignition limits are in force.
            if ed.session.range == LimitRange::Expert {
                ui.label(
                    RichText::new(
                        "EXPERT RANGE: less fuel, less oil and more ignition advance are allowed. Engine damage can result.",
                    )
                    .strong()
                    .color(Color32::from_rgb(185, 25, 20)),
                );
            }
            // Stays on screen for a file that was opened despite the warning.
            if !ed.session.stock_maps {
                ui.label(
                    RichText::new(
                        "NOT A STOCK CALIBRATION: your values are added on top of an existing tune.",
                    )
                    .strong()
                    .color(Color32::from_rgb(185, 25, 20)),
                );
            }
            ui.add_space(8.0);

            ui.horizontal(|ui| {
                for ch in Channel::ALL {
                    ui.selectable_value(&mut ed.channel, ch, channel_info(ch).name);
                }
            });
            // Fuel and Ignition have one map per map-switch position. Each is
            // adjusted on its own; the other is left exactly as it is.
            let ch = ed.channel;
            let map = ed.shown_map();
            if ch.map_count() > 1 {
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    for m in 0..ch.map_count() {
                        // A dot marks a map that has adjustments entered.
                        let edited = ed.session.map_has_values(ch, m);
                        let label = format!("Map {}{}", m + 1, if edited { " \u{2022}" } else { "" });
                        if ui.selectable_label(map == m, label).clicked() {
                            ed.map = m;
                        }
                    }
                    ui.label(
                        RichText::new(format!(
                            "Only Map {} is changed by these values.",
                            ed.shown_map() + 1
                        ))
                        .color(dim)
                        .small(),
                    );
                });
            }
            // Fuel and Ignition can be entered on the coarse grid (Simple) or
            // cell by cell (Detailed). Oil's grid is already its map.
            let detailed = ed.session.is_detailed(ch, ed.shown_map());
            if !ch.rows_on_map() {
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(!detailed, "Simple")
                        .on_hover_text("A coarse grid, blended across the map.")
                        .clicked()
                        && detailed
                    {
                        to_simple = true;
                    }
                    if ui
                        .selectable_label(detailed, "Detailed")
                        .on_hover_text(
                            "Every cell of the map. It starts with what the Simple grid gives \
                             each cell.",
                        )
                        .clicked()
                        && !detailed
                    {
                        to_detailed = true;
                    }
                    if detailed {
                        ui.label(
                            RichText::new(
                                "Every cell of this map. Going back to Simple discards cell edits.",
                            )
                            .color(dim)
                            .small(),
                        );
                    }
                });
            }
            ui.add_space(6.0);

            let map = ed.shown_map();
            let def = channel_info(ch);
            let decimals = 0;
            // Eight oil columns fit the window with slightly narrower cells.
            let cell_width = if ch.rpm_cols() > 6 { 66.0 } else { 84.0 };
            // Say plainly which way is which before the grid.
            let load_as = match ch {
                Channel::Fuel => "throttle angle",
                Channel::Ignition | Channel::Oil => "air mass per cycle",
            };
            ui.label(
                RichText::new(format!(
                    "Across: engine speed (RPM).   Down: engine load, as {load_as}."
                ))
                .color(dark),
            );
            ui.add_space(4.0);
            if detailed {
                draw_detailed_grid(ui, ed, ch, map);
            } else {
            // Leaving the Detailed view: it may enlarge the window again
            // the next time it is shown.
            ed.auto_sized = None;
            let rows = ed.row_values[ch.index()].as_deref();
            let cols = ed.col_values[ch.index()].as_deref();
            let range = ed.session.range;
            let grid = &mut ed.session.grids[ch.grid_index(map)];
            egui::Grid::new("tune_editor_grid")
                .spacing([8.0, 6.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("Load \\ RPM").color(dim).small());
                    for c in 0..ch.rpm_cols() {
                        // Each column is named by its engine speed alone;
                        // the corner label says it is RPM. The first Fuel and
                        // Ignition column also covers everything below it.
                        let rpm = match cols.and_then(|v| v.get(c)) {
                            Some(v) if c == 0 && !ch.rows_on_map() => format!("up to {:.0}", v),
                            Some(v) => format!("{:.0}", v),
                            None => format!("col {}", c + 1),
                        };
                        ui.label(RichText::new(rpm).color(dim).small());
                    }
                    ui.end_row();
                    for (r, row) in grid.adj.iter_mut().enumerate().take(ch.load_rows()) {
                        // Each row is named by the load it stands for, which
                        // is one the map itself has.
                        let label = match rows.and_then(|v| v.get(r)) {
                            Some(v) => format!("{:.0} {}", v, def.load_unit),
                            None if ch.rows_on_map() => format!("row {}", r + 1),
                            None => LOAD_LABELS.get(r).copied().unwrap_or("").to_string(),
                        };
                        ui.label(RichText::new(label).color(dim).small());
                        for (c, v) in row.iter_mut().enumerate().take(ch.rpm_cols()) {
                            // Ignition advance has a lower limit in the
                            // columns from 7000 RPM up.
                            let top = cell_max_in(ch, c, range);
                            // Blue adds (fuel, oil, advance), red takes away.
                            let colour = if *v > 0.0 {
                                Color32::from_rgb(20, 90, 200)
                            } else if *v < 0.0 {
                                Color32::from_rgb(190, 30, 25)
                            } else {
                                dark
                            };
                            let resp = ui
                                .scope(|ui| {
                                    ui.visuals_mut().override_text_color = Some(colour);
                                    ui.add_sized(
                                        [cell_width, 22.0],
                                        egui::DragValue::new(v)
                                            .speed(def.step_small as f64 * 0.2)
                                            .range(min_adjustment_in(ch, range)..=top)
                                            .fixed_decimals(decimals)
                                            .suffix(unit_suffix(ch)),
                                    )
                                })
                                .inner;
                            // Settle on a value the map can store once the
                            // drag or the typing is finished.
                            if resp.drag_stopped() || resp.lost_focus() {
                                *v = snap_cell_in(ch, c, *v, range);
                            }
                        }
                        ui.end_row();
                    }
                });
            }

            ui.add_space(8.0);
            // One short line per tab. Which map is changed is already said
            // beside the Map 1 / Map 2 buttons; the README has the detail.
            let note = match ch {
                Channel::Fuel => "Changes the lambda target. The airflow maps are not touched.",
                Channel::Ignition => "+ is more advance. Applied to the nearest 0.47\u{00B0} step.",
                Channel::Oil => "Each cell is one cell of the oil map. Same for both map-switch positions.",
            };
            ui.label(RichText::new(note).color(dim).small());
            // Ignition advance is allowed further at low engine speed than at
            // high, so its limits line names both.
            let limits = if ch == Channel::Ignition {
                ignition_limits_text(ed.session.range)
            } else {
                format!(
                    "Limits: {}{unit} to {}{unit} per cell.",
                    format_adjustment(ch, min_adjustment_in(ch, ed.session.range)),
                    format_adjustment(ch, widest_adjustment(ch, ed.session.range)),
                    unit = unit_suffix(ch)
                )
            };
            ui.label(RichText::new(limits).color(dim).small());
            // The wider limits are a choice, made with a warning. It covers
            // all three tabs.
            {
                let mut expert = ed.session.range == LimitRange::Expert;
                if ui
                    .checkbox(&mut expert, "Expert range (wider limits on fuel, oil and ignition)")
                    .on_hover_text(
                        "Allows less fuel, less oil, more oil and more ignition advance than \
                         the standard limits. You are warned first.",
                    )
                    .changed()
                {
                    expert_wanted = Some(expert);
                }
            }
            if !detailed {
                ui.label(
                    RichText::new("Drag a cell, or click it and type.")
                        .color(dim)
                        .small(),
                );
            }
            ui.add_space(4.0);
            ui.label(
                RichText::new("Less fuel, less oil or more ignition advance can damage the engine.")
                    .color(Color32::from_rgb(185, 25, 20))
                    .small(),
            );

            ui.add_space(12.0);
            ui.horizontal(|ui| {
                if ui
                    .button(format!("Zero {}", map_name(ch, map)))
                    .clicked()
                {
                    zero_map = true;
                }
                if ui.button("Zero all").clicked() {
                    zero_all = true;
                }
                if ch.map_count() > 1
                    && ui
                        .button(format!("Copy to Map {}", 2 - map))
                        .on_hover_text("Replace the other map's values with these, to make the same adjustment in both.")
                        .clicked()
                {
                    copy_to_other = true;
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.button("  Close  ").clicked() {
                        close_clicked = true;
                    }
                    if ui.button("  Save as new tune...  ").clicked() {
                        save_clicked = true;
                    }
                });
            });
            // Values can be passed between riders as a small file. It only
            // loads onto, and can only be made from, a stock calibration.
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Shared adjustments:").color(dim).small());
                if ui
                    .button("Load...")
                    .on_hover_text("Load values someone shared with you (a .m3cadj file) into the editor.")
                    .clicked()
                {
                    load_shared_clicked = true;
                }
                if ui
                    .button("Share...")
                    .on_hover_text("Save the values in the editor as a file someone else can load.")
                    .clicked()
                {
                    share_clicked = true;
                }
            });
        });

    let (ch, map) = (ed.channel, ed.shown_map());
    let slot = ch.grid_index(map);
    match expert_wanted {
        Some(true) => {
            let go = rfd::MessageDialog::new()
                .set_title("Expert range")
                .set_level(rfd::MessageLevel::Warning)
                .set_description(EXPERT_RANGE_WARNING)
                .set_buttons(rfd::MessageButtons::YesNo)
                .show()
                == rfd::MessageDialogResult::Yes;
            if go {
                ed.session.set_range(LimitRange::Expert);
            }
        }
        Some(false) => {
            // Going back pulls in every value past the standard limits.
            let past = ed.session.values_past(LimitRange::Standard);
            let go = past == 0
                || rfd::MessageDialog::new()
                    .set_title("Expert range")
                    .set_level(rfd::MessageLevel::Warning)
                    .set_description(format!(
                        "{past} value(s) are past the standard limits and will be \
                         pulled back to them.\n\nGo back to the standard range?"
                    ))
                    .set_buttons(rfd::MessageButtons::YesNo)
                    .show()
                    == rfd::MessageDialogResult::Yes;
            if go {
                ed.session.set_range(LimitRange::Standard);
            }
        }
        None => {}
    }
    if zero_all {
        // Everything back to nothing entered, in the Simple view.
        ed.session.grids = Default::default();
        ed.session.cells = Default::default();
        ed.session.set_range(LimitRange::Standard);
        ed.selection = None;
    } else if zero_map {
        ed.session.grids[slot] = Default::default();
        // A map in the Detailed view stays there, with every cell at zero.
        if let Some(cells) = &mut ed.session.cells[slot] {
            cells.v.fill(0.0);
        }
    } else if copy_to_other && ch.map_count() > 1 {
        let other = ch.grid_index(1 - map);
        ed.session.grids[other] = ed.session.grids[slot];
        ed.session.cells[other] = ed.session.cells[slot].clone();
    } else if to_detailed {
        // Whole numbers first, as when saving, so the cells start from what
        // the Simple grid shows.
        for row in ed.session.grids[slot].adj.iter_mut() {
            for (col, v) in row.iter_mut().enumerate() {
                *v = snap_cell_in(ch, col, *v, ed.session.range);
            }
        }
        let _ = ed.session.make_detailed(ch, map);
        ed.selection = None;
    } else if to_simple {
        // Nothing is lost if no cell was changed; otherwise ask first.
        let go = ed.cells_match_simple(ch, map)
            || rfd::MessageDialog::new()
                .set_title("Tune Editor")
                .set_level(rfd::MessageLevel::Warning)
                .set_description(format!(
                    "Going back to the Simple view discards the cell-by-cell values of {} and \
                     brings back the Simple grid it had before.\n\nGo back to Simple?",
                    map_name(ch, map)
                ))
                .set_buttons(rfd::MessageButtons::YesNo)
                .show()
                == rfd::MessageDialogResult::Yes;
        if go {
            ed.session.reset_to_simple(ch, map);
            ed.selection = None;
        }
    }
    if save_clicked {
        EditorAction::Save
    } else if load_shared_clicked {
        EditorAction::LoadShared
    } else if share_clicked {
        EditorAction::Share
    } else if close_clicked || !open {
        EditorAction::Close
    } else {
        EditorAction::None
    }
}

struct OpenM3cApp {
    tx: Sender<Cmd>,
    rx: Receiver<Evt>,
    icon_tex: Option<(TextureHandle, f32)>,
    wordmark_tex: Option<(TextureHandle, f32)>,

    settings: AppSettings,
    draft_settings: AppSettings,
    key_store: KeyStore,
    key_input: String,
    active_seed: Option<[u8; 4]>,
    active_vin: String,
    opened_bin: Option<OpenedBin>,
    session_log_file: Option<File>,

    busy: bool,
    flash_active: bool,
    progress: f32,
    vbatt: Option<f32>,

    logs: Vec<LogLine>,
    show_first_run_prompt: bool,
    show_settings: bool,
    show_help: bool,
    show_ecu_picker: bool,
    picker_tab: PickerTab,
    picker_search: String,
    picker_group_by_module: bool,
    picker_temp_ecu_idx: usize,
    picker_brand: &'static str,
    picker_model_idx: usize,
    pending_write: Option<PendingWrite>,
    error_popup: Option<(String, String)>,
    /// Non-error result shown in a popup (e.g. Check / Fix CRC).
    info_popup: Option<(String, String)>,
    /// The tune editor, while its window is open.
    tune_editor: Option<TuneEditorUi>,
}

impl OpenM3cApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let mut visuals = egui::Visuals::light();
        visuals.panel_fill = Color32::from_rgb(208, 208, 208);
        visuals.window_fill = Color32::from_rgb(235, 235, 235);
        visuals.widgets.inactive.bg_fill = Color32::from_rgb(236, 236, 236);
        visuals.widgets.inactive.weak_bg_fill = Color32::from_rgb(236, 236, 236);
        visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, Color32::from_rgb(135, 135, 135));
        visuals.widgets.hovered.bg_fill = Color32::from_rgb(225, 238, 250);
        visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, Color32::from_rgb(60, 127, 177));
        visuals.widgets.active.bg_fill = Color32::from_rgb(200, 224, 245);
        visuals.widgets.inactive.rounding = Rounding::same(2.0);
        visuals.widgets.hovered.rounding = Rounding::same(2.0);
        visuals.widgets.active.rounding = Rounding::same(2.0);
        cc.egui_ctx.set_visuals(visuals);

        let icon_tex = load_png_rgba(ICON_PNG).map(|(rgba, w, h)| {
            let color_img = ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
            let tex = cc
                .egui_ctx
                .load_texture("openm3c_icon", color_img, TextureOptions::LINEAR);
            (tex, w as f32 / h as f32)
        });
        let wordmark_tex = load_png_rgba(WORDMARK_PNG).map(|(rgba, w, h)| {
            let color_img = ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
            let tex = cc
                .egui_ctx
                .load_texture("openm3c_wordmark", color_img, TextureOptions::LINEAR);
            (tex, w as f32 / h as f32)
        });

        let (tx, rx) = spawn_flash_worker(cc.egui_ctx.clone());

        // Copy 0.1 files from the exe folder BEFORE loading anything.
        let migration_notes = migrate_legacy_files();
        let (mut settings, existed) = AppSettings::load_or_default();
        if settings.selected_ecu_idx >= ECU_FAMILIES.len() || !ECU_FAMILIES[settings.selected_ecu_idx].enabled {
            settings.selected_ecu_idx = 0;
        }
        let show_first_run_prompt = !existed && !settings.device_configured;
        let draft_settings = settings.clone();
        let (key_store, key_store_warning) = KeyStore::load_or_default();
        let key_input = key_store.active_key.clone();

        // Create automatic session log file inside `logs/`
        let ldir = logs_dir();
        let _ = std::fs::create_dir_all(&ldir);
        let log_path = ldir.join(format!(
            "OpenM3C_{}.log",
            chrono::Local::now().format("%Y%m%d_%H%M%S")
        ));
        let session_log_file = OpenOptions::new().create(true).append(true).open(&log_path).ok();

        let mut app = Self {
            tx,
            rx,
            icon_tex,
            wordmark_tex,
            settings,
            draft_settings,
            key_store,
            key_input,
            active_seed: None,
            active_vin: String::new(),
            opened_bin: None,
            session_log_file,
            busy: false,
            flash_active: false,
            progress: 0.0,
            vbatt: None,
            logs: Vec::new(),
            show_first_run_prompt,
            show_settings: false,
            show_help: false,
            show_ecu_picker: false,
            picker_tab: PickerTab::EcuFid,
            picker_search: String::new(),
            picker_group_by_module: false,
            picker_temp_ecu_idx: 0,
            picker_brand: "KTM",
            picker_model_idx: 0,
            pending_write: None,
            error_popup: None,
            info_popup: None,
            tune_editor: None,
        };

        let ram_str = total_ram_mb()
            .map(|mb| format!("{}MB", mb))
            .unwrap_or_else(|| "Unknown".into());

        app.push_log(LogLevel::Highlight, "OpenM3C started!");
        app.push_log(LogLevel::Info, &format!("Current version: {}", APP_VERSION));
        app.push_log(LogLevel::Info, "");
        app.push_log(LogLevel::Info, &format!("CPU: {}", host_cpu_label()));
        app.push_log(LogLevel::Info, &format!("OS: {}", host_os_label()));
        app.push_log(LogLevel::Info, &format!("RAM: {}", ram_str));
        app.push_log(
            LogLevel::Info,
            &format!("Session log: {}", log_path.display()),
        );
        app.push_log(
            LogLevel::Info,
            &format!("Data folder: {}", app_data_dir().display()),
        );
        for note in migration_notes {
            app.push_log(LogLevel::Info, &note);
        }
        if let Some(w) = key_store_warning {
            app.push_log(LogLevel::Error, &w);
            app.error_popup = Some(("Key Store Problem".into(), w));
        }
        app.push_log(LogLevel::Info, "");
        app.push_log(LogLevel::Info, "Ready...");
        let fam = ECU_FAMILIES[app.settings.selected_ecu_idx];
        app.push_log(
            LogLevel::Highlight,
            &format!("Selected family: FID {} — {}", fam.fid, fam.name),
        );
        app.push_log(
            LogLevel::Info,
            &format!(
                "ECU key store loaded: {} user-saved key(s).",
                app.key_store.entries.len()
            ),
        );
        if let Some(k) = parse_bytes4(&app.key_input) {
            let shown = key_for_log(k, app.settings.show_keys_in_log);
            app.push_log(LogLevel::Info, &format!("Stored active 4-byte ECU key: {}", shown));
        }
        app.sync_keys_to_worker();

        app
    }

    fn sync_keys_to_worker(&self) {
        let mut known_keys = self.key_store.to_seed_map();
        if let Some(ref ob) = self.opened_bin {
            if let (Some(s), Some(k)) = (ob.seed, ob.key) {
                known_keys.insert(s, k);
            }
        }
        let typed = parse_bytes4(&self.key_input);
        let stored_active = parse_bytes4(&self.key_store.active_key);
        // If a seed is attached to the current box value, also map it directly;
        // otherwise pass the 4-byte key as the manual fallback for unseen seeds.
        let manual_key = if let (Some(s), Some(k)) = (self.active_seed, typed) {
            known_keys.insert(s, k);
            stored_active.or(Some(k))
        } else {
            typed.or(stored_active)
        };
        let _ = self.tx.send(Cmd::SyncKeys {
            known_keys,
            manual_key,
            show_keys: self.settings.show_keys_in_log,
        });
    }

    /// Save the key store; on failure log it and show a popup. Returns success.
    fn persist_keys(&mut self) -> bool {
        match self.key_store.save() {
            Ok(()) => true,
            Err(e) => {
                let msg = format!(
                    "Could not save the key store to {}: {}. The key is only kept until OpenM3C closes.",
                    keys_path().display(),
                    e
                );
                self.push_log(LogLevel::Error, &msg);
                self.error_popup = Some(("Save Key Failed".into(), msg));
                false
            }
        }
    }

    fn is_current_key_saved(&self) -> bool {
        let Some(k) = parse_bytes4(&self.key_input) else {
            return false;
        };
        if let Some(ref ob) = self.opened_bin {
            if ob.bin_unsaved {
                return false;
            }
        }
        self.key_store.has_saved_pair(self.active_seed, k)
    }

    fn save_current_key(&mut self) {
        let Some(key) = parse_bytes4(&self.key_input) else {
            let msg = "Please enter a valid 4-byte hex key (8 hex digits, e.g. 12 34 56 78).".to_string();
            self.push_log(LogLevel::Error, &msg);
            self.error_popup = Some(("Invalid 4-Byte Key".into(), msg));
            return;
        };
        self.key_input = format_bytes4(key);
        let source = self
            .opened_bin
            .as_ref()
            .map(|b| b.filename.clone())
            .unwrap_or_else(|| "Manual entry".to_string());
        let vin = self.active_vin.clone();
        self.key_store.upsert(self.active_seed, key, &vin, &source);
        if let Some(ref mut ob) = self.opened_bin {
            ob.bin_unsaved = false;
        }
        match self.key_store.save() {
            Ok(()) => {
                self.sync_keys_to_worker();
                let seed_note = self
                    .active_seed
                    .map(|s| format!(" (Seed {})", format_bytes4(s)))
                    .unwrap_or_default();
                self.push_log(
                    LogLevel::Success,
                    &format!(
                        "Saved 4-byte ECU key: {}{} -> {}",
                        key_for_log(key, self.settings.show_keys_in_log),
                        seed_note,
                        keys_path().display()
                    ),
                );
            }
            Err(e) => {
                let msg = format!("Could not save key store: {}", e);
                self.push_log(LogLevel::Error, &msg);
                self.error_popup = Some(("Save Key Failed".into(), msg));
            }
        }
    }

    fn load_bin_bytes(&mut self, filename: String, bytes: Vec<u8>, mark_bin_unsaved: bool) {
        let vin = extract_bin_vin(&bytes).unwrap_or_else(|| "NOT FOUND".into());
        let cal_id = extract_bin_cal_id(&bytes);
        let sk = extract_bin_seed_key(&bytes);
        let (seed, key) = match sk {
            Some((s, k)) => (Some(s), Some(k)),
            None => (None, None),
        };
        if let Some(k) = key {
            self.key_input = format_bytes4(k);
        } else {
            self.key_input.clear();
        }
        self.active_seed = seed;
        self.active_vin = vin.clone();
        self.opened_bin = Some(OpenedBin {
            filename: filename.clone(),
            data: bytes,
            vin: vin.clone(),
            cal_id: cal_id.clone(),
            seed,
            key,
            bin_unsaved: mark_bin_unsaved,
        });
        self.sync_keys_to_worker();

        let seed_txt = seed
            .map(format_bytes4)
            .unwrap_or_else(|| "NOT FOUND".into());
        let key_txt = key
            .map(|k| key_for_log(k, self.settings.show_keys_in_log))
            .unwrap_or_else(|| "NOT FOUND".into());
        let status_txt = if mark_bin_unsaved { "UNSAVED" } else { "Saved" };
        self.push_log(
            LogLevel::Highlight,
            &format!(
                "Opened .bin: {} | VIN: {} | Seed: {} | Key: {} [{}]",
                filename, vin, seed_txt, key_txt, status_txt
            ),
        );
    }

    fn prompt_open_bin(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Open 256 KB M3C .bin File")
            .add_filter("M3C Flash Binary", &["bin"])
            .add_filter("All Files", &["*"])
            .pick_file()
        {
            match std::fs::read(&path) {
                Ok(bytes) => {
                    if bytes.len() != M3C_FLASH_SIZE {
                        let msg = format!(
                            "Wrong file size: {} bytes (expected 262,144 bytes for M3C).",
                            bytes.len()
                        );
                        self.push_log(LogLevel::Error, &msg);
                        self.error_popup = Some(("Invalid File Size".into(), msg));
                        return;
                    }
                    let fname = path
                        .file_name()
                        .map(|n| n.to_string_lossy().into_owned())
                        .unwrap_or_else(|| path.display().to_string());
                    self.load_bin_bytes(fname, bytes, true);
                }
                Err(e) => {
                    let msg = format!("Could not open .bin file: {}", e);
                    self.push_log(LogLevel::Error, &msg);
                    self.error_popup = Some(("Open Failed".into(), msg));
                }
            }
        }
    }

    fn prompt_save_opened_bin(&mut self) {
        let Some(ref ob) = self.opened_bin else {
            return;
        };
        let default_name = if !ob.filename.is_empty() {
            ob.filename.clone()
        } else {
            self.build_read_filename(&ob.cal_id, &ob.vin)
        };
        let data_to_write = ob.data.clone();
        let ob_pair = ob.seed.zip(ob.key);
        let ob_vin = ob.vin.clone();

        if let Some(save_path) = rfd::FileDialog::new()
            .set_title("Save 256 KB M3C .bin File")
            .set_file_name(&default_name)
            .add_filter("M3C Flash Binary", &["bin"])
            .save_file()
        {
            match std::fs::write(&save_path, &data_to_write) {
                Ok(()) => {
                    let saved_name = save_path
                        .file_name()
                        .map(|n| n.to_string_lossy().into_owned())
                        .unwrap_or_else(|| save_path.display().to_string());
                    if let Some(ref mut ob_mut) = self.opened_bin {
                        ob_mut.filename = saved_name.clone();
                        ob_mut.bin_unsaved = false;
                    }
                    // Store the file's OWN seed/key pair. A key typed into the box
                    // is never filed under this file's seed (use Save Key for that).
                    let key_note = match ob_pair {
                        Some((s, k)) => {
                            self.key_store.upsert(Some(s), k, &ob_vin, &saved_name);
                            self.sync_keys_to_worker();
                            if self.persist_keys() {
                                " (its seed/key pair was stored in the key store)"
                            } else {
                                " (key store NOT saved, see error)"
                            }
                        }
                        None => " (no seed/key found in this file)",
                    };
                    self.push_log(
                        LogLevel::Success,
                        &format!("Saved 256 KB .bin to: {}{}", save_path.display(), key_note),
                    );
                }
                Err(e) => {
                    let msg = format!("Failed to save .bin file: {}", e);
                    self.push_log(LogLevel::Error, &msg);
                    self.error_popup = Some(("Save Failed".into(), msg));
                }
            }
        }
    }

    fn backend_options() -> Vec<(&'static str, BackendKind)> {
        vec![
            #[cfg(target_os = "windows")]
            (
                "Tactrix Inc. - OpenPort 2.0 J2534 ISO/CAN",
                BackendKind::WindowsOpenPortJ2534,
            ),
            ("Offline M3C ECU Simulator", BackendKind::Simulator),
        ]
    }

    fn selected_backend(&self) -> (&'static str, BackendKind) {
        let opts = Self::backend_options();
        let idx = self.settings.backend_idx.min(opts.len() - 1);
        opts[idx].clone()
    }

    fn append_raw_log(&mut self, level: LogLevel, line: String) {
        if let Some(ref mut f) = self.session_log_file {
            let _ = writeln!(f, "{}", line);
            let _ = f.flush();
        }
        self.logs.push(LogLine { text: line, level });
    }

    fn push_log(&mut self, level: LogLevel, msg: &str) {
        if msg.is_empty() {
            self.append_raw_log(level, String::new());
        } else {
            let ts = chrono::Local::now().format("%H:%M:%S");
            self.append_raw_log(level, format!("[{}]: {}", ts, msg));
        }
    }

    fn save_log_as(&mut self) {
        let name = format!(
            "OpenM3C_Log_{}.txt",
            chrono::Local::now().format("%Y%m%d_%H%M%S")
        );
        if let Some(p) = rfd::FileDialog::new()
            .set_file_name(&name)
            .add_filter("Text Log", &["txt", "log"])
            .save_file()
        {
            let body: String = self
                .logs
                .iter()
                .map(|l| l.text.as_str())
                .collect::<Vec<_>>()
                .join("\n");
            match std::fs::write(&p, body) {
                Ok(()) => self.push_log(LogLevel::Info, &format!("Saved log to {}", p.display())),
                Err(e) => self.push_log(LogLevel::Error, &format!("Failed to save log: {}", e)),
            }
        }
    }

    fn build_read_filename(&self, cal_id: &str, vin: &str) -> String {
        let clean = |s: &str| -> String {
            s.chars()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-')
                .collect()
        };
        let mut parts = Vec::new();
        let cal = clean(cal_id);
        parts.push(if cal.is_empty() {
            "M3C_Read".to_string()
        } else {
            cal
        });
        if self.settings.add_vin_to_filename {
            let v = clean(vin);
            if !v.is_empty() {
                parts.push(v);
            }
        }
        if self.settings.add_datetime_to_filename {
            parts.push(chrono::Local::now().format("%Y%m%d_%H%M%S").to_string());
        }
        format!("{}.bin", parts.join("_"))
    }

    fn poll_events(&mut self) {
        while let Ok(ev) = self.rx.try_recv() {
            match ev {
                Evt::Log(level, text) => self.append_raw_log(level, text),
                Evt::ErrorPopup { title, message } => {
                    self.error_popup = Some((title, message));
                }
                Evt::Progress(p) => self.progress = p.clamp(0.0, 1.0),
                Evt::Vbatt(v) => self.vbatt = v,
                Evt::FlashActive(a) => self.flash_active = a,
                Evt::Busy(b) => self.busy = b,
                Evt::UnlockedKey { seed, key, vin } => {
                    self.key_input = format_bytes4(key);
                    self.active_seed = Some(seed);
                    self.active_vin = vin;
                    // If user already had this active key saved manually, bind the live seed too
                    if parse_bytes4(&self.key_store.active_key) == Some(key)
                        && !self.key_store.has_saved_pair(Some(seed), key)
                    {
                        self.key_store
                            .upsert(Some(seed), key, &self.active_vin, "Live ECU unlock");
                        self.persist_keys();
                        self.sync_keys_to_worker();
                    }
                }
                Evt::ReadFinished { data, cal_id, vin } => {
                    let default_name =
                        self.build_read_filename(&read_name_id(&data, &cal_id), &vin);
                    if let Some(save_path) = rfd::FileDialog::new()
                        .set_title("Save 256 KB M3C Flash Read")
                        .set_file_name(&default_name)
                        .add_filter("M3C Flash Binary", &["bin"])
                        .save_file()
                    {
                        match std::fs::write(&save_path, &data) {
                            Ok(()) => {
                                let saved_name = save_path
                                    .file_name()
                                    .map(|n| n.to_string_lossy().into_owned())
                                    .unwrap_or_else(|| default_name.clone());
                                self.load_bin_bytes(saved_name.clone(), data, false);
                                if let Some(k) = parse_bytes4(&self.key_input) {
                                    self.key_store
                                        .upsert(self.active_seed, k, &vin, &saved_name);
                                    self.persist_keys();
                                    self.sync_keys_to_worker();
                                }
                                self.push_log(
                                    LogLevel::Success,
                                    &format!("Saved 256 KB dump to: {}", save_path.display()),
                                );
                            }
                            Err(e) => {
                                self.load_bin_bytes(default_name, data, true);
                                self.push_log(
                                    LogLevel::Error,
                                    &format!("Failed to save file: {}", e),
                                );
                            }
                        }
                    } else {
                        self.load_bin_bytes(default_name, data, true);
                        self.push_log(
                            LogLevel::Info,
                            "Save canceled — dump kept open in memory (click 'Save .bin' to save it).",
                        );
                    }
                }
            }
        }
    }

    fn prompt_write_file(&mut self) {
        if self.busy {
            return;
        }
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Select 256 KB M3C .bin File to Write")
            .add_filter("M3C Flash Binary", &["bin"])
            .pick_file()
        {
            match std::fs::read(&path) {
                Ok(bytes) => {
                    if bytes.len() != M3C_FLASH_SIZE {
                        let msg = format!(
                            "Wrong file size: {} bytes (expected 262,144 bytes).",
                            bytes.len()
                        );
                        self.push_log(LogLevel::Error, &msg);
                        self.error_popup = Some(("Invalid File Size".into(), msg));
                        return;
                    }
                    let file_vin = extract_bin_vin(&bytes).unwrap_or_else(|| "NOT FOUND".into());
                    // The file is NOT modified here. If its CRCs are wrong, work out
                    // what the repair would change so the user can confirm it.
                    let (crc_status, crc_fixes, crc_header_count) = match verify_checksums(&bytes) {
                        Ok(rep) if rep.all_valid => (
                            format!("VALID ({} CRC-16/MODBUS headers)", rep.blocks.len()),
                            Vec::new(),
                            rep.blocks.len(),
                        ),
                        Ok(rep) => {
                            let mut copy = bytes.clone();
                            match fix_checksums(&mut copy) {
                                Ok(fixed) => (
                                    format!(
                                        "MISMATCH: {} of {} header(s) will be rewritten before flashing",
                                        fixed.fixed_count,
                                        rep.blocks.len()
                                    ),
                                    fixed.fixed,
                                    rep.blocks.len(),
                                ),
                                Err(e) => {
                                    let msg = format!("Checksum repair failed: {}", e);
                                    self.push_log(LogLevel::Error, &msg);
                                    self.error_popup = Some(("Checksum Error".into(), msg));
                                    return;
                                }
                            }
                        }
                        Err(e) => {
                            let msg = format!("Invalid M3C image: {}", e);
                            self.push_log(LogLevel::Error, &msg);
                            self.error_popup = Some(("Invalid Image".into(), msg));
                            return;
                        }
                    };
                    self.push_log(
                        LogLevel::Info,
                        &format!("Selected for write: {} | VIN {} | CRC {}", path.display(), file_vin, crc_status),
                    );
                    self.pending_write = Some(PendingWrite {
                        path_label: path.display().to_string(),
                        file_key: extract_bin_seed_key(&bytes),
                        image: bytes,
                        file_vin,
                        crc_status,
                        crc_fixes,
                        crc_header_count,
                        crc_ack: false,
                        include_boot: false,
                        confirmed: false,
                    });
                }
                Err(e) => {
                    let msg = format!("Could not read file: {}", e);
                    self.push_log(LogLevel::Error, &msg);
                    self.error_popup = Some(("Open Failed".into(), msg));
                }
            }
        }
    }

    /// "Check / Fix CRC" menu: verify a file and save a repaired copy if needed.
    fn check_fix_crc_file(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .set_title("Select 256 KB .bin to Verify / Fix CRC-16/MODBUS")
            .add_filter("M3C Flash Binary", &["bin"])
            .pick_file()
        else {
            return;
        };
        let mut bytes = match std::fs::read(&path) {
            Ok(b) => b,
            Err(e) => {
                let msg = format!("Could not read {}: {}", path.display(), e);
                self.push_log(LogLevel::Error, &msg);
                self.error_popup = Some(("Check / Fix CRC".into(), msg));
                return;
            }
        };
        let fname = path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_else(|| path.display().to_string());
        let outcome = match crc_check(&mut bytes) {
            Ok(o) => o,
            Err(msg) => {
                let msg = format!("{}: {}", fname, msg);
                self.push_log(LogLevel::Error, &msg);
                self.error_popup = Some(("Check / Fix CRC".into(), msg));
                return;
            }
        };
        let count_warning = if outcome.headers() != EXPECTED_CRC_HEADERS {
            let w = format!(
                "Warning: {} CRC header(s) found; stock M3C images have {}. Check this file came from an M3C ECU.",
                outcome.headers(),
                EXPECTED_CRC_HEADERS
            );
            self.push_log(LogLevel::Error, &w);
            format!("\n\n{}", w)
        } else {
            String::new()
        };
        match outcome {
            CrcCheck::Valid { headers } => {
                self.push_log(
                    LogLevel::Success,
                    &format!("CRC-16 OK ({} headers valid): {}", headers, path.display()),
                );
                self.info_popup = Some((
                    "Check / Fix CRC".into(),
                    format!(
                        "✔ CRC OK — all {} CRC-16 headers are valid.\n\n{}\n\nNothing was changed.{}",
                        headers, fname, count_warning
                    ),
                ));
            }
            CrcCheck::Fixed { headers, fixes } => {
                let mut lines = String::new();
                for f in &fixes {
                    let l = format!(
                        "CRC @ 0x{:05X}: {:04X} -> {:04X}",
                        f.crc_offset, f.old_crc, f.new_crc
                    );
                    self.push_log(LogLevel::Info, &format!("  {}", l));
                    lines.push_str(&format!("\n  {}", l));
                }
                let out_path = path.with_file_name(format!(
                    "{}_CHK_OK.bin",
                    path.file_stem().unwrap_or_default().to_string_lossy()
                ));
                match std::fs::write(&out_path, &bytes) {
                    Ok(()) => {
                        self.push_log(
                            LogLevel::Success,
                            &format!(
                                "Fixed {} of {} header(s) and saved a copy: {} (original unchanged)",
                                fixes.len(),
                                headers,
                                out_path.display()
                            ),
                        );
                        self.info_popup = Some((
                            "Check / Fix CRC".into(),
                            format!(
                                "Fixed {} of {} CRC-16 header(s) in {}:{}\n\nSaved a corrected copy:\n{}\n\nThe original file was not changed.{}",
                                fixes.len(),
                                headers,
                                fname,
                                lines,
                                out_path.display(),
                                count_warning
                            ),
                        ));
                    }
                    Err(e) => {
                        let msg = format!("Could not save {}: {}", out_path.display(), e);
                        self.push_log(LogLevel::Error, &msg);
                        self.error_popup = Some(("Check / Fix CRC".into(), msg));
                    }
                }
            }
        }
    }

    // --- Tune editor ---------------------------------------------------------

    /// Ask before throwing away values entered in the tune editor. True if
    /// there is nothing to lose, or the user chose to discard it.
    fn confirm_discard_tune_edits(&self) -> bool {
        let unsaved = self
            .tune_editor
            .as_ref()
            .is_some_and(TuneEditorUi::has_unsaved_changes);
        if !unsaved {
            return true;
        }
        rfd::MessageDialog::new()
            .set_title("Tune Editor")
            .set_level(rfd::MessageLevel::Warning)
            .set_description(
                "The values you entered have not been saved as a tune.\n\n\
                 Close the Tune Editor and lose them?",
            )
            .set_buttons(rfd::MessageButtons::YesNo)
            .show()
            == rfd::MessageDialogResult::Yes
    }

    fn prompt_open_tune_editor(&mut self) {
        // Opening another tune replaces the one being edited.
        if !self.confirm_discard_tune_edits() {
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .set_title("Select the 256 KB .bin to edit")
            .add_filter("M3C Flash Binary", &["bin"])
            .pick_file()
        else {
            return;
        };
        self.open_tune_editor(&path, None);
    }

    /// Open `path` in the editor. `starting_tune` is given when the user has
    /// been asked to locate the tune an edited tune was made from.
    fn open_tune_editor(&mut self, path: &Path, starting_tune: Option<&Path>) {
        match open_for_editing(path, starting_tune) {
            Ok(OpenOutcome::Ready(session)) => {
                // The values entered are added to what is in the file. If its
                // maps are not the factory ones, it was tuned before, and they
                // would stack on that tune: warn, and open only on a yes.
                if !session.stock_maps {
                    let go_on = rfd::MessageDialog::new()
                        .set_title("Tune Editor - not a stock calibration")
                        .set_level(rfd::MessageLevel::Warning)
                        .set_description(NOT_STOCK_WARNING)
                        .set_buttons(rfd::MessageButtons::YesNo)
                        .show();
                    if go_on != rfd::MessageDialogResult::Yes {
                        self.push_log(
                            LogLevel::Highlight,
                            &format!(
                                "Tune editor: {} was not opened: its maps are not the factory ones",
                                session.base_path.display()
                            ),
                        );
                        return;
                    }
                    self.push_log(
                        LogLevel::Error,
                        &format!(
                            "Tune editor: {} does not have the factory fuel, ignition and oil \
                             maps. Opened anyway at the user's choice.",
                            session.base_path.display()
                        ),
                    );
                }
                let what = if session.readjusting {
                    format!(
                        "Tune editor: adjusting {} (made from {}), {}",
                        path.display(),
                        session.base_path.display(),
                        session.software.name()
                    )
                } else {
                    format!("Tune editor: {} ({})", path.display(), session.software.name())
                };
                self.push_log(LogLevel::Highlight, &what);
                self.tune_editor = Some(TuneEditorUi::new(*session));
            }
            Ok(OpenOutcome::NeedStartingTune(name)) => {
                let choose = rfd::MessageDialog::new()
                    .set_title("Tune Editor")
                    .set_description(format!(
                        "This tune was made from {name}, which is not in the same folder.\n\n\
                         To adjust it, choose that starting tune. Its adjustments are applied to \
                         the starting tune again, so they do not stack."
                    ))
                    .set_buttons(rfd::MessageButtons::OkCancel)
                    .show();
                if choose != rfd::MessageDialogResult::Ok {
                    return;
                }
                let Some(base) = rfd::FileDialog::new()
                    .set_title(format!("Locate the starting tune ({name})"))
                    .add_filter("M3C Flash Binary", &["bin"])
                    .pick_file()
                else {
                    return;
                };
                if base.is_file() {
                    self.open_tune_editor(path, Some(&base));
                }
            }
            Err(e) => {
                let msg = editor_refusal_text(&e);
                self.push_log(
                    LogLevel::Error,
                    &format!("Tune editor: {} was not opened: {}", path.display(), e),
                );
                self.error_popup = Some(("Tune Editor".into(), msg));
            }
        }
    }

    /// Build the edited tune and save it, with its record, as a new file.
    fn save_tune_editor(&mut self) {
        let Some(mut ed) = self.tune_editor.take() else {
            return;
        };
        // What is saved is what can be stored: whole percent, whole ignition steps.
        for (ch, map) in GRID_SLOTS {
            for row in ed.session.grids[ch.grid_index(map)].adj.iter_mut() {
                for (col, v) in row.iter_mut().enumerate() {
                    *v = snap_cell_in(ch, col, *v, ed.session.range);
                }
            }
        }
        // Cells far from the cell beside them are pointed out before saving.
        let spiky = detailed_spike_summary(&ed.session);
        if !spiky.is_empty() {
            let go_on = rfd::MessageDialog::new()
                .set_title("Tune Editor")
                .set_level(rfd::MessageLevel::Warning)
                .set_description(format!(
                    "Some cells are far from the cell beside them (more than {:.0} % of fuel or \
                     {:.0}\u{00B0} of ignition):\n{}\n\nThey are outlined in orange in the \
                     Detailed view. A single cell that stands apart is usually a slip.\n\nSave \
                     the tune anyway?",
                    spike_threshold(Channel::Fuel),
                    spike_threshold(Channel::Ignition),
                    spiky
                ))
                .set_buttons(rfd::MessageButtons::YesNo)
                .show();
            if go_on != rfd::MessageDialogResult::Yes {
                self.tune_editor = Some(ed);
                return;
            }
        }
        let built = match ed.session.build() {
            Ok(b) => b,
            Err(e) => {
                self.error_popup = Some(("Tune Editor".into(), e.to_string()));
                self.tune_editor = Some(ed);
                return;
            }
        };
        let mut dialog = rfd::FileDialog::new()
            .set_title("Save the edited tune as a new 256 KB .bin")
            .set_file_name(ed.session.suggested_file_name())
            .add_filter("M3C Flash Binary", &["bin"]);
        if let Some(dir) = ed.session.base_path.parent() {
            dialog = dialog.set_directory(dir);
        }
        let Some(out) = dialog.save_file() else {
            self.tune_editor = Some(ed);
            return;
        };
        if let Err(e) = ed.session.save(&built, &out) {
            let msg = format!("Could not save {}: {}", out.display(), e);
            self.push_log(LogLevel::Error, &msg);
            self.error_popup = Some(("Tune Editor".into(), msg));
            self.tune_editor = Some(ed);
            return;
        }

        // Report what was actually applied: the grid is interpolated onto the
        // maps, so the largest change in a map can be a little under the value entered.
        let (applied, limit_notice) = applied_summary(&built.stats);
        let base_name = ed
            .session
            .base_path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        self.push_log(
            LogLevel::Success,
            &format!(
                "Tune editor: saved {} ({}; {} checksum header(s) repaired){}",
                out.display(),
                ed.session.software.name(),
                built.crc_fixed,
                applied.replace("\n  ", "; ")
            ),
        );
        if let Some(notice) = &limit_notice {
            self.push_log(LogLevel::Error, &format!("Tune editor: {notice}"));
        }
        self.info_popup = Some((
            "Tune Editor".into(),
            format!(
                "Saved the edited tune:\n{}\n\n{}. Applied:{}{}\n\nThese are totals against the \
                 starting tune, {}, which was not changed.\n\nIts adjustments were saved beside \
                 it as {}. Keep the two files together: that record is what lets this tune be \
                 adjusted again.\n\nTo flash it, open it with Open .bin and write it as usual.",
                out.display(),
                ed.session.software.name(),
                applied,
                limit_notice
                    .map(|n| format!("\n\n{n}"))
                    .unwrap_or_default(),
                base_name,
                record_path(&out)
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default()
            ),
        ));
    }

    fn render_tune_editor(&mut self, ctx: &egui::Context) {
        let Some(ed) = self.tune_editor.as_mut() else {
            return;
        };
        // The share form sits over the editor while it is open.
        if let Some(form) = ed.share_form.as_mut() {
            match draw_share_form(ctx, form) {
                ShareFormAction::Save => self.save_shared_adjustment(),
                ShareFormAction::Cancel => ed.share_form = None,
                ShareFormAction::None => {}
            }
            return;
        }
        match draw_tune_editor(ctx, ed) {
            EditorAction::Save => self.save_tune_editor(),
            EditorAction::Close => {
                if self.confirm_discard_tune_edits() {
                    self.tune_editor = None;
                }
            }
            EditorAction::LoadShared => self.load_shared_adjustment(),
            EditorAction::Share => self.begin_share_adjustment(),
            EditorAction::None => {}
        }
    }

    /// Open the form for sharing the editor's values, if they can be shared.
    fn begin_share_adjustment(&mut self) {
        let Some(ed) = self.tune_editor.as_mut() else {
            return;
        };
        // Asked now, with empty labels, so a tune that cannot be shared says
        // so before anything is typed.
        match ed.session.share("", "", "", "") {
            Ok(_) => ed.share_form = Some(ShareForm::default()),
            Err(e) => self.error_popup = Some(("Share adjustments".into(), e.to_string())),
        }
    }

    /// Write the editor's values, with the label from the form, as a shared file.
    fn save_shared_adjustment(&mut self) {
        let Some(ed) = self.tune_editor.as_mut() else {
            return;
        };
        let Some(form) = ed.share_form.as_ref() else {
            return;
        };
        let app = format!("OpenM3C {APP_VERSION}");
        let adj = match ed.session.share(&form.name, &form.author, &form.notes, &app) {
            Ok(a) => a,
            Err(e) => {
                ed.share_form = None;
                self.error_popup = Some(("Share adjustments".into(), e.to_string()));
                return;
            }
        };
        // A file name from the label, kept to plain characters.
        let stem: String = adj
            .name
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' })
            .collect();
        let stem = stem.trim_matches('_');
        let default_name = format!(
            "{}_{}.{SHARED_EXTENSION}",
            adj.software,
            if stem.is_empty() { "adjustment" } else { stem }
        );
        let Some(out) = rfd::FileDialog::new()
            .set_title("Save the shared adjustment")
            .set_file_name(&default_name)
            .add_filter("M3C shared adjustment", &[SHARED_EXTENSION])
            .save_file()
        else {
            return; // the form stays open
        };
        match std::fs::write(&out, adj.to_json()) {
            Ok(()) => {
                ed.share_form = None;
                self.push_log(
                    LogLevel::Success,
                    &format!("Tune editor: shared adjustment saved to {}", out.display()),
                );
                self.info_popup = Some((
                    "Share adjustments".into(),
                    format!(
                        "Saved:\n{}\n\nIt is for {} and loads only onto a stock calibration with \
                         the same factory maps. Nothing about your bike is in it.",
                        out.display(),
                        adj.software
                    ),
                ));
            }
            Err(e) => {
                let msg = format!("Could not save {}: {}", out.display(), e);
                self.push_log(LogLevel::Error, &msg);
                self.error_popup = Some(("Share adjustments".into(), msg));
            }
        }
    }

    /// Load a shared adjustment file into the editor's grids, after its
    /// checks and a preview.
    fn load_shared_adjustment(&mut self) {
        let Some(ed) = self.tune_editor.as_mut() else {
            return;
        };
        let Some(path) = rfd::FileDialog::new()
            .set_title("Select the shared adjustment to load")
            .add_filter("M3C shared adjustment", &[SHARED_EXTENSION])
            .pick_file()
        else {
            return;
        };
        // Read no more than a shared file can be, parse it strictly, and
        // check it against this tune before anything is shown as loadable.
        let checked = std::fs::metadata(&path)
            .map_err(M3cError::from)
            .and_then(|m| {
                if m.len() > MAX_SHARED_BYTES as u64 {
                    Err(M3cError::NotEditable(
                        "This file is too large to be a shared adjustment".into(),
                    ))
                } else {
                    Ok(std::fs::read_to_string(&path)?)
                }
            })
            .and_then(|text| SharedAdjustment::from_json(&text))
            .and_then(|adj| ed.session.check_shared(&adj).map(|()| adj));
        let adj = match checked {
            Ok(a) => a,
            Err(e) => {
                let msg = e.to_string();
                self.push_log(
                    LogLevel::Error,
                    &format!("Tune editor: {} was not loaded: {}", path.display(), msg),
                );
                self.error_popup = Some(("Load shared adjustment".into(), format!("{msg}.")));
                return;
            }
        };
        let target = m3c_core::maps::extract_bin_cal_id(&ed.session.base);
        let replaces = GRID_SLOTS
            .iter()
            .any(|&(ch, map)| ed.session.map_has_values(ch, map));
        let go_on = rfd::MessageDialog::new()
            .set_title("Load shared adjustment")
            .set_level(rfd::MessageLevel::Warning)
            .set_description(shared_preview_text(&adj, &target, replaces))
            .set_buttons(rfd::MessageButtons::YesNo)
            .show();
        if go_on != rfd::MessageDialogResult::Yes {
            return;
        }
        // A file with ignition past the standard limits needs the expert
        // range, which is only put in force if the user agrees to it.
        let allow_expert = adj.expert
            && rfd::MessageDialog::new()
                .set_title("Expert range")
                .set_level(rfd::MessageLevel::Warning)
                .set_description(format!(
                    "This shared adjustment holds values past the standard limits.\n\n\
                     {EXPERT_RANGE_WARNING}\n\nIf you answer No, those values are \
                     pulled back to the standard limits and the rest is loaded."
                ))
                .set_buttons(rfd::MessageButtons::YesNo)
                .show()
                == rfd::MessageDialogResult::Yes;
        match ed.session.load_shared(&adj, allow_expert) {
            Ok(report) => {
                let mut msg = String::from(
                    "Loaded the shared values into the editor. Look them over on each tab, \
                     change what you want, then save a tune as usual.",
                );
                if report.reduced > 0 {
                    msg.push_str(&format!(
                        "\n\n{} value(s) in the file were past this editor's limits and were \
                         pulled back to them.",
                        report.reduced
                    ));
                }
                self.push_log(
                    LogLevel::Highlight,
                    &format!(
                        "Tune editor: loaded shared adjustment {} (made for {}; {} value(s) held to the limits)",
                        path.display(),
                        adj.software,
                        report.reduced
                    ),
                );
                self.info_popup = Some(("Load shared adjustment".into(), msg));
            }
            Err(e) => self.error_popup = Some(("Load shared adjustment".into(), e.to_string())),
        }
    }

    fn draw_header_banner(&self, ui: &mut egui::Ui) {
        egui::Frame::none()
            .fill(Color32::WHITE)
            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(175, 175, 175)))
            .inner_margin(Margin::symmetric(14.0, 8.0))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.horizontal(|ui| {
                    if let Some((ref tex, aspect)) = self.icon_tex {
                        let h = 44.0_f32;
                        let w = h * aspect;
                        ui.image((tex.id(), Vec2::new(w, h)));
                        ui.add_space(10.0);
                    }
                    if let Some((ref tex, aspect)) = self.wordmark_tex {
                        let h = 42.0_f32;
                        let w = h * aspect;
                        ui.image((tex.id(), Vec2::new(w, h)));
                    } else {
                        ui.label(
                            RichText::new("Open")
                                .size(28.0)
                                .strong()
                                .color(Color32::from_rgb(18, 30, 48)),
                        );
                        ui.label(
                            RichText::new("M3C")
                                .size(28.0)
                                .strong()
                                .color(Color32::from_rgb(0, 112, 243)),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::BOTTOM), |ui| {
                        ui.label(
                            RichText::new("Continental M3C CAN Flasher  •  OpenPort 2.0")
                                .size(11.5)
                                .color(Color32::from_rgb(90, 90, 90)),
                        );
                    });
                });
            });
    }

    fn render_ecu_picker_modal(&mut self, ctx: &egui::Context) {
        if !self.show_ecu_picker {
            return;
        }
        let mut open = true;
        let mut apply_selection = false;
        let mut cancel_clicked = false;
        let mut open_help = false;

        egui::Window::new("Select Vehicle / ECU")
            .collapsible(false)
            .resizable(false)
            .open(&mut open)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.set_min_size(Vec2::new(640.0, 340.0));

                // Tabs + Search bar (exact manual Image 3/4 layout)
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.picker_tab, PickerTab::EcuFid, "  ECU / FID  ");
                    ui.selectable_value(
                        &mut self.picker_tab,
                        PickerTab::MotoExtreme,
                        "  Moto / Extreme  ",
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.add(
                            egui::TextEdit::singleline(&mut self.picker_search)
                                .hint_text("Search ECU / Bike...")
                                .desired_width(180.0),
                        );
                    });
                });
                ui.separator();

                let q = self.picker_search.trim().to_lowercase();
                let chk = |b: bool| if b { "☑" } else { "☐" };

                match self.picker_tab {
                    PickerTab::EcuFid => {
                        egui::Frame::none()
                            .fill(Color32::WHITE)
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(145, 145, 145)))
                            .show(ui, |ui| {
                                // Black table header matching BitBox manual
                                egui::Frame::none()
                                    .fill(Color32::from_rgb(18, 18, 18))
                                    .inner_margin(Margin::symmetric(6.0, 4.0))
                                    .show(ui, |ui| {
                                        ui.horizontal(|ui| {
                                            ui.allocate_ui(Vec2::new(42.0, 16.0), |ui| {
                                                ui.label(RichText::new("FID").color(Color32::WHITE).strong());
                                            });
                                            ui.allocate_ui(Vec2::new(430.0, 16.0), |ui| {
                                                ui.label(RichText::new("ECU Name").color(Color32::WHITE).strong());
                                            });
                                            for col_hdr in ["R", "VR", "W", "CS"] {
                                                ui.allocate_ui(Vec2::new(26.0, 16.0), |ui| {
                                                    ui.label(RichText::new(col_hdr).color(Color32::WHITE).strong());
                                                });
                                            }
                                        });
                                    });

                                egui::ScrollArea::vertical().max_height(225.0).show(ui, |ui| {
                                    let mut last_group = "";
                                    for (idx, fam) in ECU_FAMILIES.iter().enumerate() {
                                        if !q.is_empty()
                                            && !fam.name.to_lowercase().contains(&q)
                                            && !fam.fid.to_string().contains(&q)
                                            && !fam.module_group.to_lowercase().contains(&q)
                                        {
                                            continue;
                                        }
                                        if self.picker_group_by_module && fam.module_group != last_group {
                                            last_group = fam.module_group;
                                            egui::Frame::none()
                                                .fill(Color32::from_rgb(228, 228, 228))
                                                .inner_margin(Margin::symmetric(6.0, 3.0))
                                                .show(ui, |ui| {
                                                    ui.set_min_width(ui.available_width());
                                                    ui.label(RichText::new(fam.module_group).strong().size(12.0));
                                                });
                                        }

                                        let selected = self.picker_temp_ecu_idx == idx;
                                        let row_bg = if selected {
                                            Color32::from_rgb(212, 42, 32)
                                        } else {
                                            Color32::WHITE
                                        };
                                        let txt_col = if selected {
                                            Color32::WHITE
                                        } else if fam.enabled {
                                            Color32::from_rgb(20, 65, 185)
                                        } else {
                                            Color32::from_rgb(145, 145, 145)
                                        };

                                        let resp = egui::Frame::none()
                                            .fill(row_bg)
                                            .inner_margin(Margin::symmetric(6.0, 4.0))
                                            .show(ui, |ui| {
                                                ui.horizontal(|ui| {
                                                    ui.allocate_ui(Vec2::new(42.0, 16.0), |ui| {
                                                        ui.label(RichText::new(format!("{}", fam.fid)).color(txt_col));
                                                    });
                                                    ui.allocate_ui(Vec2::new(430.0, 16.0), |ui| {
                                                        ui.label(RichText::new(fam.name).color(txt_col));
                                                    });
                                                    for flag in [fam.can_read, fam.can_vr, fam.can_write, fam.can_cs] {
                                                        ui.allocate_ui(Vec2::new(26.0, 16.0), |ui| {
                                                            ui.label(RichText::new(chk(flag)).color(txt_col));
                                                        });
                                                    }
                                                });
                                            })
                                            .response
                                            .interact(egui::Sense::click());

                                        if fam.enabled {
                                            if resp.clicked() {
                                                self.picker_temp_ecu_idx = idx;
                                            }
                                            if resp.double_clicked() {
                                                self.picker_temp_ecu_idx = idx;
                                                apply_selection = true;
                                            }
                                        }
                                    }
                                });
                            });
                    }
                    PickerTab::MotoExtreme => {
                        // Brand / Model / Engine 3-pane selector (Image 5, p. 7)
                        ui.columns(2, |cols| {
                            cols[0].label(RichText::new("Brand").strong());
                            egui::Frame::none()
                                .fill(Color32::WHITE)
                                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(145, 145, 145)))
                                .show(&mut cols[0], |ui| {
                                    ui.set_min_height(105.0);
                                    for b in ["KTM", "Husqvarna", "GasGas"] {
                                        if ui.selectable_label(self.picker_brand == b, b).clicked() {
                                            self.picker_brand = b;
                                            self.picker_model_idx = 0;
                                        }
                                    }
                                });

                            cols[1].label(RichText::new("Model").strong());
                            egui::Frame::none()
                                .fill(Color32::WHITE)
                                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(145, 145, 145)))
                                .show(&mut cols[1], |ui| {
                                    ui.set_min_height(105.0);
                                    let models: Vec<(usize, &MotoVehicle)> = MOTO_VEHICLES
                                        .iter()
                                        .enumerate()
                                        .filter(|(_, v)| {
                                            v.brand == self.picker_brand
                                                && (q.is_empty()
                                                    || v.model.to_lowercase().contains(&q)
                                                    || v.engine.to_lowercase().contains(&q))
                                        })
                                        .collect();
                                    for (list_i, (_, v)) in models.iter().enumerate() {
                                        let fam = ECU_FAMILIES[v.ecu_idx];
                                        let lbl = if fam.enabled {
                                            format!("{} ({})", v.model, v.years)
                                        } else {
                                            format!("{} ({}) [M4C — Soon]", v.model, v.years)
                                        };
                                        let txt = RichText::new(lbl).color(if fam.enabled {
                                            Color32::from_rgb(20, 65, 185)
                                        } else {
                                            Color32::from_rgb(145, 145, 145)
                                        });
                                        if ui
                                            .selectable_label(self.picker_model_idx == list_i, txt)
                                            .clicked()
                                        {
                                            self.picker_model_idx = list_i;
                                            if fam.enabled {
                                                self.picker_temp_ecu_idx = v.ecu_idx;
                                            }
                                        }
                                    }
                                });
                        });

                        ui.add_space(6.0);
                        // Bottom details row showing Engine | FID | ECU Type | R VR W CS
                        let matched: Vec<&MotoVehicle> = MOTO_VEHICLES
                            .iter()
                            .filter(|v| {
                                v.brand == self.picker_brand
                                    && (q.is_empty()
                                        || v.model.to_lowercase().contains(&q)
                                        || v.engine.to_lowercase().contains(&q))
                            })
                            .collect();
                        if let Some(v) = matched.get(self.picker_model_idx) {
                            let fam = ECU_FAMILIES[v.ecu_idx];
                            egui::Frame::none()
                                .fill(Color32::WHITE)
                                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(145, 145, 145)))
                                .inner_margin(Margin::same(8.0))
                                .show(ui, |ui| {
                                    ui.set_min_width(ui.available_width());
                                    ui.horizontal(|ui| {
                                        ui.label(RichText::new(format!("{} {}", v.brand, v.model)).strong());
                                        ui.separator();
                                        ui.label(v.engine);
                                        ui.separator();
                                        ui.label(format!("FID {}", fam.fid));
                                        ui.separator();
                                        ui.label(format!(
                                            "R:{} VR:{} W:{} CS:{}",
                                            chk(fam.can_read),
                                            chk(fam.can_vr),
                                            chk(fam.can_write),
                                            chk(fam.can_cs)
                                        ));
                                    });
                                    if !fam.enabled {
                                        ui.label(
                                            RichText::new("Continental M4C (2024+ TBI) support is planned and not enabled yet.")
                                                .small()
                                                .color(Color32::from_rgb(150, 70, 30)),
                                        );
                                    }
                                });
                        }
                    }
                }

                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(
                            ECU_FAMILIES[self.picker_temp_ecu_idx].enabled,
                            egui::Button::new("    OK    "),
                        )
                        .clicked()
                    {
                        apply_selection = true;
                    }
                    if ui.button("  Cancel  ").clicked() {
                        cancel_clicked = true;
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("  Help  ").clicked() {
                            open_help = true;
                        }
                        if self.picker_tab == PickerTab::EcuFid {
                            ui.checkbox(&mut self.picker_group_by_module, "Group by Module");
                        }
                    });
                });
            });

        if apply_selection && ECU_FAMILIES[self.picker_temp_ecu_idx].enabled {
            self.settings.selected_ecu_idx = self.picker_temp_ecu_idx;
            let _ = self.settings.save();
            let fam = ECU_FAMILIES[self.settings.selected_ecu_idx];
            self.push_log(
                LogLevel::Highlight,
                &format!("Selected family: FID {} — {}", fam.fid, fam.name),
            );
            open = false;
        }
        if open_help {
            self.show_help = true;
        }
        if cancel_clicked || !open {
            self.show_ecu_picker = false;
        }
    }
}

impl Drop for OpenM3cApp {
    fn drop(&mut self) {
        let _ = self.tx.send(Cmd::Shutdown);
    }
}

impl eframe::App for OpenM3cApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll_events();
        if self.busy {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        }

        // Closing the window exits the process and would kill the worker thread
        // mid-erase/mid-write, so refuse to close while an ECU operation runs.
        if self.busy && ctx.input(|i| i.viewport().close_requested()) {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.error_popup = Some((
                "ECU Operation In Progress".into(),
                "OpenM3C cannot be closed while an ECU read/write is running. \
                 Interrupting a flash write can permanently brick the ECU."
                    .into(),
            ));
        }

        // Closing the window with values entered in the tune editor but not
        // saved would lose them without a word: ask first.
        if !self.busy && ctx.input(|i| i.viewport().close_requested()) {
            if self.confirm_discard_tune_edits() {
                self.tune_editor = None;
            } else {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            }
        }

        // 1. Black Top Menu Bar (Settings | Logs ▾ | Open .bin | Check / Fix CRC | Tune Editor | Release ECU)
        egui::TopBottomPanel::top("menu_bar")
            .frame(
                egui::Frame::none()
                    .fill(Color32::from_rgb(12, 12, 12))
                    .inner_margin(Margin::symmetric(8.0, 4.0)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    let menu_btn = |ui: &mut egui::Ui, label: &str| {
                        ui.add(
                            egui::Button::new(RichText::new(label).color(Color32::WHITE).size(12.5))
                                .fill(Color32::TRANSPARENT)
                                .stroke(Stroke::NONE),
                        )
                    };
                    if menu_btn(ui, "Settings").clicked() {
                        self.draft_settings = self.settings.clone();
                        self.show_settings = true;
                    }

                    // Logs dropdown menu. A menu button is drawn with the default
                    // (light) button colours, so make it match the flat white-on-black
                    // buttons beside it; the menu's own contents keep the normal style.
                    ui.scope(|ui| {
                        let dark = Color32::from_rgb(52, 52, 52);
                        let w = &mut ui.visuals_mut().widgets;
                        for (state, fill) in [
                            (&mut w.inactive, Color32::TRANSPARENT),
                            (&mut w.hovered, dark),
                            (&mut w.active, dark),
                            (&mut w.open, dark),
                        ] {
                            state.weak_bg_fill = fill;
                            state.bg_fill = fill;
                            state.bg_stroke = Stroke::NONE;
                            state.expansion = 0.0;
                        }
                        // "\u{23F7}" is the down-pointing triangle in egui's built-in font
                        // (the old "\u{25BE}" is not in it and showed as an empty box).
                        ui.menu_button(
                            RichText::new("Logs \u{23F7}").color(Color32::WHITE).size(12.5),
                            |ui| {
                                ui.set_style(ui.ctx().style());
                                if ui.button("Open Logs folder").clicked() {
                                    open_folder_in_os(&logs_dir());
                                    ui.close_menu();
                                }
                                if ui.button("Save log file as...").clicked() {
                                    self.save_log_as();
                                    ui.close_menu();
                                }
                                ui.separator();
                                if ui.button("Clear screen log").clicked() {
                                    self.logs.clear();
                                    ui.close_menu();
                                }
                            },
                        );
                    });

                    if menu_btn(ui, "Open .bin").clicked() && !self.busy {
                        self.prompt_open_bin();
                    }

                    if menu_btn(ui, "Check / Fix CRC").clicked() && !self.busy {
                        self.check_fix_crc_file();
                    }

                    // Works on files, not on the ECU, so it is always available.
                    if menu_btn(ui, "Tune Editor").clicked() && !self.busy {
                        self.prompt_open_tune_editor();
                    }

                    if self.flash_active && !self.busy && menu_btn(ui, "Release ECU").clicked() {
                        let _ = self.tx.send(Cmd::ReleaseSession);
                    }
                });
            });

        // 2. Bottom Status Bar
        egui::TopBottomPanel::bottom("status_bar")
            .frame(
                egui::Frame::none()
                    .fill(Color32::from_rgb(196, 196, 196))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(155, 155, 155)))
                    .inner_margin(Margin::symmetric(10.0, 5.0)),
            )
            .show(ctx, |ui| {
                let (dev_label, _) = self.selected_backend();
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("Selected device: {}", dev_label))
                            .size(12.0)
                            .color(Color32::from_rgb(55, 55, 55)),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let mode_txt = if self.flash_active {
                            "State: FLASH MODE"
                        } else if self.busy {
                            "State: BUSY"
                        } else {
                            "State: Ready"
                        };
                        ui.label(
                            RichText::new(mode_txt)
                                .size(12.0)
                                .color(if self.flash_active {
                                    Color32::from_rgb(195, 35, 30)
                                } else {
                                    Color32::from_rgb(55, 55, 55)
                                }),
                        );
                        if let Some(v) = self.vbatt {
                            ui.separator();
                            ui.label(
                                RichText::new(format!("VBATT: {:.1}V", v))
                                    .size(12.0)
                                    .color(Color32::from_rgb(45, 45, 45)),
                            );
                        }
                    });
                });
            });

        // 3. Central Panel
        egui::CentralPanel::default()
            .frame(
                egui::Frame::none()
                    .fill(Color32::from_rgb(208, 208, 208))
                    .inner_margin(Margin::same(0.0)),
            )
            .show(ctx, |ui| {
                self.draw_header_banner(ui);

                egui::Frame::none()
                    .inner_margin(Margin::same(10.0))
                    .show(ui, |ui| {
                        // Top Row: Select Vehicle/ECU button + active family display
                        let active_fam = ECU_FAMILIES[self.settings.selected_ecu_idx];
                        ui.horizontal(|ui| {
                            if ui
                                .add_enabled(
                                    !self.busy,
                                    egui::Button::new("Select Vehicle / ECU     >")
                                        .min_size(Vec2::new(226.0, 28.0)),
                                )
                                .clicked()
                            {
                                self.picker_temp_ecu_idx = self.settings.selected_ecu_idx;
                                self.show_ecu_picker = true;
                            }
                            ui.add_space(4.0);
                            egui::Frame::none()
                                .fill(Color32::from_rgb(218, 218, 218))
                                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(145, 145, 145)))
                                .inner_margin(Margin::symmetric(8.0, 5.0))
                                .show(ui, |ui| {
                                    ui.set_min_size(Vec2::new(ui.available_width(), 18.0));
                                    ui.centered_and_justified(|ui| {
                                        ui.label(
                                            RichText::new(format!(
                                                "FID {}: {}",
                                                active_fam.fid, active_fam.name
                                            ))
                                            .size(12.2)
                                            .color(Color32::from_rgb(25, 25, 25)),
                                        );
                                    });
                                });
                        });

                        ui.add_space(6.0);

                        // ECU 4-Byte Security Key Bar (enter/save key + open/save .bin)
                        egui::Frame::none()
                            .fill(Color32::from_rgb(226, 226, 226))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(145, 145, 145)))
                            .inner_margin(Margin::symmetric(8.0, 5.0))
                            .show(ui, |ui| {
                                ui.set_min_width(ui.available_width());
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new("ECU Key (4-byte):")
                                            .size(12.2)
                                            .strong()
                                            .color(Color32::from_rgb(25, 25, 25)),
                                    );
                                    let key_resp = ui.add_enabled(
                                        !self.busy,
                                        egui::TextEdit::singleline(&mut self.key_input)
                                            .font(egui::TextStyle::Monospace)
                                            .hint_text("XX XX XX XX")
                                            .desired_width(106.0),
                                    );
                                    if key_resp.changed() {
                                        // If user manually edits the key away from the opened .bin's key,
                                        // detach active_seed so their manual 4-byte key applies cleanly.
                                        let typed = parse_bytes4(&self.key_input);
                                        if let Some(ref ob) = self.opened_bin {
                                            if ob.key != typed {
                                                self.active_seed = None;
                                            }
                                        }
                                        self.sync_keys_to_worker();
                                    }

                                    let key_valid = parse_bytes4(&self.key_input).is_some();
                                    if ui
                                        .add_enabled(
                                            !self.busy && key_valid,
                                            egui::Button::new("Save Key")
                                                .min_size(Vec2::new(72.0, 22.0)),
                                        )
                                        .clicked()
                                    {
                                        self.save_current_key();
                                    }

                                    ui.separator();

                                    if ui
                                        .add_enabled(
                                            !self.busy,
                                            egui::Button::new("Open .bin...")
                                                .min_size(Vec2::new(78.0, 22.0)),
                                        )
                                        .clicked()
                                    {
                                        self.prompt_open_bin();
                                    }
                                    if ui
                                        .add_enabled(
                                            !self.busy && self.opened_bin.is_some(),
                                            egui::Button::new("Save .bin...")
                                                .min_size(Vec2::new(76.0, 22.0)),
                                        )
                                        .clicked()
                                    {
                                        self.prompt_save_opened_bin();
                                    }

                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        let (status_txt, status_col) = if self.key_input.trim().is_empty() {
                                            (
                                                "No key entered".to_string(),
                                                Color32::from_rgb(95, 95, 95),
                                            )
                                        } else if !key_valid {
                                            (
                                                "● Invalid (4 hex bytes)".to_string(),
                                                Color32::from_rgb(205, 25, 25),
                                            )
                                        } else if let Some(ref ob) = self.opened_bin {
                                            if ob.bin_unsaved {
                                                (
                                                    "● Unsaved (New .bin)".to_string(),
                                                    Color32::from_rgb(205, 25, 25),
                                                )
                                            } else if !self.is_current_key_saved() {
                                                (
                                                    "● Unsaved".to_string(),
                                                    Color32::from_rgb(205, 25, 25),
                                                )
                                            } else {
                                                (
                                                    "● Saved".to_string(),
                                                    Color32::from_rgb(20, 135, 50),
                                                )
                                            }
                                        } else if !self.is_current_key_saved() {
                                            (
                                                "● Unsaved".to_string(),
                                                Color32::from_rgb(205, 25, 25),
                                            )
                                        } else {
                                            (
                                                "● Saved".to_string(),
                                                Color32::from_rgb(20, 135, 50),
                                            )
                                        };
                                        ui.label(
                                            RichText::new(status_txt)
                                                .size(12.0)
                                                .strong()
                                                .color(status_col),
                                        );
                                    });
                                });

                                if let Some(ref ob) = self.opened_bin {
                                    ui.add_space(3.0);
                                    ui.horizontal(|ui| {
                                        let seed_txt = ob
                                            .seed
                                            .map(format_bytes4)
                                            .unwrap_or_else(|| "N/A".into());
                                        let key_txt = ob
                                            .key
                                            .map(format_bytes4)
                                            .unwrap_or_else(|| "N/A".into());
                                        ui.label(
                                            RichText::new(format!(
                                                "Loaded .bin: {}   |   VIN: {}   |   Seed: {}   |   Key: {}",
                                                ob.filename, ob.vin, seed_txt, key_txt
                                            ))
                                            .size(11.3)
                                            .color(Color32::from_rgb(55, 55, 65)),
                                        );
                                    });
                                }
                            });

                        ui.add_space(6.0);
                        ui.separator();
                        ui.add_space(6.0);

                        // Main Two-Column Area
                        let main_height = (ui.available_height() - 36.0).max(240.0);
                        ui.horizontal_top(|ui| {
                            // LEFT COLUMN: Action buttons
                            ui.allocate_ui(Vec2::new(226.0, main_height), |ui| {
                                // Centre-aligned column: a button's label follows the
                                // layout's alignment, so a plain vertical layout puts the
                                // labels of the wide buttons at the left edge.
                                ui.with_layout(Layout::top_down(Align::Center), |ui| {
                                    let (_, backend) = self.selected_backend();
                                    let btn_h = 28.0;

                                    if ui
                                        .add_enabled(
                                            !self.busy,
                                            egui::Button::new("Identify")
                                                .min_size(Vec2::new(226.0, btn_h)),
                                        )
                                        .clicked()
                                    {
                                        let _ = self.tx.send(Cmd::Identify(backend.clone()));
                                    }
                                    ui.add_space(5.0);

                                    ui.horizontal(|ui| {
                                        if ui
                                            .add_enabled(
                                                !self.busy,
                                                egui::Button::new("Read")
                                                    .min_size(Vec2::new(109.0, btn_h)),
                                            )
                                            .clicked()
                                        {
                                            self.busy = true;
                                            let _ = self.tx.send(Cmd::ReadFlash(backend.clone()));
                                        }
                                        ui.add_space(2.0);
                                        if ui
                                            .add_enabled(
                                                !self.busy,
                                                egui::Button::new("Write")
                                                    .min_size(Vec2::new(109.0, btn_h)),
                                            )
                                            .clicked()
                                        {
                                            self.prompt_write_file();
                                        }
                                    });
                                    ui.add_space(5.0);

                                    if ui
                                        .add(
                                            egui::Button::new("Help")
                                                .min_size(Vec2::new(226.0, btn_h)),
                                        )
                                        .clicked()
                                    {
                                        self.show_help = true;
                                    }
                                });
                            });

                            ui.add_space(8.0);

                            // RIGHT COLUMN: White Log Console with Right-Click Context Menu
                            let mut ctx_save_log = false;
                            let mut ctx_copy_log = false;
                            let mut ctx_open_folder = false;

                            let log_frame = egui::Frame::none()
                                .fill(Color32::WHITE)
                                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(130, 130, 130)))
                                .inner_margin(Margin::same(8.0))
                                .show(ui, |ui| {
                                    ui.set_min_size(Vec2::new(
                                        ui.available_width(),
                                        main_height - 16.0,
                                    ));
                                    egui::ScrollArea::vertical()
                                        .max_height(main_height - 16.0)
                                        .stick_to_bottom(true)
                                        .show(ui, |ui| {
                                            ui.set_min_width(ui.available_width());
                                            // The log sits inside a horizontal row, and a
                                            // scroll area inherits that direction. Without
                                            // this, every entry lands on one line.
                                            ui.vertical(|ui| {
                                            for line in &self.logs {
                                                if line.text.is_empty() {
                                                    // Blank separator line between groups.
                                                    ui.add_space(12.5);
                                                    continue;
                                                }
                                                let col = match line.level {
                                                    LogLevel::Info => Color32::from_rgb(20, 20, 20),
                                                    LogLevel::Highlight => {
                                                        Color32::from_rgb(20, 50, 215)
                                                    }
                                                    LogLevel::Success => {
                                                        Color32::from_rgb(20, 135, 50)
                                                    }
                                                    LogLevel::Error => {
                                                        Color32::from_rgb(205, 30, 25)
                                                    }
                                                    LogLevel::Data => {
                                                        Color32::from_rgb(20, 50, 215)
                                                    }
                                                };
                                                let mut text = RichText::new(&line.text)
                                                    .size(12.5)
                                                    .color(col);
                                                if line.level == LogLevel::Data {
                                                    text = text.monospace();
                                                }
                                                ui.label(text);
                                            }
                                            });
                                        });
                                });

                            log_frame.response.context_menu(|ui| {
                                if ui.button("Save log as...").clicked() {
                                    ctx_save_log = true;
                                    ui.close_menu();
                                }
                                if ui.button("Copy log to clipboard").clicked() {
                                    ctx_copy_log = true;
                                    ui.close_menu();
                                }
                                ui.separator();
                                if ui.button("Open Logs folder").clicked() {
                                    ctx_open_folder = true;
                                    ui.close_menu();
                                }
                            });

                            if ctx_save_log {
                                self.save_log_as();
                            }
                            if ctx_copy_log {
                                let all: String = self
                                    .logs
                                    .iter()
                                    .map(|l| l.text.as_str())
                                    .collect::<Vec<_>>()
                                    .join("\n");
                                ctx.copy_text(all);
                                self.push_log(LogLevel::Info, "Copied log text to clipboard.");
                            }
                            if ctx_open_folder {
                                open_folder_in_os(&logs_dir());
                            }
                        });

                        ui.add_space(8.0);

                        // Full-Width Progress Bar
                        let pct = self.progress * 100.0;
                        let pb = egui::ProgressBar::new(self.progress)
                            .desired_height(22.0)
                            .fill(Color32::from_rgb(56, 155, 225))
                            .text(
                                RichText::new(format!("{:.1}%", pct))
                                    .color(Color32::from_rgb(20, 20, 20)),
                            );
                        ui.add(pb);
                    });
            });

        // First-Run Device Prompt (manual p. 3, Image 1)
        if self.show_first_run_prompt {
            egui::Window::new("OpenM3C — First Run Setup")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.set_min_width(360.0);
                    ui.label("J2534 / CAN device not configured yet. Do you want to set your device now?");
                    ui.add_space(12.0);
                    ui.horizontal(|ui| {
                        if ui.button("    Yes    ").clicked() {
                            self.show_first_run_prompt = false;
                            self.draft_settings = self.settings.clone();
                            self.show_settings = true;
                        }
                        if ui.button("    No    ").clicked() {
                            self.show_first_run_prompt = false;
                        }
                    });
                });
        }

        // Settings Modal (manual p. 4, Image 2: Device + Filename options + Apply/Cancel)
        if self.show_settings {
            let mut open = true;
            let mut apply_clicked = false;
            let mut cancel_clicked = false;
            egui::Window::new("Settings")
                .collapsible(false)
                .resizable(false)
                .open(&mut open)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.set_min_width(410.0);
                    ui.label(RichText::new("Devices:").strong());
                    let opts = Self::backend_options();
                    if self.draft_settings.backend_idx >= opts.len() {
                        self.draft_settings.backend_idx = 0;
                    }
                    egui::ComboBox::from_id_salt("settings_device_combo")
                        .selected_text(opts[self.draft_settings.backend_idx].0)
                        .width(380.0)
                        .show_ui(ui, |ui| {
                            for (i, (lbl, _)) in opts.iter().enumerate() {
                                ui.selectable_value(&mut self.draft_settings.backend_idx, i, *lbl);
                            }
                        });


                    ui.add_space(10.0);
                    ui.separator();
                    ui.add_space(6.0);
                    ui.label(RichText::new("Options:").strong());
                    ui.checkbox(
                        &mut self.draft_settings.add_vin_to_filename,
                        "Filename: Add VIN to filename",
                    );
                    ui.checkbox(
                        &mut self.draft_settings.add_datetime_to_filename,
                        "Filename: Add date/time to filename",
                    );
                    ui.checkbox(
                        &mut self.draft_settings.show_keys_in_log,
                        "Show 4-byte ECU keys in logs and CAN traces (keep off before sharing logs)",
                    );

                    ui.add_space(12.0);
                    ui.horizontal(|ui| {
                        if ui.button("   Apply   ").clicked() {
                            apply_clicked = true;
                        }
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if ui.button("  Cancel  ").clicked() {
                                cancel_clicked = true;
                            }
                        });
                    });
                });

            if apply_clicked {
                self.draft_settings.device_configured = true;
                self.settings = self.draft_settings.clone();
                self.sync_keys_to_worker();
                match self.settings.save() {
                    Ok(()) => {
                        let (lbl, _) = self.selected_backend();
                        self.push_log(
                            LogLevel::Highlight,
                            &format!("Settings saved. Selected device: {}", lbl),
                        );
                    }
                    Err(e) => {
                        self.push_log(LogLevel::Error, &format!("Could not save settings: {}", e));
                    }
                }
                self.show_settings = false;
            } else if cancel_clicked || !open {
                self.show_settings = false;
            }
        }

        // Enhanced Select Vehicle / ECU Modal
        self.render_ecu_picker_modal(ctx);

        // Help / Pinout Modal
        if self.show_help {
            let mut open = true;
            egui::Window::new("OpenM3C Help & Pinout")
                .collapsible(false)
                .resizable(false)
                .open(&mut open)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.set_min_width(450.0);
                    ui.label(RichText::new("Continental M3C Bench / OBD-II Wiring (500 kbps CAN)").strong());
                    ui.label("• CAN-H : ECU Pin B1  <->  OpenPort OBD-II Pin 6");
                    ui.label("• CAN-L : ECU Pin C1  <->  OpenPort OBD-II Pin 14");
                    ui.label("• +12V  : ECU Pin A4 & B4  <->  OpenPort Pin 16 (+12V supply)");
                    ui.label("• GND   : ECU Pin M4  <->  OpenPort Pin 4 & 5 (GND)");
                    ui.add_space(8.0);
                    ui.label(RichText::new("Recommended Workflow").strong());
                    ui.label("1. Click 'Identify' to verify communication (safe, read-only).");
                    ui.label("2. Click 'Read' to save a full 256 KB stock backup before modifying anything.");
                    ui.label("3. Edit your .bin in TunerPro (on Write, any CRC-16 repair is shown for you to confirm).");
                    ui.label("4. Connect a stable 12V+ battery charger before clicking 'Write' (writes are refused below 12.0 V).");
                    ui.label("5. After finishing, cycle ignition OFF for 5s, then ON.");
                    ui.add_space(8.0);
                    ui.label(RichText::new("Logs & Settings").strong());
                    ui.label("• Every session is automatically logged in the 'logs' folder.");
                    ui.label("• Right-click inside the log window to save or copy the current log.");
                    ui.add_space(8.0);
                    if ui.button("Close").clicked() {
                        self.show_help = false;
                    }
                });
            if !open {
                self.show_help = false;
            }
        }

        // Write Confirmation Modal
        let mut start_write: Option<(Vec<u8>, WriteOptions, Option<SeedKey>)> = None;
        let mut cancel_write = false;
        let busy = self.busy;
        let vbatt = self.vbatt;
        let min_v = DEFAULT_MIN_VBATT_MV as f32 / 1000.0;
        if let Some(ref mut pw) = self.pending_write {
            let red = Color32::from_rgb(195, 30, 25);
            egui::Window::new("⚠ Confirm ECU Flash Write (256 KB)")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.set_min_width(460.0);
                    ui.label(format!("File: {}", pw.path_label));
                    ui.label(format!("File VIN: {}", pw.file_vin));
                    ui.label(format!("Checksum: {}", pw.crc_status));
                    if pw.crc_header_count != EXPECTED_CRC_HEADERS {
                        ui.label(
                            RichText::new(format!(
                                "Warning: {} CRC header(s) found; stock M3C images have {}. Check this file came from an M3C ECU.",
                                pw.crc_header_count, EXPECTED_CRC_HEADERS
                            ))
                            .color(red),
                        );
                    }
                    if !pw.crc_fixes.is_empty() {
                        ui.add_space(4.0);
                        for f in &pw.crc_fixes {
                            ui.monospace(format!(
                                "  CRC @ 0x{:05X}: {:04X} -> {:04X}",
                                f.crc_offset, f.old_crc, f.new_crc
                            ));
                        }
                        ui.checkbox(
                            &mut pw.crc_ack,
                            "I edited this file on purpose and want these checksums rewritten. (A file that was not edited should not have bad checksums: it may be damaged.)",
                        );
                    }
                    ui.add_space(6.0);
                    match vbatt {
                        Some(v) if v < min_v => {
                            ui.label(
                                RichText::new(format!(
                                    "Supply voltage {:.1} V is below {:.1} V: the write will be refused. Connect a charger.",
                                    v, min_v
                                ))
                                .color(red)
                                .strong(),
                            );
                        }
                        Some(v) => {
                            ui.label(format!("Supply voltage: {:.1} V", v));
                        }
                        None => {
                            ui.label("Supply voltage: not reported by this adapter — check it yourself.");
                        }
                    }
                    ui.add_space(4.0);
                    ui.checkbox(
                        &mut pw.include_boot,
                        "Rewrite boot code (not needed for map edits)",
                    );
                    if pw.include_boot {
                        ui.label(
                            RichText::new(
                                "Section 2 holds the boot code. If power or USB drops while it is being rewritten, only a BDM programmer can recover the ECU.",
                            )
                            .color(red),
                        );
                    } else {
                        ui.label(
                            RichText::new("The boot code (Section 2) will be compared with the ECU first and skipped if unchanged.")
                                .size(11.5),
                        );
                    }
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(
                            "Keep a stable 12V+ charger/bench supply connected. The write is followed by a full read-back to verify it. Do NOT interrupt power or unplug USB!",
                        )
                        .color(red),
                    );
                    ui.add_space(6.0);
                    ui.checkbox(
                        &mut pw.confirmed,
                        "I confirm stable 12V+ power and want to write this image to the ECU.",
                    );
                    ui.add_space(8.0);
                    let can_start = pw.confirmed && (pw.crc_fixes.is_empty() || pw.crc_ack) && !busy;
                    ui.horizontal(|ui| {
                        if ui.button("Cancel").clicked() {
                            cancel_write = true;
                        }
                        if ui
                            .add_enabled(
                                can_start,
                                egui::Button::new(
                                    RichText::new("Start Flash")
                                        .color(Color32::from_rgb(200, 30, 25))
                                        .strong(),
                                ),
                            )
                            .clicked()
                        {
                            let opts = WriteOptions {
                                include_boot_section: pw.include_boot,
                                ..WriteOptions::default()
                            };
                            start_write = Some((pw.image.clone(), opts, pw.file_key));
                            cancel_write = true;
                        }
                        if busy {
                            ui.label("Waiting for the current operation to finish...");
                        }
                    });
                });
        }
        if let Some((img, opts, file_key)) = start_write {
            let (_, backend) = self.selected_backend();
            // Mark busy now (not when the worker's Busy event arrives) so the
            // buttons and the close-guard are locked from the first frame.
            self.busy = true;
            let _ = self.tx.send(Cmd::WriteFlash {
                backend,
                image: img,
                opts,
                file_key,
            });
        }
        if cancel_write {
            self.pending_write = None;
        }

        // Tune Editor
        self.render_tune_editor(ctx);

        // Info (result) Popup
        let mut close_info = false;
        if let Some((ref title, ref msg)) = self.info_popup {
            egui::Window::new(title.as_str())
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.set_min_width(380.0);
                    ui.label(
                        RichText::new(msg)
                            .size(13.0)
                            .color(Color32::from_rgb(20, 20, 20)),
                    );
                    ui.add_space(12.0);
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("    OK    ").clicked() {
                            close_info = true;
                        }
                    });
                });
        }
        if close_info {
            self.info_popup = None;
        }

        // Error Message Popup
        let mut close_err = false;
        if let Some((ref title, ref msg)) = self.error_popup {
            egui::Window::new(format!("⚠ {}", title))
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.set_min_width(380.0);
                    ui.label(
                        RichText::new(msg)
                            .size(13.0)
                            .color(Color32::from_rgb(185, 25, 20)),
                    );
                    ui.add_space(12.0);
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("    OK    ").clicked() {
                            close_err = true;
                        }
                    });
                });
        }
        if close_err {
            self.error_popup = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v01_settings(backend_idx: usize) -> AppSettings {
        // A 0.1 settings file: no version, old serial fields (ignored now)
        let json = format!(
            r#"{{"device_configured":true,"backend_idx":{},"serial_port":"COM3",
                "socketcan_iface":"can0","add_vin_to_filename":true,
                "add_datetime_to_filename":true,"selected_ecu_idx":0}}"#,
            backend_idx
        );
        let mut s: AppSettings = serde_json::from_str(&json).unwrap();
        s.migrate();
        s
    }

    #[test]
    fn v01_device_choices_map_to_new_list() {
        assert_eq!(v01_settings(0).backend_idx, 0); // J2534 stays J2534
        assert_eq!(v01_settings(1).backend_idx, 0); // removed serial -> J2534
        assert_eq!(v01_settings(2).backend_idx, 1); // Simulator stays Simulator
        assert_eq!(v01_settings(2).settings_version, SETTINGS_VERSION);
        assert!(!v01_settings(0).show_keys_in_log);
    }

    #[test]
    fn current_settings_are_not_remapped() {
        let mut s = AppSettings::new_default();
        s.backend_idx = 1;
        s.migrate();
        assert_eq!(s.backend_idx, 1);
    }

    #[test]
    fn crc_check_reports_valid_file_unchanged() {
        let mut img = m3c_core::sample::synthetic_image();
        let orig = img.clone();
        match crc_check(&mut img).unwrap() {
            CrcCheck::Valid { headers } => assert_eq!(headers, 1),
            other => panic!("expected Valid, got {:?}", other),
        }
        assert_eq!(img, orig);
    }

    #[test]
    fn crc_check_reports_each_fixed_header() {
        let mut img = m3c_core::sample::synthetic_image();
        img[0x10] ^= 0xFF;
        match crc_check(&mut img).unwrap() {
            CrcCheck::Fixed { headers, fixes } => {
                assert_eq!(headers, 1);
                assert_eq!(fixes.len(), 1);
                assert_eq!(fixes[0].crc_offset, m3c_core::sample::SAMPLE_CRC_OFFSET);
            }
            other => panic!("expected Fixed, got {:?}", other),
        }
        assert!(verify_checksums(&img).unwrap().all_valid);
    }

    #[test]
    fn editor_refusal_names_the_verified_software() {
        let e = M3cError::NotEditable("ECU software 'KM557EU2125105' has not been verified for editing".into());
        let text = editor_refusal_text(&e);
        assert!(text.starts_with("ECU software 'KM557EU2125105' has not been verified for editing."));
        assert!(text.contains(verified_software_list()));
        assert!(text.contains("can still be written to an ECU"));
        // Other errors (a file that cannot be read, say) are shown as they are.
        let io = M3cError::Io(std::io::Error::other("disk gone"));
        assert_eq!(editor_refusal_text(&io), "I/O error: disk gone");
    }

    /// The Detailed view draws without a display in each of its modes, with
    /// a block selected and a cell standing apart, and changes nothing.
    #[test]
    fn detailed_view_draws_headless() {
        let session = EditSession {
            opened_path: PathBuf::from("ORIG_BIKE.bin"),
            base_path: PathBuf::from("ORIG_BIKE.bin"),
            base: vec![0u8; M3C_FLASH_SIZE],
            software: m3c_core::maps::EcuSoftware::Sw2021Plus,
            readjusting: false,
            stock_maps: true,
            grids: Default::default(),
            cells: Default::default(),
            range: LimitRange::Standard,
        };
        let mut ed = TuneEditorUi::new(session);
        assert!(!ed.has_unsaved_changes());
        let slot = Channel::Ignition.grid_index(1);
        let mut cells = CellGrid::zero(20, 30);
        cells.set(3, 4, -9.0);
        cells.set(10, 10, 2.5);
        ed.session.cells[slot] = Some(cells.clone());
        ed.cell_rpm[Channel::Ignition.index()] = Some((0..30).map(|i| 1000.0 + 345.0 * i as f32).collect());
        ed.cell_load[Channel::Ignition.index()] = Some((0..20).map(|i| 19.0 * i as f32).collect());
        ed.channel = Channel::Ignition;
        ed.map = 1;
        ed.selection = Some(((2, 3), (4, 6)));
        ed.selection_slot = slot;
        // A map with cell values counts as changed, and as having values.
        assert!(ed.has_unsaved_changes());
        assert!(ed.session.map_has_values(Channel::Ignition, 1));
        assert!(!ed.session.map_has_values(Channel::Ignition, 0));
        assert_eq!(
            ed.selected_rect(slot),
            Some(CellRect { load0: 2, rpm0: 3, load1: 4, rpm1: 6 })
        );
        assert_eq!(ed.selected_rect(0), None);
        let ctx = egui::Context::default();
        for show in [CellShow::Adjustment, CellShow::Result, CellShow::Stock] {
            ed.cell_show = show;
            let mut action = EditorAction::Close;
            let out = ctx.run(egui::RawInput::default(), |ctx| {
                action = draw_tune_editor(ctx, &mut ed);
            });
            assert_eq!(action, EditorAction::None, "{show:?}");
            assert!(!out.shapes.is_empty());
        }
        assert_eq!(ed.session.cells[slot].as_ref(), Some(&cells));
        // The first time the grid is shown the program window is asked to
        // grow to show all of it: 30 columns and 20 rows need 1344 by 854
        // points. It is asked once, not every frame.
        let sizes = |out: &egui::FullOutput| -> Vec<Vec2> {
            out.viewport_output
                .values()
                .flat_map(|v| v.commands.iter())
                .filter_map(|c| match c {
                    egui::ViewportCommand::InnerSize(s) => Some(*s),
                    _ => None,
                })
                .collect()
        };
        let small = || egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, Vec2::new(800.0, 610.0))),
            ..Default::default()
        };
        ed.auto_sized = None;
        let ctx = egui::Context::default();
        let first = ctx.run(small(), |ctx| {
            draw_tune_editor(ctx, &mut ed);
        });
        assert_eq!(sizes(&first), vec![Vec2::new(1344.0, 854.0)]);
        let second = ctx.run(small(), |ctx| {
            draw_tune_editor(ctx, &mut ed);
        });
        assert!(sizes(&second).is_empty());
        // A window that is already large enough is left alone, and one on a
        // small monitor is only taken as far as the monitor allows.
        let ctx = egui::Context::default();
        let none = ctx.run(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    Vec2::new(1600.0, 1000.0),
                )),
                ..Default::default()
            },
            |ctx| grow_window_to(ctx, Vec2::new(1344.0, 848.0)),
        );
        assert!(sizes(&none).is_empty());
        let ctx = egui::Context::default();
        let mut input = small();
        input.viewports.entry(egui::ViewportId::ROOT).or_default().monitor_size =
            Some(Vec2::new(1280.0, 800.0));
        let capped = ctx.run(input, |ctx| grow_window_to(ctx, Vec2::new(1344.0, 848.0)));
        assert_eq!(sizes(&capped), vec![Vec2::new(1260.0, 720.0)]);
        let ctx = egui::Context::default();
        let mut input = small();
        input.viewports.entry(egui::ViewportId::ROOT).or_default().maximized = Some(true);
        let maxed = ctx.run(input, |ctx| grow_window_to(ctx, Vec2::new(1344.0, 848.0)));
        assert!(sizes(&maxed).is_empty());
        // The window with the largest grid (ignition, 30 by 20) fits the
        // program's default and smallest window sizes: the grid scrolls.
        for (w, h) in [(800.0, 610.0), (740.0, 520.0), (1600.0, 1000.0)] {
            let ctx = egui::Context::default();
            let input = || egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, Vec2::new(w, h))),
                ..Default::default()
            };
            for _ in 0..3 {
                let _ = ctx.run(input(), |ctx| {
                    draw_tune_editor(ctx, &mut ed);
                });
            }
            let rect = ctx
                .memory(|m| m.area_rect(egui::Id::new("Tune Editor")))
                .expect("the editor window");
            println!("screen {w}x{h}: editor window {}x{}", rect.width(), rect.height());
            assert!(rect.width() <= w && rect.height() <= h, "{rect:?} in {w}x{h}");
            // On a wide screen all thirty columns are on show.
            assert!(w < 1500.0 || rect.width() > 1258.0);
        }
        assert!(detailed_spike_summary(&ed.session).contains("Ignition Map 2: 5 cell(s)"));
        // The information panel: nothing for a file that is not verified
        // software; for one that is, the values and what differs from factory.
        assert!(file_info_lines(&vec![0u8; M3C_FLASH_SIZE]).is_empty());
        let mut img = vec![0u8; M3C_FLASH_SIZE];
        img[0x68F0..0x68FE].copy_from_slice(b"KM557EU2125103");
        img[0xAE19..0xAE1C].copy_from_slice(&[127, 133, 130]);
        for off in [0xAD83, 0xAD87, 0xAD9C, 0xADAE] {
            img[off..off + 2].copy_from_slice(&11000u16.to_be_bytes());
        }
        img[0xADF1] = 50;
        img[0xADF2..0xADF4].copy_from_slice(&65280u16.to_be_bytes());
        img[0x3A04E..0x3A050].copy_from_slice(&3697u16.to_be_bytes());
        img[0x3A03A..0x3A03C].copy_from_slice(&(0xFFFF - 3697u16).to_be_bytes());
        let lines = file_info_lines(&img);
        assert_eq!(lines.len(), 5);
        assert_eq!(lines[0], ("This file (not editable)".into(), false));
        assert_eq!(lines[1], ("Engine hours: 61.6".into(), false));
        assert_eq!(lines[2], ("Rev limit: 11000 RPM".into(), false));
        assert_eq!(
            lines[3],
            ("Fan: on 93 \u{00B0}C, off 87 \u{00B0}C (factory 90 / 85)".into(), true)
        );
        assert_eq!(
            lines[4],
            ("Cold-start oil: 255 cc/h below 10 \u{00B0}C".into(), false)
        );
        img[0x3A03A] ^= 1; // the record no longer checks out
        assert!(file_info_lines(&img)[1].0.ends_with("not recorded in this file"));
        ed.info_lines = lines;

        // The limits line comes from the range's table, and the expert range
        // draws with its warning line.
        let standard = ignition_limits_text(LimitRange::Standard);
        assert!(standard.contains("-26\u{00B0} retard") && standard.contains("5250: +10\u{00B0}"));
        assert!(standard.contains("7000: +14\u{00B0}") && standard.contains("9250: +3\u{00B0}"));
        assert!(!standard.contains("+21"));
        assert!(ignition_limits_text(LimitRange::Expert).contains("6000: +21\u{00B0}"));
        ed.session.set_range(LimitRange::Expert);
        assert!(ed.has_unsaved_changes());
        let ctx = egui::Context::default();
        let out = ctx.run(egui::RawInput::default(), |ctx| {
            draw_tune_editor(ctx, &mut ed);
        });
        assert!(!out.shapes.is_empty());
        assert_eq!(ed.session.range, LimitRange::Expert);
        // With the information panel and the expert line both showing, the
        // window still fits the smallest program window.
        let ctx = egui::Context::default();
        for _ in 0..3 {
            let _ = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        Vec2::new(740.0, 520.0),
                    )),
                    ..Default::default()
                },
                |ctx| {
                    draw_tune_editor(ctx, &mut ed);
                },
            );
        }
        let rect = ctx
            .memory(|m| m.area_rect(egui::Id::new("Tune Editor")))
            .expect("the editor window");
        println!("with panel and expert line, 740x520: {}x{}", rect.width(), rect.height());
        assert!(rect.width() <= 740.0 && rect.height() <= 520.0, "{rect:?}");
        assert!(EXPERT_RANGE_WARNING.contains("21 degrees") && EXPERT_RANGE_WARNING.contains("-28 %"));
        assert_eq!(format_cell_adjustment(0.0), "0");
        assert_eq!(format_cell_adjustment(3.0), "+3");
        assert_eq!(format_cell_adjustment(-2.4), "-2.4");
        assert_eq!(format_map_value(Channel::Fuel, 0.8711), "0.87");
        assert_eq!(format_map_value(Channel::Ignition, 16.875), "16.9");
    }

    /// The editor window lays out and draws without a display, for every
    /// channel, whether or not the starting tune's axes can be shown.
    #[test]
    fn tune_editor_window_draws_headless() {
        let session = EditSession {
            opened_path: PathBuf::from("EDIT_ORIG_BIKE.bin"),
            base_path: PathBuf::from("ORIG_BIKE.bin"),
            base: vec![0u8; M3C_FLASH_SIZE],
            software: m3c_core::maps::EcuSoftware::Sw2021Plus,
            readjusting: true,
            stock_maps: false,
            grids: Default::default(),
            cells: Default::default(),
            range: LimitRange::Standard,
        };
        let mut ed = TuneEditorUi::new(session);
        ed.session.grids[Channel::Fuel.grid_index(0)].adj[4][4] = 5.0;
        ed.session.grids[Channel::Ignition.grid_index(1)].adj[0][0] = -1.0;
        ed.row_values[Channel::Fuel.index()] = Some(vec![0.0, 18.0, 36.0, 54.0, 72.0]);
        ed.row_values[Channel::Oil.index()] = Some(vec![25.0, 45.0, 65.0, 100.0, 155.0, 360.0]);
        ed.col_values[Channel::Oil.index()] =
            Some(vec![1792.0, 3008.0, 4544.0, 4992.0, 5504.0, 7488.0, 9024.0, 9984.0]);
        ed.session.grids[Channel::Oil.grid_index(0)].adj[5][7] = 110.0;
        assert_eq!(map_name(Channel::Fuel, 1), "Fuel Map 2");
        assert_eq!(map_name(Channel::Oil, 0), "Oil");
        let ctx = egui::Context::default();
        for (ch, map) in GRID_SLOTS {
            ed.channel = ch;
            ed.map = map;
            let mut action = EditorAction::Close;
            let out = ctx.run(egui::RawInput::default(), |ctx| {
                action = draw_tune_editor(ctx, &mut ed);
            });
            assert_eq!(action, EditorAction::None, "{ch:?}");
            assert!(!out.shapes.is_empty(), "{ch:?} drew nothing");
        }
        // Drawing does not disturb the values.
        assert_eq!(ed.session.grids[Channel::Fuel.grid_index(0)].adj[4][4], 5.0);
        assert_eq!(ed.session.grids[Channel::Ignition.grid_index(1)].adj[0][0], -1.0);
        assert!(!ed.session.grids[Channel::Fuel.grid_index(1)].any_nonzero());
        // Map 2 stays selected when Oil is shown, but Oil has only one map.
        ed.channel = Channel::Oil;
        ed.map = 1;
        assert_eq!(ed.shown_map(), 0);
    }

    /// The preview before a shared adjustment is loaded says what the file
    /// claims, what it is for and how big its changes are.
    #[test]
    fn shared_adjustment_preview_says_what_it_is() {
        let mut grids: [m3c_core::maps::Overlay; GRID_COUNT] = Default::default();
        grids[Channel::Fuel.grid_index(0)].adj[2][1] = 5.0;
        grids[Channel::Ignition.grid_index(1)].adj[0][5] = -12.0;
        let adj = SharedAdjustment {
            software: "KM557EU2125103".into(),
            maps_fp: 1,
            name: "Woods map".into(),
            author: String::new(),
            notes: "More oil up top.".into(),
            app: "OpenM3C".into(),
            grids,
            cells: Default::default(),
            expert: false,
        };
        let same = shared_preview_text(&adj, "KM557EU2125103", false);
        assert!(same.contains("Name: Woods map"));
        assert!(same.contains("From: (not given)"));
        assert!(same.contains("do not prove who made it"));
        assert!(same.contains("Made for: KM557EU2125103"));
        assert!(same.contains("Fuel Map 1: +0 % to +5 %"));
        assert!(same.contains("Ignition Map 2: -12\u{00B0} to +0\u{00B0}"));
        assert!(!same.contains("will be replaced") && !same.contains("same factory"));
        assert!(same.ends_with("Load these values?"));
        // Onto another number with the same factory maps, with values already
        // in the editor: both are said.
        let other = shared_preview_text(&adj, "KM557EU2125104", true);
        assert!(other.contains("Your tune is KM557EU2125104, which has the same factory"));
        assert!(other.contains("The values now in the editor will be replaced."));
    }

    /// The share form draws without a display.
    #[test]
    fn share_form_draws_headless() {
        let mut form = ShareForm {
            name: "Woods map".into(),
            ..Default::default()
        };
        let ctx = egui::Context::default();
        let mut action = ShareFormAction::Cancel;
        let out = ctx.run(egui::RawInput::default(), |ctx| {
            action = draw_share_form(ctx, &mut form);
        });
        assert_eq!(action, ShareFormAction::None);
        assert!(!out.shapes.is_empty());
        assert_eq!(form.name, "Woods map");
    }

    /// Closing the editor warns only when something entered would be lost.
    #[test]
    fn unsaved_changes_are_noticed() {
        let mut grids: [m3c_core::maps::Overlay; GRID_COUNT] = Default::default();
        grids[Channel::Oil.grid_index(0)].adj[0][0] = 20.0; // an edited tune, re-opened
        let session = EditSession {
            opened_path: PathBuf::from("EDIT_ORIG_BIKE.bin"),
            base_path: PathBuf::from("ORIG_BIKE.bin"),
            base: vec![0u8; M3C_FLASH_SIZE],
            software: m3c_core::maps::EcuSoftware::Sw2021Plus,
            readjusting: true,
            stock_maps: true,
            grids,
            cells: Default::default(),
            range: LimitRange::Standard,
        };
        let mut ed = TuneEditorUi::new(session);
        assert!(!ed.has_unsaved_changes()); // as opened, with its earlier values
        ed.session.grids[Channel::Fuel.grid_index(1)].adj[2][3] = 5.0;
        assert!(ed.has_unsaved_changes());
        ed.session.grids[Channel::Fuel.grid_index(1)].adj[2][3] = 0.0;
        assert!(!ed.has_unsaved_changes()); // put back
        // A cell part-way through a drag that would save as the same value.
        ed.session.grids[Channel::Fuel.grid_index(0)].adj[0][0] = 0.3;
        assert!(!ed.has_unsaved_changes());
        ed.session.grids[Channel::Oil.grid_index(0)].adj[0][0] = 0.0; // an earlier value removed
        assert!(ed.has_unsaved_changes());
    }

    /// Cells that hit the largest value a map can hold are reported, per map.
    #[test]
    fn save_summary_reports_cells_at_the_storage_limit() {
        let st = |changed, limited, lo, hi| {
            Some(ApplyStats {
                software: m3c_core::maps::EcuSoftware::Sw2021Plus,
                changed,
                limited,
                min_applied: lo,
                max_applied: hi,
            })
        };
        let mut stats = [None; GRID_COUNT];
        stats[Channel::Fuel.grid_index(0)] = st(90, 0, 1.0, 19.7);
        let (applied, notice) = applied_summary(&stats);
        assert_eq!(applied, "\n  Fuel Map 1: +1 % to +20 % (90 cells)");
        assert!(notice.is_none());

        stats[Channel::Ignition.grid_index(1)] = st(12, 1, -9.375, -0.47);
        stats[Channel::Oil.grid_index(0)] = st(8, 4, 25.0, 100.0);
        let (applied, notice) = applied_summary(&stats);
        // Ignition carries the degree sign, so it cannot be read as a percentage.
        assert!(applied.contains("Ignition Map 2: -9.38\u{00B0} to -0.47\u{00B0} (12 cells), 1 at the storage limit"));
        assert!(applied.contains("Oil: +25 % to +100 % (8 cells), 4 at the storage limit"));
        assert_eq!(unit_suffix(Channel::Ignition), "\u{00B0}");
        assert_eq!(unit_suffix(Channel::Fuel), " %");
        let notice = notice.unwrap();
        assert!(notice.starts_with("Storage limit reached: 1 cell in Ignition Map 2, 4 cells in Oil could not"), "{notice}");
    }

    /// A read is named after the software number inside the image, which is
    /// what says which map definition file fits it.
    #[test]
    fn read_names_use_the_images_software_number() {
        let mut img = vec![0xFFu8; M3C_FLASH_SIZE];
        // No software number in the image: what the ECU reported is used.
        assert_eq!(read_name_id(&img, "A2C00000000"), "A2C00000000");
        assert_eq!(read_name_id(&img, ""), "");
        img[0x68F0..0x68FE].copy_from_slice(b"KM557EU2125103");
        assert_eq!(read_name_id(&img, "A2C00000000"), "KM557EU2125103");
        assert_eq!(read_name_id(&img, ""), "KM557EU2125103");
        assert_eq!(read_name_id(&[], "A2C00000000"), "A2C00000000");
    }

    #[test]
    fn adjustments_are_shown_in_their_channels_unit() {
        assert_eq!(format_adjustment(Channel::Fuel, 5.0), "+5");
        assert_eq!(format_adjustment(Channel::Oil, -10.0), "-10");
        assert_eq!(format_adjustment(Channel::Ignition, -9.0), "-9");
        assert_eq!(format_applied(Channel::Ignition, -0.9375), "-0.94");
        assert_eq!(format_applied(Channel::Oil, 109.7), "+110");
    }

    #[test]
    fn crc_check_rejects_wrong_size() {
        let mut small = vec![0u8; 1000];
        assert!(crc_check(&mut small).is_err());
    }

    #[test]
    fn ecu_info_block_lists_every_field() {
        let info = m3c_core::flasher::EcuInfo {
            vin: "VBK0000000M000001".into(),
            cal_id: "KM557EU2125101".into(),
            date: "15.04.21".into(),
            version: "QH251010".into(),
            hardware: "A2C00000001".into(),
            supplier: String::new(),
            serial: "0000000001".into(),
        };
        let lines = ecu_info_lines(&info);
        assert_eq!(lines[0], "  Software number:  KM557EU2125101");
        assert_eq!(lines[1], "  Hardware number:  A2C00000001");
        assert_eq!(lines[2], "  Supplier number:  n/a");
        assert_eq!(lines[3], "  Part number:      QH251010");
        assert_eq!(lines[4], "  VIN:              VBK0000000M000001");
        assert_eq!(lines[5], "  Serial number:    0000000001");
    }

    #[test]
    fn adapter_versions_are_split_and_ordered() {
        assert_eq!(
            adapter_version_lines("FW: 1.17.4877 | DLL: 1.02.4791 Jun  2 2016 | API: 04.04"),
            vec!["API: 04.04", "DLL: 1.02.4791 Jun  2 2016", "Firmware: 1.17.4877"]
        );
    }

    #[test]
    fn windows_11_product_name_is_corrected() {
        assert_eq!(fix_windows_product_name("Windows 10 Pro", Some(26300)), "Windows 11 Pro");
        assert_eq!(fix_windows_product_name("Windows 10 Pro", Some(19045)), "Windows 10 Pro");
        assert_eq!(fix_windows_product_name("Windows 10 Pro", None), "Windows 10 Pro");
    }

    #[test]
    fn keys_hidden_in_logs_by_default() {
        assert!(!key_for_log([1, 2, 3, 4], false).contains("01"));
        assert_eq!(key_for_log([1, 2, 3, 4], true), "01 02 03 04");
    }
}
