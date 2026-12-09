//! ERM-style TPI Tuning Overlay Engine for Continental M3C (`KM557EU2125101`).
//!
//! Operates non-destructively on a 256 KB base `.bin` image:
//! - **Basic Mode**: 2×2 Throttle vs RPM deltas for Fuel & Ignition on Map 1 & Map 2 + Presets
//! - **Pro / Pro+ Mode**: 30-cell (5×6) Fuel & Ignition grids for Map 1 & Map 2,
//!   15-cell (3×5) Oil grid + "Set oil output to zero" toggle, named Profiles,
//!   copy/import between profiles, and import from Basic Mode (`B`)
//! - **Advanced Tune Settings**: Stoichiometric AFR (Fuel Type), Cooling Fan ON/OFF temp,
//!   and Cold Start Fuel multiplier
//! - Automatic **CRC-16/MODBUS** recalculation on every generated output `.bin`

use serde::{Deserialize, Serialize};

use crate::checksum::{fix_checksums, ChecksumReport};
use crate::{M3cError, M3C_FLASH_SIZE, Result};

// =========================================================================
// Verified KM557EU2125101.bin calibration table offsets & dimensions
// =========================================================================

/// Lambda Setpoint - Map 1 (20 TPS × 18 RPM, u8, Lambda = X * 0.00390625 + 0.5)
pub const ADDR_LAMBDA_MAP1: usize = 0x8410;
/// Lambda Setpoint - Map 2 (20 TPS × 18 RPM, u8, Lambda = X * 0.00390625 + 0.5)
pub const ADDR_LAMBDA_MAP2: usize = 0x8578;
/// Shared 20-point TPS axis (u16 BE, deg = X * 0.001953125, WOT ≈ 72°)
pub const ADDR_AXIS_TPS20: usize = 0x6F39;
/// Shared 18-point RPM axis (u16 BE, RPM = X)
pub const ADDR_AXIS_RPM18: usize = 0x6E25;

/// Ignition Timing TPS Offset - Map 1 (12 TPS × 18 RPM, u8, deg = (X - 64) * 0.46875)
pub const ADDR_IGN_OFFSET_MAP1: usize = 0x78F5;
/// Ignition Timing TPS Offset - Map 2 (12 TPS × 18 RPM, u8, deg = (X - 64) * 0.46875)
pub const ADDR_IGN_OFFSET_MAP2: usize = 0x79CD;
/// 12-point TPS axis for Ignition TPS Offset (u8, deg = X * 0.5, WOT ≈ 72°)
pub const ADDR_AXIS_TPS12: usize = 0x6F2B;

/// Fuel Main TPS vs RPM (>10% TPS): 20 × 30 u16 BE (scaled by Stoich AFR)
pub const ADDR_FUEL_MAIN_TPS: usize = 0x8A76;
/// Fuel Main CCPS vs RPM (<10% TPS): 30 × 30 u16 BE (scaled by Stoich AFR)
pub const ADDR_FUEL_MAIN_CCPS: usize = 0x9000;

/// Oil Injection - Normal Condition: 8 RPM × 6 Load u16 BE (cc/h = X * 0.00390625)
pub const ADDR_OIL_NORMAL: usize = 0xA4C8;
pub const ADDR_AXIS_OIL_RPM8: usize = 0x6B19; // u8, RPM = X * 64
pub const ADDR_OIL_COLD_START: usize = 0xADF2; // u16 BE

/// Cranking / Afterstart Fuel - Map 1 & Map 2: 12 × 8 u16 BE
pub const ADDR_CRANK_MAP1: usize = 0xA000;
pub const ADDR_CRANK_MAP2: usize = 0xA0C0;
/// ECT Fuel Compensation Curve - Map 1 & Map 2: 12 × 1 u16 BE
pub const ADDR_ECT_COMP_MAP1: usize = 0xA330;
pub const ADDR_ECT_COMP_MAP2: usize = 0xA348;

/// Cooling Fan Activation Thresholds (u8, °C = X - 40)
pub const ADDR_FAN_OFF: usize = 0xAE19;
pub const ADDR_FAN_ON: usize = 0xAE1A;
pub const ADDR_FAN_POSTVENT: usize = 0xAE1B;

// =========================================================================
// ERM UI Grid Axes (matching ERM.pdf Sections 5 & 6)
// =========================================================================

pub const PRO_RPM_COLS: [f32; 6] = [1500.0, 3000.0, 4500.0, 6000.0, 7500.0, 9000.0];
pub const PRO_TPS_ROWS: [f32; 5] = [0.0, 15.0, 30.0, 50.0, 85.0];

pub const OIL_RPM_COLS: [f32; 5] = [1500.0, 3000.0, 4500.0, 6000.0, 7000.0];
pub const OIL_TPS_ROWS: [f32; 3] = [15.0, 30.0, 50.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TuningMode {
    Basic,
    Pro,
    ProPlus,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BasicPreset {
    Base,
    Richer,
    Leaner,
    Softer,
    Custom,
}

impl BasicPreset {
    pub const ALL: &'static [BasicPreset] = &[
        BasicPreset::Base,
        BasicPreset::Richer,
        BasicPreset::Leaner,
        BasicPreset::Softer,
        BasicPreset::Custom,
    ];

    pub fn label(&self) -> &'static str {
        match self {
            BasicPreset::Base => "Base (Unmodified)",
            BasicPreset::Richer => "Richer",
            BasicPreset::Leaner => "Leaner",
            BasicPreset::Softer => "Softer",
            BasicPreset::Custom => "Custom",
        }
    }
}

/// 2×2 Basic Tuning delta grid for a single map (Map 1 or Map 2).
/// Rows: `[0] = 0..30% TPS`, `[1] = 30..100% TPS`
/// Cols: `[0] = 0..4500 RPM`, `[1] = 4500..9000+ RPM`
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BasicMapGrid {
    pub preset: BasicPreset,
    /// Fuel % change (`-10..=10`)
    pub fuel_pct: [[i16; 2]; 2],
    /// Ignition degrees change (`-5..=3`)
    pub ign_deg: [[i16; 2]; 2],
}

impl Default for BasicMapGrid {
    fn default() -> Self {
        Self {
            preset: BasicPreset::Base,
            fuel_pct: [[0, 0], [0, 0]],
            ign_deg: [[0, 0], [0, 0]],
        }
    }
}

impl BasicMapGrid {
    pub fn apply_preset(&mut self, preset: BasicPreset) {
        self.preset = preset;
        match preset {
            BasicPreset::Base => {
                self.fuel_pct = [[0, 0], [0, 0]];
                self.ign_deg = [[0, 0], [0, 0]];
            }
            BasicPreset::Richer => {
                self.fuel_pct = [[3, 3], [3, 3]];
                self.ign_deg = [[0, 0], [0, 0]];
            }
            BasicPreset::Leaner => {
                self.fuel_pct = [[-2, -2], [-2, -2]];
                self.ign_deg = [[0, 0], [0, 0]];
            }
            BasicPreset::Softer => {
                self.fuel_pct = [[2, 2], [2, 2]];
                self.ign_deg = [[-2, -2], [-2, -2]];
            }
            BasicPreset::Custom => {}
        }
    }
}

/// Basic Tuning configuration (both Map 1 & Map 2).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct BasicTune {
    pub map1: BasicMapGrid,
    pub map2: BasicMapGrid,
}

/// Pro / Pro+ Named Profile (30-cell Fuel & Ignition for Map 1 & Map 2 + 15-cell Oil).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProProfile {
    pub name: String,
    /// `[row (5 TPS)][col (6 RPM)]` fuel % delta
    pub fuel_map1: [[i16; 6]; 5],
    pub fuel_map2: [[i16; 6]; 5],
    /// `[row (5 TPS)][col (6 RPM)]` ignition degree delta
    pub ign_map1: [[i16; 6]; 5],
    pub ign_map2: [[i16; 6]; 5],
    /// `[row (3 TPS)][col (5 RPM)]` oil % delta (applies to both maps)
    pub oil_pct: [[i16; 5]; 3],
    /// ERM Sec. 6.4.6: "Set oil output to zero" (for premix conversion)
    pub oil_output_zero: bool,
}

impl ProProfile {
    pub fn empty(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            fuel_map1: [[0; 6]; 5],
            fuel_map2: [[0; 6]; 5],
            ign_map1: [[0; 6]; 5],
            ign_map2: [[0; 6]; 5],
            oil_pct: [[0; 5]; 3],
            oil_output_zero: false,
        }
    }

    pub fn erase_data(&mut self) {
        self.fuel_map1 = [[0; 6]; 5];
        self.fuel_map2 = [[0; 6]; 5];
        self.ign_map1 = [[0; 6]; 5];
        self.ign_map2 = [[0; 6]; 5];
        self.oil_pct = [[0; 5]; 3];
        self.oil_output_zero = false;
    }

    /// ERM Sec. 6.9: Import Basic Tuning 2×2 cells into this 5×6 Pro Profile.
    /// Rows `0..=2` (0%, 15%, 30%) receive Basic row 0; rows `3..=4` (50%, 85%+) receive Basic row 1.
    /// Cols `0..=2` (1500..4500) receive Basic col 0; cols `3..=5` (6000..9000+) receive Basic col 1.
    pub fn import_from_basic(&mut self, basic: &BasicTune) {
        for r in 0..5 {
            let br = if r <= 2 { 0 } else { 1 };
            for c in 0..6 {
                let bc = if c <= 2 { 0 } else { 1 };
                self.fuel_map1[r][c] = basic.map1.fuel_pct[br][bc];
                self.fuel_map2[r][c] = basic.map2.fuel_pct[br][bc];
                self.ign_map1[r][c] = basic.map1.ign_deg[br][bc];
                self.ign_map2[r][c] = basic.map2.ign_deg[br][bc];
            }
        }
    }

    /// Enforce Pro Mode limits (`Fuel ±10%`, `Ign -5..+3°`, `Oil -50..+100%`).
    pub fn clamp_pro_limits(&mut self) {
        for r in 0..5 {
            for c in 0..6 {
                self.fuel_map1[r][c] = self.fuel_map1[r][c].clamp(-10, 10);
                self.fuel_map2[r][c] = self.fuel_map2[r][c].clamp(-10, 10);
                self.ign_map1[r][c] = self.ign_map1[r][c].clamp(-5, 3);
                self.ign_map2[r][c] = self.ign_map2[r][c].clamp(-5, 3);
            }
        }
        for r in 0..3 {
            for c in 0..5 {
                self.oil_pct[r][c] = self.oil_pct[r][c].clamp(-50, 100);
            }
        }
    }
}

/// ERM Section 7: Advanced Tune Settings (applies to both Basic and Pro/Pro+).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AdvancedSettings {
    /// Stoichiometric AFR (stock unleaded = 14.7, E10 = 14.2, MRX02 = 13.3, E85 = 10.0)
    pub stoich_afr: f32,
    /// Cooling fan activation temperature in °C (stock = 90°C; OFF set to ON - 5°C)
    pub fan_on_c: i16,
    /// Cold start additional fuel multiplier (`0.00`..=`2.00`, `1.00` = stock)
    pub cold_start_mult: f32,
}

impl Default for AdvancedSettings {
    fn default() -> Self {
        Self {
            stoich_afr: 14.7,
            fan_on_c: 90,
            cold_start_mult: 1.0,
        }
    }
}

/// Complete tuning workspace persisted as JSON alongside base `.bin` files.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TuneProject {
    pub mode: TuningMode,
    pub basic: BasicTune,
    /// `None` = Unmodified, `Some(idx)` = Profile `0..5`
    pub selected_profile: Option<usize>,
    pub profiles: Vec<ProProfile>,
    pub advanced: AdvancedSettings,
}

impl Default for TuneProject {
    fn default() -> Self {
        Self {
            mode: TuningMode::Basic,
            basic: BasicTune::default(),
            selected_profile: Some(0),
            profiles: (1..=5)
                .map(|i| ProProfile::empty(format!("Profile {}", i)))
                .collect(),
            advanced: AdvancedSettings::default(),
        }
    }
}

/// Summary of applying a tune overlay onto a base 256 KB `.bin`.
#[derive(Debug, Clone)]
pub struct ApplySummary {
    pub bytes_changed: usize,
    pub fan_on_c: i16,
    pub fan_off_c: i16,
    pub stoich_scale: f32,
    pub checksum: ChecksumReport,
}

fn read_be_u16(buf: &[u8], off: usize) -> u16 {
    u16::from_be_bytes([buf[off], buf[off + 1]])
}

fn write_be_u16(buf: &mut [u8], off: usize, val: u16) {
    let b = val.to_be_bytes();
    buf[off] = b[0];
    buf[off + 1] = b[1];
}

/// Bilinear interpolation on a rectangular grid `(row_axis, col_axis, values)`.
fn bilinear_sample<const R: usize, const C: usize>(
    row_axis: &[f32; R],
    col_axis: &[f32; C],
    grid: &[[i16; C]; R],
    y: f32,
    x: f32,
) -> f32 {
    let (r0, r1, ty) = find_bracket(row_axis, y);
    let (c0, c1, tx) = find_bracket(col_axis, x);

    let v00 = grid[r0][c0] as f32;
    let v01 = grid[r0][c1] as f32;
    let v10 = grid[r1][c0] as f32;
    let v11 = grid[r1][c1] as f32;

    let top = v00 + (v01 - v00) * tx;
    let bot = v10 + (v11 - v10) * tx;
    top + (bot - top) * ty
}

fn find_bracket<const N: usize>(axis: &[f32; N], val: f32) -> (usize, usize, f32) {
    if val <= axis[0] {
        return (0, 0, 0.0);
    }
    if val >= axis[N - 1] {
        return (N - 1, N - 1, 0.0);
    }
    for i in 0..N - 1 {
        if val >= axis[i] && val <= axis[i + 1] {
            let span = axis[i + 1] - axis[i];
            let t = if span.abs() < 1e-6 {
                0.0
            } else {
                (val - axis[i]) / span
            };
            return (i, i + 1, t);
        }
    }
    (N - 1, N - 1, 0.0)
}

/// Read the active cooling fan ON temperature (°C) directly from a 256 KB `.bin`.
pub fn read_bin_fan_on_c(bin: &[u8]) -> Option<i16> {
    if bin.len() == M3C_FLASH_SIZE {
        Some(bin[ADDR_FAN_ON] as i16 - 40)
    } else {
        None
    }
}

/// Build a modified 256 KB `.bin` by overlaying `project` onto `base_bin`
/// and recalculating all CRC-16/MODBUS checksums.
pub fn apply_tune_overlay(base_bin: &[u8], project: &TuneProject) -> Result<(Vec<u8>, ApplySummary)> {
    if base_bin.len() != M3C_FLASH_SIZE {
        return Err(M3cError::BadFileSize {
            got: base_bin.len(),
            expected: M3C_FLASH_SIZE,
        });
    }

    let mut out = base_bin.to_vec();

    // Resolve effective 5×6 / 3×5 overlay profile from Basic or Pro/Pro+ mode
    let effective_profile: Option<ProProfile> = match project.mode {
        TuningMode::Basic => {
            let mut p = ProProfile::empty("Basic");
            p.import_from_basic(&project.basic);
            p.clamp_pro_limits();
            Some(p)
        }
        TuningMode::Pro => project.selected_profile.and_then(|idx| {
            project.profiles.get(idx).cloned().map(|mut p| {
                p.clamp_pro_limits();
                p
            })
        }),
        TuningMode::ProPlus => project
            .selected_profile
            .and_then(|idx| project.profiles.get(idx).cloned()),
    };

    // Read native axes from base_bin
    let mut tps20_pct = [0.0f32; 20];
    for i in 0..20 {
        let deg = read_be_u16(base_bin, ADDR_AXIS_TPS20 + i * 2) as f32 * 0.001953125;
        tps20_pct[i] = (deg / 72.0 * 100.0).clamp(0.0, 100.0);
    }
    let mut rpm18 = [0.0f32; 18];
    for i in 0..18 {
        rpm18[i] = read_be_u16(base_bin, ADDR_AXIS_RPM18 + i * 2) as f32;
    }
    let mut tps12_pct = [0.0f32; 12];
    for i in 0..12 {
        let deg = base_bin[ADDR_AXIS_TPS12 + i] as f32 * 0.5;
        tps12_pct[i] = (deg / 72.0 * 100.0).clamp(0.0, 100.0);
    }
    let mut oil_rpm8 = [0.0f32; 8];
    for i in 0..8 {
        oil_rpm8[i] = base_bin[ADDR_AXIS_OIL_RPM8 + i] as f32 * 64.0;
    }

    if let Some(ref prof) = effective_profile {
        // 1. Fuel Map 1 & Map 2 via per-map Lambda Setpoint tables (20 TPS × 18 RPM)
        // Richer (+pct) -> lower Lambda: new_lambda = old_lambda / (1.0 + pct / 100.0)
        for (addr, grid) in [
            (ADDR_LAMBDA_MAP1, &prof.fuel_map1),
            (ADDR_LAMBDA_MAP2, &prof.fuel_map2),
        ] {
            for r in 0..18 {
                for c in 0..20 {
                    let pct = bilinear_sample(&PRO_TPS_ROWS, &PRO_RPM_COLS, grid, tps20_pct[c], rpm18[r]);
                    if pct.abs() < 0.01 {
                        continue;
                    }
                    let off = addr + r * 20 + c;
                    let old_lambda = base_bin[off] as f32 * 0.00390625 + 0.5;
                    let factor = (1.0 + pct / 100.0).clamp(0.15, 2.5);
                    let new_lambda = (old_lambda / factor).clamp(0.55, 1.45);
                    let raw = ((new_lambda - 0.5) / 0.00390625).round().clamp(0.0, 255.0) as u8;
                    out[off] = raw;
                }
            }
        }

        // 2. Ignition Map 1 & Map 2 via per-map Ignition TPS Offset tables (12 TPS × 18 RPM)
        // Equation: deg = (raw - 64) * 0.46875 -> delta_raw = delta_deg / 0.46875
        for (addr, grid) in [
            (ADDR_IGN_OFFSET_MAP1, &prof.ign_map1),
            (ADDR_IGN_OFFSET_MAP2, &prof.ign_map2),
        ] {
            for r in 0..18 {
                for c in 0..12 {
                    let delta_deg =
                        bilinear_sample(&PRO_TPS_ROWS, &PRO_RPM_COLS, grid, tps12_pct[c], rpm18[r]);
                    if delta_deg.abs() < 0.01 {
                        continue;
                    }
                    let off = addr + r * 12 + c;
                    let old_raw = base_bin[off] as f32;
                    let new_raw = (old_raw + delta_deg / 0.46875).round().clamp(0.0, 255.0) as u8;
                    out[off] = new_raw;
                }
            }
        }

        // 3. Oil Injection Map (6 Load rows × 8 RPM cols, u16 BE)
        if prof.oil_output_zero {
            for i in 0..(6 * 8) {
                write_be_u16(&mut out, ADDR_OIL_NORMAL + i * 2, 0);
            }
            write_be_u16(&mut out, ADDR_OIL_COLD_START, 0);
        } else {
            let load_equiv_tps = [15.0f32, 22.0, 30.0, 42.0, 55.0, 85.0];
            for r in 0..6 {
                for c in 0..8 {
                    let pct = bilinear_sample(
                        &OIL_TPS_ROWS,
                        &OIL_RPM_COLS,
                        &prof.oil_pct,
                        load_equiv_tps[r],
                        oil_rpm8[c],
                    );
                    if pct.abs() < 0.01 {
                        continue;
                    }
                    let off = ADDR_OIL_NORMAL + (r * 8 + c) * 2;
                    let old_val = read_be_u16(base_bin, off) as f32;
                    let factor = (1.0 + pct / 100.0).clamp(0.0, 3.0);
                    let new_val = (old_val * factor).round().clamp(0.0, 65535.0) as u16;
                    write_be_u16(&mut out, off, new_val);
                }
            }
        }
    }

    // 4. Advanced Setting: Fuel Type (Stoichiometric AFR)
    // Lower AFR -> proportionally more fuel across both main fuel airflow maps
    let stoich_afr = project.advanced.stoich_afr.clamp(8.5, 16.5);
    let stoich_scale = 14.7 / stoich_afr;
    if (stoich_scale - 1.0).abs() > 0.002 {
        for i in 0..(20 * 30) {
            let off = ADDR_FUEL_MAIN_TPS + i * 2;
            let v = (read_be_u16(&out, off) as f32 * stoich_scale)
                .round()
                .clamp(0.0, 65535.0) as u16;
            write_be_u16(&mut out, off, v);
        }
        for i in 0..(30 * 30) {
            let off = ADDR_FUEL_MAIN_CCPS + i * 2;
            let v = (read_be_u16(&out, off) as f32 * stoich_scale)
                .round()
                .clamp(0.0, 65535.0) as u16;
            write_be_u16(&mut out, off, v);
        }
    }

    // 5. Advanced Setting: Cooling Fan Activation Temperature (°C)
    let fan_on_c = project.advanced.fan_on_c.clamp(65, 110);
    let fan_off_c = fan_on_c - 5;
    let base_fan_on = base_bin[ADDR_FAN_ON] as i16 - 40;
    if fan_on_c != base_fan_on {
        out[ADDR_FAN_ON] = (fan_on_c + 40).clamp(0, 255) as u8;
        out[ADDR_FAN_OFF] = (fan_off_c + 40).clamp(0, 255) as u8;
        out[ADDR_FAN_POSTVENT] = (fan_on_c + 40).clamp(0, 255) as u8;
    }

    // 6. Advanced Setting: Cold Start Fuel Multiplier (1.00 = stock)
    let cs_mult = project.advanced.cold_start_mult.clamp(0.0, 2.0);
    if (cs_mult - 1.0).abs() > 0.005 {
        for addr in [ADDR_CRANK_MAP1, ADDR_CRANK_MAP2] {
            for i in 0..(12 * 8) {
                let off = addr + i * 2;
                let v = (read_be_u16(&out, off) as f32 * cs_mult)
                    .round()
                    .clamp(0.0, 65535.0) as u16;
                write_be_u16(&mut out, off, v);
            }
        }
        for addr in [ADDR_ECT_COMP_MAP1, ADDR_ECT_COMP_MAP2] {
            for i in 0..12 {
                let off = addr + i * 2;
                let v = (read_be_u16(&out, off) as f32 * cs_mult)
                    .round()
                    .clamp(0.0, 65535.0) as u16;
                write_be_u16(&mut out, off, v);
            }
        }
    }

    // 7. Recalculate CRC-16/MODBUS checksums automatically
    let checksum = fix_checksums(&mut out)?;
    let bytes_changed = base_bin
        .iter()
        .zip(out.iter())
        .filter(|(a, b)| a != b)
        .count();

    Ok((
        out,
        ApplySummary {
            bytes_changed,
            fan_on_c,
            fan_off_c,
            stoich_scale,
            checksum,
        },
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overlay_preserves_bin_when_unmodified_and_patches_cleanly_when_modified() {
        let Ok(path) = std::env::var("M3C_TEST_BIN") else {
            return;
        };
        if let Ok(base) = std::fs::read(path) {
            let mut proj = TuneProject::default();
            let (out0, sum0) = apply_tune_overlay(&base, &proj).unwrap();
            assert_eq!(sum0.bytes_changed, 0);
            assert_eq!(out0, base);

            // Apply Richer preset + Fan 85°C + E10 fuel (14.2)
            proj.basic.map1.apply_preset(BasicPreset::Richer);
            proj.advanced.fan_on_c = 85;
            proj.advanced.stoich_afr = 14.2;

            let (out1, sum1) = apply_tune_overlay(&base, &proj).unwrap();
            assert!(sum1.bytes_changed > 100);
            assert!(sum1.checksum.all_valid);
            assert_eq!(out1[ADDR_FAN_ON], 85 + 40);
            assert_eq!(out1[ADDR_FAN_OFF], 80 + 40);
            // VIN must remain untouched
            assert_eq!(
                crate::extract_bin_vin(&out1),
                crate::extract_bin_vin(&base)
            );
        }
    }
}
