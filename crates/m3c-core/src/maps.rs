//! Tune editor: Fuel, Ignition and Oil adjustments for a 256 KB M3C image.
//!
//! The editor works on a coarse grid of adjustments, engine speed across and
//! engine load down, which is interpolated onto the ECU's own maps. Map
//! addresses, sizes, axes and conversions come from the reverse-engineered
//! XDFs for the 2021+ software and the 2020 software, and were checked against
//! real dumps of every calibration id on the verified list:
//!
//! * **Fuel** - Lambda Setpoint `0x8410` / `0x8578`, 18 RPM x 20 throttle, U8,
//!   one per map switch (Map 1, Map 2). `lambda = raw * 0.00390625 + 0.5`. Fuel delivered goes
//!   as 1 / lambda, so "+5 % fuel" divides lambda by 1.05. The airflow maps
//!   (`0x9000`, `0x8A76`) are deliberately left alone: they model air mass,
//!   which is also the load axis of the ignition and oil maps.
//! * **Ignition** - `0x7AA5` / `0x7CFD`, 30 RPM x 20 air mass, U8, one per map
//!   switch. `degrees = raw * 0.46875 - 30`. Because of that offset a
//!   percentage of the raw value is meaningless, so ignition is adjusted in
//!   degrees. It is entered in whole degrees and applied as the nearest whole
//!   number of raw steps.
//! * **Oil** - `0xA4C8`, 6 air mass x 8 RPM, U16, cc/h.
//!
//! Each map's own RPM and load axes are read from the image, so a grid column
//! labelled 7k lands on the map cells at 7000 RPM.
//!
//! Fuel and Ignition have one map per map-switch position. Each is adjusted on
//! its own, with its own grid: an adjustment to Map 1 never touches Map 2.
//!
//! Only software that has been verified is edited: see [`check_editable`].
//!
//! This is the same engine, with the same definitions, limits and edit-record
//! format, as the TouchM3C handheld (`lib/m3c_core/src/m3c_maps.cpp` there).
//! A change to either must be made in both.

use serde::{Deserialize, Serialize};

use crate::checksum::{crc16_modbus_update, verify_checksums};
use crate::{M3cError, Result, M3C_FLASH_SIZE};

/// Calibration id ("software number") inside a 256 KB M3C image.
pub const BIN_CAL_ID_OFFSET: usize = 0x68F0;
pub const BIN_CAL_ID_LEN: usize = 14;

/// Checksum of the ECU's program code, stored big-endian at this offset. It is
/// fixed per software family (it does not change when maps are edited), so it
/// identifies the code a calibration belongs to.
pub const APP_CRC_OFFSET: usize = 0x4;
pub const APP_CRC_2020: u16 = 0x5196;
pub const APP_CRC_2021_PLUS: u16 = 0xD52F;

/// The grid: 6 RPM columns x 5 load rows.
pub const RPM_COLS: usize = 6;
pub const LOAD_ROWS: usize = 5;
/// The most load rows any channel's grid has. Fuel and Ignition use
/// [`LOAD_ROWS`], spread evenly from the bottom of the map's load axis to the
/// top. Oil uses the oil map's own six load rows, one grid row each: that
/// map's rows are bunched at low load (25 to 155 mg, then 360), so evenly
/// spaced rows would miss most of them.
pub const MAX_LOAD_ROWS: usize = 6;
/// The most RPM columns any channel's grid has. Fuel and Ignition use
/// [`RPM_COLS`], at the engine speeds in [`RPM_NODES`]. Oil uses the oil
/// map's own eight RPM columns, so that each cell of the Oil grid is one cell
/// of the oil map and an entry lands on it in full.
pub const MAX_RPM_COLS: usize = 8;

/// Engine speed of each grid column, and labels for both axes (low -> high).
pub const RPM_NODES: [f32; RPM_COLS] = [1500.0, 3000.0, 5000.0, 7000.0, 9000.0, 11000.0];
pub const RPM_LABELS: [&str; RPM_COLS] = ["idle", "3k", "5k", "7k", "9k", "11k"];
pub const LOAD_LABELS: [&str; LOAD_ROWS] = ["low", "1/4", "1/2", "3/4", "high"];

/// The calibration id stored in an image, or an empty string if there is none.
pub fn extract_bin_cal_id(image: &[u8]) -> String {
    match image.get(BIN_CAL_ID_OFFSET..BIN_CAL_ID_OFFSET + BIN_CAL_ID_LEN) {
        Some(id) if id.iter().all(|b| b.is_ascii_graphic()) => {
            String::from_utf8_lossy(id).into_owned()
        }
        _ => String::new(),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Channel {
    Fuel,
    Ignition,
    Oil,
}

impl Channel {
    pub const ALL: [Channel; 3] = [Channel::Fuel, Channel::Ignition, Channel::Oil];

    pub fn index(self) -> usize {
        match self {
            Channel::Fuel => 0,
            Channel::Ignition => 1,
            Channel::Oil => 2,
        }
    }

    /// How many maps the channel has: Fuel and Ignition have one per map
    /// switch position (Map 1 and Map 2); Oil has one.
    pub fn map_count(self) -> usize {
        match self {
            Channel::Fuel | Channel::Ignition => 2,
            Channel::Oil => 1,
        }
    }

    /// Where the grid for map `map` (0 = Map 1) of this channel sits among
    /// the editor's [`GRID_COUNT`] grids.
    /// How many load rows this channel's grid has.
    pub fn load_rows(self) -> usize {
        match self {
            Channel::Fuel | Channel::Ignition => LOAD_ROWS,
            Channel::Oil => MAX_LOAD_ROWS,
        }
    }

    /// How many RPM columns this channel's grid has.
    pub fn rpm_cols(self) -> usize {
        match self {
            Channel::Fuel | Channel::Ignition => RPM_COLS,
            Channel::Oil => MAX_RPM_COLS,
        }
    }

    /// True if the grid is the map itself, cell for cell (Oil): each row is
    /// one of the map's load rows and each column one of its RPM columns.
    /// False if the grid is a coarse one spread evenly across the map's axes
    /// and interpolated onto it (Fuel, Ignition).
    pub fn rows_on_map(self) -> bool {
        self == Channel::Oil
    }

    pub fn grid_index(self, map: usize) -> usize {
        let map = map.min(self.map_count() - 1);
        match self {
            Channel::Fuel => map,
            Channel::Ignition => 2 + map,
            Channel::Oil => 4,
        }
    }
}

/// The editor keeps one grid per map it can change. Each map is adjusted on
/// its own: an adjustment to Map 1 never touches Map 2.
pub const GRID_COUNT: usize = 5;

/// Every grid, as (channel, map), in [`Channel::grid_index`] order.
pub const GRID_SLOTS: [(Channel, usize); GRID_COUNT] = [
    (Channel::Fuel, 0),
    (Channel::Fuel, 1),
    (Channel::Ignition, 0),
    (Channel::Ignition, 1),
    (Channel::Oil, 0),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdjustMode {
    /// `new = raw * (1 + value / 100)`
    Percent,
    /// `new = raw + value / unit_per_raw`
    Degrees,
    /// The value is percent fuel; the map holds lambda:
    /// `lambda = raw * unit_per_raw + raw_offset`, `new lambda = lambda / (1 + value / 100)`.
    FuelViaLambda,
}

/// An axis stored in the image as `count` big-endian values of `elem_bytes`.
#[derive(Debug, Clone, Copy)]
pub struct AxisDef {
    pub offset: usize,
    pub count: usize,
    pub elem_bytes: usize,
}

/// One table inside the image, with the axes the firmware uses for it.
#[derive(Debug, Clone, Copy)]
pub struct TableDef {
    pub data_offset: usize,
    pub rows: usize,
    pub cols: usize,
    /// 1 (U8) or 2 (U16, big-endian).
    pub elem_bytes: usize,
    /// `true`: RPM down the rows, load across the columns.
    pub rpm_is_rows: bool,
    pub rpm_axis: AxisDef,
    /// RPM per raw axis unit.
    pub rpm_scale: f32,
    /// Throttle or air mass, low to high.
    pub load_axis: AxisDef,
}

/// Everything the editor needs to know about one channel.
#[derive(Debug, Clone, Copy)]
pub struct ChannelDef {
    pub channel: Channel,
    pub name: &'static str,
    pub mode: AdjustMode,
    /// Degrees: degrees per raw step. FuelViaLambda: lambda per raw step.
    pub unit_per_raw: f32,
    /// FuelViaLambda: lambda at raw 0.
    pub raw_offset: f32,
    /// Limits on a grid value, in the channel's unit.
    pub min_adj: f32,
    pub max_adj: f32,
    /// The editor's two step sizes.
    pub step_small: f32,
    pub step_large: f32,
    /// "%" or "deg".
    pub unit: &'static str,
    /// What the load axis of this channel is, and how to show its values.
    pub load_name: &'static str,
    pub load_unit: &'static str,
    /// Display units per raw load-axis unit.
    pub load_scale: f32,
    pub tables: &'static [TableDef],
}

/// The adjustment grid. Values are in the channel's unit (percent for Fuel and
/// Oil, degrees for Ignition), indexed `[load][rpm]`. A channel uses the first
/// [`Channel::load_rows`] rows and [`Channel::rpm_cols`] columns; any others
/// stay zero.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Overlay {
    pub adj: [[f32; MAX_RPM_COLS]; MAX_LOAD_ROWS],
}

impl Overlay {
    pub fn any_nonzero(&self) -> bool {
        self.adj.iter().flatten().any(|&v| v != 0.0)
    }

    /// A grid for `ch` with `v` in every cell the channel uses.
    pub fn filled(ch: Channel, v: f32) -> Self {
        let mut ov = Overlay::default();
        for row in ov.adj.iter_mut().take(ch.load_rows()) {
            row[..ch.rpm_cols()].fill(v);
        }
        ov
    }

    /// The first `rows` rows and `cols` columns, as written to an edit record.
    pub(crate) fn to_rows(self, rows: usize, cols: usize) -> RawGrid {
        self.adj[..rows]
            .iter()
            .map(|r| r[..cols].to_vec())
            .collect()
    }

    /// A grid from the rows of an edit record, which must be `rows` by `cols`.
    pub(crate) fn from_rows(
        v: &RawGrid,
        rows: usize,
        cols: usize,
    ) -> std::result::Result<Self, String> {
        if v.len() != rows || v.iter().any(|r| r.len() != cols) {
            return Err(format!("a grid is not {rows} rows of {cols}"));
        }
        let mut ov = Overlay::default();
        for (dst, src) in ov.adj.iter_mut().zip(v) {
            dst[..cols].copy_from_slice(src);
        }
        Ok(ov)
    }
}

/// How the Oil grid of an edit record is laid out. It has changed twice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OilLayout {
    /// Record versions 1 and 2: five rows spread evenly across the load axis,
    /// six columns at [`RPM_NODES`].
    EvenRows,
    /// Version 3: the map's six load rows, six columns at [`RPM_NODES`].
    MapRows,
    /// Version 4: the map itself, six load rows by eight RPM columns.
    MapCells,
}

impl OilLayout {
    fn dims(self) -> (usize, usize) {
        match self {
            OilLayout::EvenRows => (LOAD_ROWS, RPM_COLS),
            OilLayout::MapRows => (MAX_LOAD_ROWS, RPM_COLS),
            OilLayout::MapCells => (MAX_LOAD_ROWS, MAX_RPM_COLS),
        }
    }

    fn version(self) -> u32 {
        match self {
            OilLayout::EvenRows => 2,
            OilLayout::MapRows => 3,
            OilLayout::MapCells => 4,
        }
    }
}

/// The ECU software families the editor has map definitions for. Each has its
/// own XDF and its own definition set; a tune is only ever edited with the set
/// for the software it identifies as.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EcuSoftware {
    /// 2020 software.
    Sw2020,
    /// 2021+ software.
    Sw2021Plus,
}

// --- map definitions ---------------------------------------------------------

/// Degrees per raw step of the main ignition maps (`deg = raw * 0.46875 - 30`).
const IGN_DEG_PER_RAW: f32 = 0.46875;
/// The ignition angle a stored 0 stands for, in degrees of crank angle.
const IGN_DEG_AT_ZERO: f32 = -30.0;
/// Lambda Setpoint maps: `lambda = raw * 0.00390625 + 0.5`.
const LAMBDA_PER_RAW: f32 = 0.003_906_25;
const LAMBDA_AT_ZERO: f32 = 0.5;

/// Shared 30-point RPM axis of the main ignition maps.
const RPM_AXIS_MAIN: AxisDef = AxisDef {
    offset: 0x6D85,
    count: 30,
    elem_bytes: 2,
};
/// 18-point RPM axis and 20-point throttle axis of the Lambda Setpoint maps.
const RPM_AXIS_LAMBDA: AxisDef = AxisDef {
    offset: 0x6E25,
    count: 18,
    elem_bytes: 2,
};
const TPS_AXIS: AxisDef = AxisDef {
    offset: 0x6F39,
    count: 20,
    elem_bytes: 2,
};
const AIR_AXIS_IGN: AxisDef = AxisDef {
    offset: 0x6CED,
    count: 20,
    elem_bytes: 2,
};

const fn lambda_table(data_offset: usize) -> TableDef {
    TableDef {
        data_offset,
        rows: 18,
        cols: 20,
        elem_bytes: 1,
        rpm_is_rows: true,
        rpm_axis: RPM_AXIS_LAMBDA,
        rpm_scale: 1.0,
        load_axis: TPS_AXIS,
    }
}

const fn ignition_table(data_offset: usize) -> TableDef {
    TableDef {
        data_offset,
        rows: 30,
        cols: 20,
        elem_bytes: 1,
        rpm_is_rows: true,
        rpm_axis: RPM_AXIS_MAIN,
        rpm_scale: 1.0,
        load_axis: AIR_AXIS_IGN,
    }
}

const OIL_TABLE: TableDef = TableDef {
    data_offset: 0xA4C8,
    rows: 6,
    cols: 8,
    elem_bytes: 2,
    rpm_is_rows: false,
    rpm_axis: AxisDef {
        offset: 0x6B19,
        count: 8,
        elem_bytes: 1,
    },
    rpm_scale: 64.0,
    load_axis: AxisDef {
        offset: 0x6AD5,
        count: 6,
        elem_bytes: 2,
    },
};

// The two software families must never share a definition file: the 2020
// software has its scalars at 0xAE62-0xAFFF, and everything from 0xB2AB on, one
// byte lower than the 2021+ software. Every map and axis the editor touches
// lies below 0xAE62 (the highest is the oil map, ending at 0xA527), which is
// why the two sets below hold the same addresses. They are still separate
// sets, each taken from its own XDF and selected by the software an image
// identifies as, so nothing from one family is ever applied to the other. Any
// item added in the shifted ranges must be given per software.

// 2021+ software: KM557EU2125101_300_TPI_Enhanced XDF (250 and 300 share it).
const FUEL_TABLES_2021: [TableDef; 2] = [lambda_table(0x8410), lambda_table(0x8578)];
const IGN_TABLES_2021: [TableDef; 2] = [ignition_table(0x7AA5), ignition_table(0x7CFD)];
const OIL_TABLES_2021: [TableDef; 1] = [OIL_TABLE];

// 2020 software: KM557EU2025002_300_TPI_Enhanced XDF.
const FUEL_TABLES_2020: [TableDef; 2] = [lambda_table(0x8410), lambda_table(0x8578)];
const IGN_TABLES_2020: [TableDef; 2] = [ignition_table(0x7AA5), ignition_table(0x7CFD)];
const OIL_TABLES_2020: [TableDef; 1] = [OIL_TABLE];

// Limits and steps are the same for every verified software. The tighter side
// of each limit is the direction that damages a two-stroke: less fuel, less
// oil, more advance. The limits in these definitions are the widest of all
// (the expert range); what a range allows is given by min_adjustment_in() and
// max_adjustment_in().
const fn fuel_def(tables: &'static [TableDef]) -> ChannelDef {
    ChannelDef {
        channel: Channel::Fuel,
        name: "Fuel",
        mode: AdjustMode::FuelViaLambda,
        unit_per_raw: LAMBDA_PER_RAW,
        raw_offset: LAMBDA_AT_ZERO,
        min_adj: FUEL_LEAN_EXPERT,
        max_adj: FUEL_RICH_LIMIT,
        step_small: 1.0,
        step_large: 5.0,
        unit: "%",
        load_name: "throttle",
        load_unit: "deg",
        load_scale: 0.001_953_125,
        tables,
    }
}

// Entered in whole degrees: up to 26 of retard, and of advance up to a limit
// that depends on engine speed and on the range in use (see LimitRange). The
// limits here are the widest of all; a cell's own limit is applied on top.
// The map stores steps of 0.46875 deg, so each value is applied as the
// nearest whole number of steps: 1 deg is 2 steps (0.94 deg), 3 deg is 6
// steps (2.81 deg), 10 deg is 21 steps (9.84 deg), 14 deg is 30 steps
// (14.06 deg), -26 deg is 55 steps (25.78 deg). What is applied is never
// more than 0.25 deg from what was entered.
const fn ignition_def(tables: &'static [TableDef]) -> ChannelDef {
    ChannelDef {
        channel: Channel::Ignition,
        name: "Ignition",
        mode: AdjustMode::Degrees,
        unit_per_raw: IGN_DEG_PER_RAW,
        raw_offset: 0.0,
        min_adj: IGN_RETARD_LIMIT,
        max_adj: IGN_ADVANCE_WIDEST,
        step_small: 1.0,
        step_large: 2.0,
        unit: "deg",
        load_name: "air mass",
        load_unit: "mg/cyc",
        load_scale: 0.015_625,
        tables,
    }
}

const fn oil_def(tables: &'static [TableDef]) -> ChannelDef {
    ChannelDef {
        channel: Channel::Oil,
        name: "Oil",
        mode: AdjustMode::Percent,
        unit_per_raw: 0.0,
        raw_offset: 0.0,
        min_adj: OIL_LESS_EXPERT,
        max_adj: OIL_MORE_EXPERT,
        step_small: 1.0,
        step_large: 5.0,
        unit: "%",
        load_name: "air mass",
        load_unit: "mg/cyc",
        load_scale: 0.015_625,
        tables,
    }
}

static CHANNELS_2021: [ChannelDef; 3] = [
    fuel_def(&FUEL_TABLES_2021),
    ignition_def(&IGN_TABLES_2021),
    oil_def(&OIL_TABLES_2021),
];
static CHANNELS_2020: [ChannelDef; 3] = [
    fuel_def(&FUEL_TABLES_2020),
    ignition_def(&IGN_TABLES_2020),
    oil_def(&OIL_TABLES_2020),
];

/// The only software the editor will touch. An id belongs here only when a real
/// dump carrying exactly that id has been checked against the family's XDF:
/// program checksum, four valid checksum headers, and every axis of every
/// edited map reading cleanly. Do not add an id on the strength of its name;
/// other TPI models, older software and future releases stay out until a dump
/// of that exact software has been verified.
const VERIFIED_SOFTWARE: [(&str, EcuSoftware); 8] = [
    // 2021+ 300
    ("KM557EU2125101", EcuSoftware::Sw2021Plus),
    ("KM557EU2125102", EcuSoftware::Sw2021Plus),
    ("KM557EU2125103", EcuSoftware::Sw2021Plus),
    ("KM557EU2125104", EcuSoftware::Sw2021Plus),
    // 2021+ 250: the 250 and the 300 are treated as one software for the XDF.
    ("KM555EU2125101", EcuSoftware::Sw2021Plus),
    ("KM555EU2125103", EcuSoftware::Sw2021Plus),
    // 2020 300
    ("KM557EU2025001", EcuSoftware::Sw2020),
    ("KM557EU2025002", EcuSoftware::Sw2020),
];

impl EcuSoftware {
    /// Short name for messages.
    pub fn name(self) -> &'static str {
        match self {
            EcuSoftware::Sw2020 => "2020 software",
            EcuSoftware::Sw2021Plus => "2021+ software",
        }
    }

    /// The XDF the definitions for this software were taken from.
    pub fn xdf(self) -> &'static str {
        match self {
            EcuSoftware::Sw2020 => {
                "KM557EU2025002_300_TPI_Enhanced_v0.1.0_Claude_fable_52_2026-12-09.xdf"
            }
            EcuSoftware::Sw2021Plus => {
                "KM557EU2125101_300_TPI_Enhanced_v0.1.0_Claude_fable_52_2026-12-09.xdf"
            }
        }
    }

    /// The program checksum every image of this software carries.
    pub fn app_crc(self) -> u16 {
        match self {
            EcuSoftware::Sw2020 => APP_CRC_2020,
            EcuSoftware::Sw2021Plus => APP_CRC_2021_PLUS,
        }
    }
}

/// Human-readable list of the verified calibration ids, for messages.
pub fn verified_software_list() -> &'static str {
    "KM557EU2125101 to 104, KM555EU2125101, KM555EU2125103, KM557EU2025001 and KM557EU2025002"
}

/// Identify the software from a calibration id alone. Exact match against the
/// verified list only; nothing is matched by pattern.
pub fn identify_cal_id(cal_id: &str) -> Option<EcuSoftware> {
    VERIFIED_SOFTWARE
        .iter()
        .find(|(id, _)| *id == cal_id)
        .map(|&(_, sw)| sw)
}

/// The definition of a channel for one software.
pub fn channel_def(sw: EcuSoftware, ch: Channel) -> &'static ChannelDef {
    match sw {
        EcuSoftware::Sw2020 => &CHANNELS_2020[ch.index()],
        EcuSoftware::Sw2021Plus => &CHANNELS_2021[ch.index()],
    }
}

/// What is the same for a channel in every verified software: its name, unit,
/// limits and step sizes (not its tables). For the editor's display.
pub fn channel_info(ch: Channel) -> &'static ChannelDef {
    &CHANNELS_2021[ch.index()]
}

/// Ignition advance is limited by engine speed. More advance is the direction
/// that damages a two-stroke, so the most is allowed in the mid-range and
/// the least at the top.
///
/// * [`LimitRange::Standard`]: up to 10 degrees to 5250 RPM, 14 from 5500 to
///   7000, 10 from 7500 to 8500, 7 at 9000 and 3 from 9250 up.
/// * [`LimitRange::Expert`]: up to 15 degrees to 5000 RPM, 21 from 6000 to
///   7000, 20 at 7500, 14 at 8000, and the same 7 and 3 at the top. It is
///   only used when the user has asked for it and been warned.
///
/// Between the listed speeds the limit moves in a straight line. Retard is
/// limited to 26 degrees at any speed in both.
///
/// Fuel and oil follow the same two ranges. More fuel (to +30 %) and more oil
/// (to +140 %) are the safe direction and are in the standard range. Less
/// fuel and less oil are the direction that seizes a two-stroke: the standard
/// range stops at -10 % of each, and the expert range goes to -14 % of fuel
/// and -28 % of oil, and to +200 % of oil.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LimitRange {
    #[default]
    Standard,
    Expert,
}

/// More fuel, in both ranges; less fuel, in each.
pub const FUEL_RICH_LIMIT: f32 = 30.0;
pub const FUEL_LEAN_STANDARD: f32 = -10.0;
pub const FUEL_LEAN_EXPERT: f32 = -14.0;
/// More oil and less oil, in each range.
pub const OIL_MORE_STANDARD: f32 = 140.0;
pub const OIL_MORE_EXPERT: f32 = 200.0;
pub const OIL_LESS_STANDARD: f32 = -10.0;
pub const OIL_LESS_EXPERT: f32 = -28.0;

/// The most that may be taken from a cell of `ch` in `range` (a negative
/// number): less fuel, less oil, or ignition retard.
pub fn min_adjustment_in(ch: Channel, range: LimitRange) -> f32 {
    match (ch, range) {
        (Channel::Fuel, LimitRange::Standard) => FUEL_LEAN_STANDARD,
        (Channel::Fuel, LimitRange::Expert) => FUEL_LEAN_EXPERT,
        (Channel::Oil, LimitRange::Standard) => OIL_LESS_STANDARD,
        (Channel::Oil, LimitRange::Expert) => OIL_LESS_EXPERT,
        (Channel::Ignition, _) => IGN_RETARD_LIMIT,
    }
}

const IGN_ADVANCE_STANDARD: [(f32, f32); 7] = [
    (5250.0, 10.0),
    (5500.0, 14.0),
    (7000.0, 14.0),
    (7500.0, 10.0),
    (8500.0, 10.0),
    (9000.0, 7.0),
    (9250.0, 3.0),
];
const IGN_ADVANCE_EXPERT: [(f32, f32); 9] = [
    (5000.0, 15.0),
    (5250.0, 18.0),
    (6000.0, 21.0),
    (7000.0, 21.0),
    (7500.0, 20.0),
    (8000.0, 14.0),
    (8500.0, 12.0),
    (9000.0, 7.0),
    (9250.0, 3.0),
];
/// The most advance either range allows anywhere, and the most retard.
pub const IGN_ADVANCE_WIDEST: f32 = 21.0;
pub const IGN_RETARD_LIMIT: f32 = -26.0;

/// The advance limit of a range as (engine speed, degrees) points: the first
/// holds for every lower speed and the last for every higher one.
pub fn advance_table(range: LimitRange) -> &'static [(f32, f32)] {
    match range {
        LimitRange::Standard => &IGN_ADVANCE_STANDARD,
        LimitRange::Expert => &IGN_ADVANCE_EXPERT,
    }
}

/// The most that may be added to a cell of `ch` at engine speed `rpm` in
/// `range`. Only Ignition depends on the speed and the range; the others have
/// one upper limit.
pub fn max_adjustment_in(ch: Channel, rpm: f32, range: LimitRange) -> f32 {
    match (ch, range) {
        (Channel::Fuel, _) => return FUEL_RICH_LIMIT,
        (Channel::Oil, LimitRange::Standard) => return OIL_MORE_STANDARD,
        (Channel::Oil, LimitRange::Expert) => return OIL_MORE_EXPERT,
        (Channel::Ignition, _) => {}
    }
    let table = advance_table(range);
    let (first, last) = (table[0], table[table.len() - 1]);
    if rpm <= first.0 {
        return first.1;
    }
    for pair in table.windows(2) {
        let ((r0, a0), (r1, a1)) = (pair[0], pair[1]);
        if rpm <= r1 {
            return a0 + (a1 - a0) * (rpm - r0) / (r1 - r0);
        }
    }
    last.1
}

/// [`max_adjustment_in`] the standard range.
pub fn max_adjustment_at(ch: Channel, rpm: f32) -> f32 {
    max_adjustment_in(ch, rpm, LimitRange::Standard)
}

/// The most that may be added anywhere in `range`.
pub fn widest_adjustment(ch: Channel, range: LimitRange) -> f32 {
    if ch != Channel::Ignition {
        return max_adjustment_in(ch, 0.0, range);
    }
    advance_table(range)
        .iter()
        .fold(0.0, |m: f32, p| m.max(p.1))
}

/// The upper limit of a grid cell in column `col` of `ch`. Fuel and Ignition
/// columns are at [`RPM_NODES`]; Oil has one limit for every cell.
pub fn cell_max_in(ch: Channel, col: usize, range: LimitRange) -> f32 {
    match RPM_NODES.get(col) {
        Some(&rpm) if !ch.rows_on_map() => max_adjustment_in(ch, rpm, range),
        _ => max_adjustment_in(ch, 0.0, range),
    }
}

/// [`cell_max_in`] the standard range.
pub fn cell_max(ch: Channel, col: usize) -> f32 {
    cell_max_in(ch, col, LimitRange::Standard)
}

/// Round a grid value in column `col` to what the editor works in and keep
/// it inside that cell's limits.
pub fn snap_cell_in(ch: Channel, col: usize, value: f32, range: LimitRange) -> f32 {
    snap_adjustment(ch, value).clamp(min_adjustment_in(ch, range), cell_max_in(ch, col, range))
}

/// [`snap_cell_in`] the standard range.
pub fn snap_cell(ch: Channel, col: usize, value: f32) -> f32 {
    snap_cell_in(ch, col, value, LimitRange::Standard)
}

/// Keep a grid value inside the channel's widest limits (see [`cell_max`]
/// for the limit of a particular cell).
pub fn clamp_adjustment(ch: Channel, value: f32) -> f32 {
    let def = channel_info(ch);
    value.clamp(def.min_adj, def.max_adj)
}

/// Round a grid value to what the editor works in, inside the channel's
/// limits: whole percent, or whole degrees.
pub fn snap_adjustment(ch: Channel, value: f32) -> f32 {
    let def = channel_info(ch);
    let step = def.step_small;
    clamp_adjustment(ch, (value / step).round() * step)
}

fn read_raw(image: &[u8], off: usize, elem_bytes: usize) -> u32 {
    if elem_bytes == 1 {
        image[off] as u32
    } else {
        ((image[off] as u32) << 8) | image[off + 1] as u32
    }
}

/// Read an axis. `None` if it does not fit or is not a rising sequence with a
/// real range (erased flash, for instance), in which case it must not be trusted.
fn read_axis(image: &[u8], axis: &AxisDef, scale: f32) -> Option<Vec<f32>> {
    if axis.count < 2 || axis.offset + axis.count * axis.elem_bytes > image.len() {
        return None;
    }
    let mut out: Vec<f32> = Vec::with_capacity(axis.count);
    for i in 0..axis.count {
        let v = read_raw(image, axis.offset + i * axis.elem_bytes, axis.elem_bytes) as f32 * scale;
        if out.last().is_some_and(|&prev| v < prev) {
            return None;
        }
        out.push(v);
    }
    (out[out.len() - 1] > out[0]).then_some(out)
}

/// Decide whether an image may be edited, and with which definitions. Every
/// one of these must hold, or the image is refused untouched:
///
/// 1. its calibration id is on the verified list;
/// 2. the program checksum stored at [`APP_CRC_OFFSET`] is that family's;
/// 3. the program code really has that checksum (it is recomputed), so the
///    code is the code that was analysed, not merely labelled as it;
/// 4. every axis of every map the editor changes reads as a rising sequence,
///    as it does in every verified dump.
///
/// On refusal the error says which check failed, for the user.
pub fn check_editable(image: &[u8]) -> Result<EcuSoftware> {
    if image.len() != M3C_FLASH_SIZE {
        return Err(M3cError::NotEditable("Not a 256 KB ECU image".into()));
    }
    // 1. The calibration id must be one that was verified.
    let cal_id = extract_bin_cal_id(image);
    let Some(sw) = identify_cal_id(&cal_id) else {
        return Err(M3cError::NotEditable(format!(
            "ECU software '{}' has not been verified for editing",
            if cal_id.is_empty() {
                "(no id)"
            } else {
                &cal_id
            }
        )));
    };
    // 2. The calibration id is ordinary calibration data and can be wrong or
    //    edited; the program checksum says which code the image carries.
    let stored = ((image[APP_CRC_OFFSET] as u16) << 8) | image[APP_CRC_OFFSET + 1] as u16;
    if stored != sw.app_crc() {
        return Err(M3cError::NotEditable(format!(
            "The calibration id says {}, but the program in this file is not that software",
            sw.name()
        )));
    }
    // 3. That field is only a label unless the code actually sums to it.
    let code_ok = verify_checksums(image).is_ok_and(|rep| {
        rep.blocks
            .iter()
            .any(|b| b.crc_offset == APP_CRC_OFFSET && b.is_valid() && b.computed_crc == stored)
    });
    if !code_ok {
        return Err(M3cError::NotEditable(format!(
            "The program code in this file does not match its checksum, so it is not the verified {}",
            sw.name()
        )));
    }
    // 4. The maps must be where the verified software has them.
    for ch in Channel::ALL {
        let def = channel_def(sw, ch);
        for t in def.tables {
            if read_axis(image, &t.rpm_axis, t.rpm_scale).is_none()
                || read_axis(image, &t.load_axis, 1.0).is_none()
            {
                return Err(M3cError::NotEditable(format!(
                    "The {} map axes in this file are not where the verified software has them",
                    def.name
                )));
            }
        }
    }
    Ok(sw)
}

/// A fingerprint of the maps the editor changes (both Lambda Setpoint maps,
/// both ignition maps and the oil map), in [`GRID_SLOTS`] order. `None` if a
/// map does not fit in the image.
pub fn editor_maps_fingerprint(image: &[u8], sw: EcuSoftware) -> Option<u32> {
    let mut bytes = Vec::new();
    for (ch, map) in GRID_SLOTS {
        let t = channel_def(sw, ch).tables.get(map)?;
        bytes.extend_from_slice(
            image.get(t.data_offset..t.data_offset + t.rows * t.cols * t.elem_bytes)?,
        );
    }
    Some(image_fingerprint(&bytes))
}

/// The factory maps, as [`editor_maps_fingerprint`], for each verified
/// software. They come from stock reads: the fuel, ignition and oil maps are
/// byte for byte the same in every stock read of a software number, and the
/// same across several numbers.
///
/// * `0x98F0_10E5` - stock `KM557EU2025002`, `2125101` and `2125102` (seven
///   reads). `KM557EU2025001` is listed with it: no stock read of that number
///   has been seen, and it is the earlier release of `2025002`.
/// * `0x98F0_F83F` - stock `KM557EU2125103` and `2125104` (fifteen reads).
/// * The two 250 numbers rest on one stock read each.
const STOCK_MAPS: [(&str, u32); 8] = [
    ("KM557EU2025001", 0x98F0_10E5),
    ("KM557EU2025002", 0x98F0_10E5),
    ("KM557EU2125101", 0x98F0_10E5),
    ("KM557EU2125102", 0x98F0_10E5),
    ("KM557EU2125103", 0x98F0_F83F),
    ("KM557EU2125104", 0x98F0_F83F),
    ("KM555EU2125101", 0xB3DE_EC28),
    ("KM555EU2125103", 0xB3DE_6A8B),
];

/// Settings and records of a file that the editor shows but does not change.
/// They are read from fixed places that are the same in the 2020 and 2021+
/// software (they are in both map definition files), and are shown so that a
/// change made outside the five maps the editor edits can be seen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FileInfo {
    /// The coolant temperatures, in degrees C, at which the radiator fan
    /// switches off and on, and the one for running it after shutdown.
    pub fan_off_c: i32,
    pub fan_on_c: i32,
    pub fan_after_c: i32,
    /// The rev limit in RPM: the lowest of the four thresholds the limiter uses.
    pub rev_limit_rpm: u32,
    /// The coolant temperature below which extra oil is given on a cold
    /// start, or `None` if that is switched off.
    pub cold_oil_below_c: Option<i32>,
    /// How much extra oil that is, in cc per hour (0 if it is switched off).
    pub cold_oil_cc_h: u32,
    /// How long the engine has run, in minutes, as the ECU recorded it when
    /// the file was read. `None` if the file holds no record that checks out
    /// (a file put together from parts, for instance).
    pub engine_minutes: Option<u32>,
}

const FAN_OFF_OFFSET: usize = 0xAE19;
const REV_LIMIT_OFFSETS: [usize; 4] = [0xAD83, 0xAD87, 0xAD9C, 0xADAE];
const COLD_OIL_TEMP_OFFSET: usize = 0xADF1;
const COLD_OIL_FLOW_OFFSET: usize = 0xADF2;
/// Temperatures are stored as degrees C plus 40.
const TEMP_OFFSET_C: i32 = 40;
/// The ECU keeps its running time in four records, written in turn. Each
/// holds the minutes as a 16-bit number and, 20 bytes before it, the same
/// number inverted, which is how a record that is whole is told from one
/// that is erased or half written. These are the places of the minutes.
const ENGINE_MINUTES_OFFSETS: [usize; 4] = [0x3A04E, 0x3A836, 0x3B04E, 0x3B836];
const ENGINE_MINUTES_CHECK_BEFORE: usize = 0x14;

/// How long the engine has run, in minutes: the largest of the records that
/// check out (the time only goes up, so the largest is the latest).
pub fn engine_minutes(image: &[u8]) -> Option<u32> {
    let word = |off: usize| Some(((*image.get(off)? as u32) << 8) | *image.get(off + 1)? as u32);
    ENGINE_MINUTES_OFFSETS
        .iter()
        .filter_map(|&off| {
            let (minutes, check) = (word(off)?, word(off - ENGINE_MINUTES_CHECK_BEFORE)?);
            (minutes != 0xFFFF && minutes + check == 0xFFFF).then_some(minutes)
        })
        .max()
}

/// Read the [`FileInfo`] of an image. `None` unless its calibration id is
/// verified software, since the places are only known for that.
pub fn file_info(image: &[u8]) -> Option<FileInfo> {
    identify_cal_id(&extract_bin_cal_id(image))?;
    if image.len() < M3C_FLASH_SIZE {
        return None;
    }
    let temp = |off: usize| image[off] as i32 - TEMP_OFFSET_C;
    let word = |off: usize| ((image[off] as u32) << 8) | image[off + 1] as u32;
    // Cold-start oil is off if its flow is zero or its temperature is the
    // lowest that can be stored.
    let cold_on = word(COLD_OIL_FLOW_OFFSET) != 0 && image[COLD_OIL_TEMP_OFFSET] != 0;
    Some(FileInfo {
        fan_off_c: temp(FAN_OFF_OFFSET),
        fan_on_c: temp(FAN_OFF_OFFSET + 1),
        fan_after_c: temp(FAN_OFF_OFFSET + 2),
        rev_limit_rpm: REV_LIMIT_OFFSETS
            .iter()
            .map(|&o| word(o))
            .min()
            .unwrap_or(0),
        cold_oil_below_c: cold_on.then(|| temp(COLD_OIL_TEMP_OFFSET)),
        // Stored in 256ths of a cc per hour.
        cold_oil_cc_h: if cold_on {
            word(COLD_OIL_FLOW_OFFSET) / 256
        } else {
            0
        },
        engine_minutes: engine_minutes(image),
    })
}

/// What [`FileInfo`] holds in a stock file of each verified software number,
/// from stock reads: (fan off, fan on, fan after, rev limit, cold-start oil).
/// `KM557EU2025001` is taken to be as `2025002`; no stock read of it has
/// been seen.
type FactoryValues = (i32, i32, i32, u32, Option<i32>);
const FACTORY_INFO: [(&str, FactoryValues); 8] = [
    ("KM557EU2025001", (85, 90, 90, 11000, None)),
    ("KM557EU2025002", (85, 90, 90, 11000, None)),
    ("KM557EU2125101", (85, 90, 90, 11000, None)),
    ("KM557EU2125102", (85, 90, 90, 11000, Some(10))),
    ("KM557EU2125103", (85, 90, 90, 11000, Some(10))),
    ("KM557EU2125104", (85, 90, 90, 10500, Some(10))),
    ("KM555EU2125101", (85, 90, 90, 11000, None)),
    ("KM555EU2125103", (85, 90, 90, 11000, Some(10))),
];

/// The factory settings for the software number of an image (its engine
/// minutes are `None`: every bike has its own). `None` if the number is not
/// verified.
pub fn factory_file_info(image: &[u8]) -> Option<FileInfo> {
    let cal_id = extract_bin_cal_id(image);
    let &(_, (fan_off_c, fan_on_c, fan_after_c, rev_limit_rpm, cold_oil_below_c)) =
        FACTORY_INFO.iter().find(|(id, _)| *id == cal_id)?;
    Some(FileInfo {
        fan_off_c,
        fan_on_c,
        fan_after_c,
        rev_limit_rpm,
        cold_oil_below_c,
        // Where the factory file has it on, it is 255 cc per hour.
        cold_oil_cc_h: if cold_oil_below_c.is_some() { 255 } else { 0 },
        engine_minutes: None,
    })
}

/// Whether an image still has the factory fuel, ignition and oil maps for its
/// software number. The editor's values are added to whatever is in the file
/// and its limits are measured from it, so on a file that was tuned before
/// they stack on that tune: `+8` degrees on top of 8 already added is 16.
/// `None` if the software is not on the verified list.
pub fn has_stock_maps(image: &[u8]) -> Option<bool> {
    let cal_id = extract_bin_cal_id(image);
    let sw = identify_cal_id(&cal_id)?;
    let stock = STOCK_MAPS.iter().find(|(id, _)| *id == cal_id)?.1;
    Some(editor_maps_fingerprint(image, sw) == Some(stock))
}

/// Position of an engine speed across the grid's RPM columns, 0 to 1.
pub fn rpm_to_grid(rpm: f32) -> f32 {
    let last = RPM_COLS - 1;
    if rpm <= RPM_NODES[0] {
        return 0.0;
    }
    if rpm >= RPM_NODES[last] {
        return 1.0;
    }
    for i in 0..last {
        if rpm <= RPM_NODES[i + 1] {
            let t = (rpm - RPM_NODES[i]) / (RPM_NODES[i + 1] - RPM_NODES[i]);
            return (i as f32 + t) / last as f32;
        }
    }
    1.0
}

/// Bilinearly sample a grid of `rows` load rows. `rpm_n` and `load_n` are
/// positions across the grid, 0 (first column / row) to 1 (last).
pub fn sample_overlay(ov: &Overlay, rows: usize, rpm_n: f32, load_n: f32) -> f32 {
    let rows = rows.clamp(1, MAX_LOAD_ROWS);
    let fx = rpm_n.clamp(0.0, 1.0) * (RPM_COLS - 1) as f32;
    let fy = load_n.clamp(0.0, 1.0) * (rows - 1) as f32;
    let (x0, y0) = (fx as usize, fy as usize);
    let x1 = (x0 + 1).min(RPM_COLS - 1);
    let y1 = (y0 + 1).min(rows - 1);
    let (tx, ty) = (fx - x0 as f32, fy - y0 as f32);
    let top = ov.adj[y0][x0] + (ov.adj[y0][x1] - ov.adj[y0][x0]) * tx;
    let bot = ov.adj[y1][x0] + (ov.adj[y1][x1] - ov.adj[y1][x0]) * tx;
    top + (bot - top) * ty
}

/// Which of a map's load breakpoints the rows of a coarse grid sit on: for
/// each of `rows` positions spread evenly from the bottom of the axis to the
/// top, the breakpoint nearest to it (the lower one on a tie). A row then
/// stands for a load the map really has, so a value entered on it lands on
/// that row of cells in full. For the verified software this gives 0, 17, 32,
/// 56 and 72 degrees of throttle for Fuel, and 0, 85, 180, 260 and 360 mg for
/// Ignition. `None` if the axis has too few distinct points.
fn row_point_indices(axis: &[f32], rows: usize) -> Option<Vec<usize>> {
    let (lo, hi) = (*axis.first()?, *axis.last()?);
    let mut out: Vec<usize> = Vec::with_capacity(rows);
    for i in 0..rows {
        let target = lo + (hi - lo) * i as f32 / (rows - 1) as f32;
        let mut best = 0;
        for (k, v) in axis.iter().enumerate() {
            if (v - target).abs() < (axis[best] - target).abs() {
                best = k;
            }
        }
        // Every row must be a different, higher point than the one before.
        if out.last().is_some_and(|&prev| axis[best] <= axis[prev]) {
            return None;
        }
        out.push(best);
    }
    Some(out)
}

/// Where a load value falls down a coarse grid whose rows sit at the loads
/// `row_loads`, as a position from 0 (first row) to 1 (last): on a row if it
/// is that row's load, otherwise between the two rows either side of it.
fn load_position(row_loads: &[f32], load: f32) -> f32 {
    let last = row_loads.len() - 1;
    if load <= row_loads[0] {
        return 0.0;
    }
    for k in 0..last {
        if load <= row_loads[k + 1] {
            let t = (load - row_loads[k]) / (row_loads[k + 1] - row_loads[k]);
            return (k as f32 + t) / last as f32;
        }
    }
    1.0
}

/// The loads, in raw axis units, that the rows of a coarse grid stand for:
/// the map's own points from [`row_point_indices`], or evenly spaced values
/// if the axis does not have enough distinct points.
fn coarse_row_loads(axis: &[f32], rows: usize) -> Vec<f32> {
    match row_point_indices(axis, rows) {
        Some(idx) => idx.into_iter().map(|i| axis[i]).collect(),
        None => {
            let (lo, hi) = (axis[0], axis[axis.len() - 1]);
            (0..rows)
                .map(|i| lo + (hi - lo) * i as f32 / (rows - 1) as f32)
                .collect()
        }
    }
}

/// The load-axis value, in display units, that each grid row of `ch` stands
/// for in its first table (low to high). For Oil these are the map's own load
/// rows. For Fuel and Ignition they are five of the map's own load points,
/// chosen to be spread across the axis. `None` if the axis cannot be read.
pub fn load_row_values(image: &[u8], sw: EcuSoftware, ch: Channel) -> Option<Vec<f32>> {
    let def = channel_def(sw, ch);
    let axis = read_axis(image, &def.tables.first()?.load_axis, def.load_scale)?;
    let rows = ch.load_rows();
    if ch.rows_on_map() {
        return (axis.len() == rows).then_some(axis);
    }
    Some(coarse_row_loads(&axis, rows))
}

/// Turn a Fuel or Ignition grid from an older edit record, whose five rows
/// were spread evenly across the load axis, into a grid on the map's own load
/// points: each row gets what the old grid gave the cells at that row's load,
/// rounded to the editor's whole numbers. Between rows the two grids blend
/// differently, so the result is the nearest equivalent, not an exact copy.
/// `None` if the axis cannot be read.
pub fn coarse_grid_from_even_rows(
    image: &[u8],
    sw: EcuSoftware,
    ch: Channel,
    old: &Overlay,
) -> Option<Overlay> {
    let axis = read_axis(image, &channel_def(sw, ch).tables.first()?.load_axis, 1.0)?;
    let rows = ch.load_rows();
    let (lo, span) = (axis[0], axis[axis.len() - 1] - axis[0]);
    let mut out = Overlay::default();
    let cols = ch.rpm_cols();
    for (row, load) in out.adj.iter_mut().zip(coarse_row_loads(&axis, rows)) {
        for (c, v) in row.iter_mut().take(cols).enumerate() {
            let rpm_n = c as f32 / (cols - 1) as f32;
            *v = snap_cell(ch, c, sample_overlay(old, rows, rpm_n, (load - lo) / span));
        }
    }
    Some(out)
}

/// The engine speed each grid column of `ch` stands for. For Oil these are
/// the oil map's own RPM columns, read from the image; for Fuel and Ignition
/// they are [`RPM_NODES`]. `None` if the axis cannot be read.
pub fn rpm_col_values(image: &[u8], sw: EcuSoftware, ch: Channel) -> Option<Vec<f32>> {
    if !ch.rows_on_map() {
        return Some(RPM_NODES.to_vec());
    }
    let t = channel_def(sw, ch).tables.first()?;
    let axis = read_axis(image, &t.rpm_axis, t.rpm_scale)?;
    (axis.len() == ch.rpm_cols()).then_some(axis)
}

/// Turn an Oil grid from an older edit record into the cell-for-cell grid
/// that does the same thing to the map: each cell gets what the old grid,
/// interpolated the old way, gave that cell of the map. Values are rounded to
/// whole percent. A grid already in [`OilLayout::MapCells`] is returned as it
/// is. `None` if the oil map's axes cannot be read.
pub fn oil_grid_from_older(
    image: &[u8],
    sw: EcuSoftware,
    old: &Overlay,
    layout: OilLayout,
) -> Option<Overlay> {
    if layout == OilLayout::MapCells {
        return Some(*old);
    }
    let t = channel_def(sw, Channel::Oil).tables.first()?;
    let load = read_axis(image, &t.load_axis, 1.0)?;
    let rpm = read_axis(image, &t.rpm_axis, t.rpm_scale)?;
    if load.len() != Channel::Oil.load_rows() || rpm.len() != Channel::Oil.rpm_cols() {
        return None;
    }
    let (lo, span) = (load[0], load[load.len() - 1] - load[0]);
    let (old_rows, _) = layout.dims();
    let mut out = Overlay::default();
    for (r, row) in out.adj.iter_mut().take(load.len()).enumerate() {
        let load_n = match layout {
            OilLayout::EvenRows => (load[r] - lo) / span,
            _ => r as f32 / (load.len() - 1) as f32,
        };
        for (c, v) in row.iter_mut().take(rpm.len()).enumerate() {
            let at = sample_overlay(old, old_rows, rpm_to_grid(rpm[c]), load_n);
            *v = snap_adjustment(Channel::Oil, at);
        }
    }
    Some(out)
}

/// Adjustments for every cell of one Fuel or Ignition map: the editor's
/// Detailed view. Values are in the channel's unit, indexed `[load][rpm]` on
/// the map's own load and RPM points (low to high), so each value goes to one
/// cell of the map and nowhere else. A map either has one of these or uses
/// its coarse [`Overlay`]; a cell grid made from a coarse grid by
/// [`cells_from_overlay`] changes the map exactly as that coarse grid does.
#[derive(Debug, Clone, PartialEq)]
pub struct CellGrid {
    pub loads: usize,
    pub rpms: usize,
    /// `loads * rpms` values, row by row.
    pub v: Vec<f32>,
}

impl CellGrid {
    pub fn zero(loads: usize, rpms: usize) -> Self {
        CellGrid {
            loads,
            rpms,
            v: vec![0.0; loads * rpms],
        }
    }

    pub fn get(&self, load: usize, rpm: usize) -> f32 {
        self.v[load * self.rpms + rpm]
    }

    pub fn set(&mut self, load: usize, rpm: usize, value: f32) {
        self.v[load * self.rpms + rpm] = value;
    }

    pub fn any_nonzero(&self) -> bool {
        self.v.iter().any(|&v| v != 0.0)
    }

    pub(crate) fn to_rows(&self) -> RawGrid {
        self.v.chunks(self.rpms).map(<[f32]>::to_vec).collect()
    }

    /// A cell grid from the rows of a file, which must be `loads` by `rpms`.
    pub(crate) fn from_rows(
        v: &RawGrid,
        loads: usize,
        rpms: usize,
    ) -> std::result::Result<Self, String> {
        if v.len() != loads || v.iter().any(|r| r.len() != rpms) {
            return Err(format!("a detailed grid is not {loads} rows of {rpms}"));
        }
        Ok(CellGrid {
            loads,
            rpms,
            v: v.iter().flatten().copied().collect(),
        })
    }
}

/// The size of the Detailed grid of `ch`, as (load rows, RPM columns): the
/// size of its maps. `None` for Oil, whose ordinary grid is already the map.
pub fn cell_dims(ch: Channel) -> Option<(usize, usize)> {
    if ch.rows_on_map() {
        return None;
    }
    let t = channel_info(ch).tables.first()?;
    Some(if t.rpm_is_rows {
        (t.cols, t.rows)
    } else {
        (t.rows, t.cols)
    })
}

/// The engine speed of each column of the Detailed grid of `ch`: the RPM
/// points of its maps. `None` if the axis cannot be read.
pub fn cell_rpm_values(image: &[u8], sw: EcuSoftware, ch: Channel) -> Option<Vec<f32>> {
    let (_, rpms) = cell_dims(ch)?;
    let t = channel_def(sw, ch).tables.first()?;
    let axis = read_axis(image, &t.rpm_axis, t.rpm_scale)?;
    (axis.len() == rpms).then_some(axis)
}

/// The load, in display units, of each row of the Detailed grid of `ch`: the
/// load points of its maps. `None` if the axis cannot be read.
pub fn cell_load_values(image: &[u8], sw: EcuSoftware, ch: Channel) -> Option<Vec<f32>> {
    let (loads, _) = cell_dims(ch)?;
    let def = channel_def(sw, ch);
    let axis = read_axis(image, &def.tables.first()?.load_axis, def.load_scale)?;
    (axis.len() == loads).then_some(axis)
}

/// The Detailed grid that does to a map exactly what the coarse grid `ov`
/// does: each cell gets the value the coarse grid gives it, already held to
/// the limits. The values are not rounded, so that nothing changes when a map
/// is taken from the Simple view to the Detailed one. `None` for Oil, or if
/// an axis cannot be read.
pub fn cells_from_overlay(
    image: &[u8],
    sw: EcuSoftware,
    ch: Channel,
    ov: &Overlay,
) -> Option<CellGrid> {
    cells_from_overlay_in(image, sw, ch, ov, LimitRange::Standard)
}

/// [`cells_from_overlay`] with the limits of `range`.
pub fn cells_from_overlay_in(
    image: &[u8],
    sw: EcuSoftware,
    ch: Channel,
    ov: &Overlay,
    range: LimitRange,
) -> Option<CellGrid> {
    let (loads, rpms) = cell_dims(ch)?;
    let def = channel_def(sw, ch);
    let t = def.tables.first()?;
    let rpm_axis = read_axis(image, &t.rpm_axis, t.rpm_scale)?;
    let load_axis = read_axis(image, &t.load_axis, 1.0)?;
    if rpm_axis.len() != rpms || load_axis.len() != loads {
        return None;
    }
    let grid_rows = ch.load_rows();
    let row_loads = coarse_row_loads(&load_axis, grid_rows);
    let mut out = CellGrid::zero(loads, rpms);
    for (l, &load) in load_axis.iter().enumerate() {
        let load_n = load_position(&row_loads, load);
        for (r, &rpm) in rpm_axis.iter().enumerate() {
            let v = sample_overlay(ov, grid_rows, rpm_to_grid(rpm), load_n).clamp(
                min_adjustment_in(ch, range),
                max_adjustment_in(ch, rpm, range),
            );
            out.set(l, r, v);
        }
    }
    Some(out)
}

/// What map `map` of `ch` holds in `image`, cell by cell and laid out as the
/// Detailed grid is, in the unit the map is read in: lambda for Fuel, degrees
/// of crank angle for Ignition (the map's steps of 0.46875 less 30, as in the
/// verified map definition files). `None` for Oil or if the map is not there.
pub fn cell_map_values(image: &[u8], sw: EcuSoftware, ch: Channel, map: usize) -> Option<CellGrid> {
    let (loads, rpms) = cell_dims(ch)?;
    let def = channel_def(sw, ch);
    let t = def.tables.get(map)?;
    if image.len() < t.data_offset + t.rows * t.cols * t.elem_bytes {
        return None;
    }
    let mut out = CellGrid::zero(loads, rpms);
    for r in 0..t.rows {
        for c in 0..t.cols {
            let (rpm_idx, load_idx) = if t.rpm_is_rows { (r, c) } else { (c, r) };
            let raw = read_raw(
                image,
                t.data_offset + (r * t.cols + c) * t.elem_bytes,
                t.elem_bytes,
            );
            let value = match def.mode {
                AdjustMode::Degrees => raw as f32 * def.unit_per_raw + IGN_DEG_AT_ZERO,
                AdjustMode::FuelViaLambda => raw as f32 * def.unit_per_raw + def.raw_offset,
                AdjustMode::Percent => raw as f32,
            };
            out.set(load_idx, rpm_idx, value);
        }
    }
    Some(out)
}

/// Round a Detailed value to the editor's whole numbers and keep it inside
/// the limits of a cell at engine speed `rpm`.
pub fn snap_cell_value(ch: Channel, rpm: f32, value: f32) -> f32 {
    snap_cell_value_in(ch, rpm, value, LimitRange::Standard)
}

/// [`snap_cell_value`] with the limits of `range`.
pub fn snap_cell_value_in(ch: Channel, rpm: f32, value: f32, range: LimitRange) -> f32 {
    let def = channel_info(ch);
    let v = if value.is_finite() { value } else { 0.0 };
    ((v / def.step_small).round() * def.step_small).clamp(
        min_adjustment_in(ch, range),
        max_adjustment_in(ch, rpm, range),
    )
}

/// A block of cells of a Detailed grid, corners included.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CellRect {
    pub load0: usize,
    pub rpm0: usize,
    pub load1: usize,
    pub rpm1: usize,
}

impl CellRect {
    /// The block with these two cells at opposite corners.
    pub fn between(a: (usize, usize), b: (usize, usize)) -> Self {
        CellRect {
            load0: a.0.min(b.0),
            rpm0: a.1.min(b.1),
            load1: a.0.max(b.0),
            rpm1: a.1.max(b.1),
        }
    }

    pub fn contains(&self, load: usize, rpm: usize) -> bool {
        (self.load0..=self.load1).contains(&load) && (self.rpm0..=self.rpm1).contains(&rpm)
    }
}

/// What can be done to a block of cells at once.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CellOp {
    /// Add this much to every cell.
    Add(f32),
    /// Set every cell to this.
    Set(f32),
    /// Move every cell halfway towards the average of the cells beside it.
    Smooth,
    /// Fill the block with an even blend between its four corner cells.
    Blend,
}

/// Do `op` to the cells of `rect`. Every cell touched is rounded to the
/// editor's whole numbers and held to the limits of its own engine speed
/// (`rpm_axis` is [`cell_rpm_values`]). A block that does not fit the grid is
/// left alone.
pub fn edit_cells(grid: &mut CellGrid, ch: Channel, rpm_axis: &[f32], rect: CellRect, op: CellOp) {
    edit_cells_in(grid, ch, rpm_axis, rect, op, LimitRange::Standard)
}

/// [`edit_cells`] with the limits of `range`.
pub fn edit_cells_in(
    grid: &mut CellGrid,
    ch: Channel,
    rpm_axis: &[f32],
    rect: CellRect,
    op: CellOp,
    range: LimitRange,
) {
    if rect.load1 >= grid.loads
        || rect.rpm1 >= grid.rpms
        || rect.load0 > rect.load1
        || rect.rpm0 > rect.rpm1
        || rpm_axis.len() != grid.rpms
    {
        return;
    }
    let before = grid.clone();
    let (dl, dr) = (rect.load1 - rect.load0, rect.rpm1 - rect.rpm0);
    for l in rect.load0..=rect.load1 {
        for (r, &rpm) in rpm_axis
            .iter()
            .enumerate()
            .take(rect.rpm1 + 1)
            .skip(rect.rpm0)
        {
            let old = before.get(l, r);
            let new = match op {
                CellOp::Add(d) => old + d,
                CellOp::Set(v) => v,
                CellOp::Smooth => {
                    let mut sum = 0.0;
                    let mut n = 0.0;
                    if l > 0 {
                        sum += before.get(l - 1, r);
                        n += 1.0;
                    }
                    if l + 1 < grid.loads {
                        sum += before.get(l + 1, r);
                        n += 1.0;
                    }
                    if r > 0 {
                        sum += before.get(l, r - 1);
                        n += 1.0;
                    }
                    if r + 1 < grid.rpms {
                        sum += before.get(l, r + 1);
                        n += 1.0;
                    }
                    if n == 0.0 {
                        old
                    } else {
                        (old + sum / n) / 2.0
                    }
                }
                CellOp::Blend => {
                    let tl = if dl == 0 {
                        0.0
                    } else {
                        (l - rect.load0) as f32 / dl as f32
                    };
                    let tr = if dr == 0 {
                        0.0
                    } else {
                        (r - rect.rpm0) as f32 / dr as f32
                    };
                    let top = before.get(rect.load0, rect.rpm0)
                        + (before.get(rect.load0, rect.rpm1) - before.get(rect.load0, rect.rpm0))
                            * tr;
                    let bot = before.get(rect.load1, rect.rpm0)
                        + (before.get(rect.load1, rect.rpm1) - before.get(rect.load1, rect.rpm0))
                            * tr;
                    top + (bot - top) * tl
                }
            };
            grid.set(l, r, snap_cell_value_in(ch, rpm, new, range));
        }
    }
}

/// How far a cell of a Detailed grid may be from the cell beside it before
/// the editor points it out: 5 % of fuel, 4 degrees of ignition. A single
/// cell far from its neighbours is usually a slip, and the engine passes
/// through it in an instant with nothing either side to blend it.
pub fn spike_threshold(ch: Channel) -> f32 {
    match ch {
        Channel::Ignition => 4.0,
        Channel::Fuel | Channel::Oil => 5.0,
    }
}

/// The cells of a Detailed grid that differ from a cell beside them (in the
/// same row or the same column) by more than [`spike_threshold`]: one flag
/// per cell, in the grid's order.
pub fn spike_cells(ch: Channel, grid: &CellGrid) -> Vec<bool> {
    let limit = spike_threshold(ch);
    let mut out = vec![false; grid.v.len()];
    for l in 0..grid.loads {
        for r in 0..grid.rpms {
            let here = grid.get(l, r);
            if r + 1 < grid.rpms && (here - grid.get(l, r + 1)).abs() > limit {
                out[l * grid.rpms + r] = true;
                out[l * grid.rpms + r + 1] = true;
            }
            if l + 1 < grid.loads && (here - grid.get(l + 1, r)).abs() > limit {
                out[l * grid.rpms + r] = true;
                out[(l + 1) * grid.rpms + r] = true;
            }
        }
    }
    out
}

/// What an apply actually did, in the channel's unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ApplyStats {
    /// Which definitions were used.
    pub software: EcuSoftware,
    /// Cells whose stored value changed.
    pub changed: usize,
    /// Cells that hit the bottom or top of the storable range.
    pub limited: usize,
    /// Smallest and largest change among changed cells.
    pub min_applied: f32,
    pub max_applied: f32,
}

fn apply_table(
    image: &mut [u8],
    def: &ChannelDef,
    t: &TableDef,
    ov: &Overlay,
    cells: Option<&CellGrid>,
    range: LimitRange,
    stats: &mut ApplyStats,
) {
    // Where each of the table's RPM and load breakpoints falls on the grid.
    // check_editable() has already established that both axes are usable.
    let (Some(rpm_axis), Some(load_axis)) = (
        read_axis(image, &t.rpm_axis, t.rpm_scale),
        read_axis(image, &t.load_axis, 1.0),
    ) else {
        return;
    };
    let (rpm_count, load_count) = if t.rpm_is_rows {
        (t.rows, t.cols)
    } else {
        (t.cols, t.rows)
    };
    if rpm_axis.len() != rpm_count || load_axis.len() != load_count {
        return;
    }
    // A grid that is the map itself is applied cell for cell. Otherwise the
    // grid's rows sit on five of the map's own load points, and each of the
    // map's breakpoints is placed on or between them by its value.
    let grid_rows = def.channel.load_rows();
    let row_loads = coarse_row_loads(&load_axis, grid_rows);
    let cell_for_cell =
        def.channel.rows_on_map() && load_count == grid_rows && rpm_count == def.channel.rpm_cols();
    let raw_max: i64 = if t.elem_bytes == 1 { 255 } else { 65535 };
    // A Detailed grid must be the size of the map.
    if cells.is_some_and(|g| g.loads != load_count || g.rpms != rpm_count) {
        return;
    }

    for r in 0..t.rows {
        for c in 0..t.cols {
            let (rpm_idx, load_idx) = if t.rpm_is_rows { (r, c) } else { (c, r) };
            let value = if let Some(g) = cells {
                g.get(load_idx, rpm_idx)
            } else if cell_for_cell {
                ov.adj[load_idx][rpm_idx]
            } else {
                sample_overlay(
                    ov,
                    grid_rows,
                    rpm_to_grid(rpm_axis[rpm_idx]),
                    load_position(&row_loads, load_axis[load_idx]),
                )
            }
            // Never past the limits, which for ignition advance depend on the
            // engine speed of this cell of the map.
            .clamp(
                min_adjustment_in(def.channel, range),
                max_adjustment_in(def.channel, rpm_axis[rpm_idx], range),
            );
            if value == 0.0 {
                continue;
            }
            let off = t.data_offset + (r * t.cols + c) * t.elem_bytes;
            let raw = read_raw(image, off, t.elem_bytes) as i64;
            let wanted: i64 = match def.mode {
                AdjustMode::Percent => (raw as f64 * (1.0 + value as f64 / 100.0)).round() as i64,
                AdjustMode::Degrees => raw + (value / def.unit_per_raw).round() as i64,
                AdjustMode::FuelViaLambda => {
                    // More fuel means a lower lambda target.
                    let lambda = raw as f64 * def.unit_per_raw as f64 + def.raw_offset as f64;
                    let target = lambda / (1.0 + value as f64 / 100.0);
                    ((target - def.raw_offset as f64) / def.unit_per_raw as f64).round() as i64
                }
            };
            let v = wanted.clamp(0, raw_max);
            if v == raw {
                continue;
            }
            if t.elem_bytes == 1 {
                image[off] = v as u8;
            } else {
                image[off] = (v >> 8) as u8;
                image[off + 1] = v as u8;
            }
            let applied = match def.mode {
                AdjustMode::Percent if raw != 0 => (v - raw) as f32 * 100.0 / raw as f32,
                AdjustMode::Percent => 0.0,
                AdjustMode::Degrees => (v - raw) as f32 * def.unit_per_raw,
                AdjustMode::FuelViaLambda => {
                    let before = raw as f64 * def.unit_per_raw as f64 + def.raw_offset as f64;
                    let after = v as f64 * def.unit_per_raw as f64 + def.raw_offset as f64;
                    ((before / after - 1.0) * 100.0) as f32
                }
            };
            if stats.changed == 0 {
                stats.min_applied = applied;
                stats.max_applied = applied;
            } else {
                stats.min_applied = stats.min_applied.min(applied);
                stats.max_applied = stats.max_applied.max(applied);
            }
            stats.changed += 1;
            if v != wanted {
                stats.limited += 1;
            }
        }
    }
}

/// Apply `ov` to one map of `ch` (`map` 0 is Map 1, 1 is Map 2), in place,
/// using the definitions for the software the image identifies as. No other
/// map is touched. Refuses any image that does not pass [`check_editable`],
/// without changing it. The caller must repair the checksums afterwards.
pub fn apply_overlay(
    image: &mut [u8],
    ch: Channel,
    map: usize,
    ov: &Overlay,
) -> Result<ApplyStats> {
    apply_grid(image, ch, map, ov, None, LimitRange::Standard)
}

/// [`apply_overlay`] with the limits of `range`.
pub fn apply_overlay_in(
    image: &mut [u8],
    ch: Channel,
    map: usize,
    ov: &Overlay,
    range: LimitRange,
) -> Result<ApplyStats> {
    apply_grid(image, ch, map, ov, None, range)
}

/// As [`apply_overlay`], from a Detailed grid: each value goes to its own
/// cell of the map, held to the limits of that cell. Refuses a grid that is
/// not the size of the map.
pub fn apply_cells(
    image: &mut [u8],
    ch: Channel,
    map: usize,
    cells: &CellGrid,
) -> Result<ApplyStats> {
    apply_cells_in(image, ch, map, cells, LimitRange::Standard)
}

/// [`apply_cells`] with the limits of `range`.
pub fn apply_cells_in(
    image: &mut [u8],
    ch: Channel,
    map: usize,
    cells: &CellGrid,
    range: LimitRange,
) -> Result<ApplyStats> {
    if cell_dims(ch) != Some((cells.loads, cells.rpms)) || cells.v.len() != cells.loads * cells.rpms
    {
        return Err(M3cError::NotEditable(format!(
            "The detailed {} grid is not the size of the map",
            channel_info(ch).name
        )));
    }
    apply_grid(image, ch, map, &Overlay::default(), Some(cells), range)
}

fn apply_grid(
    image: &mut [u8],
    ch: Channel,
    map: usize,
    ov: &Overlay,
    cells: Option<&CellGrid>,
    range: LimitRange,
) -> Result<ApplyStats> {
    let software = check_editable(image)?;
    let def = channel_def(software, ch);
    let Some(table) = def.tables.get(map) else {
        return Err(M3cError::NotEditable(format!(
            "{} has no Map {}",
            def.name,
            map + 1
        )));
    };
    let mut stats = ApplyStats {
        software,
        changed: 0,
        limited: 0,
        min_applied: 0.0,
        max_applied: 0.0,
    };
    apply_table(image, def, table, ov, cells, range, &mut stats);
    Ok(stats)
}

/// A 32-bit fingerprint of a whole image, for telling whether a tune file is
/// still the one that was saved (it is not a security check). Same value as
/// the TouchM3C handheld computes, so edit records work on both.
pub fn image_fingerprint(data: &[u8]) -> u32 {
    if data.is_empty() {
        return 0;
    }
    let (first, second) = data.split_at(data.len() / 2);
    let a = crc16_modbus_update(0xFFFF, first) as u32;
    let b = crc16_modbus_update(0x1D0F, second) as u32;
    (a << 16) | b
}

/// How an edited tune was made: the tune it started from and the grid that was
/// applied. Kept beside the edited tune (same name, `.adj`) so the tune can be
/// re-opened showing the values already entered, and re-saved by applying the
/// whole grid to the starting tune again. That keeps every adjustment, and the
/// editor's limits, measured against the starting tune instead of stacking.
///
/// The JSON form is the one the TouchM3C handheld writes, so a tune edited on
/// either can be adjusted on the other.
///
/// Record versions:
/// * 6 - as 5, with a Detailed grid (`fuel1c`, `fuel2c`, `ign1c`, `ign2c`:
///   one value per cell of the map, load rows by RPM columns) for each map
///   that was edited cell by cell. Written only when there is one, so a tune
///   edited in the Simple view alone still gets a version 5 record that
///   older editors read.
/// * 5 - one grid per map (`fuel1`, `fuel2`, `ign1`, `ign2`, `oil`). The oil
///   grid is the oil map itself, six load rows by eight RPM columns. The rows
///   of the fuel and ignition grids sit on five of the map's own load points.
/// * 4 - the fuel and ignition rows were spread evenly across the load axis.
/// * 3 - the oil grid had the map's six load rows but six columns at
///   [`RPM_NODES`].
/// * 2 - the oil grid had five rows spread evenly across the load axis.
/// * 1 - one grid per channel (`fuel`, `ign`, `oil`), applied to both maps.
///
/// Older versions are still read. Version 1 opens as the same grid on both
/// maps, which is what was done to that tune. An older oil grid is marked by
/// [`EditRecord::oil_layout`] and converted, once the starting tune is at
/// hand, by [`oil_grid_from_older`]; evenly spaced fuel and ignition rows are
/// marked by [`EditRecord::coarse_rows_even`] and converted by
/// [`coarse_grid_from_even_rows`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawEditRecord", into = "RawEditRecord")]
pub struct EditRecord {
    /// The starting tune, as `/tunes/<file name>` (the handheld's card path).
    /// Only the file name matters here: it is looked for beside the edited tune.
    pub base: String,
    /// [`image_fingerprint`] of the starting tune when it was edited.
    pub base_fp: u32,
    /// [`image_fingerprint`] of the edited tune as saved.
    pub result_fp: u32,
    /// One grid per map, indexed by [`Channel::grid_index`].
    pub grids: [Overlay; GRID_COUNT],
    /// The Detailed grid of each map that has one, indexed like `grids`. A
    /// map with one is made from it and its coarse grid is not applied.
    pub cells: [Option<CellGrid>; GRID_COUNT],
    /// Which ignition limits the values were entered under. Written as
    /// `"expert": true`, and only when it is the expert range.
    pub range: LimitRange,
    /// How the oil grid is laid out. Anything but [`OilLayout::MapCells`]
    /// must be converted before it is used.
    pub oil_layout: OilLayout,
    /// True for a record before version 5: the Fuel and Ignition grids have
    /// rows spread evenly across the load axis and must be converted with
    /// [`coarse_grid_from_even_rows`] before they are used.
    pub coarse_rows_even: bool,
}

pub(crate) type RawGrid = Vec<Vec<f32>>;

/// The record as it is written to the `.adj` file.
#[derive(Serialize, Deserialize)]
struct RawEditRecord {
    base: String,
    base_fp: u32,
    result_fp: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    v: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fuel1: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fuel2: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ign1: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ign2: Option<RawGrid>,
    // Version 1 only: one grid applied to both maps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fuel: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ign: Option<RawGrid>,
    oil: RawGrid,
    // Version 6: the Detailed grid of each map that has one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fuel1c: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fuel2c: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ign1c: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ign2c: Option<RawGrid>,
    // The expert ignition range was in use.
    #[serde(default, skip_serializing_if = "is_false")]
    expert: bool,
}

fn is_false(b: &bool) -> bool {
    !*b
}

impl From<EditRecord> for RawEditRecord {
    fn from(r: EditRecord) -> Self {
        let rows = |ch: Channel, map: usize| {
            Some(r.grids[ch.grid_index(map)].to_rows(ch.load_rows(), ch.rpm_cols()))
        };
        // An oil grid still in an older layout is written as it was read.
        let (oil_rows, oil_cols) = r.oil_layout.dims();
        RawEditRecord {
            // A record still in an older layout is written as it was read.
            v: Some(if r.coarse_rows_even {
                r.oil_layout.version()
            } else if r.cells.iter().any(Option::is_some) {
                EditRecord::CELLS_VERSION
            } else {
                EditRecord::VERSION
            }),
            fuel1c: r.cells[0].as_ref().map(CellGrid::to_rows),
            fuel2c: r.cells[1].as_ref().map(CellGrid::to_rows),
            ign1c: r.cells[2].as_ref().map(CellGrid::to_rows),
            ign2c: r.cells[3].as_ref().map(CellGrid::to_rows),
            expert: r.range == LimitRange::Expert,
            fuel1: rows(Channel::Fuel, 0),
            fuel2: rows(Channel::Fuel, 1),
            ign1: rows(Channel::Ignition, 0),
            ign2: rows(Channel::Ignition, 1),
            fuel: None,
            ign: None,
            oil: r.grids[4].to_rows(oil_rows, oil_cols),
            base: r.base,
            base_fp: r.base_fp,
            result_fp: r.result_fp,
        }
    }
}

impl TryFrom<RawEditRecord> for EditRecord {
    type Error = String;

    fn try_from(r: RawEditRecord) -> std::result::Result<Self, String> {
        let coarse = |g: &RawGrid| Overlay::from_rows(g, LOAD_ROWS, RPM_COLS);
        let version = r.v.unwrap_or(1);
        let oil_layout = match version {
            1 | 2 => OilLayout::EvenRows,
            3 => OilLayout::MapRows,
            4 | EditRecord::VERSION | EditRecord::CELLS_VERSION => OilLayout::MapCells,
            v => {
                return Err(format!(
                    "the record is version {v}, which this version of the editor does not know"
                ))
            }
        };
        let (oil_rows, oil_cols) = oil_layout.dims();
        let oil = Overlay::from_rows(&r.oil, oil_rows, oil_cols)?;
        let grids = if version == 1 {
            // Version 1: the one grid went into both maps.
            let (Some(fuel), Some(ign)) = (&r.fuel, &r.ign) else {
                return Err("the record has no fuel or ignition grid".into());
            };
            let (fuel, ign) = (coarse(fuel)?, coarse(ign)?);
            [fuel, fuel, ign, ign, oil]
        } else {
            let (Some(f1), Some(f2), Some(i1), Some(i2)) = (&r.fuel1, &r.fuel2, &r.ign1, &r.ign2)
            else {
                return Err("the record is missing a map's grid".into());
            };
            [coarse(f1)?, coarse(f2)?, coarse(i1)?, coarse(i2)?, oil]
        };
        let mut cells: [Option<CellGrid>; GRID_COUNT] = Default::default();
        if version == EditRecord::CELLS_VERSION {
            let sources = [&r.fuel1c, &r.fuel2c, &r.ign1c, &r.ign2c];
            for ((ch, map), src) in GRID_SLOTS.into_iter().zip(sources) {
                let (Some(rows), Some((loads, rpms))) = (src, cell_dims(ch)) else {
                    continue;
                };
                cells[ch.grid_index(map)] = Some(CellGrid::from_rows(rows, loads, rpms)?);
            }
        }
        Ok(EditRecord {
            base: r.base,
            base_fp: r.base_fp,
            result_fp: r.result_fp,
            grids,
            cells,
            range: if r.expert {
                LimitRange::Expert
            } else {
                LimitRange::Standard
            },
            oil_layout,
            coarse_rows_even: version < EditRecord::VERSION,
        })
    }
}

impl EditRecord {
    /// The handheld keeps tunes in this folder of its card.
    pub const CARD_TUNES_DIR: &'static str = "/tunes/";
    /// The record version this editor writes for a tune with no Detailed grid.
    pub const VERSION: u32 = 5;
    /// The record version it writes for a tune with one.
    pub const CELLS_VERSION: u32 = 6;

    /// The grid for one map of a channel (`map` 0 is Map 1).
    pub fn grid(&self, ch: Channel, map: usize) -> &Overlay {
        &self.grids[ch.grid_index(map)]
    }

    /// The file name of the starting tune, without any folder.
    pub fn base_file_name(&self) -> &str {
        self.base.rsplit(['/', '\\']).next().unwrap_or(&self.base)
    }

    /// A record can be edited by hand: never trust its values past the limits
    /// or off the editor's whole-number steps.
    pub fn clamp_to_limits(&mut self) {
        for (ch, map) in GRID_SLOTS {
            for row in self.grids[ch.grid_index(map)].adj.iter_mut() {
                for (col, v) in row.iter_mut().enumerate() {
                    // Whole numbers too: records written before ignition was
                    // entered in whole degrees hold values such as 0.9375.
                    *v = snap_cell_in(ch, col, if v.is_finite() { *v } else { 0.0 }, self.range);
                }
            }
            // Detailed values are held to the widest limits here, and to the
            // limit of each cell's own engine speed when they are applied.
            // They are not rounded: a grid brought over from the Simple view
            // holds the in-between values that view gave each cell.
            if let Some(g) = &mut self.cells[ch.grid_index(map)] {
                for v in g.v.iter_mut() {
                    *v = (if v.is_finite() { *v } else { 0.0 }).clamp(
                        min_adjustment_in(ch, self.range),
                        widest_adjustment(ch, self.range),
                    );
                }
            }
        }
    }
}

/// Builders for images that pass the editor's checks, shared by the tests of
/// this module and of `editor`.
#[cfg(test)]
pub(crate) mod testutil {
    use super::*;
    use crate::checksum::crc16_modbus;

    pub(crate) fn put_u16(b: &mut [u8], off: usize, v: u32) {
        b[off] = (v >> 8) as u8;
        b[off + 1] = v as u8;
    }

    pub(crate) fn fill_table(b: &mut [u8], t: &TableDef, raw: u32) {
        for i in 0..t.rows * t.cols {
            if t.elem_bytes == 1 {
                b[t.data_offset + i] = raw as u8;
            } else {
                put_u16(b, t.data_offset + i * 2, raw);
            }
        }
    }

    pub(crate) fn uniform(v: f32) -> Overlay {
        Overlay {
            adj: [[v; MAX_RPM_COLS]; MAX_LOAD_ROWS],
        }
    }

    /// The axes of every map the editor changes, with the values found in the dumps.
    pub(crate) fn put_axes(b: &mut [u8]) {
        const RPM30: [u32; 30] = [
            1000, 1500, 1700, 2000, 2250, 2500, 2750, 3000, 3250, 3500, 4000, 4250, 4500, 4750,
            5000, 5250, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000, 9250, 9500, 9750, 10000,
            10500, 11000,
        ];
        const RPM18: [u32; 18] = [
            1500, 2000, 3000, 4500, 4750, 5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000,
            9500, 10000, 10500, 11000,
        ];
        const TPS: [f32; 20] = [
            0.0, 0.5, 1.0, 2.0, 3.5, 5.0, 6.5, 8.0, 10.0, 12.0, 14.0, 17.0, 21.0, 26.0, 32.0, 40.0,
            48.0, 56.0, 64.0, 72.0,
        ];
        const AIR20: [u32; 20] = [
            0, 30, 45, 60, 75, 85, 95, 105, 125, 126, 150, 180, 200, 220, 240, 260, 290, 320, 340,
            360,
        ];
        const OIL_RPM: [u32; 8] = [1792, 3008, 4544, 4992, 5504, 7488, 9024, 9984];
        const OIL_AIR: [u32; 6] = [25, 45, 65, 100, 155, 360];
        for (i, v) in RPM30.iter().enumerate() {
            put_u16(b, 0x6D85 + i * 2, *v);
        }
        for (i, v) in RPM18.iter().enumerate() {
            put_u16(b, 0x6E25 + i * 2, *v);
        }
        for (i, v) in TPS.iter().enumerate() {
            put_u16(b, 0x6F39 + i * 2, (*v / 0.001_953_125) as u32);
        }
        for (i, v) in AIR20.iter().enumerate() {
            put_u16(b, 0x6CED + i * 2, v * 64);
        }
        for (i, v) in OIL_RPM.iter().enumerate() {
            b[0x6B19 + i] = (v / 64) as u8;
        }
        for (i, v) in OIL_AIR.iter().enumerate() {
            put_u16(b, 0x6AD5 + i * 2, v * 64);
        }
    }

    /// Give an image a program-checksum header (at offset 4) that is genuinely
    /// valid and equals `crc`: one descriptor covering 0x1E0-0x1FF, with two
    /// bytes in that range chosen so the range really sums to `crc`.
    pub(crate) fn put_program_checksum(b: &mut [u8], crc: u16) {
        b[..4].fill(0xFF);
        put_u16(b, 4, crc as u32);
        put_u16(b, 6, 1);
        b[8..16].copy_from_slice(&[0x00, 0xF0, 0x81, 0xE0, 0x00, 0xF0, 0x81, 0xFF]);
        for v in 0..=u16::MAX {
            b[0x1E0] = (v >> 8) as u8;
            b[0x1E1] = v as u8;
            if crc16_modbus(&b[0x1E0..0x200]) == crc {
                return;
            }
        }
        panic!("could not build a program checksum");
    }

    /// A minimal image that passes every check the editor makes for the
    /// software its calibration id names. `app_crc` overrides the checksum to
    /// build a mismatch.
    pub(crate) fn editor_buf(cal_id: &str, app_crc: Option<u16>) -> Vec<u8> {
        let mut b = vec![0u8; M3C_FLASH_SIZE];
        b[BIN_CAL_ID_OFFSET..BIN_CAL_ID_OFFSET + BIN_CAL_ID_LEN].copy_from_slice(cal_id.as_bytes());
        let crc = app_crc.unwrap_or_else(|| {
            identify_cal_id(cal_id).map_or(APP_CRC_2021_PLUS, EcuSoftware::app_crc)
        });
        put_program_checksum(&mut b, crc);
        put_axes(&mut b);
        b
    }

    pub(crate) fn std_buf() -> Vec<u8> {
        editor_buf("KM557EU2125101", None)
    }
}

#[cfg(test)]
mod tests {
    use super::testutil::*;
    use super::*;
    use crate::sample::synthetic_image;

    #[test]
    fn fuel_is_changed_through_the_lambda_maps_only() {
        let fuel = channel_info(Channel::Fuel);
        assert_eq!(fuel.mode, AdjustMode::FuelViaLambda);
        assert_eq!(fuel.tables.len(), 2);
        assert_eq!(fuel.tables[0].data_offset, 0x8410);
        assert_eq!(fuel.tables[1].data_offset, 0x8578);

        let mut buf = std_buf();
        fill_table(&mut buf, &fuel.tables[0], 128); // lambda 1.000
        fill_table(&mut buf, &fuel.tables[1], 128);
        buf[0x9000..0x9000 + 1800].fill(0x5A); // airflow maps: must stay as they are
        buf[0x8A76..0x8A76 + 1200].fill(0x5A);
        let st = apply_overlay(&mut buf, Channel::Fuel, 0, &uniform(20.0)).unwrap();
        assert_eq!(st.changed, 360);
        // +20 % fuel: lambda 1.000 / 1.2 = 0.833 -> raw 85 (0.832), i.e. +20.2 % actual.
        assert_eq!(buf[0x8410], 85);
        assert!((st.min_applied - 20.0).abs() < 0.3 && (st.max_applied - 20.0).abs() < 0.3);
        // Map 2 is a separate map and is left exactly as it was.
        assert!(buf[0x8578..0x8578 + 360].iter().all(|&b| b == 128));
        assert!(buf[0x9000..0x9000 + 1800].iter().all(|&b| b == 0x5A));
        assert!(buf[0x8A76..0x8A76 + 1200].iter().all(|&b| b == 0x5A));

        let none = apply_overlay(&mut buf, Channel::Fuel, 0, &Overlay::default()).unwrap();
        assert_eq!(none.changed, 0);
    }

    #[test]
    fn limits_hold_at_the_grid_and_when_applying() {
        // The widest limits of all (the expert range).
        assert_eq!(clamp_adjustment(Channel::Fuel, 500.0), 30.0);
        assert_eq!(clamp_adjustment(Channel::Fuel, -100.0), -14.0);
        assert_eq!(clamp_adjustment(Channel::Oil, 999.0), 200.0);
        assert_eq!(clamp_adjustment(Channel::Oil, -99.0), -28.0);
        // What each range allows. More fuel and more oil are the safe
        // direction; less of either is held tighter in the standard range.
        use LimitRange::{Expert, Standard};
        assert_eq!(min_adjustment_in(Channel::Fuel, Standard), -10.0);
        assert_eq!(min_adjustment_in(Channel::Fuel, Expert), -14.0);
        assert_eq!(max_adjustment_in(Channel::Fuel, 3000.0, Standard), 30.0);
        assert_eq!(max_adjustment_in(Channel::Fuel, 3000.0, Expert), 30.0);
        assert_eq!(min_adjustment_in(Channel::Oil, Standard), -10.0);
        assert_eq!(min_adjustment_in(Channel::Oil, Expert), -28.0);
        assert_eq!(max_adjustment_in(Channel::Oil, 3000.0, Standard), 140.0);
        assert_eq!(max_adjustment_in(Channel::Oil, 3000.0, Expert), 200.0);
        assert_eq!(min_adjustment_in(Channel::Ignition, Standard), -26.0);
        assert_eq!(min_adjustment_in(Channel::Ignition, Expert), -26.0);
        assert_eq!(snap_cell(Channel::Fuel, 2, -50.0), -10.0);
        assert_eq!(snap_cell_in(Channel::Fuel, 2, -50.0, Expert), -14.0);
        assert_eq!(snap_cell(Channel::Oil, 7, 500.0), 140.0);
        assert_eq!(snap_cell_in(Channel::Oil, 7, 500.0, Expert), 200.0);
        assert_eq!(snap_cell(Channel::Oil, 0, -50.0), -10.0);
        assert_eq!(snap_cell_in(Channel::Oil, 0, -50.0, Expert), -28.0);
        assert_eq!(cell_max_in(Channel::Oil, 7, Expert), 200.0);
        assert_eq!(clamp_adjustment(Channel::Ignition, 30.0), 21.0); // advance, at its widest
        assert_eq!(clamp_adjustment(Channel::Ignition, -30.0), -26.0); // retard
                                                                       // Ignition advance is limited by engine speed. The standard range:
                                                                       // 10 degrees to 5250 RPM, 14 from 5500 to 7000, 10 from 7500 to 8500,
                                                                       // 7 at 9000 and 3 from 9250, in straight lines between.
        for (rpm, deg) in [
            (1000.0, 10.0),
            (5250.0, 10.0),
            (5375.0, 12.0),
            (5500.0, 14.0),
            (7000.0, 14.0),
            (7250.0, 12.0),
            (7500.0, 10.0),
            (8500.0, 10.0),
            (9000.0, 7.0),
            (9250.0, 3.0),
            (11000.0, 3.0),
        ] {
            assert_eq!(max_adjustment_at(Channel::Ignition, rpm), deg, "{rpm}");
        }
        // The expert range, which is only used when asked for.
        for (rpm, deg) in [
            (1000.0, 15.0),
            (5000.0, 15.0),
            (5125.0, 16.5),
            (6000.0, 21.0),
            (7000.0, 21.0),
            (7500.0, 20.0),
            (8000.0, 14.0),
            (9000.0, 7.0),
            (9250.0, 3.0),
            (11000.0, 3.0),
        ] {
            assert_eq!(
                max_adjustment_in(Channel::Ignition, rpm, LimitRange::Expert),
                deg,
                "{rpm}"
            );
        }
        // The expert range is never tighter than the standard one.
        for rpm in (1000..=11000).step_by(50) {
            let r = rpm as f32;
            assert!(
                max_adjustment_in(Channel::Ignition, r, LimitRange::Expert)
                    >= max_adjustment_at(Channel::Ignition, r)
            );
        }
        assert_eq!(
            widest_adjustment(Channel::Ignition, LimitRange::Standard),
            14.0
        );
        assert_eq!(
            widest_adjustment(Channel::Ignition, LimitRange::Expert),
            IGN_ADVANCE_WIDEST
        );
        assert_eq!(widest_adjustment(Channel::Oil, LimitRange::Expert), 200.0);
        assert_eq!(widest_adjustment(Channel::Oil, LimitRange::Standard), 140.0);
        assert_eq!(max_adjustment_at(Channel::Fuel, 11000.0), 30.0);
        assert_eq!(
            max_adjustment_in(Channel::Fuel, 6000.0, LimitRange::Expert),
            30.0
        );
        let cols: Vec<f32> = (0..6).map(|c| cell_max(Channel::Ignition, c)).collect();
        assert_eq!(cols, [10.0, 10.0, 10.0, 14.0, 7.0, 3.0]);
        let cols: Vec<f32> = (0..6)
            .map(|c| cell_max_in(Channel::Ignition, c, LimitRange::Expert))
            .collect();
        assert_eq!(cols, [15.0, 15.0, 15.0, 21.0, 7.0, 3.0]);
        assert_eq!(cell_max(Channel::Oil, 7), 140.0);
        assert_eq!(snap_cell(Channel::Ignition, 2, 12.4), 10.0);
        assert_eq!(
            snap_cell_in(Channel::Ignition, 2, 12.4, LimitRange::Expert),
            12.0
        );
        assert_eq!(snap_cell(Channel::Ignition, 5, 9.4), 3.0);
        assert_eq!(snap_cell(Channel::Ignition, 3, -30.0), -26.0);
        assert_eq!(snap_cell(Channel::Fuel, 5, 99.0), 30.0);
        // Typed values are snapped to what can be stored.
        assert_eq!(snap_adjustment(Channel::Ignition, 0.9375), 1.0);
        assert_eq!(snap_adjustment(Channel::Ignition, -9.375), -9.0);
        assert_eq!(snap_adjustment(Channel::Ignition, 2.8125), 3.0);
        assert_eq!(snap_adjustment(Channel::Fuel, 4.6), 5.0);
        assert_eq!(snap_adjustment(Channel::Fuel, 99.0), 30.0);

        // A value past the limit that reaches apply_overlay anyway is clamped
        // too: fuel can be leaned by 10 % at most, never cut.
        let fuel = channel_info(Channel::Fuel);
        let mut buf = std_buf();
        fill_table(&mut buf, &fuel.tables[0], 128);
        fill_table(&mut buf, &fuel.tables[1], 128);
        let st = apply_overlay(&mut buf, Channel::Fuel, 0, &uniform(-100.0)).unwrap();
        assert_eq!(buf[0x8410], 156); // lambda 1.000 / 0.9 = 1.111 -> raw 156
        assert!((st.min_applied + 10.0).abs() < 0.3);
        assert_eq!(st.limited, 0);
        // The expert range goes to 14 % less fuel, and no further.
        let mut buf = std_buf();
        fill_table(&mut buf, &fuel.tables[0], 128);
        let st = apply_overlay_in(&mut buf, Channel::Fuel, 0, &uniform(-100.0), Expert).unwrap();
        assert_eq!(buf[0x8410], 170); // lambda 1.000 / 0.86 = 1.163 -> raw 170
        assert!((st.min_applied + 14.0).abs() < 0.3);
        // More fuel stops at 30 % in both.
        for range in [Standard, Expert] {
            let mut buf = std_buf();
            fill_table(&mut buf, &fuel.tables[0], 128);
            let st = apply_overlay_in(&mut buf, Channel::Fuel, 0, &uniform(99.0), range).unwrap();
            assert!((st.max_applied - 30.0).abs() < 0.5, "{}", st.max_applied);
        }
        // Oil: +140 % and -10 % in the standard range, +200 % and -28 % in
        // the expert one.
        let oil = channel_info(Channel::Oil);
        let get16 = |b: &[u8], off: usize| ((b[off] as u32) << 8) | b[off + 1] as u32;
        for (range, ask, raw) in [
            (Standard, 999.0, 2400),
            (Expert, 999.0, 3000),
            (Standard, -99.0, 900),
            (Expert, -99.0, 720),
        ] {
            let mut buf = std_buf();
            fill_table(&mut buf, &oil.tables[0], 1000);
            apply_overlay_in(&mut buf, Channel::Oil, 0, &uniform(ask), range).unwrap();
            assert_eq!(get16(&buf, 0xA4C8), raw, "{range:?} {ask}");
        }
    }

    /// Ignition is stored as raw * 0.46875 - 30 degrees, so it is moved in
    /// degrees (whole raw steps), in the one map that was asked for.
    #[test]
    fn ignition_is_adjusted_in_degrees() {
        let ign = channel_info(Channel::Ignition);
        assert_eq!(ign.mode, AdjustMode::Degrees);
        let mut buf = std_buf();
        fill_table(&mut buf, &ign.tables[0], 100); // 16.875 deg
        fill_table(&mut buf, &ign.tables[1], 40); // -11.25 deg: a percentage would move this the wrong amount
        let st = apply_overlay(&mut buf, Channel::Ignition, 0, &uniform(-2.0 * 0.46875)).unwrap();
        assert_eq!(st.changed, 600);
        assert_eq!(buf[0x7AA5], 98);
        assert_eq!(buf[0x7CFD], 40); // Map 2: untouched
        assert_eq!(st.min_applied, -0.9375);
        assert_eq!(st.max_applied, -0.9375);
        // The same adjustment asked of Map 2 moves Map 2 by the same two steps.
        let st2 = apply_overlay(&mut buf, Channel::Ignition, 1, &uniform(-2.0 * 0.46875)).unwrap();
        assert_eq!(st2.changed, 600);
        assert_eq!(buf[0x7CFD], 38);
        assert_eq!(buf[0x7AA5], 98);

        // One step is the smallest change, and it does change the map.
        apply_overlay(&mut buf, Channel::Ignition, 0, &uniform(ign.step_small)).unwrap();
        assert_eq!(buf[0x7AA5], 100); // one degree is two steps

        // Whole degrees are applied as the nearest whole number of steps:
        // never more than a quarter of a degree from what was entered, and
        // the widest limits are 21 degrees of advance and 26 of retard.
        assert_eq!(
            (ign.min_adj, ign.max_adj, ign.step_small),
            (-26.0, 21.0, 1.0)
        );
        for (deg, steps) in [
            (1, 2),
            (2, 4),
            (3, 6),
            (8, 17),
            (10, 21),
            (-1, -2),
            (-4, -9),
            (-9, -19),
            (-20, -43),
            (-26, -55),
        ] {
            let mut img = std_buf();
            fill_table(&mut img, &ign.tables[0], 100);
            let st = apply_overlay(&mut img, Channel::Ignition, 0, &uniform(deg as f32)).unwrap();
            assert_eq!(img[0x7AA5] as i32, 100 + steps, "{deg} deg");
            assert!((st.max_applied - deg as f32).abs() <= 0.25, "{deg} deg");
        }
    }

    /// A grid column lands on the map cells at that engine speed, and the
    /// value entered is what those cells get.
    #[test]
    fn the_grid_follows_the_maps_own_axes() {
        let get16 = |b: &[u8], off: usize| ((b[off] as u32) << 8) | b[off + 1] as u32;
        let fuel = channel_info(Channel::Fuel);
        let mut buf = std_buf();
        fill_table(&mut buf, &fuel.tables[0], 128);
        fill_table(&mut buf, &fuel.tables[1], 128);
        let mut ov = Overlay::default();
        ov.adj[4][3] = 10.0; // full throttle / 7k
        let st = apply_overlay(&mut buf, Channel::Fuel, 0, &ov).unwrap();
        // In the Lambda Setpoint RPM axis, 7000 RPM is row 9, 9000 is row 13, 5000 is row 5.
        let cell = |t: &TableDef, rpm_idx: usize, tps_idx: usize| {
            buf[t.data_offset + rpm_idx * t.cols + tps_idx]
        };
        assert_eq!(cell(&fuel.tables[0], 9, 19), 105); // 7000 RPM, 72 deg: +10 % (lambda 0.910)
        assert_eq!(cell(&fuel.tables[0], 10, 19), 110); // 7500 RPM: three quarters of it
        assert_eq!(cell(&fuel.tables[0], 13, 19), 128); // 9000 RPM: the next column, untouched
        assert_eq!(cell(&fuel.tables[0], 5, 19), 128); // 5000 RPM: untouched
        assert_eq!(cell(&fuel.tables[1], 9, 19), 128); // Map 2: untouched
        assert!((st.max_applied - 10.0).abs() < 0.5);
        assert!((rpm_to_grid(7000.0) - 0.6).abs() < 1e-4);

        // Oil's rows are the oil map's own load rows; fuel's are evenly spaced.
        let oil_rows = load_row_values(&buf, EcuSoftware::Sw2021Plus, Channel::Oil).unwrap();
        assert_eq!(oil_rows, [25.0, 45.0, 65.0, 100.0, 155.0, 360.0]);
        assert_eq!(
            (Channel::Oil.load_rows(), Channel::Fuel.load_rows()),
            (6, 5)
        );
        // A value on one oil row lands on that map row in full and on no other.
        let oil = &channel_info(Channel::Oil).tables[0];
        let mut img = std_buf();
        fill_table(&mut img, oil, 10000);
        let mut ov = Overlay::default();
        ov.adj[4] = [110.0; MAX_RPM_COLS]; // the 155 mg row
        let st = apply_overlay(&mut img, Channel::Oil, 0, &ov).unwrap();
        assert_eq!(st.changed, oil.cols);
        assert!((st.min_applied - 110.0).abs() < 0.01 && (st.max_applied - 110.0).abs() < 0.01);
        let row = |r: usize| get16(&img, oil.data_offset + r * oil.cols * 2);
        assert_eq!((row(3), row(4), row(5)), (10000, 21000, 10000));

        // Oil's columns are the oil map's own RPM columns too, so the Oil grid
        // is the map itself: a value in one cell lands in that one map cell.
        let oil_cols = rpm_col_values(&buf, EcuSoftware::Sw2021Plus, Channel::Oil).unwrap();
        assert_eq!(
            oil_cols,
            [1792.0, 3008.0, 4544.0, 4992.0, 5504.0, 7488.0, 9024.0, 9984.0]
        );
        assert_eq!(
            rpm_col_values(&buf, EcuSoftware::Sw2021Plus, Channel::Fuel).unwrap(),
            RPM_NODES
        );
        assert_eq!((Channel::Oil.rpm_cols(), Channel::Fuel.rpm_cols()), (8, 6));
        let mut one = std_buf();
        fill_table(&mut one, oil, 10000);
        let before = one.clone();
        let mut ov = Overlay::default();
        ov.adj[2][5] = 90.0; // 65 mg, 7488 RPM
        let st = apply_overlay(&mut one, Channel::Oil, 0, &ov).unwrap();
        assert_eq!(
            (st.changed, st.min_applied, st.max_applied),
            (1, 90.0, 90.0)
        );
        let off = oil.data_offset + (2 * oil.cols + 5) * 2;
        assert_eq!(get16(&one, off), 19000);
        assert_eq!(one[..off], before[..off]);
        assert_eq!(one[off + 2..], before[off + 2..]);

        // A grid from when oil had the map's rows but six columns at fixed
        // engine speeds becomes the cell-for-cell grid that does the same:
        // 90 % at 7000 RPM reached the 5504 column at 23 % and 7488 at 68 %.
        let mut old = Overlay::default();
        old.adj[2][3] = 90.0;
        let made =
            oil_grid_from_older(&buf, EcuSoftware::Sw2021Plus, &old, OilLayout::MapRows).unwrap();
        assert_eq!(made.adj[2], [0.0, 0.0, 0.0, 0.0, 23.0, 68.0, 0.0, 0.0]);
        assert!(made
            .adj
            .iter()
            .enumerate()
            .all(|(r, row)| r == 2 || row.iter().all(|&v| v == 0.0)));
        // A grid already cell for cell is left as it is.
        assert_eq!(
            oil_grid_from_older(&buf, EcuSoftware::Sw2021Plus, &made, OilLayout::MapCells),
            Some(made)
        );

        // The rows of the Fuel and Ignition grids sit on five of the map's
        // own load points, spread across the axis, for the editor to show.
        let rows = load_row_values(&buf, EcuSoftware::Sw2021Plus, Channel::Fuel).unwrap();
        assert_eq!(rows, [0.0, 17.0, 32.0, 56.0, 72.0]);
        let rows = load_row_values(&buf, EcuSoftware::Sw2021Plus, Channel::Ignition).unwrap();
        assert_eq!(rows, [0.0, 85.0, 180.0, 260.0, 360.0]);
        // Evenly spaced targets pick the nearest point, the lower on a tie.
        assert_eq!(
            row_point_indices(&[0.0, 1.0, 2.0, 3.0, 4.0], 3),
            Some(vec![0, 2, 4])
        );
        assert_eq!(
            row_point_indices(&[0.0, 1.0, 3.0, 4.0], 3),
            Some(vec![0, 1, 3])
        );
        assert_eq!(row_point_indices(&[0.0, 4.0], 3), None); // too few points
        assert_eq!(load_position(&[0.0, 10.0, 30.0], 10.0), 0.5);
        assert_eq!(load_position(&[0.0, 10.0, 30.0], 20.0), 0.75);
        assert_eq!(load_position(&[0.0, 10.0, 30.0], 99.0), 1.0);

        // So a value on a row lands on that row of cells in full, and blends
        // to the rows either side. +25 % on the middle fuel row (32 degrees):
        let fuel = channel_info(Channel::Fuel);
        let mut img = std_buf();
        fill_table(&mut img, &fuel.tables[0], 128);
        let mut ov = Overlay::default();
        ov.adj[2] = [25.0; MAX_RPM_COLS];
        let st = apply_overlay(&mut img, Channel::Fuel, 0, &ov).unwrap();
        let pct = |tps_idx: usize| {
            let raw = img[fuel.tables[0].data_offset + 9 * 20 + tps_idx] as f64;
            (1.0 / (raw * 0.003_906_25 + 0.5) - 1.0) * 100.0
        };
        assert!((pct(14) - 25.0).abs() < 0.4, "{}", pct(14)); // 32 deg: in full
        assert!((st.max_applied - 25.0).abs() < 0.4);
        assert!((pct(13) - 15.0).abs() < 0.4, "{}", pct(13)); // 26 deg: 9/15 of the way from 17
        assert!((pct(15) - 16.7).abs() < 0.4, "{}", pct(15)); // 40 deg: 16/24 of the way from 56
        assert_eq!((pct(11), pct(17)), (0.0, 0.0)); // 17 and 56 deg: the rows either side
                                                    // -4 degrees on the second ignition row (85 mg) is 9 whole steps there.
        let ign = channel_info(Channel::Ignition);
        let mut img = std_buf();
        fill_table(&mut img, &ign.tables[0], 100);
        let mut ov = Overlay::default();
        ov.adj[1] = [-4.0; MAX_RPM_COLS];
        apply_overlay(&mut img, Channel::Ignition, 0, &ov).unwrap();
        let steps = |air_idx: usize| img[ign.tables[0].data_offset + 7 * 20 + air_idx] as i32 - 100;
        assert_eq!((steps(0), steps(5), steps(11)), (0, -9, 0)); // 0, 85 and 180 mg

        // A grid from when the rows were evenly spaced (0, 18, 36, 54, 72
        // degrees) becomes the nearest equivalent on the map's points: each
        // row shows what the cells at its load received.
        let mut old = Overlay::default();
        old.adj[2] = [25.0; MAX_RPM_COLS]; // 36 degrees
        let made =
            coarse_grid_from_even_rows(&buf, EcuSoftware::Sw2021Plus, Channel::Fuel, &old).unwrap();
        let col0: Vec<f32> = (0..5).map(|r| made.adj[r][0]).collect();
        assert_eq!(col0, [0.0, 0.0, 19.0, 0.0, 0.0]); // 32 deg had 25 * (1 - 4/18)
        assert_eq!(made.adj[2][..6], [19.0; 6]);
        assert_eq!(made.adj[2][6..], [0.0; 2]);
    }

    /// Adjusting an edited tune means applying the changed grid to the tune it
    /// was made from. Then the grid values are totals, and the limits hold
    /// however many times the tune is adjusted.
    #[test]
    fn readjusting_does_not_stack() {
        let fuel = channel_info(Channel::Fuel);
        let ign = channel_info(Channel::Ignition);
        let mut start = std_buf();
        for t in fuel.tables {
            fill_table(&mut start, t, 128);
        }
        for t in ign.tables {
            fill_table(&mut start, t, 100);
        }
        let fuel_pct = |b: &[u8]| ((1.0 / (b[0x8410] as f64 * 0.003_906_25 + 0.5)) - 1.0) * 100.0;

        let mut edit1 = start.clone();
        apply_overlay(&mut edit1, Channel::Fuel, 0, &uniform(5.0)).unwrap();
        // The rider wants +7 instead: the remembered grid goes from 5 to 7 and
        // is applied to the starting tune again.
        let mut edit2 = start.clone();
        apply_overlay(&mut edit2, Channel::Fuel, 0, &uniform(7.0)).unwrap();
        assert!((fuel_pct(&edit2) - 7.0).abs() < 0.4);
        // Applying +7 to the already-edited tune instead would have stacked to about +12.
        let mut stacked = edit1.clone();
        apply_overlay(&mut stacked, Channel::Fuel, 0, &uniform(7.0)).unwrap();
        assert!(fuel_pct(&stacked) > 11.0);

        // Pressing the lean and advance limits again and again never passes them.
        let (mut lean, mut advance) = (Overlay::default(), Overlay::default());
        let mut tune = start.clone();
        for _ in 0..5 {
            for v in lean.adj.iter_mut().flatten() {
                *v = clamp_adjustment(Channel::Fuel, *v - 10.0);
            }
            for v in advance.adj.iter_mut().flatten() {
                *v = clamp_adjustment(Channel::Ignition, *v + ign.step_large);
            }
            tune = start.clone(); // always from the starting tune
            apply_overlay(&mut tune, Channel::Fuel, 0, &lean).unwrap();
            apply_overlay(&mut tune, Channel::Ignition, 0, &advance).unwrap();
        }
        assert!((fuel_pct(&tune) + 10.0).abs() < 0.4);
        // 1000 RPM: 100 + 21 steps, 10 deg, the advance limit low down.
        assert_eq!(tune[0x7AA5], 121);
        // 11000 RPM: 100 + 6 steps, 2.8 deg, the advance limit at the top.
        assert_eq!(tune[0x7AA5 + 29 * 20], 106);

        // Asking for the most everywhere gives each cell of the map the
        // limit of its own engine speed.
        let mut img = start.clone();
        apply_overlay(&mut img, Channel::Ignition, 0, &uniform(21.0)).unwrap();
        let steps = |img: &[u8], rpm_row: usize| img[0x7AA5 + rpm_row * 20 + 3] as i32 - 100;
        assert_eq!(steps(&img, 14), 21); // 5000 RPM: 10 deg
        assert_eq!(steps(&img, 17), 30); // 6000 RPM: 14 deg
        assert_eq!(steps(&img, 19), 30); // 7000 RPM: 14 deg
        assert_eq!(steps(&img, 20), 21); // 7500 RPM: 10 deg
        assert_eq!(steps(&img, 23), 15); // 9000 RPM: 7 deg
        assert_eq!(steps(&img, 24), 6); // 9250 RPM: 3 deg
        assert_eq!(steps(&img, 27), 6); // 10000 RPM
                                        // The expert range allows more, except at the top.
        let mut img = start.clone();
        apply_overlay_in(
            &mut img,
            Channel::Ignition,
            0,
            &uniform(21.0),
            LimitRange::Expert,
        )
        .unwrap();
        assert_eq!(steps(&img, 14), 32); // 5000 RPM: 15 deg
        assert_eq!(steps(&img, 17), 45); // 6000 RPM: 21 deg
        assert_eq!(steps(&img, 20), 43); // 7500 RPM: 20 deg
        assert_eq!(steps(&img, 23), 15); // 9000 RPM: 7 deg
        assert_eq!(steps(&img, 27), 6); // 10000 RPM: 3 deg
                                        // Retard is the same at every speed, in both.
        let mut img = start.clone();
        apply_overlay(&mut img, Channel::Ignition, 0, &uniform(-99.0)).unwrap();
        assert!((0..30).all(|r| img[0x7AA5 + r * 20] == 100 - 55));

        // The fingerprint that ties an edit record to its files notices any change.
        assert_eq!(image_fingerprint(&start), image_fingerprint(&start.clone()));
        assert_ne!(image_fingerprint(&start), image_fingerprint(&edit1));
        let mut one_bit = start.clone();
        one_bit[0x3FFFF] ^= 1;
        assert_ne!(image_fingerprint(&start), image_fingerprint(&one_bit));
    }

    /// Only calibration ids verified against an XDF and a real dump are editable.
    #[test]
    fn only_verified_software_is_identified() {
        for id in [
            "KM557EU2125101",
            "KM557EU2125102",
            "KM557EU2125103",
            "KM557EU2125104",
            "KM555EU2125101",
            "KM555EU2125103",
        ] {
            assert_eq!(identify_cal_id(id), Some(EcuSoftware::Sw2021Plus), "{id}");
        }
        assert_eq!(identify_cal_id("KM557EU2025001"), Some(EcuSoftware::Sw2020));
        assert_eq!(identify_cal_id("KM557EU2025002"), Some(EcuSoftware::Sw2020));
        // Nothing is matched by pattern.
        for id in [
            "KM557EU2125105", // a later release of a verified family
            "KM557EU2125207",
            "KM555EU2125102", // 250 release with no dump
            "KM555EU2125104",
            "KM557EU2025003",
            "KM557EU2225101", // a later model year
            "KM553EU2125101", // another displacement
            "KM557EU1825001", // older software
            "KM557EU2125ABC",
            "KM557EU2125",
            "km557eu2125101",
            "",
        ] {
            assert_eq!(identify_cal_id(id), None, "{id}");
        }
        assert!(EcuSoftware::Sw2020.xdf().contains("KM557EU2025002"));
        assert!(EcuSoftware::Sw2021Plus.xdf().contains("KM557EU2125101"));

        // The editor only reaches below the ranges where the two families
        // differ (0xAE62 on), so neither set can touch a shifted item.
        for sw in [EcuSoftware::Sw2020, EcuSoftware::Sw2021Plus] {
            for ch in Channel::ALL {
                for t in channel_def(sw, ch).tables {
                    assert!(t.data_offset + t.rows * t.cols * t.elem_bytes <= 0xAE62);
                    assert!(t.rpm_axis.offset + t.rpm_axis.count * t.rpm_axis.elem_bytes <= 0xAE62);
                    assert!(
                        t.load_axis.offset + t.load_axis.count * t.load_axis.elem_bytes <= 0xAE62
                    );
                }
            }
        }
    }

    /// An image is identified by its calibration id, its program checksum, the
    /// program code itself, and its map axes.
    #[test]
    fn the_whole_image_is_checked_before_editing() {
        assert!(check_editable(&synthetic_image()).is_err());
        assert_eq!(
            check_editable(&editor_buf("KM557EU2125103", None)).unwrap(),
            EcuSoftware::Sw2021Plus
        );
        assert_eq!(
            check_editable(&editor_buf("KM557EU2025001", None)).unwrap(),
            EcuSoftware::Sw2020
        );

        // A 2021+ id on 2020 code (or the reverse), or code that is neither.
        let mixed = editor_buf("KM557EU2125101", Some(APP_CRC_2020));
        let mixed2 = editor_buf("KM557EU2025002", Some(APP_CRC_2021_PLUS));
        let odd = editor_buf("KM557EU2125101", Some(0x1234));
        // A verified id and checksum field are only labels: the program code
        // must really sum to that checksum, and the axes must be readable.
        let mut patched_code = std_buf();
        patched_code[0x1F0] ^= 1; // inside the range the program checksum covers
        let mut typed_in = vec![0u8; M3C_FLASH_SIZE]; // id and checksum field typed into a blank file
        typed_in[BIN_CAL_ID_OFFSET..BIN_CAL_ID_OFFSET + BIN_CAL_ID_LEN]
            .copy_from_slice(b"KM557EU2125101");
        put_u16(&mut typed_in, APP_CRC_OFFSET, APP_CRC_2021_PLUS as u32);
        let mut no_rpm_axis = std_buf();
        no_rpm_axis[0x6E25..0x6E25 + 36].fill(0);
        let mut falling_axis = editor_buf("KM557EU2025002", None);
        put_u16(&mut falling_axis, 0x6F39 + 10, 1); // throttle axis no longer rising

        let err = check_editable(&patched_code).unwrap_err().to_string();
        assert!(err.contains("program code"), "{err}");

        // Each supported image is edited with its own definitions.
        for id in ["KM557EU2125101", "KM557EU2025002"] {
            let mut buf = editor_buf(id, None);
            fill_table(&mut buf, &channel_info(Channel::Fuel).tables[0], 128);
            let st = apply_overlay(&mut buf, Channel::Fuel, 0, &uniform(10.0)).unwrap();
            assert_eq!(Some(st.software), identify_cal_id(id));
            assert_eq!(buf[0x8410], 105);
        }

        // Anything that is not verified is refused, and not one byte changed.
        // That includes an unverified id on the same program code as a verified one.
        for mut other in [
            editor_buf("KM557EU2225101", None),
            mixed,
            mixed2,
            odd,
            editor_buf("KM557EU2125105", Some(APP_CRC_2021_PLUS)),
            editor_buf("KM555EU2125102", Some(APP_CRC_2021_PLUS)),
            patched_code,
            typed_in,
            no_rpm_axis,
            falling_axis,
            vec![0u8; 1000],
        ] {
            if other.len() == M3C_FLASH_SIZE {
                fill_table(&mut other, &channel_info(Channel::Fuel).tables[0], 128);
            }
            let before = other.clone();
            assert!(check_editable(&other).is_err());
            assert!(apply_overlay(&mut other, Channel::Fuel, 0, &uniform(10.0)).is_err());
            assert_eq!(other, before);
        }
    }

    /// Each map is adjusted on its own. Changing Map 1 leaves every byte of
    /// Map 2 as it was, and the reverse; Oil has one map.
    #[test]
    fn one_map_is_changed_at_a_time() {
        assert_eq!(Channel::Fuel.map_count(), 2);
        assert_eq!(Channel::Ignition.map_count(), 2);
        assert_eq!(Channel::Oil.map_count(), 1);
        // Every (channel, map) has its own grid.
        let mut seen = [false; GRID_COUNT];
        for (ch, map) in GRID_SLOTS {
            assert!(map < ch.map_count());
            assert!(!std::mem::replace(&mut seen[ch.grid_index(map)], true));
        }
        assert!(seen.iter().all(|&s| s));

        let mut start = std_buf();
        for ch in Channel::ALL {
            for t in channel_info(ch).tables {
                fill_table(&mut start, t, 120);
            }
        }
        for (ch, map) in GRID_SLOTS {
            let mut img = start.clone();
            let st =
                apply_overlay(&mut img, ch, map, &uniform(channel_info(ch).step_large)).unwrap();
            let t = &channel_info(ch).tables[map];
            let (a, b) = (
                t.data_offset,
                t.data_offset + t.rows * t.cols * t.elem_bytes,
            );
            assert_eq!(st.changed, t.rows * t.cols, "{ch:?} map {map}");
            assert_ne!(img[a..b], start[a..b]);
            // Nothing outside that one map moved.
            assert_eq!(img[..a], start[..a], "{ch:?} map {map}");
            assert_eq!(img[b..], start[b..], "{ch:?} map {map}");
        }
        // There is no Map 2 for oil, and no Map 3 for anything.
        let mut img = start.clone();
        assert!(apply_overlay(&mut img, Channel::Oil, 1, &uniform(5.0)).is_err());
        assert!(apply_overlay(&mut img, Channel::Fuel, 2, &uniform(5.0)).is_err());
        assert_eq!(img, start);
    }

    /// The editor can tell whether a file still has the factory maps. (The
    /// factory maps themselves are not in this repository; the ignored
    /// `real_dumps` test checks them against real reads.)
    #[test]
    fn tuned_maps_are_told_from_factory_ones() {
        // Every verified software has a factory fingerprint.
        for (id, _) in VERIFIED_SOFTWARE {
            assert!(STOCK_MAPS.iter().any(|(s, _)| *s == id), "{id}");
        }
        assert_eq!(STOCK_MAPS.len(), VERIFIED_SOFTWARE.len());

        // The fingerprint covers exactly the maps the editor changes.
        let mut img = std_buf();
        for ch in Channel::ALL {
            for t in channel_info(ch).tables {
                fill_table(&mut img, t, 120);
            }
        }
        let sw = EcuSoftware::Sw2021Plus;
        let base = editor_maps_fingerprint(&img, sw).unwrap();
        for (ch, map) in GRID_SLOTS {
            let t = &channel_info(ch).tables[map];
            for off in [
                t.data_offset,
                t.data_offset + t.rows * t.cols * t.elem_bytes - 1,
            ] {
                let mut changed = img.clone();
                changed[off] ^= 1;
                assert_ne!(
                    editor_maps_fingerprint(&changed, sw),
                    Some(base),
                    "{ch:?} map {map}"
                );
            }
        }
        let mut elsewhere = img.clone();
        elsewhere[0x9000] ^= 1; // an airflow map: not one the editor changes
        elsewhere[0xA4C8 - 1] ^= 1; // the byte before the oil map
        assert_eq!(editor_maps_fingerprint(&elsewhere, sw), Some(base));

        // A made-up image of verified software does not have the factory
        // maps; unverified software has no answer.
        assert_eq!(has_stock_maps(&img), Some(false));
        assert_eq!(has_stock_maps(&editor_buf("KM557EU2125105", None)), None);
        assert_eq!(has_stock_maps(&[0u8; 100]), None);
    }

    /// A cell cannot hold more than its storage allows (65535 for the oil map).
    /// It is set to that limit, and counted, so the editor can say so.
    #[test]
    fn cells_at_the_storage_limit_are_counted() {
        let oil = &channel_info(Channel::Oil).tables[0];
        let mut buf = std_buf();
        fill_table(&mut buf, oil, 20000);
        // The top load row holds values that cannot be doubled.
        for c in 0..oil.cols {
            let off = oil.data_offset + ((oil.rows - 1) * oil.cols + c) * 2;
            buf[off] = (40000u32 >> 8) as u8;
            buf[off + 1] = (40000u32 & 0xFF) as u8;
        }
        let st = apply_overlay(&mut buf, Channel::Oil, 0, &uniform(100.0)).unwrap();
        assert_eq!(st.changed, oil.rows * oil.cols);
        assert_eq!(st.limited, oil.cols);
        let top = oil.data_offset + (oil.rows - 1) * oil.cols * 2;
        assert_eq!((buf[top], buf[top + 1]), (0xFF, 0xFF));
        assert_eq!(
            (buf[oil.data_offset], buf[oil.data_offset + 1]),
            (0x9C, 0x40)
        ); // 40000
           // What was applied is reported as it landed: +100 % where it fitted,
           // +63.8 % (40000 -> 65535) where it did not.
        assert!((st.max_applied - 100.0).abs() < 0.01);
        assert!((st.min_applied - 63.8375).abs() < 0.01);

        // Within range, nothing is limited.
        let mut ok = std_buf();
        fill_table(&mut ok, oil, 20000);
        assert_eq!(
            apply_overlay(&mut ok, Channel::Oil, 0, &uniform(100.0))
                .unwrap()
                .limited,
            0
        );
    }

    fn flat_maps() -> Vec<u8> {
        let mut b = std_buf();
        for t in channel_info(Channel::Fuel).tables {
            fill_table(&mut b, t, 128);
        }
        for t in channel_info(Channel::Ignition).tables {
            fill_table(&mut b, t, 100);
        }
        b
    }

    #[test]
    fn file_information_is_read_not_changed() {
        let put = |b: &mut [u8], off: usize, v: u32| {
            b[off] = (v >> 8) as u8;
            b[off + 1] = v as u8;
        };
        let mut b = editor_buf("KM557EU2125104", None);
        b[0xAE19..0xAE1C].copy_from_slice(&[125, 130, 130]); // 85, 90, 90 C
        for off in [0xAD83, 0xAD87, 0xAD9C, 0xADAE] {
            put(&mut b, off, 10500);
        }
        b[0xADF1] = 50; // 10 C
        put(&mut b, 0xADF2, 65280);
        // No running-time record yet: the area is erased.
        b[0x3A000..0x3C000].fill(0xFF);
        let info = file_info(&b).unwrap();
        assert_eq!(
            (info.fan_off_c, info.fan_on_c, info.fan_after_c),
            (85, 90, 90)
        );
        assert_eq!(info.rev_limit_rpm, 10500);
        assert_eq!((info.cold_oil_below_c, info.cold_oil_cc_h), (Some(10), 255));
        assert_eq!(info.engine_minutes, None);
        // That is what the factory file of this number holds.
        let factory = factory_file_info(&b).unwrap();
        assert_eq!(factory, info);

        // A tune that moves the fan and one rev threshold shows as different.
        b[0xAE19] = 127;
        b[0xAE1A] = 133;
        put(&mut b, 0xAD9C, 11500);
        // Halving the cold-start oil shows too.
        put(&mut b, 0xADF2, 32000);
        assert_eq!(file_info(&b).unwrap().cold_oil_cc_h, 125);
        put(&mut b, 0xADF2, 0); // cold-start oil switched off
        let tuned = file_info(&b).unwrap();
        assert_eq!((tuned.fan_off_c, tuned.fan_on_c), (87, 93));
        assert_eq!(tuned.rev_limit_rpm, 10500); // the lowest threshold still rules
        assert_eq!((tuned.cold_oil_below_c, tuned.cold_oil_cc_h), (None, 0));
        assert_ne!(tuned, factory);

        // Running time: the largest record that checks out. 3697 minutes is
        // 61.6 hours.
        let record = |b: &mut [u8], off: usize, minutes: u32, good: bool| {
            put(b, off, minutes);
            put(b, off - 0x14, if good { 0xFFFF - minutes } else { 1234 });
        };
        record(&mut b, 0x3A04E, 3690, true);
        record(&mut b, 0x3A836, 3697, true);
        record(&mut b, 0x3B04E, 9999, false); // half written: not believed
        assert_eq!(engine_minutes(&b), Some(3697));
        assert_eq!(file_info(&b).unwrap().engine_minutes, Some(3697));
        record(&mut b, 0x3B836, 0xFFFF, true); // erased: not a time
        assert_eq!(engine_minutes(&b), Some(3697));
        assert_eq!(engine_minutes(&b[..0x3A000]), None);

        // Nothing is read from software that is not verified.
        let other = editor_buf("KM557EU2125105", None);
        assert!(file_info(&other).is_none() && factory_file_info(&other).is_none());
        // 2020 and 250 numbers have their own factory values.
        let old = factory_file_info(&editor_buf("KM557EU2025002", None)).unwrap();
        assert_eq!((old.rev_limit_rpm, old.cold_oil_below_c), (11000, None));
    }

    #[test]
    fn a_detailed_grid_does_what_the_simple_grid_did() {
        let base = flat_maps();
        let sw = check_editable(&base).unwrap();
        assert_eq!(cell_dims(Channel::Fuel), Some((20, 18)));
        assert_eq!(cell_dims(Channel::Ignition), Some((20, 30)));
        assert_eq!(cell_dims(Channel::Oil), None);
        for ch in [Channel::Fuel, Channel::Ignition] {
            // An uneven grid that reaches both limits.
            let mut ov = Overlay::default();
            for (r, row) in ov.adj.iter_mut().take(LOAD_ROWS).enumerate() {
                for (c, v) in row.iter_mut().take(RPM_COLS).enumerate() {
                    *v = snap_cell(ch, c, 9.0 * r as f32 - 7.0 * c as f32);
                }
            }
            let cells = cells_from_overlay(&base, sw, ch, &ov).unwrap();
            assert_eq!(Some((cells.loads, cells.rpms)), cell_dims(ch));
            for map in 0..2 {
                let (mut a, mut b) = (base.clone(), base.clone());
                let sa = apply_overlay(&mut a, ch, map, &ov).unwrap();
                let sb = apply_cells(&mut b, ch, map, &cells).unwrap();
                assert!(sa.changed > 100);
                assert_eq!(a, b);
                assert_eq!(sa, sb);
            }
        }
        // The grid's labels are the map's own points.
        let rpm = cell_rpm_values(&base, sw, Channel::Ignition).unwrap();
        assert_eq!((rpm[0], rpm[29]), (1000.0, 11000.0));
        let tps = cell_load_values(&base, sw, Channel::Fuel).unwrap();
        assert_eq!(tps.len(), 20);
        assert!(cells_from_overlay(&base, sw, Channel::Oil, &Overlay::default()).is_none());

        // A grid that is not the size of the map is refused, image untouched.
        let mut img = base.clone();
        let wrong = CellGrid::zero(20, 18);
        assert!(apply_cells(&mut img, Channel::Ignition, 0, &wrong).is_err());
        assert!(apply_cells(&mut img, Channel::Oil, 0, &wrong).is_err());
        assert_eq!(img, base);
    }

    #[test]
    fn cells_are_edited_in_blocks_inside_their_limits() {
        let base = flat_maps();
        let sw = check_editable(&base).unwrap();
        let rpm = cell_rpm_values(&base, sw, Channel::Ignition).unwrap();
        let mut g = CellGrid::zero(20, 30);
        let all = CellRect::between((0, 0), (19, 29));

        // Advance is held by each cell's own engine speed.
        edit_cells(&mut g, Channel::Ignition, &rpm, all, CellOp::Set(30.0));
        for (c, &r) in rpm.iter().enumerate() {
            assert_eq!(g.get(7, c), max_adjustment_at(Channel::Ignition, r));
        }
        assert_eq!((g.get(0, 0), g.get(0, 29)), (10.0, 3.0));
        let mut x = CellGrid::zero(20, 30);
        edit_cells_in(
            &mut x,
            Channel::Ignition,
            &rpm,
            all,
            CellOp::Set(30.0),
            LimitRange::Expert,
        );
        assert_eq!((x.get(0, 0), x.get(0, 17), x.get(0, 29)), (15.0, 21.0, 3.0));
        // Retard stops at the limit; whole numbers only.
        edit_cells(&mut g, Channel::Ignition, &rpm, all, CellOp::Add(-40.0));
        assert!(g.v.iter().all(|&v| v == -26.0));
        let one = CellRect::between((4, 4), (4, 4));
        edit_cells(&mut g, Channel::Ignition, &rpm, one, CellOp::Set(2.4));
        assert_eq!(g.get(4, 4), 2.0);
        assert_eq!(g.get(4, 5), -26.0);

        // Blend fills a block evenly between its corners.
        let frpm = cell_rpm_values(&base, sw, Channel::Fuel).unwrap();
        let mut f = CellGrid::zero(20, 18);
        f.set(2, 6, 8.0);
        f.set(4, 6, 8.0);
        f.set(3, 3, 99.0);
        let block = CellRect::between((4, 6), (2, 2));
        assert_eq!(
            block,
            CellRect {
                load0: 2,
                rpm0: 2,
                load1: 4,
                rpm1: 6
            }
        );
        edit_cells(&mut f, Channel::Fuel, &frpm, block, CellOp::Blend);
        assert_eq!((f.get(3, 2), f.get(3, 4), f.get(3, 6)), (0.0, 4.0, 8.0));
        assert_eq!(f.get(3, 3), 2.0);

        // Smooth pulls a lone cell halfway to its neighbours.
        let mut f = CellGrid::zero(20, 18);
        f.set(5, 5, 10.0);
        assert_eq!(
            spike_cells(Channel::Fuel, &f)
                .iter()
                .filter(|&&s| s)
                .count(),
            5
        );
        let lone = CellRect::between((5, 5), (5, 5));
        edit_cells(&mut f, Channel::Fuel, &frpm, lone, CellOp::Smooth);
        assert_eq!(f.get(5, 5), 5.0);
        // 5 % apart is not pointed out; more is.
        assert!(spike_cells(Channel::Fuel, &f).iter().all(|&s| !s));
        f.set(0, 0, -6.0);
        let flags = spike_cells(Channel::Fuel, &f);
        assert!(flags[0] && flags[1] && flags[18] && !flags[19]);
        assert_eq!(spike_threshold(Channel::Ignition), 4.0);

        // A block that does not fit the grid is left alone.
        let before = f.clone();
        let off = CellRect::between((0, 0), (20, 3));
        edit_cells(&mut f, Channel::Fuel, &frpm, off, CellOp::Set(1.0));
        assert_eq!(f, before);
    }

    #[test]
    fn detailed_grids_are_kept_in_the_record() {
        let mut cells: [Option<CellGrid>; GRID_COUNT] = Default::default();
        let mut g = CellGrid::zero(20, 30);
        g.set(19, 29, 2.5);
        g.set(0, 0, 99.0);
        cells[Channel::Ignition.grid_index(1)] = Some(g.clone());
        let rec = EditRecord {
            base: "/tunes/ORIG_ABC.bin".into(),
            base_fp: 1,
            result_fp: 2,
            grids: [Overlay::default(); GRID_COUNT],
            cells,
            range: LimitRange::Standard,
            oil_layout: OilLayout::MapCells,
            coarse_rows_even: false,
        };
        let text = serde_json::to_string(&rec).unwrap();
        assert!(text.contains("\"v\":6") && text.contains("\"ign2c\":"));
        assert!(!text.contains("fuel1c"));
        let mut back: EditRecord = serde_json::from_str(&text).unwrap();
        assert_eq!(back, rec);
        // Values from the file are held to the limits, but not rounded.
        back.clamp_to_limits();
        let got = back.cells[Channel::Ignition.grid_index(1)]
            .as_ref()
            .unwrap();
        assert_eq!((got.get(19, 29), got.get(0, 0)), (2.5, 14.0));
        // The range the values were entered under is kept, and written only
        // when it is the expert one.
        assert!(!text.contains("expert"));
        let mut wide = rec.clone();
        wide.range = LimitRange::Expert;
        let wide_text = serde_json::to_string(&wide).unwrap();
        assert!(wide_text.contains("\"expert\":true"));
        let mut wide_back: EditRecord = serde_json::from_str(&wide_text).unwrap();
        assert_eq!(wide_back.range, LimitRange::Expert);
        wide_back.clamp_to_limits();
        assert_eq!(wide_back.cells[3].as_ref().unwrap().get(0, 0), 21.0);

        // A grid of the wrong size is refused; an unknown version too.
        let bad = text.replacen("\"ign2c\":[[", "\"ign2c\":[[0.0,", 1);
        assert!(serde_json::from_str::<EditRecord>(&bad).is_err());
        let newer = text.replace("\"v\":6", "\"v\":7");
        assert!(serde_json::from_str::<EditRecord>(&newer).is_err());
        // A version 5 record does not carry Detailed grids.
        let older = text.replace("\"v\":6", "\"v\":5");
        let rec5: EditRecord = serde_json::from_str(&older).unwrap();
        assert!(rec5.cells.iter().all(Option::is_none));
    }

    #[test]
    fn edit_records_use_the_handhelds_format() {
        let mut ov = Overlay::default();
        ov.adj[4][3] = 5.0;
        let mut grids = [Overlay::default(); GRID_COUNT];
        grids[Channel::Fuel.grid_index(0)] = ov;
        let rec = EditRecord {
            base: "/tunes/ORIG_ABC.bin".into(),
            base_fp: 0x1234_5678,
            result_fp: 0x9ABC_DEF0,
            grids,
            oil_layout: OilLayout::MapCells,
            cells: Default::default(),
            range: LimitRange::Standard,
            coarse_rows_even: false,
        };
        assert_eq!(rec.base_file_name(), "ORIG_ABC.bin");
        assert_eq!(rec.grid(Channel::Fuel, 0).adj[4][3], 5.0);
        assert_eq!(rec.grid(Channel::Fuel, 1).adj[4][3], 0.0);

        // Written with one grid per map, and read back the same.
        let text = serde_json::to_string(&rec).unwrap();
        for key in [
            "\"v\":5",
            "\"fuel1\":",
            "\"fuel2\":",
            "\"ign1\":",
            "\"ign2\":",
            "\"oil\":",
        ] {
            assert!(text.contains(key), "{key} missing from {text}");
        }
        assert!(!text.contains("\"fuel\":") && !text.contains("\"ign\":"));
        assert_eq!(serde_json::from_str::<EditRecord>(&text).unwrap(), rec);

        // A record from before maps were separate: its one grid went into both
        // maps, and that is how it opens.
        let zeros =
            serde_json::to_string(&Overlay::default().to_rows(LOAD_ROWS, RPM_COLS)).unwrap();
        let five = serde_json::to_string(&ov.to_rows(LOAD_ROWS, RPM_COLS)).unwrap();
        let old = format!(
            "{{\"base\":\"/tunes/ORIG_ABC.bin\",\"base_fp\":1,\"result_fp\":2,\"fuel\":{five},\"ign\":{zeros},\"oil\":{zeros}}}"
        );
        let old: EditRecord = serde_json::from_str(&old).unwrap();
        assert_eq!(old.grid(Channel::Fuel, 0).adj[4][3], 5.0);
        assert_eq!(old.grid(Channel::Fuel, 1).adj[4][3], 5.0);
        assert!(!old.grid(Channel::Ignition, 1).any_nonzero());
        // Its oil grid is in the old even spacing, to be converted on opening.
        assert_eq!(old.oil_layout, OilLayout::EvenRows);
        // Version 5 writes five rows of six for fuel and ignition, and the
        // oil map's own six rows of eight for oil.
        let shape = |key: &str| {
            let v: serde_json::Value = serde_json::from_str(&text).unwrap();
            let rows = v[key].as_array().unwrap();
            (rows.len(), rows[0].as_array().unwrap().len())
        };
        assert_eq!(
            (shape("fuel1"), shape("ign2"), shape("oil")),
            ((5, 6), (5, 6), (6, 8))
        );
        assert_eq!(rec.oil_layout, OilLayout::MapCells);
        // Each older version has its own oil shape, and a grid of the wrong
        // shape for its version is refused.
        for v in [2, 3] {
            let wrong = text.replace("\"v\":5", &format!("\"v\":{v}"));
            assert!(serde_json::from_str::<EditRecord>(&wrong).is_err(), "v{v}");
        }
        let row6 = "[0.0,0.0,0.0,0.0,0.0,0.0]";
        let oil_at = text.find("\"oil\":").unwrap();
        let with_oil = |v: u32, rows: usize| {
            let oil = vec![row6; rows].join(",");
            format!("{}\"oil\":[{}]}}", &text[..oil_at], oil)
                .replace("\"v\":5", &format!("\"v\":{v}"))
        };
        let v3: EditRecord = serde_json::from_str(&with_oil(3, 6)).unwrap();
        assert_eq!(v3.oil_layout, OilLayout::MapRows);
        let v2: EditRecord = serde_json::from_str(&with_oil(2, 5)).unwrap();
        assert_eq!(v2.oil_layout, OilLayout::EvenRows);
        // An older record is written back in the layout it was read in.
        assert!(serde_json::to_string(&v3).unwrap().contains("\"v\":3"));
        // Before version 5 the fuel and ignition rows were evenly spaced.
        assert!(v3.coarse_rows_even && v2.coarse_rows_even && old.coarse_rows_even);
        assert!(!rec.coarse_rows_even);
        let v4: EditRecord = serde_json::from_str(&text.replace("\"v\":5", "\"v\":4")).unwrap();
        assert!(v4.coarse_rows_even);
        assert_eq!(v4.oil_layout, OilLayout::MapCells);
        assert!(serde_json::to_string(&v4).unwrap().contains("\"v\":4"));
        // A record this editor does not understand is refused, not guessed at.
        let newer = text.replace("\"v\":5", "\"v\":7");
        assert!(serde_json::from_str::<EditRecord>(&newer).is_err());
        let partial = text.replace("\"ign2\":", "\"ign9\":");
        assert!(serde_json::from_str::<EditRecord>(&partial).is_err());

        // A record edited by hand past the limits is pulled back inside them.
        let mut wild = rec.clone();
        wild.grids[Channel::Fuel.grid_index(1)].adj[0][0] = -80.0;
        wild.grids[Channel::Ignition.grid_index(0)].adj[0][0] = f32::NAN;
        wild.grids[Channel::Ignition.grid_index(1)].adj[0][0] = 40.0;
        wild.grids[Channel::Ignition.grid_index(1)].adj[0][4] = 40.0; // the 9000 RPM column
        wild.grids[Channel::Oil.grid_index(0)].adj[0][0] = 900.0;
        wild.clamp_to_limits();
        assert_eq!(wild.grids[1].adj[0][0], -10.0);
        assert_eq!(wild.grids[2].adj[0][0], 0.0);
        assert_eq!(wild.grids[3].adj[0][0], 10.0);
        assert_eq!(wild.grids[3].adj[0][4], 7.0);
        // Values from before whole degrees are brought to whole degrees.
        let mut old = rec.clone();
        old.grids[2].adj[1][1] = 0.9375;
        old.grids[2].adj[1][2] = -9.375;
        old.clamp_to_limits();
        assert_eq!(
            (old.grids[2].adj[1][1], old.grids[2].adj[1][2]),
            (1.0, -9.0)
        );
        assert_eq!(wild.grids[4].adj[0][0], 140.0);
    }

    /// Runs the engine over real dumps, when a folder of them is supplied:
    /// `OPENM3C_DUMP_DIR=<folder> cargo test -p m3c-core -- --ignored real_dumps`.
    /// Prints no VIN and no key.
    #[test]
    #[ignore = "needs OPENM3C_DUMP_DIR pointing at a folder of real .bin dumps"]
    fn real_dumps() {
        fn walk(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
            for e in std::fs::read_dir(dir).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    walk(&p, out);
                } else if p.extension().is_some_and(|x| x.eq_ignore_ascii_case("bin")) {
                    out.push(p);
                }
            }
        }
        let dir = std::env::var("OPENM3C_DUMP_DIR").expect("set OPENM3C_DUMP_DIR");
        let mut files = Vec::new();
        walk(std::path::Path::new(&dir), &mut files);
        let (mut editable, mut refused) = (0, 0);
        let (mut stock, mut tuned) = (0, 0);
        let mut ov = Overlay::default();
        ov.adj[4][4] = 5.0;
        for f in files {
            let img = std::fs::read(&f).unwrap();
            if img.len() != M3C_FLASH_SIZE {
                continue;
            }
            let cal = extract_bin_cal_id(&img);
            match check_editable(&img) {
                Ok(sw) => {
                    assert_eq!(identify_cal_id(&cal), Some(sw));
                    match has_stock_maps(&img) {
                        Some(true) => stock += 1,
                        Some(false) => tuned += 1,
                        None => panic!("{cal} is editable but has no factory fingerprint"),
                    }
                    let mut edited = img.clone();
                    for (ch, map) in GRID_SLOTS {
                        let st = apply_overlay(&mut edited, ch, map, &ov).unwrap();
                        assert!(st.changed > 0, "{cal}: {ch:?} map {map} changed nothing");
                    }
                    crate::checksum::fix_checksums(&mut edited).unwrap();
                    // Still the same software, and nothing changed past the calibration area.
                    assert_eq!(check_editable(&edited).unwrap(), sw);
                    assert_eq!(edited[0xBBF0..], img[0xBBF0..]);
                    editable += 1;
                }
                Err(e) => {
                    assert!(
                        identify_cal_id(&cal).is_none(),
                        "{cal} is verified but refused: {e}"
                    );
                    refused += 1;
                }
            }
        }
        println!("real dumps: {editable} editable, {refused} refused");
        println!("real dumps: {stock} with the factory maps, {tuned} without");
        assert!(stock > 0);
        assert!(editable > 0);
    }
}
