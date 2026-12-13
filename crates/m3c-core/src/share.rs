//! Shared adjustments: the tune editor's values in a file that can be passed
//! from one rider to another (`.m3cadj`).
//!
//! The record the editor keeps beside each edited tune (`.adj`) cannot be
//! shared: it names the starting tune, whose file name holds the bike's VIN,
//! and its fingerprints cover that one bike's whole image. A shared adjustment
//! holds only the values and what they are for: the software number it was
//! made on and a fingerprint of the factory fuel, ignition and oil maps it was
//! made against. Nothing about the bike is in it.
//!
//! The rule that keeps it safe is that the values only mean anything on top
//! of the factory maps:
//!
//! * it can only be made from a starting tune that has the factory maps;
//! * it can only be loaded onto a starting tune that has the same factory
//!   maps (the same software number, or another number that shares them).
//!
//! A shared file comes from a stranger and may have been edited by hand. It
//! is read strictly, its text is cut down to plain short labels, and its
//! values are held to the editor's limits whatever the file says. It cannot
//! prove who made it.

use serde::{Deserialize, Serialize};

use crate::editor::EditSession;
use crate::maps::{
    cell_dims, cell_rpm_values, channel_info, editor_maps_fingerprint, extract_bin_cal_id,
    identify_cal_id, max_adjustment_in, min_adjustment_in, snap_cell_in, CellGrid, Channel,
    EditRecord, LimitRange, Overlay, RawGrid, GRID_COUNT, GRID_SLOTS,
};
use crate::{M3cError, Result};

/// The file extension of a shared adjustment.
pub const SHARED_EXTENSION: &str = "m3cadj";
/// The version of the shared file this editor writes for an adjustment with
/// no Detailed grid. Editors from before the Detailed view read it too.
pub const SHARED_VERSION: u32 = 1;
/// The version it writes for an adjustment that has a Detailed grid.
pub const SHARED_CELLS_VERSION: u32 = 2;
const FORMAT: &str = "m3c-adjustment";
/// A shared file is a few kilobytes; anything much larger is not one.
pub const MAX_SHARED_BYTES: usize = 64 * 1024;
/// How long the labels may be, in characters.
pub const MAX_LABEL_CHARS: usize = 60;
pub const MAX_NOTES_CHARS: usize = 500;

fn refuse(msg: impl Into<String>) -> M3cError {
    M3cError::NotEditable(msg.into())
}

/// The editor's values, with what they are for and a label from whoever
/// shared them.
#[derive(Debug, Clone, PartialEq)]
pub struct SharedAdjustment {
    /// The software number the adjustment was made on.
    pub software: String,
    /// [`editor_maps_fingerprint`] of the factory maps it was made against.
    pub maps_fp: u32,
    /// What the file says about itself. Plain text from whoever made it.
    pub name: String,
    pub author: String,
    pub notes: String,
    /// The program that wrote it, for example "OpenM3C 0.6.0".
    pub app: String,
    /// One grid per map, indexed by [`Channel::grid_index`].
    pub grids: [Overlay; GRID_COUNT],
    /// The Detailed grid of each map that has one, indexed like `grids`. A
    /// map with one is made from it and its coarse grid is not applied.
    pub cells: [Option<CellGrid>; GRID_COUNT],
    /// True if a value in it is outside the standard limits, so it
    /// needs the expert range ([`LimitRange::Expert`]) to load in full. Written
    /// as `"expert": true`, and only then.
    pub expert: bool,
}

/// The file as it is written.
#[derive(Serialize, Deserialize)]
struct RawShared {
    format: String,
    v: u32,
    /// The layout of the grids, which is the edit record version they match.
    layout: u32,
    software: String,
    maps_fp: u32,
    #[serde(default)]
    name: String,
    #[serde(default)]
    author: String,
    #[serde(default)]
    notes: String,
    #[serde(default)]
    app: String,
    fuel1: RawGrid,
    fuel2: RawGrid,
    ign1: RawGrid,
    ign2: RawGrid,
    oil: RawGrid,
    // Version 2: the Detailed grid of each map that has one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fuel1c: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fuel2c: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ign1c: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ign2c: Option<RawGrid>,
    #[serde(default, skip_serializing_if = "is_false")]
    expert: bool,
}

fn is_false(b: &bool) -> bool {
    !*b
}

/// Cut a label from a shared file down to short plain text: no control
/// characters (they become spaces), no leading or trailing space, and no more
/// than `max` characters.
pub fn clean_label(text: &str, max: usize) -> String {
    let plain: String = text
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect();
    plain
        .trim()
        .chars()
        .take(max)
        .collect::<String>()
        .trim()
        .to_string()
}

impl SharedAdjustment {
    /// The text of the file.
    pub fn to_json(&self) -> String {
        let rows = |ch: Channel, map: usize| {
            self.grids[ch.grid_index(map)].to_rows(ch.load_rows(), ch.rpm_cols())
        };
        let detailed = self.has_cells();
        let raw = RawShared {
            format: FORMAT.into(),
            v: if detailed {
                SHARED_CELLS_VERSION
            } else {
                SHARED_VERSION
            },
            layout: if detailed {
                EditRecord::CELLS_VERSION
            } else {
                EditRecord::VERSION
            },
            fuel1c: self.cells[0].as_ref().map(CellGrid::to_rows),
            fuel2c: self.cells[1].as_ref().map(CellGrid::to_rows),
            ign1c: self.cells[2].as_ref().map(CellGrid::to_rows),
            ign2c: self.cells[3].as_ref().map(CellGrid::to_rows),
            expert: self.expert,
            software: self.software.clone(),
            maps_fp: self.maps_fp,
            name: self.name.clone(),
            author: self.author.clone(),
            notes: self.notes.clone(),
            app: self.app.clone(),
            fuel1: rows(Channel::Fuel, 0),
            fuel2: rows(Channel::Fuel, 1),
            ign1: rows(Channel::Ignition, 0),
            ign2: rows(Channel::Ignition, 1),
            oil: rows(Channel::Oil, 0),
        };
        // The fields are plain strings and numbers: this cannot fail. A
        // file with Detailed grids holds a couple of thousand values, so it
        // is written without the line breaks.
        if detailed {
            serde_json::to_string(&raw).unwrap_or_default()
        } else {
            serde_json::to_string_pretty(&raw).unwrap_or_default()
        }
    }

    /// True if any map has a Detailed grid.
    pub fn has_cells(&self) -> bool {
        self.cells.iter().any(Option::is_some)
    }

    /// True if map `map` of `ch` would be changed by this adjustment.
    fn changes(&self, ch: Channel, map: usize) -> bool {
        let slot = ch.grid_index(map);
        match &self.cells[slot] {
            Some(c) => c.any_nonzero(),
            None => self.grids[slot].any_nonzero(),
        }
    }

    /// Read a shared file. Anything that is not exactly a shared adjustment
    /// this editor understands is refused, with the reason.
    pub fn from_json(text: &str) -> Result<Self> {
        if text.len() > MAX_SHARED_BYTES {
            return Err(refuse("This file is too large to be a shared adjustment"));
        }
        let raw: RawShared = serde_json::from_str(text)
            .map_err(|e| refuse(format!("This is not a shared adjustment file ({e})")))?;
        if raw.format != FORMAT {
            return Err(refuse("This is not a shared adjustment file"));
        }
        let known = (raw.v == SHARED_VERSION && raw.layout == EditRecord::VERSION)
            || (raw.v == SHARED_CELLS_VERSION && raw.layout == EditRecord::CELLS_VERSION);
        if !known {
            return Err(refuse(
                "This shared adjustment was made by a different version of the editor and \
                 cannot be read by this one",
            ));
        }
        let software = clean_label(&raw.software, 20);
        if identify_cal_id(&software).is_none() {
            return Err(refuse(format!(
                "This shared adjustment is for software '{software}', which has not been \
                 verified for editing"
            )));
        }
        let mut grids = [Overlay::default(); GRID_COUNT];
        let sources = [&raw.fuel1, &raw.fuel2, &raw.ign1, &raw.ign2, &raw.oil];
        for ((ch, map), rows) in GRID_SLOTS.into_iter().zip(sources) {
            if rows.iter().flatten().any(|v| !v.is_finite()) {
                return Err(refuse(
                    "This shared adjustment holds a value that is not a number",
                ));
            }
            grids[ch.grid_index(map)] = Overlay::from_rows(rows, ch.load_rows(), ch.rpm_cols())
                .map_err(|e| {
                    refuse(format!(
                        "This shared adjustment is not laid out correctly: {e}"
                    ))
                })?;
        }
        let mut cells: [Option<CellGrid>; GRID_COUNT] = Default::default();
        if raw.v == SHARED_CELLS_VERSION {
            let sources = [&raw.fuel1c, &raw.fuel2c, &raw.ign1c, &raw.ign2c];
            for ((ch, map), src) in GRID_SLOTS.into_iter().zip(sources) {
                let (Some(rows), Some((loads, rpms))) = (src, cell_dims(ch)) else {
                    continue;
                };
                if rows.iter().flatten().any(|v| !v.is_finite()) {
                    return Err(refuse(
                        "This shared adjustment holds a value that is not a number",
                    ));
                }
                cells[ch.grid_index(map)] =
                    Some(CellGrid::from_rows(rows, loads, rpms).map_err(|e| {
                        refuse(format!(
                            "This shared adjustment is not laid out correctly: {e}"
                        ))
                    })?);
            }
        }
        Ok(SharedAdjustment {
            cells,
            expert: raw.expert,
            software,
            maps_fp: raw.maps_fp,
            name: clean_label(&raw.name, MAX_LABEL_CHARS),
            author: clean_label(&raw.author, MAX_LABEL_CHARS),
            notes: clean_label(&raw.notes, MAX_NOTES_CHARS),
            app: clean_label(&raw.app, MAX_LABEL_CHARS),
            grids,
        })
    }

    /// The smallest and largest value in each grid that has any, for a
    /// preview: (channel, map, smallest, largest).
    pub fn ranges(&self) -> Vec<(Channel, usize, f32, f32)> {
        let mut out = Vec::new();
        for (ch, map) in GRID_SLOTS {
            if !self.changes(ch, map) {
                continue;
            }
            let slot = ch.grid_index(map);
            let vals: Vec<f32> = match &self.cells[slot] {
                Some(c) => c.v.clone(),
                None => self.grids[slot].adj.iter().flatten().copied().collect(),
            };
            let lo = vals.iter().fold(f32::INFINITY, |a, &b| a.min(b));
            let hi = vals.iter().fold(f32::NEG_INFINITY, |a, &b| a.max(b));
            out.push((ch, map, lo, hi));
        }
        out
    }
}

/// Hold every value of a Detailed grid to the limits of its own cell. Returns
/// how many values were past them.
fn hold_cells(ch: Channel, rpm: &[f32], grid: &mut CellGrid, range: LimitRange) -> usize {
    let mut reduced = 0;
    for (i, v) in grid.v.iter_mut().enumerate() {
        let held = v.clamp(
            min_adjustment_in(ch, range),
            max_adjustment_in(ch, rpm[i % grid.rpms], range),
        );
        if held != *v {
            reduced += 1;
        }
        *v = held;
    }
    reduced
}

/// What loading a shared adjustment did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoadReport {
    /// Values that were past the editor's limits and were pulled back to them.
    pub reduced: usize,
    /// True if the adjustment was made on the same software number as the
    /// tune it was loaded onto; false if on another number that has the same
    /// factory maps.
    pub same_software: bool,
}

impl EditSession {
    /// Make a shared adjustment from the values in the editor. Only from a
    /// starting tune that has the factory maps: values entered on top of
    /// someone's tune mean nothing on a stock bike.
    pub fn share(
        &self,
        name: &str,
        author: &str,
        notes: &str,
        app: &str,
    ) -> Result<SharedAdjustment> {
        if !self.stock_maps {
            return Err(refuse(
                "These values were entered on a tune that is not a stock calibration, so they \
                 cannot be shared: on a stock bike they would not give the same result",
            ));
        }
        let mut grids = self.grids;
        for (ch, map) in GRID_SLOTS {
            for row in grids[ch.grid_index(map)].adj.iter_mut() {
                for (col, v) in row.iter_mut().enumerate() {
                    *v = snap_cell_in(ch, col, *v, self.range);
                }
            }
        }
        // Detailed values are held to the limit of each cell's own engine
        // speed, as they are when the tune is built.
        let mut cells = self.cells.clone();
        for (ch, map) in GRID_SLOTS {
            let Some(grid) = &mut cells[ch.grid_index(map)] else {
                continue;
            };
            let rpm = cell_rpm_values(&self.base, self.software, ch)
                .ok_or_else(|| refuse("The maps in the starting tune cannot be read"))?;
            hold_cells(ch, &rpm, grid, self.range);
        }
        let any = GRID_SLOTS.into_iter().any(|(ch, map)| {
            let slot = ch.grid_index(map);
            match &cells[slot] {
                Some(c) => c.any_nonzero(),
                None => grids[slot].any_nonzero(),
            }
        });
        if !any {
            return Err(refuse("There are no values to share"));
        }
        let maps_fp = editor_maps_fingerprint(&self.base, self.software)
            .ok_or_else(|| refuse("The maps in the starting tune cannot be read"))?;
        Ok(SharedAdjustment {
            software: extract_bin_cal_id(&self.base),
            maps_fp,
            name: clean_label(name, MAX_LABEL_CHARS),
            author: clean_label(author, MAX_LABEL_CHARS),
            notes: clean_label(notes, MAX_NOTES_CHARS),
            app: clean_label(app, MAX_LABEL_CHARS),
            // Marked as expert only if a value really is past the standard
            // limits, so a tune that stays inside them loads anywhere.
            expert: self.range == LimitRange::Expert && self.values_past(LimitRange::Standard) > 0,
            grids,
            cells,
        })
    }

    /// Whether a shared adjustment may be loaded onto this tune. It may only
    /// if the starting tune has the factory maps, and they are the same
    /// factory maps the adjustment was made against.
    pub fn check_shared(&self, adj: &SharedAdjustment) -> Result<()> {
        if !self.stock_maps {
            return Err(refuse(
                "A shared adjustment can only be loaded onto a stock calibration. This tune's \
                 fuel, ignition or oil maps are not the factory ones, so it has been tuned \
                 before, and the shared values would stack on that tune",
            ));
        }
        if editor_maps_fingerprint(&self.base, self.software) != Some(adj.maps_fp) {
            return Err(refuse(format!(
                "This shared adjustment was made for {}, whose factory maps are not the same as \
                 this tune's ({}). It would not give the result its author had",
                adj.software,
                extract_bin_cal_id(&self.base)
            )));
        }
        Ok(())
    }

    /// Put a shared adjustment's values into the editor, replacing what is
    /// there, after [`EditSession::check_shared`]. Each value is rounded to
    /// the editor's whole numbers and held to its limits. Nothing is written:
    /// the tune is saved from the editor as usual.
    ///
    /// A file marked expert holds values past the standard limits.
    /// With `allow_expert` (only after the user has been warned and has
    /// agreed) the expert range is put in force and they load in full;
    /// without it they are pulled back to the standard limits and counted.
    pub fn load_shared(
        &mut self,
        adj: &SharedAdjustment,
        allow_expert: bool,
    ) -> Result<LoadReport> {
        self.check_shared(adj)?;
        let range = if adj.expert && allow_expert {
            LimitRange::Expert
        } else {
            LimitRange::Standard
        };
        let mut reduced = 0;
        let mut grids = adj.grids;
        for (ch, map) in GRID_SLOTS {
            let (rows, cols) = (ch.load_rows(), ch.rpm_cols());
            let grid = &mut grids[ch.grid_index(map)];
            for row in grid.adj.iter_mut().take(rows) {
                for (col, v) in row.iter_mut().enumerate().take(cols) {
                    // What it would be with only rounding, against what the
                    // limits of this cell allow.
                    let step = channel_info(ch).step_small;
                    let rounded = (*v / step).round() * step;
                    let held = snap_cell_in(ch, col, *v, range);
                    if held != rounded {
                        reduced += 1;
                    }
                    *v = held;
                }
            }
        }
        let mut cells = adj.cells.clone();
        for (ch, map) in GRID_SLOTS {
            let Some(grid) = &mut cells[ch.grid_index(map)] else {
                continue;
            };
            let rpm = cell_rpm_values(&self.base, self.software, ch)
                .ok_or_else(|| refuse("The maps in this tune cannot be read"))?;
            if rpm.len() != grid.rpms || grid.v.len() != grid.loads * grid.rpms {
                return Err(refuse("This shared adjustment is not laid out correctly"));
            }
            reduced += hold_cells(ch, &rpm, grid, range);
        }
        self.grids = grids;
        self.cells = cells;
        self.range = range;
        Ok(LoadReport {
            reduced,
            same_software: adj.software == extract_bin_cal_id(&self.base),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::maps::testutil::*;
    use crate::maps::{has_stock_maps, EcuSoftware};
    use std::path::PathBuf;

    /// A session on a made-up image of `cal_id`. `stock` says whether it is
    /// to be treated as having the factory maps (a made-up image never does,
    /// so the tests set it).
    fn session(cal_id: &str, fill: u32, stock: bool) -> EditSession {
        let mut base = editor_buf(cal_id, None);
        for ch in Channel::ALL {
            for t in channel_info(ch).tables {
                fill_table(&mut base, t, fill);
            }
        }
        EditSession {
            opened_path: PathBuf::from("ORIG.bin"),
            base_path: PathBuf::from("ORIG.bin"),
            software: identify_cal_id(cal_id).unwrap_or(EcuSoftware::Sw2021Plus),
            base,
            readjusting: false,
            stock_maps: stock,
            grids: [Overlay::default(); GRID_COUNT],
            cells: Default::default(),
            range: LimitRange::Standard,
        }
    }

    /// Ignition past the standard limits travels only as an expert file, and
    /// loads in full only when the expert range has been agreed to.
    #[test]
    fn the_expert_range_is_asked_for() {
        let ign = Channel::Ignition.grid_index(0);
        // Inside the standard limits, a tune made in the expert range is an
        // ordinary file.
        let mut author = session("KM557EU2125103", 120, true);
        author.set_range(LimitRange::Expert);
        author.grids[ign].adj[1][3] = 12.0; // 7000 RPM: standard allows 14
        assert_eq!(author.values_past(LimitRange::Standard), 0);
        let plain = author.share("a", "", "", "t").unwrap();
        assert!(!plain.expert && !plain.to_json().contains("expert"));

        // Past them, it is marked.
        author.grids[ign].adj[1][3] = 20.0;
        author.grids[ign].adj[0][0] = 15.0;
        assert_eq!(author.values_past(LimitRange::Standard), 2);
        let adj = author.share("a", "", "", "t").unwrap();
        assert!(adj.expert);
        let text = adj.to_json();
        assert!(text.contains("\"expert\": true"));
        let read = SharedAdjustment::from_json(&text).unwrap();
        assert_eq!(read, adj);

        // Not agreed to: held to the standard limits, and counted.
        let mut rider = session("KM557EU2125104", 120, true);
        let rep = rider.load_shared(&read, false).unwrap();
        assert_eq!(rep.reduced, 2);
        assert_eq!(rider.range, LimitRange::Standard);
        assert_eq!(
            (rider.grids[ign].adj[1][3], rider.grids[ign].adj[0][0]),
            (14.0, 10.0)
        );
        // Agreed to: loaded in full, with the expert range in force.
        let mut rider = session("KM557EU2125104", 120, true);
        let rep = rider.load_shared(&read, true).unwrap();
        assert_eq!(rep.reduced, 0);
        assert_eq!(rider.range, LimitRange::Expert);
        assert_eq!(
            (rider.grids[ign].adj[1][3], rider.grids[ign].adj[0][0]),
            (20.0, 15.0)
        );
        assert_eq!(
            rider.build().unwrap().image[0x6950..0xBBF0],
            author.build().unwrap().image[0x6950..0xBBF0]
        );
        // Going back to the standard range pulls the values back.
        rider.set_range(LimitRange::Standard);
        assert_eq!(
            (rider.grids[ign].adj[1][3], rider.grids[ign].adj[0][0]),
            (14.0, 10.0)
        );
        assert_eq!(rider.values_past(LimitRange::Standard), 0);
        // Agreeing does nothing for a file that is not marked: a hand-edited
        // file cannot get past the standard limits by leaving the mark off.
        let mut unmarked = read.clone();
        unmarked.expert = false;
        let mut rider = session("KM557EU2125104", 120, true);
        assert_eq!(rider.load_shared(&unmarked, true).unwrap().reduced, 2);
        assert_eq!(rider.range, LimitRange::Standard);
        // Even marked, nothing gets past the expert limits.
        let mut over = read.clone();
        over.grids[ign].adj[0][5] = 21.0; // 11000 RPM: 3 in both ranges
        let mut rider = session("KM557EU2125104", 120, true);
        assert_eq!(rider.load_shared(&over, true).unwrap().reduced, 1);
        assert_eq!(rider.grids[ign].adj[0][5], 3.0);

        // Fuel and oil follow the same rule: less of either past the standard
        // limits, or oil past +140 %, needs the expert range.
        let mut lean = session("KM557EU2125103", 120, true);
        lean.set_range(LimitRange::Expert);
        lean.grids[Channel::Fuel.grid_index(1)].adj[2][2] = -14.0;
        lean.grids[Channel::Oil.grid_index(0)].adj[0][0] = -28.0;
        lean.grids[Channel::Oil.grid_index(0)].adj[5][7] = 200.0;
        lean.grids[Channel::Oil.grid_index(0)].adj[3][3] = 140.0; // standard allows this
        assert_eq!(lean.values_past(LimitRange::Standard), 3);
        let lj = lean.share("l", "", "", "t").unwrap();
        assert!(lj.expert);
        let mut rider = session("KM557EU2125103", 120, true);
        assert_eq!(rider.load_shared(&lj, false).unwrap().reduced, 3);
        assert_eq!(rider.grids[Channel::Fuel.grid_index(1)].adj[2][2], -10.0);
        let oil = rider.grids[Channel::Oil.grid_index(0)];
        assert_eq!(
            (oil.adj[0][0], oil.adj[5][7], oil.adj[3][3]),
            (-10.0, 140.0, 140.0)
        );
        let mut rider = session("KM557EU2125103", 120, true);
        assert_eq!(rider.load_shared(&lj, true).unwrap().reduced, 0);
        let oil = rider.grids[Channel::Oil.grid_index(0)];
        assert_eq!((oil.adj[0][0], oil.adj[5][7]), (-28.0, 200.0));
        rider.set_range(LimitRange::Standard);
        let oil = rider.grids[Channel::Oil.grid_index(0)];
        assert_eq!((oil.adj[0][0], oil.adj[5][7]), (-10.0, 140.0));
        assert_eq!(rider.grids[Channel::Fuel.grid_index(1)].adj[2][2], -10.0);

        // Detailed cells follow the same rule.
        let mut d = session("KM557EU2125103", 120, true);
        d.set_range(LimitRange::Expert);
        d.make_detailed(Channel::Ignition, 0).unwrap();
        d.cells[ign].as_mut().unwrap().set(0, 17, 21.0); // 6000 RPM
        assert_eq!(d.values_past(LimitRange::Standard), 1);
        let dj = d.share("d", "", "", "t").unwrap();
        assert!(dj.expert);
        let mut rider = session("KM557EU2125103", 120, true);
        assert_eq!(rider.load_shared(&dj, false).unwrap().reduced, 1);
        assert_eq!(rider.cells[ign].as_ref().unwrap().get(0, 17), 14.0);
    }

    #[test]
    fn detailed_grids_are_shared_too() {
        // With no Detailed grid the file is the version older editors read.
        let simple = with_values(session("KM557EU2125103", 120, true));
        let text = simple.share("a", "", "", "t").unwrap().to_json();
        assert!(text.contains("\"v\": 1") && !text.contains("fuel1c"));

        // With one it is version 2, and loads back cell for cell.
        let mut author = with_values(session("KM557EU2125103", 120, true));
        author.make_detailed(Channel::Fuel, 0).unwrap();
        author.make_detailed(Channel::Ignition, 1).unwrap();
        author.cells[Channel::Fuel.grid_index(0)]
            .as_mut()
            .unwrap()
            .set(3, 4, 7.0);
        let adj = author.share("Detailed", "", "", "t").unwrap();
        let text = adj.to_json();
        assert!(text.contains("\"v\":2") && text.contains("\"layout\":6"));
        assert!(text.contains("fuel1c") && text.contains("ign2c") && !text.contains("fuel2c"));
        assert!(text.len() < MAX_SHARED_BYTES);
        let read = SharedAdjustment::from_json(&text).unwrap();
        assert_eq!(read, adj);

        let mut rider = session("KM557EU2125104", 120, true);
        let rep = rider.load_shared(&read, false).unwrap();
        assert_eq!(rep.reduced, 0);
        assert_eq!(rider.cells, author.cells);
        assert_eq!(
            rider.build().unwrap().image[0x6950..0xBBF0],
            author.build().unwrap().image[0x6950..0xBBF0]
        );
        // A preview range comes from the cells, not the unused coarse grid.
        let fuel = read
            .ranges()
            .into_iter()
            .find(|r| r.0 == Channel::Fuel)
            .unwrap();
        assert_eq!(fuel.3, 7.0);

        // A value past a cell's limit is pulled back and counted: 8 degrees
        // of advance is allowed low down but not at the top of the range.
        let mut edited = read.clone();
        let ign = edited.cells[Channel::Ignition.grid_index(1)]
            .as_mut()
            .unwrap();
        let last = ign.rpms - 1;
        ign.set(0, last, 8.0);
        ign.set(1, 0, 99.0);
        let mut rider = session("KM557EU2125103", 120, true);
        assert_eq!(rider.load_shared(&edited, false).unwrap().reduced, 2);
        let got = rider.cells[Channel::Ignition.grid_index(1)]
            .as_ref()
            .unwrap();
        assert_eq!((got.get(0, last), got.get(1, 0)), (3.0, 10.0));

        // A Detailed grid of the wrong size, or holding a non-number, is refused.
        let bad = text.replacen("\"fuel1c\":[[", "\"fuel1c\":[[0.0,", 1);
        assert!(SharedAdjustment::from_json(&bad).is_err());
        // A version 1 file is not allowed to carry one.
        let old = text.replace("\"v\":2", "\"v\":1");
        assert!(SharedAdjustment::from_json(&old).is_err());
    }

    fn with_values(mut s: EditSession) -> EditSession {
        s.grids[Channel::Fuel.grid_index(0)].adj[2][1] = 5.0;
        s.grids[Channel::Ignition.grid_index(1)].adj[0][5] = -12.0;
        s.grids[Channel::Oil.grid_index(0)].adj[5][7] = 20.0;
        s
    }

    #[test]
    fn share_and_load_round_trip() {
        let author = with_values(session("KM557EU2125103", 120, true));
        let adj = author
            .share(
                "  Woods map\t",
                "Sam",
                "More oil up top.\nTry it.",
                "OpenM3C test",
            )
            .unwrap();
        assert_eq!(adj.software, "KM557EU2125103");
        assert_eq!(adj.name, "Woods map");
        assert_eq!(adj.notes, "More oil up top. Try it."); // one plain line

        // The file holds the values and what they are for, and nothing of the bike.
        let text = adj.to_json();
        for key in [
            "\"format\": \"m3c-adjustment\"",
            "\"v\": 1",
            "\"layout\": 5",
            "\"software\": \"KM557EU2125103\"",
            "\"maps_fp\"",
            "\"fuel1\"",
            "\"oil\"",
        ] {
            assert!(text.contains(key), "{key} missing");
        }
        for private in ["base", "result_fp", "ORIG", "vin", "VIN", "key"] {
            assert!(!text.contains(private), "{private} is in the shared file");
        }
        assert_eq!(SharedAdjustment::from_json(&text).unwrap(), adj);
        assert_eq!(
            adj.ranges(),
            [
                (Channel::Fuel, 0, 0.0, 5.0),
                (Channel::Ignition, 1, -12.0, 0.0),
                (Channel::Oil, 0, 0.0, 20.0)
            ]
        );

        // Another rider's stock read of the same software: it loads, and the
        // tune it makes is the tune the author made.
        let mut rider = session("KM557EU2125103", 120, true);
        rider.grids[Channel::Fuel.grid_index(1)].adj[0][0] = 9.0; // replaced by the load
        let report = rider.load_shared(&adj, false).unwrap();
        assert_eq!(
            report,
            LoadReport {
                reduced: 0,
                same_software: true
            }
        );
        assert_eq!(rider.grids, author.grids);
        let (a, b) = (author.build().unwrap().image, rider.build().unwrap().image);
        for (ch, map) in GRID_SLOTS {
            let t = &channel_info(ch).tables[map];
            let r = t.data_offset..t.data_offset + t.rows * t.cols * t.elem_bytes;
            assert_eq!(a[r.clone()], b[r]);
        }

        // Another software number with the same factory maps: it loads too,
        // and says it came from a different number.
        let mut cousin = session("KM557EU2125104", 120, true);
        assert_eq!(
            cousin.load_shared(&adj, false).unwrap(),
            LoadReport {
                reduced: 0,
                same_software: false
            }
        );
    }

    #[test]
    fn only_stock_to_stock() {
        let adj = with_values(session("KM557EU2125103", 120, true))
            .share("x", "", "", "")
            .unwrap();

        // Onto a tune that has been tuned before: refused, nothing changed.
        let mut tuned = session("KM557EU2125103", 120, false);
        let before = tuned.grids;
        let err = tuned.load_shared(&adj, false).unwrap_err().to_string();
        assert!(
            err.contains("only be loaded onto a stock calibration"),
            "{err}"
        );
        assert_eq!(tuned.grids, before);

        // Onto stock software whose factory maps are different: refused.
        let mut other = session("KM557EU2125101", 90, true);
        let err = other.load_shared(&adj, false).unwrap_err().to_string();
        assert!(err.contains("factory maps are not the same"), "{err}");
        assert!(!other.grids.iter().any(Overlay::any_nonzero));

        // Values entered on top of someone's tune cannot be shared at all.
        let err = with_values(session("KM557EU2125103", 120, false))
            .share("x", "", "", "")
            .unwrap_err()
            .to_string();
        assert!(err.contains("not a stock calibration"), "{err}");
        // Nor can an empty grid.
        assert!(session("KM557EU2125103", 120, true)
            .share("x", "", "", "")
            .is_err());
        // (A made-up image really is not stock.)
        assert_eq!(
            has_stock_maps(&session("KM557EU2125103", 120, true).base),
            Some(false)
        );
    }

    #[test]
    fn a_shared_file_is_not_trusted() {
        let adj = with_values(session("KM557EU2125103", 120, true))
            .share("x", "", "", "")
            .unwrap();
        let text = adj.to_json();

        // Values past the limits are pulled back, and counted.
        let mut wild = adj.clone();
        wild.grids[Channel::Fuel.grid_index(0)].adj[0][0] = -80.0; // limit -10
        wild.grids[Channel::Ignition.grid_index(0)].adj[0][4] = 8.0; // 9000 RPM: limit +7
        wild.grids[Channel::Ignition.grid_index(0)].adj[0][1] = 8.0; // 3000 RPM: allowed
        wild.grids[Channel::Oil.grid_index(0)].adj[0][0] = 4.4; // only rounded
        let mut rider = session("KM557EU2125103", 120, true);
        assert_eq!(rider.load_shared(&wild, false).unwrap().reduced, 2);
        assert_eq!(rider.grids[Channel::Fuel.grid_index(0)].adj[0][0], -10.0);
        assert_eq!(rider.grids[Channel::Ignition.grid_index(0)].adj[0][4], 7.0);
        assert_eq!(rider.grids[Channel::Ignition.grid_index(0)].adj[0][1], 8.0);
        assert_eq!(rider.grids[Channel::Oil.grid_index(0)].adj[0][0], 4.0);

        // Anything that is not exactly a shared adjustment is refused.
        let bad = |t: String| SharedAdjustment::from_json(&t).is_err();
        assert!(bad("not json".into()));
        assert!(bad("{}".into()));
        assert!(bad(text.replace("m3c-adjustment", "something-else")));
        assert!(bad(text.replace("\"v\": 1", "\"v\": 2")));
        assert!(bad(text.replace("\"layout\": 5", "\"layout\": 4")));
        assert!(bad(text.replace("KM557EU2125103", "KM557EU2125105"))); // not verified
        assert!(bad(text.replace("\"oil\"", "\"oil9\"")));
        assert!(bad(text.replacen("5.0", "1e999", 1))); // not a number
        assert!(bad(format!("{}{}", text, " ".repeat(MAX_SHARED_BYTES))));
        // A grid of the wrong shape: one row short.
        let v: serde_json::Value = serde_json::from_str(&text).unwrap();
        let mut short = v.clone();
        short["ign1"].as_array_mut().unwrap().pop();
        assert!(bad(short.to_string()));

        // Labels are cut down to short plain text.
        let mut long = v.clone();
        long["name"] = serde_json::Value::String(format!("A\u{7}B\n{}", "x".repeat(500)));
        long["notes"] = serde_json::Value::String("n".repeat(5000));
        let read = SharedAdjustment::from_json(&long.to_string()).unwrap();
        assert!(read.name.starts_with("A B x"));
        assert_eq!(read.name.chars().count(), MAX_LABEL_CHARS);
        assert_eq!(read.notes.chars().count(), MAX_NOTES_CHARS);
        assert_eq!(clean_label("  \u{1b}[31m hi \r\n", 10), "[31m hi");
    }

    /// With real reads (`OPENM3C_DUMP_DIR`): an adjustment made on a stock
    /// read loads onto every stock read with the same factory maps and gives
    /// the same maps, and onto nothing else. Prints no VIN and no key.
    #[test]
    #[ignore = "needs OPENM3C_DUMP_DIR pointing at a folder of real .bin dumps"]
    fn real_shared_adjustments() {
        fn walk(dir: &std::path::Path, out: &mut Vec<PathBuf>) {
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
        let mut sessions = Vec::new();
        for f in files {
            if let Ok(crate::editor::OpenOutcome::Ready(s)) =
                crate::editor::open_for_editing(&f, None)
            {
                sessions.push(*s);
            }
        }
        let author = sessions
            .iter()
            .find(|s| s.stock_maps && extract_bin_cal_id(&s.base) == "KM557EU2125103")
            .expect("a stock KM557EU2125103 read")
            .clone();
        let author = with_values(author);
        let adj = SharedAdjustment::from_json(&author.share("test", "", "", "").unwrap().to_json())
            .unwrap();
        let made = author.build().unwrap().image;
        let (mut loaded, mut other_number, mut refused_tuned, mut refused_maps) = (0, 0, 0, 0);
        for s in &sessions {
            let mut s = s.clone();
            match s.load_shared(&adj, false) {
                Ok(report) => {
                    loaded += 1;
                    other_number += usize::from(!report.same_software);
                    let image = s.build().unwrap().image;
                    for (ch, map) in GRID_SLOTS {
                        let t = &crate::maps::channel_def(s.software, ch).tables[map];
                        let r = t.data_offset..t.data_offset + t.rows * t.cols * t.elem_bytes;
                        assert_eq!(image[r.clone()], made[r], "{ch:?} map {map}");
                    }
                }
                Err(_) if !s.stock_maps => refused_tuned += 1,
                Err(_) => refused_maps += 1,
            }
        }
        println!(
            "shared adjustment from stock KM557EU2125103: loaded onto {loaded} reads \
             ({other_number} of another software number), refused {refused_tuned} reads \
             without the factory maps and {refused_maps} with different factory maps"
        );
        assert!(loaded > 1 && refused_tuned > 0 && refused_maps > 0);
    }
}
