//! Tune editor, file side: opening a tune for editing, building the edited
//! image, and saving it with the record of how it was made.
//!
//! An edited tune is never edited on top of itself. Its record (`<name>.adj`,
//! see [`EditRecord`]) says which tune it started from and what was applied,
//! so opening it brings back the values already entered, and saving applies
//! the whole grid to the starting tune again. Grid values, and the editor's
//! limits, are therefore always totals against the starting tune.

use std::path::{Path, PathBuf};

use crate::checksum::fix_checksums;
use crate::maps::{
    apply_cells_in, apply_overlay_in, cell_rpm_values, cells_from_overlay_in, check_editable,
    coarse_grid_from_even_rows, has_stock_maps, image_fingerprint, max_adjustment_in,
    min_adjustment_in, oil_grid_from_older, snap_cell_in, ApplyStats, CellGrid, Channel,
    EcuSoftware, EditRecord, LimitRange, OilLayout, Overlay, GRID_COUNT, GRID_SLOTS,
};
use crate::{M3cError, Result};

/// Edited tunes are named with this prefix (as on the TouchM3C handheld).
pub const EDITED_PREFIX: &str = "EDIT_";

/// The record that sits beside an edited tune: same name, `.adj`.
pub fn record_path(tune: &Path) -> PathBuf {
    tune.with_extension("adj")
}

/// True if the file is named as an editor output, whether or not its record
/// is still there.
pub fn is_editor_output(tune: &Path) -> bool {
    tune.file_name()
        .is_some_and(|n| n.to_string_lossy().starts_with(EDITED_PREFIX))
}

fn file_name(p: &Path) -> String {
    p.file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| p.display().to_string())
}

fn refuse(msg: String) -> M3cError {
    M3cError::NotEditable(msg)
}

/// A tune open in the editor.
#[derive(Debug, Clone)]
pub struct EditSession {
    /// The tune that was opened.
    pub opened_path: PathBuf,
    /// The starting tune the grid is applied to (the same file, unless an
    /// edited tune is being adjusted again).
    pub base_path: PathBuf,
    /// The starting tune's image.
    pub base: Vec<u8>,
    /// Which software it is, and so which map definitions are used.
    pub software: EcuSoftware,
    /// True when an edited tune was opened: the grids hold what was entered before.
    pub readjusting: bool,
    /// True if the starting tune still has the factory fuel, ignition and oil
    /// maps. If not, it was tuned before, and the values entered here are
    /// added on top of that tune: the caller must warn the user.
    pub stock_maps: bool,
    /// One grid per map, indexed by [`crate::maps::Channel::grid_index`].
    pub grids: [Overlay; GRID_COUNT],
    /// The Detailed grid of each map that is being edited cell by cell,
    /// indexed like `grids`. Such a map is made from this grid alone; its
    /// coarse grid is kept only so the map can be put back to the Simple view.
    pub cells: [Option<CellGrid>; GRID_COUNT],
    /// Which limits are in force. The expert range is only ever set
    /// by the caller, after the user has been warned and has agreed.
    pub range: LimitRange,
}

/// The result of [`open_for_editing`].
#[derive(Debug, Clone)]
pub enum OpenOutcome {
    Ready(Box<EditSession>),
    /// An edited tune was opened, but the tune it was made from is not beside
    /// it. Ask the user where that file is and call [`open_for_editing`] again
    /// with it. Carries the file name that was looked for.
    NeedStartingTune(String),
}

/// Open the tune at `path` for editing.
///
/// A tune the editor made is opened through its record: the grids are filled
/// with the values already entered and the starting tune is loaded from the
/// same folder (or from `starting_tune`, if given). It must still be the file
/// the editor saved, and the starting tune must still be the file it was made
/// from; both are checked by fingerprint. Any other tune is its own starting
/// tune with empty grids. Either way the starting tune must be verified
/// software (see [`check_editable`]). On refusal the error says why.
pub fn open_for_editing(path: &Path, starting_tune: Option<&Path>) -> Result<OpenOutcome> {
    let opened = std::fs::read(path)?;
    let rec_path = record_path(path);

    if rec_path.exists() {
        let text = std::fs::read_to_string(&rec_path)?;
        let mut rec: EditRecord = serde_json::from_str(&text).map_err(|e| {
            refuse(format!(
                "The record of this tune's adjustments ({}) cannot be read: {}",
                file_name(&rec_path),
                e
            ))
        })?;
        rec.clamp_to_limits();
        if image_fingerprint(&opened) != rec.result_fp {
            return Err(refuse(
                "This tune has been changed outside the editor since it was saved, so its \
                 adjustments can no longer be shown or changed here"
                    .into(),
            ));
        }
        let base_name = rec.base_file_name().to_string();
        let base_path = match starting_tune {
            Some(p) => p.to_path_buf(),
            None => path.with_file_name(&base_name),
        };
        if !base_path.is_file() {
            return Ok(OpenOutcome::NeedStartingTune(base_name));
        }
        let base = std::fs::read(&base_path)?;
        if image_fingerprint(&base) != rec.base_fp {
            return Err(refuse(format!(
                "This tune was made from {}, but {} is not that file (or has changed since)",
                base_name,
                file_name(&base_path)
            )));
        }
        let software = check_editable(&base)?;
        // A record from before the oil grid was the oil map itself: bring its
        // oil grid over, so it shows what was done to each cell of the map.
        let mut grids = rec.grids;
        if rec.oil_layout != OilLayout::MapCells {
            let slot = Channel::Oil.grid_index(0);
            grids[slot] = oil_grid_from_older(&base, software, &grids[slot], rec.oil_layout)
                .ok_or_else(|| {
                    refuse("The oil map's axes in the starting tune cannot be read".into())
                })?;
        }
        // A record from before the fuel and ignition rows sat on the maps' own
        // load points: bring those grids over to the nearest equivalent.
        if rec.coarse_rows_even {
            for (ch, map) in GRID_SLOTS {
                if ch.rows_on_map() {
                    continue;
                }
                let slot = ch.grid_index(map);
                grids[slot] = coarse_grid_from_even_rows(&base, software, ch, &grids[slot])
                    .ok_or_else(|| {
                        refuse("A map's load axis in the starting tune cannot be read".into())
                    })?;
            }
        }
        let stock_maps = has_stock_maps(&base).unwrap_or(false);
        // Detailed values are held to the limit of each cell's own engine
        // speed, in the range the record was made under.
        let mut cells = rec.cells;
        for (ch, map) in GRID_SLOTS {
            let (Some(grid), Some(rpm)) = (
                &mut cells[ch.grid_index(map)],
                cell_rpm_values(&base, software, ch),
            ) else {
                continue;
            };
            if rpm.len() == grid.rpms {
                for (i, v) in grid.v.iter_mut().enumerate() {
                    *v = v.clamp(
                        min_adjustment_in(ch, rec.range),
                        max_adjustment_in(ch, rpm[i % grid.rpms], rec.range),
                    );
                }
            }
        }
        return Ok(OpenOutcome::Ready(Box::new(EditSession {
            opened_path: path.to_path_buf(),
            base_path,
            base,
            software,
            readjusting: true,
            stock_maps,
            grids,
            cells,
            range: rec.range,
        })));
    }

    if is_editor_output(path) {
        // Made by the editor, but with no record of how. Treating it as a fresh
        // starting tune would let adjustments stack past the limits.
        return Err(refuse(format!(
            "This tune was made by the editor, but the record of its adjustments ({}) is missing, \
             so it cannot be adjusted further. Edit the tune it was made from instead",
            file_name(&rec_path)
        )));
    }

    let software = check_editable(&opened)?;
    let stock_maps = has_stock_maps(&opened).unwrap_or(false);
    Ok(OpenOutcome::Ready(Box::new(EditSession {
        opened_path: path.to_path_buf(),
        base_path: path.to_path_buf(),
        base: opened,
        software,
        readjusting: false,
        stock_maps,
        grids: [Overlay::default(); GRID_COUNT],
        cells: Default::default(),
        range: LimitRange::Standard,
    })))
}

/// An edited tune ready to be written.
#[derive(Debug, Clone)]
pub struct BuiltTune {
    /// The edited image, checksums repaired.
    pub image: Vec<u8>,
    /// What was actually done to each map (`None` where its grid was all zero),
    /// indexed like the grids.
    pub stats: [Option<ApplyStats>; GRID_COUNT],
    /// Checksum headers that were rewritten.
    pub crc_fixed: usize,
    base_fp: u32,
    grids: [Overlay; GRID_COUNT],
    cells: [Option<CellGrid>; GRID_COUNT],
    range: LimitRange,
}

impl EditSession {
    /// Apply the grids to the starting tune and repair the checksums.
    pub fn build(&self) -> Result<BuiltTune> {
        let mut image = self.base.clone();
        let mut stats = [None; GRID_COUNT];
        let mut changed = 0;
        for (ch, map) in GRID_SLOTS {
            let slot = ch.grid_index(map);
            let st = match &self.cells[slot] {
                Some(cells) if cells.any_nonzero() => {
                    apply_cells_in(&mut image, ch, map, cells, self.range)?
                }
                Some(_) => continue,
                None if self.grids[slot].any_nonzero() => {
                    apply_overlay_in(&mut image, ch, map, &self.grids[slot], self.range)?
                }
                None => continue,
            };
            changed += st.changed;
            stats[slot] = Some(st);
        }
        if changed == 0 {
            return Err(refuse("No changes to save".into()));
        }
        let rep = fix_checksums(&mut image)?;
        Ok(BuiltTune {
            image,
            stats,
            crc_fixed: rep.fixed_count,
            base_fp: image_fingerprint(&self.base),
            grids: self.grids,
            cells: self.cells.clone(),
            range: self.range,
        })
    }

    /// How many values are outside the limits of `range` (they would be
    /// pulled back if that range were put in force).
    pub fn values_past(&self, range: LimitRange) -> usize {
        let mut n = 0;
        for (ch, map) in GRID_SLOTS {
            let slot = ch.grid_index(map);
            let low = min_adjustment_in(ch, range);
            match &self.cells[slot] {
                Some(cells) => {
                    let rpm = cell_rpm_values(&self.base, self.software, ch).unwrap_or_default();
                    for (i, &v) in cells.v.iter().enumerate() {
                        let top = rpm
                            .get(i % cells.rpms.max(1))
                            .map_or(0.0, |&r| max_adjustment_in(ch, r, range));
                        if v > top || v < low {
                            n += 1;
                        }
                    }
                }
                None => {
                    for row in self.grids[slot].adj.iter().take(ch.load_rows()) {
                        for (col, &v) in row.iter().enumerate().take(ch.rpm_cols()) {
                            if snap_cell_in(ch, col, v, range)
                                != snap_cell_in(ch, col, v, LimitRange::Expert)
                            {
                                n += 1;
                            }
                        }
                    }
                }
            }
        }
        n
    }

    /// Put `range` in force. Going to the standard range pulls back every
    /// value that is outside it. The caller must have warned the user before
    /// choosing [`LimitRange::Expert`].
    pub fn set_range(&mut self, range: LimitRange) {
        self.range = range;
        for (ch, map) in GRID_SLOTS {
            let slot = ch.grid_index(map);
            let low = min_adjustment_in(ch, range);
            for row in self.grids[slot].adj.iter_mut().take(ch.load_rows()) {
                for (col, v) in row.iter_mut().enumerate().take(ch.rpm_cols()) {
                    *v = v.clamp(low, crate::maps::cell_max_in(ch, col, range));
                }
            }
            if let Some(cells) = &mut self.cells[slot] {
                let rpm = cell_rpm_values(&self.base, self.software, ch).unwrap_or_default();
                let rpms = cells.rpms.max(1);
                for (i, v) in cells.v.iter_mut().enumerate() {
                    if let Some(&r) = rpm.get(i % rpms) {
                        *v = v.clamp(low, max_adjustment_in(ch, r, range));
                    }
                }
            }
        }
    }

    /// True if map `map` of `ch` has any value entered, in either view.
    pub fn map_has_values(&self, ch: Channel, map: usize) -> bool {
        let slot = ch.grid_index(map);
        match &self.cells[slot] {
            Some(c) => c.any_nonzero(),
            None => self.grids[slot].any_nonzero(),
        }
    }

    /// True if map `map` of `ch` is being edited cell by cell.
    pub fn is_detailed(&self, ch: Channel, map: usize) -> bool {
        self.cells[ch.grid_index(map)].is_some()
    }

    /// Take a Fuel or Ignition map to the Detailed view: its cells start with
    /// exactly what the Simple grid gives them, so the tune does not change
    /// until a cell is edited. Does nothing if the map is already there.
    pub fn make_detailed(&mut self, ch: Channel, map: usize) -> Result<()> {
        let slot = ch.grid_index(map);
        if self.cells[slot].is_some() {
            return Ok(());
        }
        let cells =
            cells_from_overlay_in(&self.base, self.software, ch, &self.grids[slot], self.range)
                .ok_or_else(|| {
                    refuse(format!(
                        "{} has no Detailed view",
                        crate::maps::channel_info(ch).name
                    ))
                })?;
        self.cells[slot] = Some(cells);
        Ok(())
    }

    /// Put a map back to the Simple view, discarding its cell-by-cell values.
    /// The Simple grid it had before comes back.
    pub fn reset_to_simple(&mut self, ch: Channel, map: usize) {
        self.cells[ch.grid_index(map)] = None;
    }

    /// A name for the edited tune: `EDIT_<starting tune>.bin`, or the first
    /// free `EDIT_<starting tune>_<n>.bin` beside the starting tune.
    pub fn suggested_file_name(&self) -> String {
        let stem = self
            .base_path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "tune".into());
        let dir = self.base_path.parent().unwrap_or(Path::new("."));
        let mut name = format!("{EDITED_PREFIX}{stem}.bin");
        for n in 1..100 {
            if !dir.join(&name).exists() {
                break;
            }
            name = format!("{EDITED_PREFIX}{stem}_{n}.bin");
        }
        name
    }

    /// Write the edited tune to `out`, with its record beside it. The starting
    /// tune itself is never overwritten.
    pub fn save(&self, built: &BuiltTune, out: &Path) -> Result<()> {
        let same = |a: &Path, b: &Path| match (a.canonicalize(), b.canonicalize()) {
            (Ok(x), Ok(y)) => x == y,
            _ => a == b,
        };
        if same(out, &self.base_path) {
            return Err(refuse(
                "That is the starting tune. Save the edited tune under a different name, so the \
                 starting tune stays as it is"
                    .into(),
            ));
        }
        let rec = EditRecord {
            base: format!(
                "{}{}",
                EditRecord::CARD_TUNES_DIR,
                file_name(&self.base_path)
            ),
            base_fp: built.base_fp,
            result_fp: image_fingerprint(&built.image),
            grids: built.grids,
            cells: built.cells.clone(),
            range: built.range,
            oil_layout: OilLayout::MapCells,
            coarse_rows_even: false,
        };
        let text = serde_json::to_string(&rec)
            .map_err(|e| M3cError::Io(std::io::Error::other(e.to_string())))?;
        std::fs::write(out, &built.image)?;
        // Without its record the tune could not be adjusted again, so a tune
        // that cannot have one is not kept.
        if let Err(e) = std::fs::write(record_path(out), text) {
            let _ = std::fs::remove_file(out);
            return Err(e.into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::checksum::verify_checksums;
    use crate::maps::testutil::*;
    use crate::maps::{channel_info, APP_CRC_2021_PLUS};

    /// A fresh, empty folder under the system temp directory.
    fn temp_dir(tag: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("openm3c_editor_{}_{}", tag, std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// A verified-software image with flat maps, written to `dir/name`.
    fn stock_tune(dir: &Path, name: &str) -> (PathBuf, Vec<u8>) {
        let mut img = editor_buf("KM557EU2125103", None);
        for t in channel_info(Channel::Fuel).tables {
            fill_table(&mut img, t, 128);
        }
        for t in channel_info(Channel::Ignition).tables {
            fill_table(&mut img, t, 100);
        }
        let path = dir.join(name);
        std::fs::write(&path, &img).unwrap();
        (path, img)
    }

    fn ready(outcome: OpenOutcome) -> EditSession {
        match outcome {
            OpenOutcome::Ready(s) => *s,
            other => panic!("expected Ready, got {other:?}"),
        }
    }

    fn fuel_pct(img: &[u8]) -> f64 {
        (1.0 / (img[0x8410] as f64 * 0.003_906_25 + 0.5) - 1.0) * 100.0
    }

    /// The expert ignition range is kept with the tune: saved in its record,
    /// back in force when it is opened again, and used when it is rebuilt.
    #[test]
    fn the_expert_range_stays_with_the_tune() {
        let dir = temp_dir("expert");
        let (stock_path, _) = stock_tune(&dir, "ORIG_BIKE.bin");
        let mut s = ready(open_for_editing(&stock_path, None).unwrap());
        assert_eq!(s.range, LimitRange::Standard);
        let slot = Channel::Ignition.grid_index(0);
        s.grids[slot].adj[0][3] = 21.0; // the 7000 RPM column
        let standard = s.build().unwrap().image;
        s.set_range(LimitRange::Expert);
        // Putting the expert range in force does not change a value.
        assert_eq!(s.grids[slot].adj[0][3], 21.0);
        let built = s.build().unwrap();
        assert_ne!(built.image, standard);
        // 7000 RPM, lowest load: 30 steps (14 deg) against 45 (21 deg).
        let cell = 0x7AA5 + 19 * 20;
        assert_eq!((standard[cell], built.image[cell]), (130, 145));

        let out = dir.join(s.suggested_file_name());
        s.save(&built, &out).unwrap();
        let text = std::fs::read_to_string(record_path(&out)).unwrap();
        assert!(text.contains("\"expert\":true") && text.contains("\"v\":5"));
        let again = ready(open_for_editing(&out, None).unwrap());
        assert_eq!(again.range, LimitRange::Expert);
        assert_eq!(again.grids[slot].adj[0][3], 21.0);
        assert_eq!(again.build().unwrap().image, built.image);

        // A record that is not marked is held to the standard limits.
        std::fs::write(record_path(&out), text.replace(",\"expert\":true", "")).unwrap();
        let plain = ready(open_for_editing(&out, None).unwrap());
        assert_eq!(plain.range, LimitRange::Standard);
        assert_eq!(plain.grids[slot].adj[0][3], 14.0);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_map_is_edited_cell_by_cell() {
        let dir = temp_dir("cells");
        let (stock_path, _) = stock_tune(&dir, "ORIG_BIKE.bin");
        let mut s = ready(open_for_editing(&stock_path, None).unwrap());
        let slot = Channel::Fuel.grid_index(0);
        s.grids[slot].adj[2][3] = 6.0;
        s.grids[Channel::Ignition.grid_index(1)].adj[1][1] = -3.0;
        let simple = s.build().unwrap().image;

        // Going to the Detailed view changes nothing in the tune.
        assert!(!s.is_detailed(Channel::Fuel, 0));
        s.make_detailed(Channel::Fuel, 0).unwrap();
        assert!(s.is_detailed(Channel::Fuel, 0) && !s.is_detailed(Channel::Fuel, 1));
        assert_eq!(s.build().unwrap().image, simple);
        assert!(s.map_has_values(Channel::Fuel, 0) && !s.map_has_values(Channel::Fuel, 1));
        // What the map holds can be read back cell by cell: lambda for fuel
        // (128 stored is 1.0), crank degrees for ignition (100 stored is 16.875).
        let lam = crate::maps::cell_map_values(&s.base, s.software, Channel::Fuel, 1).unwrap();
        assert!(lam.v.iter().all(|&v| v == 1.0));
        let deg = crate::maps::cell_map_values(&s.base, s.software, Channel::Ignition, 0).unwrap();
        assert!(deg.v.iter().all(|&v| v == 16.875));
        // Oil has no Detailed view: its grid is already the map.
        assert!(s.make_detailed(Channel::Oil, 0).is_err());

        // One cell is changed, and only that cell of that map moves.
        s.cells[slot].as_mut().unwrap().set(0, 0, 10.0);
        let built = s.build().unwrap();
        let differing: Vec<usize> = (0..simple.len())
            .filter(|&i| simple[i] != built.image[i])
            .collect();
        assert!(differing.contains(&0x8410));
        assert!(differing
            .iter()
            .all(|&i| i == 0x8410 || (0x6800..0x6810).contains(&i)));

        // Saved and opened again, the cells come back as they were.
        let out = dir.join(s.suggested_file_name());
        s.save(&built, &out).unwrap();
        let text = std::fs::read_to_string(record_path(&out)).unwrap();
        assert!(text.contains("\"v\":6") && text.contains("fuel1c") && !text.contains("ign2c"));
        let mut again = ready(open_for_editing(&out, None).unwrap());
        assert_eq!(again.cells, s.cells);
        assert_eq!(again.grids, s.grids);
        assert_eq!(again.build().unwrap().image, built.image);

        // Back to the Simple view: the cell edit is gone, the grid is back.
        again.reset_to_simple(Channel::Fuel, 0);
        assert_eq!(again.build().unwrap().image, simple);

        // An all-zero Detailed grid changes nothing, whatever the Simple grid held.
        let mut z = ready(open_for_editing(&stock_path, None).unwrap());
        z.grids[slot].adj[2][3] = 6.0;
        z.make_detailed(Channel::Fuel, 0).unwrap();
        z.cells[slot].as_mut().unwrap().v.fill(0.0);
        assert!(z.build().is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn edit_save_reopen_and_adjust() {
        let dir = temp_dir("roundtrip");
        let (stock_path, stock) = stock_tune(&dir, "ORIG_BIKE.bin");

        // Open the stock tune: it is its own starting tune, grids empty.
        let mut s = ready(open_for_editing(&stock_path, None).unwrap());
        assert!(!s.readjusting);
        assert_eq!(s.base_path, stock_path);
        assert!(!s.grids[0].any_nonzero());
        assert!(matches!(s.build(), Err(M3cError::NotEditable(m)) if m == "No changes to save"));

        s.grids[Channel::Fuel.grid_index(0)] = Overlay::filled(Channel::Fuel, 5.0);
        s.grids[Channel::Ignition.grid_index(0)].adj[4][4] = -1.0;
        let built = s.build().unwrap();
        assert!((fuel_pct(&built.image) - 5.0).abs() < 0.4);
        assert!(built.stats[Channel::Fuel.grid_index(0)].is_some());
        assert!(built.stats[Channel::Oil.grid_index(0)].is_none());
        assert_eq!(s.suggested_file_name(), "EDIT_ORIG_BIKE.bin");
        let edit1 = dir.join(s.suggested_file_name());
        s.save(&built, &edit1).unwrap();
        assert!(record_path(&edit1).is_file());
        assert_eq!(std::fs::read(&stock_path).unwrap(), stock); // the starting tune is untouched
        assert!(
            verify_checksums(&std::fs::read(&edit1).unwrap())
                .unwrap()
                .all_valid
        );
        // The next suggestion does not collide with the tune just saved.
        assert_eq!(s.suggested_file_name(), "EDIT_ORIG_BIKE_1.bin");

        // The record is in the handheld's format.
        let text = std::fs::read_to_string(record_path(&edit1)).unwrap();
        assert!(text.contains("\"base\":\"/tunes/ORIG_BIKE.bin\""), "{text}");
        assert!(text.contains("\"base_fp\":") && text.contains("\"result_fp\":"));
        assert!(text.contains("\"v\":5") && text.contains("\"fuel1\":[[5.0,"));
        assert!(
            text.contains("\"fuel2\":[[0.0,")
                && text.contains("\"ign2\":")
                && text.contains("\"oil\":")
        );

        // Re-open the edited tune: the earlier values are back, and saving
        // applies the grid to the starting tune, so +5 changed to +7 is +7.
        let mut again = ready(open_for_editing(&edit1, None).unwrap());
        assert!(again.readjusting);
        assert_eq!(again.base_path, stock_path);
        assert_eq!(again.grids[Channel::Fuel.grid_index(0)].adj[0][0], 5.0);
        assert_eq!(again.grids[Channel::Ignition.grid_index(0)].adj[4][4], -1.0);
        again.grids[Channel::Fuel.grid_index(0)] = Overlay::filled(Channel::Fuel, 7.0);
        let built2 = again.build().unwrap();
        assert!((fuel_pct(&built2.image) - 7.0).abs() < 0.4);
        let edit2 = dir.join(again.suggested_file_name());
        again.save(&built2, &edit2).unwrap();
        assert_eq!(
            ready(open_for_editing(&edit2, None).unwrap()).grids[0].adj[2][2],
            7.0
        );

        // The starting tune cannot be overwritten by a save.
        assert!(again.save(&built2, &stock_path).is_err());
        assert_eq!(std::fs::read(&stock_path).unwrap(), stock);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Map 1 and Map 2 are edited separately, and a record made when one grid
    /// went into both maps still opens as what was really done.
    #[test]
    fn maps_are_edited_separately_and_old_records_still_open() {
        let dir = temp_dir("permap");
        let (stock_path, stock) = stock_tune(&dir, "ORIG_BIKE.bin");
        let (l1, l2, i1, i2) = (
            0x8410..0x8410 + 360,
            0x8578..0x8578 + 360,
            0x7AA5..0x7AA5 + 600,
            0x7CFD..0x7CFD + 600,
        );

        // Fuel on Map 1 and ignition on Map 2 only.
        let mut s = ready(open_for_editing(&stock_path, None).unwrap());
        s.grids[Channel::Fuel.grid_index(0)] = Overlay::filled(Channel::Fuel, 10.0);
        s.grids[Channel::Ignition.grid_index(1)] = Overlay::filled(Channel::Ignition, -1.0);
        let built = s.build().unwrap();
        assert!(built.stats[Channel::Fuel.grid_index(0)].is_some());
        assert!(built.stats[Channel::Fuel.grid_index(1)].is_none());
        assert_ne!(built.image[l1.clone()], stock[l1.clone()]);
        assert_eq!(built.image[l2.clone()], stock[l2.clone()]);
        assert_eq!(built.image[i1.clone()], stock[i1.clone()]);
        assert_ne!(built.image[i2.clone()], stock[i2.clone()]);
        let edit = dir.join("EDIT_ORIG_BIKE.bin");
        s.save(&built, &edit).unwrap();
        let again = ready(open_for_editing(&edit, None).unwrap());
        assert_eq!(again.grids[Channel::Fuel.grid_index(0)].adj[2][2], 10.0);
        assert!(!again.grids[Channel::Fuel.grid_index(1)].any_nonzero());
        assert!(!again.grids[Channel::Ignition.grid_index(0)].any_nonzero());
        assert_eq!(again.grids[Channel::Ignition.grid_index(1)].adj[2][2], -1.0);

        // A tune saved by the first editor: +5 % fuel in both maps, with the
        // old one-grid record beside it.
        let mut both = ready(open_for_editing(&stock_path, None).unwrap());
        both.grids[Channel::Fuel.grid_index(0)] = Overlay::filled(Channel::Fuel, 5.0);
        both.grids[Channel::Fuel.grid_index(1)] = Overlay::filled(Channel::Fuel, 5.0);
        let old_image = both.build().unwrap().image;
        let old_path = dir.join("EDIT_OLD.bin");
        std::fs::write(&old_path, &old_image).unwrap();
        let five = "[[5.0,5.0,5.0,5.0,5.0,5.0],[5.0,5.0,5.0,5.0,5.0,5.0],[5.0,5.0,5.0,5.0,5.0,5.0],[5.0,5.0,5.0,5.0,5.0,5.0],[5.0,5.0,5.0,5.0,5.0,5.0]]";
        let zero = five.replace("5.0", "0.0");
        std::fs::write(
            record_path(&old_path),
            format!(
                "{{\"base\":\"/tunes/ORIG_BIKE.bin\",\"base_fp\":{},\"result_fp\":{},\"fuel\":{five},\"ign\":{zero},\"oil\":{zero}}}",
                image_fingerprint(&stock),
                image_fingerprint(&old_image)
            ),
        )
        .unwrap();
        // It opens showing +5 in both maps, and rebuilds to the very same file.
        let mut reopened = ready(open_for_editing(&old_path, None).unwrap());
        assert_eq!(reopened.grids[Channel::Fuel.grid_index(0)].adj[0][0], 5.0);
        assert_eq!(reopened.grids[Channel::Fuel.grid_index(1)].adj[0][0], 5.0);
        assert_eq!(reopened.build().unwrap().image, old_image);
        // From there Map 2 can be put back to stock on its own.
        reopened.grids[Channel::Fuel.grid_index(1)] = Overlay::default();
        let fixed = reopened.build().unwrap().image;
        assert_eq!(fixed[l2.clone()], stock[l2]);
        assert_eq!(fixed[l1.clone()], old_image[l1]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Checks a real edited tune, when one is supplied (it is only read):
    /// `OPENM3C_EDITED_TUNE=<EDIT file> cargo test -p m3c-core -- --ignored real_edited_tune`.
    /// Its record must reproduce the file exactly, and with the Map 2 grids
    /// zeroed, Map 2 must come out as it is in the starting tune.
    #[test]
    #[ignore = "needs OPENM3C_EDITED_TUNE pointing at an edited .bin with its .adj and starting tune"]
    fn real_edited_tune() {
        let path =
            PathBuf::from(std::env::var("OPENM3C_EDITED_TUNE").expect("set OPENM3C_EDITED_TUNE"));
        let saved = std::fs::read(&path).unwrap();
        let mut s = ready(open_for_editing(&path, None).unwrap());
        // A record from an earlier version is converted when it is opened
        // (whole degrees, the oil grid moved onto the map's rows), so the
        // rebuild can differ from the file by that rounding. Report it.
        let rebuilt = s.build().unwrap().image;
        let differing = rebuilt.iter().zip(&saved).filter(|(a, b)| a != b).count();
        println!("rebuilt from the record: {differing} bytes differ from the saved file");
        let oil = &channel_info(Channel::Oil).tables[0];
        let mut worst = 0.0f64;
        for i in 0..oil.rows * oil.cols {
            let off = oil.data_offset + i * 2;
            let (a, b) = (
                ((rebuilt[off] as u32) << 8 | rebuilt[off + 1] as u32) as f64,
                ((saved[off] as u32) << 8 | saved[off + 1] as u32) as f64,
            );
            worst = worst.max(((a - b) / b * 100.0).abs());
        }
        println!("largest oil difference between rebuild and file: {worst:.2} %");
        for (r, row) in s.grids[Channel::Oil.grid_index(0)].adj.iter().enumerate() {
            println!("oil grid row {}: {:?}", r + 1, row);
        }
        let maps_differing = |img: &[u8], base: &[u8]| {
            let mut out = Vec::new();
            for (ch, map) in GRID_SLOTS {
                let t = &crate::maps::channel_def(s.software, ch).tables[map];
                let r = t.data_offset..t.data_offset + t.rows * t.cols * t.elem_bytes;
                if img[r.clone()] != base[r] {
                    out.push(format!("{} map {}", channel_info(ch).name, map + 1));
                }
            }
            out.join(", ")
        };
        println!(
            "as saved, maps changed: {}",
            maps_differing(&saved, &s.base)
        );
        s.grids[Channel::Fuel.grid_index(1)] = Overlay::default();
        s.grids[Channel::Ignition.grid_index(1)] = Overlay::default();
        let one = s.build().unwrap().image;
        println!(
            "Map 1 only, maps changed: {}",
            maps_differing(&one, &s.base)
        );
        let built = s.build().unwrap();
        for (ch, map) in GRID_SLOTS {
            if let Some(st) = built.stats[ch.grid_index(map)] {
                println!(
                    "{} map {}: {} cells changed, {} at the storage limit",
                    channel_info(ch).name,
                    map + 1,
                    st.changed,
                    st.limited
                );
            }
        }
        for (ch, map) in GRID_SLOTS {
            let t = &crate::maps::channel_def(s.software, ch).tables[map];
            let r = t.data_offset..t.data_offset + t.rows * t.cols * t.elem_bytes;
            if map == 1 {
                assert_eq!(one[r.clone()], s.base[r], "Map 2 changed");
            } else {
                assert_eq!(
                    one[r.clone()],
                    rebuilt[r],
                    "Map 1 or oil changed when Map 2 was zeroed"
                );
            }
        }
        assert!(verify_checksums(&one).unwrap().all_valid);
    }

    /// The oil grid has one row for each load row of the oil map, so a value
    /// lands in full on that row. A record from when the oil grid was five
    /// evenly spaced rows opens as the grid that does the same to the map.
    #[test]
    fn oil_grid_sits_on_the_maps_own_load_rows() {
        let dir = temp_dir("oilrows");
        let (stock_path, mut stock) = stock_tune(&dir, "ORIG_BIKE.bin");
        let oil = &channel_info(Channel::Oil).tables[0];
        fill_table(&mut stock, oil, 10000);
        std::fs::write(&stock_path, &stock).unwrap();
        let cell = |img: &[u8], row: usize, col: usize| {
            let off = oil.data_offset + (row * oil.cols + col) * 2;
            ((img[off] as u32) << 8) | img[off + 1] as u32
        };

        // +100 % on the fifth load row (155 mg) only, at every engine speed.
        let mut s = ready(open_for_editing(&stock_path, None).unwrap());
        s.grids[Channel::Oil.grid_index(0)].adj[4] = [100.0; 8];
        let built = s.build().unwrap();
        for col in 0..oil.cols {
            assert_eq!(cell(&built.image, 4, col), 20000, "col {col}"); // in full
            for row in [0, 1, 2, 3, 5] {
                assert_eq!(cell(&built.image, row, col), 10000, "row {row} col {col}");
            }
        }
        let edit = dir.join("EDIT_ORIG_BIKE.bin");
        s.save(&built, &edit).unwrap();
        let text = std::fs::read_to_string(record_path(&edit)).unwrap();
        assert!(text.contains("\"v\":5"));
        let again = ready(open_for_editing(&edit, None).unwrap());
        assert_eq!(again.grids[Channel::Oil.grid_index(0)].adj[4], [100.0; 8]);
        assert_eq!(again.build().unwrap().image, built.image);

        // A version 2 record: five evenly spaced rows, +100 % on the top one
        // and +40 % on the bottom one. The file it describes is built here the
        // old way, by hand: bottom row (25 mg) +40 %, top row (360 mg) +100 %,
        // and the rows between by their distance along the axis.
        let axis = [25.0f32, 45.0, 65.0, 100.0, 155.0, 360.0];
        let mut old_image = stock.clone();
        let mut expected = [0u32; 6];
        for (row, load) in axis.iter().enumerate() {
            let pos = (load - 25.0) / 335.0 * 4.0; // position down the five rows
            let pct = if pos <= 1.0 {
                40.0 * (1.0 - pos)
            } else if pos >= 3.0 {
                100.0 * (pos - 3.0)
            } else {
                0.0
            };
            expected[row] = (10000.0 * (1.0 + pct as f64 / 100.0)).round() as u32;
            for col in 0..oil.cols {
                let off = oil.data_offset + (row * oil.cols + col) * 2;
                old_image[off] = (expected[row] >> 8) as u8;
                old_image[off + 1] = expected[row] as u8;
            }
        }
        crate::checksum::fix_checksums(&mut old_image).unwrap();
        let old_path = dir.join("EDIT_OLD.bin");
        std::fs::write(&old_path, &old_image).unwrap();
        let z = "[0.0,0.0,0.0,0.0,0.0,0.0]";
        let zero5 = format!("[{z},{z},{z},{z},{z}]");
        let oil5 = format!(
            "[{},{z},{z},{z},{}]",
            z.replace("0.0", "40.0"),
            z.replace("0.0", "100.0")
        );
        std::fs::write(
            record_path(&old_path),
            format!(
                "{{\"base\":\"/tunes/ORIG_BIKE.bin\",\"base_fp\":{},\"result_fp\":{},\"v\":2,\"fuel1\":{zero5},\"fuel2\":{zero5},\"ign1\":{zero5},\"ign2\":{zero5},\"oil\":{oil5}}}",
                image_fingerprint(&stock),
                image_fingerprint(&old_image)
            ),
        )
        .unwrap();
        let reopened = ready(open_for_editing(&old_path, None).unwrap());
        let grid = reopened.grids[Channel::Oil.grid_index(0)];
        // Each of the map's rows shows what that row actually received, to the
        // nearest whole percent: 40, 30, 21, 4, 0 and 100.
        let shown: Vec<f32> = (0..6).map(|r| grid.adj[r][0]).collect();
        assert_eq!(shown, [40.0, 30.0, 21.0, 4.0, 0.0, 100.0]);
        // Rebuilding gives the same map to within that rounding.
        let rebuilt = reopened.build().unwrap().image;
        for (row, want) in expected.iter().enumerate() {
            let got = cell(&rebuilt, row, 3) as i64;
            assert!(
                (got - *want as i64).abs() <= 50,
                "row {row}: {got} vs {want}"
            );
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_edited_tune_needs_its_record_and_its_starting_tune() {
        let dir = temp_dir("refusals");
        let (stock_path, _) = stock_tune(&dir, "ORIG_BIKE.bin");
        let mut s = ready(open_for_editing(&stock_path, None).unwrap());
        s.grids[Channel::Fuel.grid_index(0)].adj[4][4] = 5.0;
        let built = s.build().unwrap();
        let edit = dir.join("EDIT_ORIG_BIKE.bin");
        s.save(&built, &edit).unwrap();

        // The starting tune is moved elsewhere: the editor asks where it is,
        // and accepts it from another folder.
        let elsewhere = temp_dir("elsewhere");
        let moved = elsewhere.join("renamed_stock.bin");
        std::fs::rename(&stock_path, &moved).unwrap();
        match open_for_editing(&edit, None).unwrap() {
            OpenOutcome::NeedStartingTune(name) => assert_eq!(name, "ORIG_BIKE.bin"),
            other => panic!("expected NeedStartingTune, got {other:?}"),
        }
        let found = ready(open_for_editing(&edit, Some(&moved)).unwrap());
        assert_eq!(found.base_path, moved);
        assert_eq!(found.grids[Channel::Fuel.grid_index(0)].adj[4][4], 5.0);

        // A different file offered as the starting tune is refused.
        let (other_path, _) = stock_tune(&elsewhere, "other.bin");
        let mut other = std::fs::read(&other_path).unwrap();
        other[0x8410] ^= 1;
        std::fs::write(&other_path, &other).unwrap();
        let err = open_for_editing(&edit, Some(&other_path))
            .unwrap_err()
            .to_string();
        assert!(err.contains("is not that file"), "{err}");

        // The edited tune changed in another tool since it was saved.
        let mut tampered = std::fs::read(&edit).unwrap();
        tampered[0x7AA5] += 4;
        let tampered_path = dir.join("EDIT_TAMPERED.bin");
        std::fs::write(&tampered_path, &tampered).unwrap();
        std::fs::copy(record_path(&edit), record_path(&tampered_path)).unwrap();
        let err = open_for_editing(&tampered_path, Some(&moved))
            .unwrap_err()
            .to_string();
        assert!(err.contains("changed outside the editor"), "{err}");

        // An editor output with no record cannot become a fresh starting tune.
        std::fs::remove_file(record_path(&edit)).unwrap();
        let err = open_for_editing(&edit, None).unwrap_err().to_string();
        assert!(err.contains("record of its adjustments"), "{err}");

        // A record edited by hand past the limits is pulled back inside them.
        let (stock2, _) = stock_tune(&dir, "ORIG_TWO.bin");
        let mut s2 = ready(open_for_editing(&stock2, None).unwrap());
        s2.grids[Channel::Fuel.grid_index(0)].adj[0][0] = 5.0;
        let b2 = s2.build().unwrap();
        let e2 = dir.join("EDIT_ORIG_TWO.bin");
        s2.save(&b2, &e2).unwrap();
        let hacked = std::fs::read_to_string(record_path(&e2))
            .unwrap()
            .replacen("[[5.0,", "[[-80.0,", 1);
        std::fs::write(record_path(&e2), hacked).unwrap();
        assert_eq!(
            ready(open_for_editing(&e2, None).unwrap()).grids[0].adj[0][0],
            -10.0
        );

        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_dir_all(&elsewhere);
    }

    #[test]
    fn unverified_software_does_not_open() {
        let dir = temp_dir("unverified");
        let later = dir.join("later_release.bin");
        std::fs::write(
            &later,
            editor_buf("KM557EU2125105", Some(APP_CRC_2021_PLUS)),
        )
        .unwrap();
        let err = open_for_editing(&later, None).unwrap_err().to_string();
        assert!(err.contains("has not been verified for editing"), "{err}");
        let sample = dir.join("sample.bin");
        std::fs::write(&sample, crate::sample::synthetic_image()).unwrap();
        assert!(open_for_editing(&sample, None).is_err());
        assert!(open_for_editing(&dir.join("missing.bin"), None).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
