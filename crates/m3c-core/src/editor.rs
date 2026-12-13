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
    apply_overlay, check_editable, image_fingerprint, ApplyStats, EcuSoftware, EditRecord, Overlay,
    GRID_COUNT, GRID_SLOTS,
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
    /// One grid per map, indexed by [`crate::maps::Channel::grid_index`].
    pub grids: [Overlay; GRID_COUNT],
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
        return Ok(OpenOutcome::Ready(Box::new(EditSession {
            opened_path: path.to_path_buf(),
            base_path,
            base,
            software,
            readjusting: true,
            grids: rec.grids,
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
    Ok(OpenOutcome::Ready(Box::new(EditSession {
        opened_path: path.to_path_buf(),
        base_path: path.to_path_buf(),
        base: opened,
        software,
        readjusting: false,
        grids: [Overlay::default(); GRID_COUNT],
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
}

impl EditSession {
    /// Apply the grids to the starting tune and repair the checksums.
    pub fn build(&self) -> Result<BuiltTune> {
        let mut image = self.base.clone();
        let mut stats = [None; GRID_COUNT];
        let mut changed = 0;
        for (ch, map) in GRID_SLOTS {
            let slot = ch.grid_index(map);
            let grid = &self.grids[slot];
            if !grid.any_nonzero() {
                continue;
            }
            let st = apply_overlay(&mut image, ch, map, grid)?;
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
        })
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
    use crate::maps::{channel_info, Channel, APP_CRC_2021_PLUS};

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

        s.grids[Channel::Fuel.grid_index(0)].adj = [[5.0; 6]; 5];
        s.grids[Channel::Ignition.grid_index(0)].adj[4][4] = -0.9375;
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
        assert!(text.contains("\"v\":2") && text.contains("\"fuel1\":[[5.0,"));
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
        assert_eq!(
            again.grids[Channel::Ignition.grid_index(0)].adj[4][4],
            -0.9375
        );
        again.grids[Channel::Fuel.grid_index(0)].adj = [[7.0; 6]; 5];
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
        s.grids[Channel::Fuel.grid_index(0)].adj = [[10.0; 6]; 5];
        s.grids[Channel::Ignition.grid_index(1)].adj = [[-0.9375; 6]; 5];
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
        assert_eq!(
            again.grids[Channel::Ignition.grid_index(1)].adj[2][2],
            -0.9375
        );

        // A tune saved by the first editor: +5 % fuel in both maps, with the
        // old one-grid record beside it.
        let mut both = ready(open_for_editing(&stock_path, None).unwrap());
        both.grids[Channel::Fuel.grid_index(0)].adj = [[5.0; 6]; 5];
        both.grids[Channel::Fuel.grid_index(1)].adj = [[5.0; 6]; 5];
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
        assert_eq!(
            s.build().unwrap().image,
            saved,
            "the record does not reproduce the file"
        );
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
                    saved[r],
                    "Map 1 or oil differs from the saved edit"
                );
            }
        }
        assert!(verify_checksums(&one).unwrap().all_valid);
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
