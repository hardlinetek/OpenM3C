<p align="center">
  <img src="crates/m3c-ui/assets/openm3c_logo.png" alt="OpenM3C ECU Flasher" width="260"/>
</p>

# OpenM3C

> [!CAUTION]
> **Experimental Software — BDM Programmer Required for Recovery**
> OpenM3C is currently **experimental**. **Do NOT use this software to flash/write an ECU unless you have access to an `MC9S12XE` BDM programmer** and a verified backup to recover the ECU if a write fails or bricks it.

> [!IMPORTANT]
> **No Seed-Key Algorithm Yet (Static Key Required)**
> OpenM3C **does not currently contain the Continental M3C seed-key algorithm** to unlock an unknown ECU from scratch. It relies on the ECU's static 4-byte security key (`0x3FE5C..0x3FE5F`) being provided by the user, which requires an existing 256 KB read of that specific ECU (to extract its key via **Open .bin...**) or manual entry of its 4-byte key.

Open-source **Continental M3C CAN ECU flasher** for KTM, Husqvarna, and GasGas 2-stroke TPI motorcycles (`150 / 250 / 300 TPI`, 2018–2023), built in Rust for **Tactrix OpenPort 2.0** on **Windows** (32-bit J2534 `op20pt32.dll`).

---

## Features

- **Native Tactrix OpenPort 2.0 Support**:
  - Windows 32-bit J2534 (`op20pt32.dll`) raw 500 kbps CAN (`0x7E0` / `0x7E8`), battery voltage readout (`READ_VBATT`), and adapter firmware/DLL version detection.
  - Windows only: Tactrix ships the J2534 driver for Windows only. (Linux support was removed in 0.2.0.)
  - Built-in **Offline M3C ECU Simulator** for safe testing without connecting to a bike.
- **ECU Identification**:
  - Read-only `KWP 0x1A` identification: software, hardware, supplier and part numbers, VIN, serial number and flash date.
- **256 KB Full Flash Read & Write (`MC9S12XE`)**:
  - Strict 262,144-byte size check and live VIN match before anything is erased.
  - **CRC-16/MODBUS** verification. If a file's checksums need repairing, the exact headers and values are shown and you must confirm before writing.
  - **Read-back verification** after every write: the whole flash is read again and compared byte for byte.
  - **Boot section protection**: Section 2 (pages `0x7E`/`0x7F`, boot code) is compared with the ECU and skipped when unchanged. Rewriting it needs an explicit opt-in.
  - Writes are refused below **12.0 V** when the adapter reports supply voltage.
  - Window close guard during active flash operations and automatic session logs.
- **Tune Editor** (new in 0.5):
  - Adjusts Fuel, Ignition and Oil in a `.bin` on a grid of engine speed against load, within fixed limits, and saves a new file with its checksums repaired. See [Tune Editor](#tune-editor).
  - Only edits software that has been verified against a map definition and a real dump; everything else is refused unchanged.
- **User-Managed 4-Byte ECU Security Key (Static Key Only)**:
  - Continental M3C ECUs store a static per-ECU 4-byte Seed (`0x3FE58..0x3FE5B`) and 4-byte Key (`0x3FE5C..0x3FE5F`).
  - **OpenM3C does not currently implement the Continental seed-key algorithm and bundles no ECU keys.** Unlocking an ECU requires providing its static 4-byte key — either by clicking **Open .bin...** on an existing 256 KB read of that ECU (shown with a red `Unsaved` status until saved to `openm3c_keys.json`) or by entering the 4-byte key manually.
  - Without a key, OpenM3C stops before putting the ECU into flash mode. No guessed key is ever sent to a real ECU.
  - Keys are hidden in logs and CAN traces unless you turn on **Settings → Show 4-byte ECU keys**, so logs are safe to share.

---

## Tune Editor

**Tune Editor** in the top bar opens a 256 KB `.bin` and adjusts Fuel, Ignition
and Oil on a grid of engine speed against load. It works on files; no ECU
needs to be connected. Saving makes a new `EDIT_<name>.bin` with its checksums
repaired, and never changes the file you opened.

| Channel | Maps changed | Unit | Limit per cell |
|---|---|---|---|
| Fuel | Lambda Setpoint, throttle x RPM: Map 1 `0x8410`, Map 2 `0x8578` | percent fuel | -10 to +30 (-14 in the expert range) |
| Ignition | Air mass x RPM: Map 1 `0x7AA5`, Map 2 `0x7CFD` | whole degrees | -26 (retard); advance by engine speed: +10 to 5250 RPM, +14 from 5500 to 7000, +10 from 7500 to 8500, +3 from 9250 (more in the expert range) |
| Oil | `0xA4C8` (air mass x RPM) | percent | -10 to +140 (-28 to +200 in the expert range) |

Fuel and Ignition have one map for each map-switch position. A **Map 1 / Map 2**
selector picks which one the grid applies to, each map has its own grid, and
only the selected map is changed; the other is left exactly as it is. **Copy to
Map 2 / Map 1** repeats an adjustment in the other map. Oil has a single map.

Fuel is changed through the lambda target; the
airflow maps (`0x9000`, `0x8A76`) are left alone. Each map's own RPM and load
axes are read from the file, so a grid column lands on the map cells at that
engine speed. Less fuel, less oil and more advance are the directions that
damage a two-stroke, which is why those limits are the tighter ones.

The Oil grid is the oil map itself: six load rows (25, 45, 65, 100, 155 and
360 mg per cycle) by eight RPM columns (1792 to 9984), labelled with the map's
own values. Each cell is one cell of the map, so a value lands on it in full.
Fuel and Ignition use a coarser grid of five rows by six columns. Its rows and
columns sit on points the maps have: 1500 to 11000 RPM across, and down the
side 0, 17, 32, 56 and 72 degrees of throttle for Fuel, or 0, 85, 180, 260 and
360 mg per cycle for Ignition. A value lands on its row and column in full and
blends to the ones either side.

Ignition is entered in whole degrees. The map stores steps of 0.47 degrees, so
each value is applied as the nearest whole number of steps: 1 degree lands as
0.94, 3 as 2.81, -9 as -8.91. The summary after saving shows what was applied.

Ignition advance is limited by engine speed, because more advance is the
direction that damages a two-stroke: up to +10 degrees to 5250 RPM, +14 from
5500 to 7000, +10 from 7500 to 8500, +7 at 9000 and +3 from 9250 up, in
straight lines between. The limit is applied to each cell of the map at that
cell's own speed. Retard may go to -26 degrees at any speed.

**Expert range.** A checkbox in the editor widens the limits in the directions
that damage a two-stroke: fuel down to -14 %, oil down to -28 % and up to
+200 %, and ignition advance up to +15 degrees to 5000 RPM, +21 from 6000 to
7000, +20 at 7500 and +14 at 8000 (the same +7 and +3 at the top). Nothing
says those values are safe on any engine. The editor warns
before turning it on and keeps a red line on screen while it is on. A tune
saved with it remembers it. A shared adjustment that needs it says so, and
asks before it loads: answer No and the values past the standard limits are
pulled back to them.

**Information about the file.** At the top right the editor shows, for
information only, the engine hours the ECU had recorded when the file was
read, the rev limit, the radiator fan temperatures and the cold-start oil
setting. None of them can be changed there. A value that is not the factory
one for the file's software number is shown in orange with the factory value
beside it, so a change made outside the five maps the editor edits can be
seen.

**Start from a stock calibration.** The editor adds your values to what is
already in the file. On a file that was tuned before, they stack on that tune,
and engine damage can result. The editor compares the file's fuel, ignition and
oil maps with the factory ones for its software number, warns if they differ,
and asks before opening it.

**Simple and Detailed.** Fuel and Ignition can be entered on the coarse grid
(*Simple*) or cell by cell (*Detailed*: every cell of the map, on its own
engine speeds and loads). A map taken to Detailed starts with exactly what
its Simple grid gave each cell, so nothing changes until a cell is edited.
Select one cell or drag across a block, then add, subtract, set, *Smooth* or
*Blend*; the cells can show the adjustment, the resulting map value or the
starting tune's. The limits are the same and are held for every cell. A cell
more than 5 % of fuel or 4 degrees of ignition from the cell beside it is
outlined in orange and the editor asks before saving it. Going back to Simple
discards that map's cell edits.

**Shared adjustments.** *Share...* in the editor saves its values as a small
`.m3cadj` file that someone else can *Load...* onto their own read. It holds
the values, a name and notes, the software number and a fingerprint of the
factory maps, and nothing about the bike (no VIN, key or file names). It can
only be made from, and only loads onto, a starting tune with the same factory
fuel, ignition and oil maps; a tune that was tuned before is refused. Loading
only fills the editor: its values are held to the limits, you look them over,
and you save a tune as usual. A shared file cannot prove who made it, so treat
one from a stranger as you would any tune from a stranger.

An edited tune remembers how it was made, in an `.adj` file beside it: the
tune it started from and the grid that was applied. Opening an edited tune
shows the values already entered, and saving applies the whole grid to the
starting tune again. So the numbers, and the limits, are totals against the
starting tune: changing +5 to +7 gives +7, not +12. Keep the `.adj` file with
its tune. The format is shared with the TouchM3C handheld.

The editor only changes software that has been verified against a map
definition and a real dump. The list is explicit; nothing is matched by pattern:

| Software | Verified calibration ids |
|---|---|
| 2021+ 300 | `KM557EU2125101`, `102`, `103`, `104` |
| 2021+ 250 | `KM555EU2125101`, `KM555EU2125103` |
| 2020 300 | `KM557EU2025001`, `KM557EU2025002` |

Before a file opens, four things are checked: its calibration id is on that
list; the program checksum stored at offset `0x4` is that family's (`0xD52F`
for 2021+, `0x5196` for 2020); the program code really sums to it; and the
axes of every edited map read cleanly. Anything else is refused with the
reason and left unchanged, though it can still be written and checked as
usual. To add software, verify a dump of that exact software and add its id to
`VERIFIED_SOFTWARE` in `crates/m3c-core/src/maps.rs`.

## How Unlock Works

1. **Identify** (`1A 90/93/86/95`) reads VIN, calibration, date and version. No key is needed.
2. **Flash mode** (`01 20`) and the fixed `NB1` access string (`7D 4E 42 31`), the same for every ECU.
3. **Seed 1**: the ECU answers `01 54` with `05 A0 s0 s1 s2 s3` — the seed stored at `0x3FE58`. OpenM3C replies `05 65 k0 k1 k2 k3` with the matching key.
4. The 36 RAM flash-driver blocks are uploaded (`blocks.rs`).
5. **Seed 2**: the RAM driver sends the same stored seed and compares the reply directly with the key stored at `0x3FE5C`.

OpenM3C does not calculate keys. It looks the key up from your key store, from an opened `.bin` of that ECU, or from the key you typed. To unlock an ECU you have never read, you need its key from a BDM read, an earlier backup of that ECU, or its owner.

## Data Folder

Settings, `openm3c_keys.json` and session logs are stored per user in `%APPDATA%\OpenM3C`.

On first start, 0.2 copies `openm3c_settings.json` and `openm3c_keys.json` from the exe folder (the 0.1 location) if they exist. The originals are left in place. If the key store cannot be read, it is renamed to `openm3c_keys.json.corrupt-<date>` instead of being overwritten.

---

## Wiring Pinout (500 kbps CAN)

| ECU Connector A Pin | Function | OpenPort 2.0 (OBD-II Pin) |
|---|---|---|
| `B1` | CAN-H | Pin `6` |
| `C1` | CAN-L | Pin `14` |
| `A4`, `B4` | +12 V (Ignition/Supply) | Pin `16` (+12 V supply) |
| `M4` | GND | Pins `4` & `5` (GND) |

---

## Building from Source (Windows)

### Windows (32-bit x86 — required for Tactrix `op20pt32.dll`)
```powershell
rustup target add i686-pc-windows-msvc
cargo build --release --target i686-pc-windows-msvc --bin OpenM3C
```
Output executable: `target\i686-pc-windows-msvc\release\OpenM3C.exe`

### Running Tests
```powershell
cargo test --target i686-pc-windows-msvc
```
The simulator tests cover connect without a key, a wrong key, wrong VIN, low voltage, the boot-section guard, and verify-after-write detecting a corrupted block. Set `M3C_TEST_BIN` to a stock 256 KB read to also run the real-image checksum test.

### Releasing
Merging to `main` never publishes anything. To make a release:

1. Set the version in `Cargo.toml` (`[workspace.package] version`) and add a matching `## X.Y.Z` section to `CHANGELOG.md`.
2. Tag and push:
   ```powershell
   git tag vX.Y.Z
   git push origin vX.Y.Z
   ```
3. The **Release** workflow checks that the tag matches the version, runs clippy and the tests, builds `OpenM3C-vX.Y.Z-windows-x86.exe` with a `.sha256` file, and creates a **draft** release using that changelog section as the notes.
4. Review the draft on the Releases page and click **Publish release**.

---

## Safety & Disclaimer

> **Use at your own risk.** This project is **experimental** — do not attempt to write an ECU unless you have access to a **BDM programmer** (`MC9S12XE`) for recovery. Writing ECU flash memory can permanently damage ("brick") an ECU if power or USB is interrupted mid-write or if an incompatible firmware image is written.

- Always perform a **Read** and verify your 256 KB backup before attempting any write.
- Connect a stable **12 V+ battery charger or bench power supply** during any write (~60–90 s).
- After finishing a flash session, click **Release ECU** and cycle ignition **OFF for 5 seconds, then ON**.
- Not affiliated with or endorsed by KTM AG, Husqvarna, GasGas, Continental AG, or Tactrix Inc.

## Credits & Acknowledgments

- **[M3C-Flasher](https://github.com/Oliver942701/M3C-Flasher)** by **Oliver942701** — OpenM3C's Continental M3C CAN flashing protocol (`CONNECT` / `READ` / `WRITE`), `MC9S12XE` RAM flash-driver blocks, CRC-16/MODBUS checksum verification/repair, and diagnostic foundations are directly based on and ported from Oliver's reverse-engineering work on `M3C-Flasher`.

## License

MIT
