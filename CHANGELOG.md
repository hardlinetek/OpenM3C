# Changelog

## 0.7.5

### Tune Editor
- **The program window grows to fit the Detailed view.** The first time a map is shown cell by cell, the window is made large enough to show every cell without scrolling (about 864 by 854 for a fuel map, 1344 by 854 for an ignition map), if the monitor has the room. It only ever grows, it is done once per grid so the window can still be resized by hand afterwards, and a maximized window is left alone. On a monitor too small for it the window goes as large as fits and the rest scrolls, as before.

## 0.7.4

### Tune Editor
- In the information panel, each item is on its own line: the "This file (not editable)" heading, then engine hours, the rev limit, the fan temperatures and the cold-start oil.

## 0.7.3

An information panel in the tune editor. Nothing in the read, write or Identify path changed, and the editor changes nothing new.

### Tune Editor
- **Information about the file, top right, not editable:** engine hours, the rev limit, the radiator fan temperatures and the cold-start oil setting, read from the starting tune.
- **Engine hours** are the running time the ECU had recorded when the file was read, shown in hours to one decimal. The ECU keeps it in minutes in four records written in turn, each with a check value; the editor shows the largest record that checks out, and says so if the file has none (a file put together from parts, for instance).
- **What differs from the factory value is shown in orange**, with the factory value beside it. The factory values for each verified software number come from stock reads. This shows a change made outside the five maps the editor edits, which the stock-calibration warning does not look at.
- Nothing about the bike beyond what was already on screen is shown, and none of this goes into a shared adjustment.

## 0.7.2

Wider fuel and oil limits on the safe side, and the expert range now covers fuel and oil. Nothing in the read, write or Identify path changed.

### Tune Editor
- **More fuel to +30 % (was +25 %) and more oil to +140 % (was +110 %).** Both are the safe direction.
- **Less fuel and less oil stay at -10 %** in the standard range. They are the direction that seizes a two-stroke, and the editor changes the lambda target only, not the other fuelling tables.
- **The expert range now covers all three tabs.** With it on: fuel down to -14 %, oil down to -28 % and up to +200 %, and the ignition advance it already allowed. The checkbox is shown on every tab, and its warning lists all of them. As before it is off by default, is kept in the tune's record, and a shared adjustment that needs it asks before it loads.
- OpenM3C 0.7.1 and earlier hold fuel and oil from these files to their own older limits, as described under 0.7.1.

## 0.7.1

New ignition limits by engine speed, and an expert range behind a warning. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Ignition limits by engine speed.** The old limit allowed the most advance low down and cut it to 3 degrees from 7000 RPM. The limit is now a short table by engine speed, with the most allowed in the mid-range and the least at the top: +10 degrees to 5250 RPM, +14 from 5500 to 7000, +10 from 7500 to 8500, +7 at 9000 and +3 from 9250 up, in straight lines between, taken at each cell's own speed. Retard goes to -26 degrees (was -20).
- **Expert ignition range.** A checkbox on the Ignition tab allows more: +15 degrees to 5000 RPM, +21 from 6000 to 7000, +20 at 7500, +14 at 8000, the same at the top. The editor warns before turning it on, shows a red line while it is on, and pulls values back (after asking) when it is turned off.
- A tune saved in the expert range remembers it in its record. A shared adjustment is marked as needing it only if a value really is past the standard limits; loading one asks first, and answering No loads it with its ignition held to the standard limits. Leaving the mark off a hand-edited file does not get values past the standard limits.
- OpenM3C 0.7.0 and earlier do not know these limits. Loading a shared file from 0.7.1, they hold its ignition to their own older limits and say how many values were pulled back. Opening the record of a tune edited in 0.7.1, they do the same without saying so, so re-save such a tune in 0.7.1.

## 0.7.0

Cell-by-cell editing of the fuel and ignition maps. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Simple and Detailed views.** Fuel and Ignition now have two views of each map. *Simple* is the coarse grid as before. *Detailed* shows every cell of the map on its own engine speeds and loads: 18 speeds by 20 throttle angles for each fuel map, 30 speeds by 20 loads for each ignition map. Oil is unchanged: its grid was already the map.
- **Detailed starts from Simple.** Taking a map to Detailed gives each cell exactly what the Simple grid gave it, so the tune does not change until you edit a cell. Cells brought over can hold in-between values such as +2.4; a cell you edit is a whole number. Going back to Simple discards the cell edits and brings back the Simple grid, and asks first if there is anything to lose.
- **Blocks of cells.** Click a cell, or drag across a block (Shift-click stretches it), then add or subtract, set a value, *Smooth* (each cell moves halfway towards the cells beside it) or *Blend* (fill evenly between the four corners). The + and - keys change the selection by one step and the arrow keys move it.
- **See the map, not only the change.** The cells can show the adjustment, what the map will hold once it is applied, or what the starting tune holds (lambda for fuel, degrees for ignition). Colour always follows the adjustment.
- **Same limits, per cell.** Fuel -10 to +25 %. Ignition -20 degrees of retard at any speed; advance up to 8 degrees at 5000 RPM and below and 3 degrees from 7000 RPM up, taken at each cell's own engine speed.
- **Cells that stand apart are pointed out.** A cell more than 5 % of fuel or 4 degrees of ignition from the cell beside it is outlined in orange, and the editor asks before saving a tune that has any. It does not refuse: the limits are what stop a dangerous value, this is to catch a slip.
- **Records and shared files.** A tune with a Detailed map gets a version 6 `.adj` record and, if shared, a version 2 `.m3cadj`; both hold the cell values. A tune edited in the Simple view alone is written exactly as before, so 0.6 can still read it. 0.6 refuses the new versions and says so. Older records and shared files open as before.

## 0.6.0

Shared adjustments: the tune editor's values can be passed from one rider to another. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Share...** saves the values in the editor as a small file (`.m3cadj`) with a name, who it is from and notes. Nothing about your bike is in it: no VIN, no key, no file names. (The `.adj` record beside an edited tune is not for sharing: it names your starting tune, whose file name holds the VIN.)
- **Load...** puts a shared file's values into the editor on your own read. You see what the file says about itself, what software it was made for and how big its changes are, and you choose whether to load it. Loading only fills the editor; you look the values over and save a tune as usual.
- **Stock only, both ways.** The values only mean anything on top of the factory maps, so:
  - a shared file can only be made from a starting tune that has the factory fuel, ignition and oil maps;
  - it loads only onto a starting tune that has the same factory maps. That is the same software number, or another number that shares them (`KM557EU2025002`, `2125101` and `2125102` share one set; `2125103` and `2125104` another). The map axes are the same within a set, so the result is cell for cell the same.
  - a tune that has been tuned before is refused, with the reason. There is no "load anyway".
- **A shared file is not trusted.** It is read strictly, and anything that is not exactly a shared adjustment of a version this editor knows is refused. Its values are held to the editor's limits whatever the file says, and you are told how many were pulled back. Its labels are shown as plain short text and marked as what the file says: a shared file cannot prove who made it.

## 0.5.10

A warning before a previously tuned file is edited. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Warns if the file is not a stock calibration.** The editor adds your values to what is already in the file, and its limits are measured from the file. On a file that was tuned before they stack on that tune: +8 degrees on top of 8 already added is 16. When a file's fuel, ignition or oil maps are not the factory ones for its software number, the editor now says so and asks before opening it, and keeps a red "NOT A STOCK CALIBRATION" line in the window if you go on.
- The factory maps are known from stock reads: they are byte for byte the same in every stock read of a software number. `KM557EU2025002`, `KM557EU2125101` and `KM557EU2125102` share one set, and `KM557EU2125103` and `KM557EU2125104` another. `KM557EU2025001` is checked against the first set, as the earlier release of `2025002`; no stock read of it has been seen. The two 250 numbers rest on one stock read each.
- Only the maps the editor changes are compared. A file with factory fuel, ignition and oil maps but other calibration changes is not flagged.
- A tune made in the Tune Editor is judged by the file it was made from, so re-opening your own edit of a stock file gives no warning.

## 0.5.9

Wider ignition limits in the tune editor. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Ignition retard goes to -20 degrees** (it was -9), at any engine speed.
- **Ignition advance depends on engine speed**: up to +8 degrees at 5000 RPM and below, and +3 degrees, as before, from 7000 RPM up. Between 5000 and 7000 RPM the limit falls in a straight line from 8 to 3, and it is applied to each cell of the map at that cell's own speed, so 8 degrees entered at 5000 RPM cannot spill past the limit at 6000.
- More advance is still the direction that damages a two-stroke: the limit is a ceiling, not a recommendation.
- Fuel and Oil limits are unchanged.

## 0.5.8

A warning before unsaved tune editor values are lost. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Closing with unsaved values asks first.** If values have been entered and not saved as a tune, closing the Tune Editor (its Close button or the X), opening another tune in it, or closing OpenM3C itself now asks "Close the Tune Editor and lose them?". Before, they were discarded without a word. Nothing is asked when no value has changed since the tune was opened.

## 0.5.7

Wording and labels only. Nothing in the read, write or Identify path changed, and the tune editor applies values exactly as 0.5.6 does.

### Tune Editor
- **The grid says which way is which.** A line above it reads "Across: engine speed (RPM). Down: engine load, as throttle angle." (or "as air mass per cycle" for Ignition and Oil), and the corner reads `Load \ RPM` instead of `air mass \ RPM`.
- **Shorter notes under the grid.** Each tab has one short line instead of a paragraph: Fuel "Changes the lambda target. The airflow maps are not touched.", Ignition "+ is more advance. Applied to the nearest 0.47° step.", Oil "Each cell is one cell of the oil map. Same for both map-switch positions." Which map is being changed is already shown beside the Map 1 / Map 2 buttons, and the README has the detail.

## 0.5.6

Fuel and Ignition rows sit on loads the maps have. Nothing in the read, write or Identify path changed.

### Tune Editor
- **The five Fuel and Ignition rows are on the maps' own load points**: 0, 17, 32, 56 and 72 degrees of throttle for Fuel, and 0, 85, 180, 260 and 360 mg per cycle for Ignition, on the verified software. A value entered on a row now lands on that row of the map in full, and blends to the rows either side. The rows were spread evenly (0, 18, 36, 54, 72 degrees; 0, 90, 180, 270, 360 mg), which put three of the five between two of the map's points: in a test, +25 % fuel on the middle row reached the map as +19.5 %, and -4 degrees on the second ignition row as -3.75.
- The engine-speed columns were already on the maps' points (1500, 3000, 5000, 7000, 9000 and 11000 RPM) and are unchanged. So is Oil, which is the oil map itself.
- The grid's headings are plain values: columns read `up to 1500`, `3000`, `5000` and so on, and rows read `32 deg` or `180 mg/cyc`. They used to repeat themselves (`5k` over `5000`, `1/2 (36 deg)`).
- The `.adj` record is version 5. A tune saved earlier still opens: its Fuel and Ignition grids are moved to the new rows as what the cells at each row's load received, rounded to whole numbers. Between rows the old and new grids blend differently, so this is the nearest equivalent, and saving it again can change cells between rows slightly.

## 0.5.5

The Oil grid is the oil map itself, and no empty console window. Nothing in the read, write or Identify path changed.

### Main window
- **No black console window behind OpenM3C.** Starting the program also opened an empty terminal window, because it was built as a console program. It is now built as a windowed program. Nothing was ever printed there: the log is in the window and in the logs folder.

### Tune Editor
- **Oil has eight RPM columns, the oil map's own** (1792, 3008, 4544, 4992, 5504, 7488, 9024 and 9984 RPM on the verified software), as well as its six load rows. Each cell of the Oil grid is now one cell of the oil map, so a value lands on it in full and nowhere else. 0.5.4 put the rows on the map but kept six columns at fixed engine speeds: in a test, +90 % entered at 7000 RPM reached the map as +68 % at 7488 and +23 % at 5504.
- Fuel and Ignition are unchanged: a five by six grid spread across their 18- to 30-point axes.
- The `.adj` record is version 4, with six oil rows of eight. A tune saved earlier still opens: its oil grid is shown cell for cell as what each cell of the map actually received, rounded to whole percent.

## 0.5.4

The Oil grid uses the oil map's own load rows. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Oil has six rows, one for each load row of the oil map** (25, 45, 65, 100, 155 and 360 mg per cycle on the verified software), labelled with those values. A value entered on a row now lands on that row of the map in full. The grid used five rows spread evenly from 25 to 360, but the map's rows are bunched at low load: four of its six rows fell between the editor's first two, and nothing sat between 155 and 360. In a test, +110 % entered on the middle row reached the map as +60 % on the 155 row and nothing on any other.
- Fuel and Ignition are unchanged: five rows spread evenly across the load axis, which suits their 20-point axes.
- The `.adj` record is version 3, with six oil rows. A tune saved earlier still opens: its oil grid is shown on the map's rows as what each row actually received, rounded to whole percent.

## 0.5.3

File names that say which software a read is, and a degree sign on ignition values. Nothing in the read, write or Identify path changed.

### Read
- **A read is named after the software number inside the image**, for example `KM557EU2125103_<VIN>_<date>.bin`. The name used what the ECU reported during the read, which can come back empty and was then replaced by the hardware number (`A2C...`), so the name did not say which map definition file fits the file. `KM557EU2125...` and `KM555EU2125...` are 2021+ software; `KM557EU2025...` is 2020 software. If the image holds no software number, the ECU's reply is used as before. Edited tunes are named after the tune they start from, so they follow.

### Tune Editor
- **Ignition values carry the degree sign** (`-9°`, `+3°`) in the grid, the limits line and the summary after saving, so they cannot be read as percentages. Fuel and oil show `%`.

## 0.5.2

Ignition in whole degrees, and the tune editor says when an adjustment did not fit. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Ignition is entered in whole degrees**, from -9 (retard) to +3 (advance), instead of values such as 0.94 and -9.38. The map stores steps of 0.47 degrees, so each value is applied as the nearest whole number of steps (1 degree lands as 0.94, 3 as 2.81, -9 as -8.91), never more than a quarter of a degree from what was entered. The most advance is unchanged at 6 steps; the most retard is 19 steps, one fewer than before. The summary after saving still shows what was applied to two decimals. A tune saved earlier opens with its ignition values rounded to whole degrees.
- **Storage limit notice.** A map cell cannot hold a number above its storage limit (65535 for the oil map, 255 for fuel and ignition) or below zero. An adjustment that would pass it was already set to the limit, but nothing said so: +100 % oil on a cell near the top of its range saved as a smaller increase with no warning. The summary after saving now counts the cells at the limit for each map and explains that they changed by less than was entered. The same notice goes in the log.

## 0.5.1

The tune editor changes one map at a time. Nothing in the read, write or Identify path changed.

### Tune Editor
- **Fuel and Ignition are edited per map.** 0.5.0 wrote every Fuel and Ignition adjustment into both map-switch tables (Map 1 and Map 2). There is now a **Map 1 / Map 2** selector under the Fuel and Ignition tabs, each map has its own grid, and an adjustment changes only the map it was entered for. The other map is left byte for byte as it was. Oil has one map and is unchanged.
- A dot beside **Map 1** or **Map 2** marks a map that has adjustments entered. **Copy to Map 2 / Map 1** makes the same adjustment in the other map when that is what you want.
- The summary after saving lists what was applied to each map separately.
- The `.adj` record now holds one grid per map (`fuel1`, `fuel2`, `ign1`, `ign2`, `oil`). A record saved by 0.5.0 still opens: it shows its values in both maps, which is what 0.5.0 did to the tune, and from there either map can be changed or zeroed on its own.

## 0.5.0

Adds a tune editor. Nothing in the read, write or Identify path changed.

### Tune Editor (new)
- **Tune Editor** in the top bar, beside **Check / Fix CRC**, opens a `.bin` and adjusts Fuel, Ignition and Oil on a grid of engine speed against load. It works on files and does not need an ECU connected.
- Saving makes a new file (`EDIT_<name>.bin`) with its checksums repaired. The file you opened is never changed.
- **Fuel** is changed through the Lambda Setpoint maps (`0x8410`, `0x8578`), in percent. The airflow maps (`0x9000`, `0x8A76`) are not touched.
- **Ignition** is changed in degrees, in steps of 0.47, in both map-switch tables (`0x7AA5`, `0x7CFD`).
- **Oil** is changed in percent in the oil injection map (`0xA4C8`).
- Each map's own RPM and load axes are read from the file, so a column labelled 7k lands on the map cells at 7000 RPM. The rows show the real throttle or air-mass values.
- Limits per cell: fuel -10 to +25 %, ignition -9.4 (retard) to +2.8 (advance) degrees, oil -10 to +110 %.
- An edited tune remembers how it was made, in an `.adj` file beside it. Opening an edited tune shows the values already entered, and saving applies them to the starting tune again, so adjustments and limits are totals and do not stack. If the starting tune is not in the same folder, the editor asks where it is.

### Verified software only
- The editor only changes software that has been checked against a map definition and a real dump: `KM557EU2125101` to `104`, `KM555EU2125101`, `KM555EU2125103`, `KM557EU2025001` and `KM557EU2025002`. Nothing is matched by pattern, so other models, older software and later releases are refused until they are verified.
- Before it opens, the whole file is checked: the calibration id, the program checksum, the program code itself (recomputed), and the axes of every map the editor changes. A refusal says which check failed, and the file is not changed.
- A tune the editor will not open can still be written to an ECU and checked as before.

The editor is the same engine as the TouchM3C handheld, with the same definitions, limits and `.adj` format, so a tune edited on one can be adjusted on the other. It has not been tried on a bike yet: flash an edited tune only with the original file to hand.

## 0.4.3

Display fix only. Nothing in the read, write or Identify path changed.

### Main window
- The **Identify** and **Help** labels are centred on their buttons. They sat at the left edge.
- The **Logs** menu button in the top bar matches the buttons beside it: white text on black, with a working down arrow. It showed an empty box after "Logs" on a light grey background.

## 0.4.2

Removes the fault-code and EEPROM buttons. Nothing in the read, write or Identify path changed.

### Removed
- **Read DTC** and **Clear DTC**, with the fault-code functions behind them. Read DTC merged the answers to several different requests and listed codes that were not stored (16 in one report).
- The greyed-out **Read EEPROM** and **Write EEPROM** buttons. They were placeholders that never did anything on the M3C.

## 0.4.1

Wording fix only. Nothing in the read, write or Identify path changed.

### Write
- The log line for a write without **Rewrite boot code** now says "Writing Section 1 (maps and application). The boot code is left as it is". The old line, "Section 2/boot only if unchanged", read as if the boot code was written.

0.4.0 was confirmed on a real ECU: a write with and without the boot code, the read-back check after each, and the battery voltage reading.

## 0.4.0

Fixes the read-back check after a write, and makes the boot option harder to pick by accident.

### Write
- The write dialog's **Include boot section (Section 2)** option is now **Rewrite boot code (not needed for map edits)**. It is still off by default. Map edits never need it: with it off, the boot code is compared with the ECU and skipped when unchanged.
- The read-back check no longer fails with "Verify Could Not Run ... Reauth NB1". On a real ECU, the check started while the ECU was still restarting after the write, so the ECU did not answer. OpenM3C now retries for about 9 seconds while the ECU restarts, and falls back to a full reconnect if it still gets no answer. The same fix applies to a Read started right after a Write.
- If the check still cannot run, the message now says that the write itself completed and how to check the ECU. The old text said not to turn the ignition off, which the situation did not call for.

The retry timing is based on one report from a real ECU and tested against the simulator. It has not been re-run on hardware yet.

## 0.3.2

Packaging only. Nothing in the read, write or Identify path changed.

### Icon
- `OpenM3C.exe` now carries the OpenM3C icon, so Explorer, the taskbar and shortcuts show it instead of the generic one.

## 0.3.1

Display fix only. Nothing in the read, write or Identify path changed.

### Log
- Each log entry is on its own line again, with the blank lines between groups. In 0.3.0 the startup and Identify output ran together on one line and off the right edge. The saved session log file was not affected.

## 0.3.0

Identify and startup now show more detail. Nothing in the read or write path changed.

The new Identify fields have been checked against the offline simulator and the stock firmware's ID table, not yet against a real ECU. Identify is read-only; a field the ECU does not answer shows `n/a`.

### Identify
- Shows battery voltage, the adapter, and its API, DLL and firmware versions each time.
- Shows an aligned block: software number, hardware number, supplier number, part number, VIN, serial number and flash date.
- Optional fields no longer fail Identify when the ECU does not answer them.
- The software number (e.g. `KM557EU2125101`) is now used in the default file name of a Read. 0.2.0 used the hardware number (`A2C...`) there and labelled it "Calibration".

### Startup
- The log shows the CPU model and the Windows edition (e.g. `Microsoft Windows 11 Pro (64bit)`).

### Simulator
- Answers the same ID requests as the ECU (`1A 84`, `8C`, `92`, `93`) and rejects unsupported ones.

## 0.2.0

Safety release. Nothing here changes the CAN protocol that was ported from M3C-Flasher; it adds checks around it. These changes are tested against the offline simulator only and still need testing on a real ECU with a BDM programmer at hand.

### Removed
- **Linux support.** OpenM3C is now Windows-only. The Linux OpenPort serial backend (`/dev/ttyACM0`) had never been tested on hardware, and the SocketCAN backend was removed with it. The `serialport` and `socketcan` dependencies are gone. A 0.1 settings file that selected the serial device now opens with the J2534 device selected.

### Write safety
- After a write, the whole flash is read back and compared with the image. A mismatch shows a "Flash Verify Failed" warning with the first bad block.
- Section 2 (pages `0x7E`/`0x7F`, system and boot code) is no longer erased by default. It is read and compared first: skipped if unchanged, refused if changed unless **Include boot section** is ticked.
- Writes are refused below 12.0 V when the adapter reports supply voltage.
- Checksum repair is no longer silent. The write dialog lists every CRC header that would change (offset, old, new) and requires a confirmation. It also warns when a file does not have the 4 headers a stock image has.
- Start Flash is disabled while another operation is running.
- A retried block read now waits 100 ms and clears the receive buffer, so late frames from the timed-out attempt cannot shift the data.

### Unlock
- A real ECU is never put into flash mode when no key is available, and the simulator's made-up key formula is never sent to a real ECU.
- The reply to the Seed 2 key is now checked; an explicit negative reply (`0x7F`) fails the connect.
- Error messages no longer contain the key that was tried.

### Key store
- Settings, keys and logs moved to a per-user data folder (`%APPDATA%\OpenM3C`). 0.1 files are copied over on first start.
- The key store is written atomically (temp file + rename). Save errors are shown instead of ignored.
- An unreadable key store is renamed to `openm3c_keys.json.corrupt-<date>` and reported, instead of being silently replaced.
- **Save .bin** stores the file's own seed/key pair, never a key typed into the box.
- Choosing a file to write no longer replaces the key box or the opened `.bin`.
- Keys are hidden in logs and CAN traces by default (Settings → Show 4-byte ECU keys).

### Other
- Check / Fix CRC shows its result in a popup (all valid, or which headers were fixed and where the corrected copy was saved), reports read, repair and save errors, and is disabled while busy.
- The window title shows the crate version (was hard-coded `1.2.0`).
- CI: GitHub Actions builds and tests on 32-bit Windows with `clippy -D warnings`, and uploads the exe.
- Release workflow: pushing a `vX.Y.Z` tag builds the exe and creates a draft GitHub Release with this changelog's notes.
- Simulator now checks the key stored in its image for both seeds, and can inject a corrupted block, low voltage, or behave like a real ECU, for tests.
