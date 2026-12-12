# Changelog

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
