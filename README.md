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

Open-source **Continental M3C CAN ECU flasher & diagnostics tool** for KTM, Husqvarna, and GasGas 2-stroke TPI motorcycles (`150 / 250 / 300 TPI`, 2018–2023), built in Rust for **Tactrix OpenPort 2.0** (Windows 32-bit J2534 `op20pt32.dll`, Linux `/dev/ttyACM0`, and Linux SocketCAN `can0`).

---

## Features

- **Native Tactrix OpenPort 2.0 Support**:
  - Windows 32-bit J2534 (`op20pt32.dll`) raw 500 kbps CAN (`0x7E0` / `0x7E8`), battery voltage readout (`READ_VBATT`), and adapter firmware/DLL version detection.
  - Linux OpenPort 2.0 serial (`/dev/ttyACM0`) and `SocketCAN` (`can0`).
  - Built-in **Offline M3C ECU Simulator** for safe testing without connecting to a bike.
- **ECU Identification & Diagnostics**:
  - Read-only `KWP 0x1A` identification (VIN, Calibration/Hardware ID, Flash Date, Part/Boot version).
  - Read & Clear Fault Codes (`KWP` / `OBD-II` / `UDS`) with KTM dash blink-code mapping.
- **256 KB Full Flash Read & Write (`MC9S12XE`)**:
  - Strict 262,144-byte size check, live VIN match verification, and automatic **CRC-16/MODBUS** checksum verification & repair before writing.
  - Window close guard during active flash operations and automatic session logs in `logs/`.
- **User-Managed 4-Byte ECU Security Key (Static Key Only)**:
  - Continental M3C ECUs store a static per-ECU 4-byte Seed (`0x3FE58..0x3FE5B`) and 4-byte Key (`0x3FE5C..0x3FE5F`).
  - **OpenM3C does not currently implement the Continental seed-key algorithm and bundles no ECU keys.** Unlocking an ECU requires providing its static 4-byte key — either by clicking **Open .bin...** on an existing 256 KB read of that ECU (shown with a red `Unsaved` status until saved to `openm3c_keys.json`) or by entering the 4-byte key manually.

---

## Wiring Pinout (500 kbps CAN)

| ECU Connector A Pin | Function | OpenPort 2.0 (OBD-II Pin) |
|---|---|---|
| `B1` | CAN-H | Pin `6` |
| `C1` | CAN-L | Pin `14` |
| `A4`, `B4` | +12 V (Ignition/Supply) | Pin `16` (+12 V supply) |
| `M4` | GND | Pins `4` & `5` (GND) |

---

## Building from Source

### Windows (32-bit x86 — required for Tactrix `op20pt32.dll`)
```powershell
rustup target add i686-pc-windows-msvc
cargo build --release --target i686-pc-windows-msvc --bin OpenM3C
```
Output executable: `target\i686-pc-windows-msvc\release\OpenM3C.exe`

### Linux (`/dev/ttyACM0` or SocketCAN `can0`)
```bash
sudo apt install pkg-config libudev-dev libgtk-3-dev libxcb-render0-dev libxcb-shape0-dev libxcb-xfixes0-dev libxkbcommon-dev libssl-dev
cargo build --release --bin OpenM3C
```
For SocketCAN adapters:
```bash
sudo ip link set can0 up type can bitrate 500000
```

### Running Tests
```powershell
cargo test --target i686-pc-windows-msvc
```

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
