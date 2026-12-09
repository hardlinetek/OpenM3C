//! Windows 32-bit J2534 backend for Tactrix OpenPort 2.0 (`op20pt32.dll`).
//!
//! Uses raw 11-bit CAN (`PROTOCOL_CAN = 0x05`) at 500 kbps so both non-ISO-TP
//! M3C flasher commands/bursts and manual ISO-TP KWP/OBD-II frames work cleanly.

use std::ffi::{c_char, c_void, CStr, CString};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use libloading::{Library, Symbol};
use m3c_core::{CanFrame, CanTransport, M3cError, Result};

const PROTOCOL_CAN: u32 = 0x05;
const CAN_BAUDRATE: u32 = 500_000;
const FILTER_PASS: u32 = 0x01;
const IOCTL_READ_VBATT: u32 = 0x03;
const IOCTL_CLEAR_TX_BUFFER: u32 = 0x07;
const IOCTL_CLEAR_RX_BUFFER: u32 = 0x08;
const RX_TX_MSG_TYPE: u32 = 0x01;
const RX_TX_INDICATION: u32 = 0x08;
const STATUS_NOERROR: i32 = 0;
const ERR_BUFFER_EMPTY: i32 = 0x10;
const ERR_TIMEOUT: i32 = 0x09;

#[repr(C)]
#[derive(Clone, Copy)]
struct PassThruMsg {
    protocol_id: u32,
    rx_status: u32,
    tx_flags: u32,
    timestamp: u32,
    data_size: u32,
    extra_data_index: u32,
    data: [u8; 4128],
}

impl Default for PassThruMsg {
    fn default() -> Self {
        Self {
            protocol_id: PROTOCOL_CAN,
            rx_status: 0,
            tx_flags: 0,
            timestamp: 0,
            data_size: 0,
            extra_data_index: 0,
            data: [0u8; 4128],
        }
    }
}

type FnPassThruOpen = unsafe extern "system" fn(*const c_void, *mut u32) -> i32;
type FnPassThruClose = unsafe extern "system" fn(u32) -> i32;
type FnPassThruConnect = unsafe extern "system" fn(u32, u32, u32, u32, *mut u32) -> i32;
type FnPassThruDisconnect = unsafe extern "system" fn(u32) -> i32;
type FnPassThruReadMsgs =
    unsafe extern "system" fn(u32, *mut PassThruMsg, *mut u32, u32) -> i32;
type FnPassThruWriteMsgs =
    unsafe extern "system" fn(u32, *const PassThruMsg, *mut u32, u32) -> i32;
type FnPassThruStartMsgFilter = unsafe extern "system" fn(
    u32,
    u32,
    *const PassThruMsg,
    *const PassThruMsg,
    *const PassThruMsg,
    *mut u32,
) -> i32;
type FnPassThruStopMsgFilter = unsafe extern "system" fn(u32, u32) -> i32;
type FnPassThruIoctl = unsafe extern "system" fn(u32, u32, *mut c_void, *mut c_void) -> i32;
type FnPassThruReadVersion =
    unsafe extern "system" fn(u32, *mut c_char, *mut c_char, *mut c_char) -> i32;
type FnPassThruGetLastError = unsafe extern "system" fn(*mut c_char) -> i32;

pub struct OpenPortJ2534 {
    lib: Library,
    device_id: u32,
    channel_id: u32,
    filter_id: u32,
    dll_path: String,
    version_info: Option<String>,
    rx_queue: Vec<CanFrame>,
    rx_scratch: Vec<PassThruMsg>,
}

impl OpenPortJ2534 {
    fn candidate_dll_paths() -> Vec<PathBuf> {
        vec![
            PathBuf::from("op20pt32.dll"),
            PathBuf::from(r"C:\Windows\SysWOW64\op20pt32.dll"),
            PathBuf::from(r"C:\Windows\System32\op20pt32.dll"),
            PathBuf::from(
                r"C:\Program Files (x86)\OpenECU\OpenPort 2.0\drivers\openport 2.0\op20pt32.dll",
            ),
        ]
    }

    pub fn open_default() -> Result<Self> {
        if cfg!(not(target_pointer_width = "32")) {
            return Err(M3cError::Transport(
                "Tactrix op20pt32.dll is 32-bit. Build/run OpenM3C with target i686-pc-windows-msvc."
                    .into(),
            ));
        }

        let mut last_err = String::new();
        let mut loaded: Option<(Library, String)> = None;
        for path in Self::candidate_dll_paths() {
            match unsafe { Library::new(&path) } {
                Ok(lib) => {
                    loaded = Some((lib, path.display().to_string()));
                    break;
                }
                Err(e) => {
                    last_err = format!("{}: {}", path.display(), e);
                }
            }
        }

        let (lib, dll_path) = loaded.ok_or_else(|| {
            M3cError::Transport(format!(
                "Could not load Tactrix op20pt32.dll (install Tactrix OpenPort 2.0 drivers). Last error: {}",
                last_err
            ))
        })?;

        let mut device_id = 0u32;
        let mut channel_id = 0u32;
        let mut filter_id = 0u32;

        unsafe {
            let open_fn: Symbol<FnPassThruOpen> = lib
                .get(b"PassThruOpen")
                .map_err(|e| M3cError::Transport(e.to_string()))?;
            let rc = open_fn(std::ptr::null(), &mut device_id);
            if rc != STATUS_NOERROR {
                let err_msg = Self::get_last_error(&lib);
                let detail = if err_msg.trim().is_empty() {
                    format!("J2534 error code 0x{:02X}", rc)
                } else {
                    format!("{} (rc=0x{:02X})", err_msg.trim(), rc)
                };
                return Err(M3cError::Transport(format!(
                    "Tactrix OpenPort 2.0 device not detected — {}. Connect the OpenPort 2.0 USB cable and try again.",
                    detail
                )));
            }

            let conn_fn: Symbol<FnPassThruConnect> = lib
                .get(b"PassThruConnect")
                .map_err(|e| M3cError::Transport(e.to_string()))?;
            let rc = conn_fn(device_id, PROTOCOL_CAN, 0, CAN_BAUDRATE, &mut channel_id);
            if rc != STATUS_NOERROR {
                let err_msg = Self::get_last_error(&lib);
                let _ = Self::close_device_raw(&lib, device_id);
                return Err(M3cError::Transport(format!(
                    "PassThruConnect(CAN 500k) failed (rc={}): {}",
                    rc, err_msg
                )));
            }

            // Pass-all 11-bit CAN filter (mask=0, pattern=0) so 0x7E8, 0x6B1, 0x6B3 all pass through
            let mask = PassThruMsg {
                data_size: 4,
                ..Default::default()
            };
            let pattern = PassThruMsg {
                data_size: 4,
                ..Default::default()
            };

            let filter_fn: Symbol<FnPassThruStartMsgFilter> = lib
                .get(b"PassThruStartMsgFilter")
                .map_err(|e| M3cError::Transport(e.to_string()))?;
            let rc = filter_fn(
                channel_id,
                FILTER_PASS,
                &mask,
                &pattern,
                std::ptr::null(),
                &mut filter_id,
            );
            if rc != STATUS_NOERROR {
                let err_msg = Self::get_last_error(&lib);
                let _ = Self::disconnect_raw(&lib, channel_id);
                let _ = Self::close_device_raw(&lib, device_id);
                return Err(M3cError::Transport(format!(
                    "PassThruStartMsgFilter failed (rc={}): {}",
                    rc, err_msg
                )));
            }
        }

        let version_info = unsafe {
            if let Ok(ver_fn) = lib.get::<FnPassThruReadVersion>(b"PassThruReadVersion") {
                let mut fw = [0i8; 128];
                let mut dll = [0i8; 128];
                let mut api = [0i8; 128];
                if ver_fn(device_id, fw.as_mut_ptr(), dll.as_mut_ptr(), api.as_mut_ptr())
                    == STATUS_NOERROR
                {
                    let fw_s = CStr::from_ptr(fw.as_ptr()).to_string_lossy().trim().to_string();
                    let dll_s = CStr::from_ptr(dll.as_ptr()).to_string_lossy().trim().to_string();
                    let api_s = CStr::from_ptr(api.as_ptr()).to_string_lossy().trim().to_string();
                    Some(format!("FW: {} | DLL: {} | API: {}", fw_s, dll_s, api_s))
                } else {
                    None
                }
            } else {
                None
            }
        };

        let mut inst = Self {
            lib,
            device_id,
            channel_id,
            filter_id,
            dll_path,
            version_info,
            rx_queue: Vec::with_capacity(64),
            rx_scratch: vec![PassThruMsg::default(); 16],
        };
        unsafe {
            if let Ok(ioctl_fn) = inst.lib.get::<FnPassThruIoctl>(b"PassThruIoctl") {
                let _ = ioctl_fn(
                    inst.channel_id,
                    IOCTL_CLEAR_TX_BUFFER,
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                );
            }
        }
        let _ = inst.clear_rx();
        Ok(inst)
    }

    unsafe fn get_last_error(lib: &Library) -> String {
        if let Ok(f) = lib.get::<FnPassThruGetLastError>(b"PassThruGetLastError") {
            let mut buf = [0i8; 256];
            f(buf.as_mut_ptr());
            return CStr::from_ptr(buf.as_ptr())
                .to_string_lossy()
                .into_owned();
        }
        String::new()
    }

    unsafe fn disconnect_raw(lib: &Library, channel_id: u32) -> i32 {
        if let Ok(f) = lib.get::<FnPassThruDisconnect>(b"PassThruDisconnect") {
            return f(channel_id);
        }
        0
    }

    unsafe fn close_device_raw(lib: &Library, device_id: u32) -> i32 {
        if let Ok(f) = lib.get::<FnPassThruClose>(b"PassThruClose") {
            return f(device_id);
        }
        0
    }
}

impl Drop for OpenPortJ2534 {
    fn drop(&mut self) {
        unsafe {
            if let Ok(f) = self.lib.get::<FnPassThruStopMsgFilter>(b"PassThruStopMsgFilter") {
                let _ = f(self.channel_id, self.filter_id);
            }
            let _ = Self::disconnect_raw(&self.lib, self.channel_id);
            let _ = Self::close_device_raw(&self.lib, self.device_id);
        }
    }
}

impl CanTransport for OpenPortJ2534 {
    fn name(&self) -> String {
        format!("Tactrix OpenPort 2.0 J2534 ({})", self.dll_path)
    }

    fn send_frame(&mut self, frame: &CanFrame) -> Result<()> {
        let mut msg = PassThruMsg {
            protocol_id: PROTOCOL_CAN,
            tx_flags: 0,
            ..Default::default()
        };
        let id_be = frame.id.to_be_bytes();
        msg.data[0..4].copy_from_slice(&id_be);
        let dlc = (frame.dlc as usize).min(8);
        msg.data[4..4 + dlc].copy_from_slice(&frame.data[..dlc]);
        msg.data_size = (4 + dlc) as u32;

        let mut num_msgs = 1u32;
        unsafe {
            let write_fn: Symbol<FnPassThruWriteMsgs> = self
                .lib
                .get(b"PassThruWriteMsgs")
                .map_err(|e| M3cError::Transport(e.to_string()))?;
            let rc = write_fn(self.channel_id, &msg, &mut num_msgs, 500);
            if rc != STATUS_NOERROR {
                let err_msg = Self::get_last_error(&self.lib);
                return Err(M3cError::Transport(format!(
                    "PassThruWriteMsgs failed (rc={}): {}",
                    rc, err_msg
                )));
            }
        }
        Ok(())
    }

    fn recv_frame(&mut self, timeout: Duration) -> Result<Option<CanFrame>> {
        if !self.rx_queue.is_empty() {
            return Ok(Some(self.rx_queue.remove(0)));
        }

        let deadline = Instant::now() + timeout;

        unsafe {
            let read_fn: Symbol<FnPassThruReadMsgs> = self
                .lib
                .get(b"PassThruReadMsgs")
                .map_err(|e| M3cError::Transport(e.to_string()))?;

            // Helper to parse valid incoming CAN RX frames from rx_scratch[..count]
            let push_valid = |scratch: &[PassThruMsg], count: usize, queue: &mut Vec<CanFrame>| {
                for m in &scratch[..count] {
                    // Skip TX echoes / TX indications and empty/SOM status frames
                    if (m.rx_status & (RX_TX_MSG_TYPE | RX_TX_INDICATION)) != 0 {
                        continue;
                    }
                    if m.data_size <= 4 {
                        continue;
                    }
                    let id = u32::from_be_bytes([m.data[0], m.data[1], m.data[2], m.data[3]]);
                    let payload_len = ((m.data_size - 4) as usize).min(8);
                    let mut data = [0u8; 8];
                    data[..payload_len].copy_from_slice(&m.data[4..4 + payload_len]);
                    queue.push(CanFrame {
                        id,
                        dlc: payload_len as u8,
                        data,
                    });
                }
            };

            loop {
                // 1) Fast non-blocking batch drain of anything already buffered in OpenPort
                let mut count = self.rx_scratch.len() as u32;
                let rc = read_fn(self.channel_id, self.rx_scratch.as_mut_ptr(), &mut count, 0);
                if count > 0 {
                    push_valid(&self.rx_scratch, count as usize, &mut self.rx_queue);
                    if !self.rx_queue.is_empty() {
                        return Ok(Some(self.rx_queue.remove(0)));
                    }
                }
                if rc != STATUS_NOERROR && rc != ERR_BUFFER_EMPTY && rc != ERR_TIMEOUT {
                    let err_msg = Self::get_last_error(&self.lib);
                    return Err(M3cError::Transport(format!(
                        "PassThruReadMsgs error (rc={}): {}",
                        rc, err_msg
                    )));
                }

                let now = Instant::now();
                if now >= deadline {
                    return Ok(None);
                }

                // 2) Blocking wait for a SINGLE frame (returns immediately on arrival)
                let rem_ms = deadline
                    .saturating_duration_since(now)
                    .as_millis()
                    .clamp(1, 50) as u32;
                let mut one = 1u32;
                let rc2 = read_fn(
                    self.channel_id,
                    self.rx_scratch.as_mut_ptr(),
                    &mut one,
                    rem_ms,
                );
                if one > 0 {
                    push_valid(&self.rx_scratch, one as usize, &mut self.rx_queue);
                    if !self.rx_queue.is_empty() {
                        return Ok(Some(self.rx_queue.remove(0)));
                    }
                }
                if rc2 != STATUS_NOERROR && rc2 != ERR_BUFFER_EMPTY && rc2 != ERR_TIMEOUT {
                    let err_msg = Self::get_last_error(&self.lib);
                    return Err(M3cError::Transport(format!(
                        "PassThruReadMsgs error (rc={}): {}",
                        rc2, err_msg
                    )));
                }
            }
        }
    }

    fn clear_rx(&mut self) -> Result<()> {
        self.rx_queue.clear();
        unsafe {
            let ioctl_fn: Symbol<FnPassThruIoctl> = self
                .lib
                .get(b"PassThruIoctl")
                .map_err(|e| M3cError::Transport(e.to_string()))?;
            let _ = ioctl_fn(
                self.channel_id,
                IOCTL_CLEAR_RX_BUFFER,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            );
        }
        Ok(())
    }

    fn read_vbatt_mv(&mut self) -> Option<u32> {
        let mut mv = 0u32;
        unsafe {
            let ioctl_fn: Symbol<FnPassThruIoctl> = self.lib.get(b"PassThruIoctl").ok()?;
            let rc = ioctl_fn(
                self.device_id,
                IOCTL_READ_VBATT,
                std::ptr::null_mut(),
                (&mut mv as *mut u32).cast::<c_void>(),
            );
            if rc == STATUS_NOERROR && mv > 0 {
                return Some(mv);
            }
        }
        None
    }

    fn device_version(&mut self) -> Option<String> {
        self.version_info.clone()
    }
}

#[allow(dead_code)]
fn _keep_cstring_import(_: CString) {}
