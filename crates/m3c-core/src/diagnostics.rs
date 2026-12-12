//! Non-invasive Continental M3C Diagnostics:
//! - Broadcast live telemetry (`0x6B1`, `0x6B3`)
//! - OBD-II Mode `01` PIDs (`0x7E0`/`0x7E8`)
//! - KWP2000 `0x30` Service Actuator Tests (verified from `KWP_30_ActuatorStart @ 0x78DA0C`)
//! - KWP2000 `0x11 0x02` ECU Power Relay / Reset (verified from `KWP_11_ECUReset @ 0x7F16F6`)

use std::time::{Duration, Instant};

use crate::{
    CanFrame, CanTransport, M3cError, Result, CAN_ID_BCAST_CLT_FLT, CAN_ID_BCAST_RPM_TPS,
    CAN_ID_ECU_REQ, CAN_ID_ECU_RESP,
};

/// Live engine telemetry matching ERM TPI Dash One & Dash Two + extended OBD/KWP channels.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct LiveTelemetry {
    pub ecu_awake: bool,
    pub rpm: u16,
    pub throttle_pct: f32,
    pub tps_volts: Option<f32>,
    pub ignition_deg: Option<f32>,
    pub coolant_c: Option<f32>,
    pub iat_c: Option<f32>,
    pub battery_v: Option<f32>,
    pub ccp_kpa: Option<f32>,
    pub baro_kpa: Option<f32>,
    pub load_pct: Option<f32>,
    pub selected_map: Option<u8>,
    pub fault_byte: Option<u8>,
    pub mil_on: bool,
    pub dtc_count: u8,
}

impl LiveTelemetry {
    /// Update broadcast-derived channels from a passively received CAN frame.
    /// Returns `true` if the frame was recognized as an ECU broadcast.
    pub fn ingest_broadcast(&mut self, frame: &CanFrame) -> bool {
        match frame.id {
            CAN_ID_BCAST_RPM_TPS if frame.dlc >= 7 => {
                self.rpm = u16::from_be_bytes([frame.data[0], frame.data[1]]);
                let raw_thr = frame.data[2];
                let pct = (raw_thr as f32 * 100.0 / 147.0).clamp(0.0, 100.0);
                self.throttle_pct = pct;
                // Estimate TPS voltage when KWP absolute TPS voltage hasn't been polled yet
                // (standard TPI range ~0.55V closed to 4.45V WOT)
                if self.tps_volts.is_none() {
                    self.tps_volts = Some(0.55 + (pct / 100.0) * (4.45 - 0.55));
                }
                self.ecu_awake = true;
                true
            }
            CAN_ID_BCAST_CLT_FLT if frame.dlc >= 7 => {
                self.fault_byte = Some(frame.data[5]);
                self.coolant_c = Some(frame.data[6] as f32 - 40.0);
                self.ecu_awake = true;
                true
            }
            _ => false,
        }
    }

    /// Update OBD-II Mode `01` decoded channels.
    pub fn ingest_obd_pid(&mut self, pid: u8, payload: &[u8]) {
        if payload.is_empty() {
            return;
        }
        let a = payload[0] as f32;
        match pid {
            0x01 => {
                self.mil_on = (payload[0] & 0x80) != 0;
                self.dtc_count = payload[0] & 0x7F;
            }
            0x04 => self.load_pct = Some(a * 100.0 / 255.0),
            0x05 => self.coolant_c = Some(a - 40.0),
            0x0B => self.ccp_kpa = Some(a),
            0x0C if payload.len() >= 2 => {
                self.rpm = ((payload[0] as u16) << 8 | payload[1] as u16) / 4;
            }
            0x0E => self.ignition_deg = Some(a / 2.0 - 64.0),
            0x0F => self.iat_c = Some(a - 40.0),
            0x11 => self.throttle_pct = (a * 100.0 / 255.0).clamp(0.0, 100.0),
            0x33 => self.baro_kpa = Some(a),
            0x42 if payload.len() >= 2 => {
                self.battery_v = Some(((payload[0] as u16) << 8 | payload[1] as u16) as f32 / 1000.0);
            }
            _ => {}
        }
    }
}

/// Service actuator tests supported by Continental M3C (`KWP 0x30` & `KWP 0x11`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServiceAction {
    FuelPump,
    IgnitionSpark,
    Injector1,
    Injector2,
    CoolingFan,
    OilPumpPrime,
    EcuPowerOff,
}

impl ServiceAction {
    pub const ALL: &'static [ServiceAction] = &[
        ServiceAction::FuelPump,
        ServiceAction::IgnitionSpark,
        ServiceAction::Injector1,
        ServiceAction::Injector2,
        ServiceAction::CoolingFan,
        ServiceAction::OilPumpPrime,
        ServiceAction::EcuPowerOff,
    ];

    pub fn label(&self) -> &'static str {
        match self {
            ServiceAction::FuelPump => "Fuel Pump Test",
            ServiceAction::IgnitionSpark => "Ignition Spark Test (2-3x)",
            ServiceAction::Injector1 => "Injector 1 Test (Left)",
            ServiceAction::Injector2 => "Injector 2 Test (Right)",
            ServiceAction::CoolingFan => "Cooling Fan Relay Test",
            ServiceAction::OilPumpPrime => "Oil Pump Prime",
            ServiceAction::EcuPowerOff => "ECU Power Relay Off (Reset)",
        }
    }

    pub fn description(&self) -> &'static str {
        match self {
            ServiceAction::FuelPump => "Activates the fuel pump for several seconds (KWP 0x30 LID 0x09).",
            ServiceAction::IgnitionSpark => "Fires the ignition coil 2-3 times (KWP 0x30 LID 0x05). DO NOT touch spark plug!",
            ServiceAction::Injector1 => "Pulses Injector 1 2-3 times (KWP 0x30 LID 0x01).",
            ServiceAction::Injector2 => "Pulses Injector 2 2-3 times (KWP 0x30 LID 0x02).",
            ServiceAction::CoolingFan => "Activates the radiator cooling fan relay (KWP 0x30 LID 0x10).",
            ServiceAction::OilPumpPrime => "Starts the oil pump priming cycle (KWP 0x30 LID 0x20). Use Stop to halt early.",
            ServiceAction::EcuPowerOff => "Commands the ECU to deactivate the main power relay (KWP 0x11 0x02).",
        }
    }

    /// KWP `0x30` Local Identifier (from `KWP_30_ActuatorStart @ 0x78DA0C`).
    pub fn kwp30_lid(&self) -> Option<u8> {
        match self {
            ServiceAction::Injector1 => Some(0x01),
            ServiceAction::Injector2 => Some(0x02),
            ServiceAction::IgnitionSpark => Some(0x05),
            ServiceAction::FuelPump => Some(0x09),
            ServiceAction::CoolingFan => Some(0x10),
            ServiceAction::OilPumpPrime => Some(0x20),
            ServiceAction::EcuPowerOff => None,
        }
    }
}

/// Perform a single-frame ISO-TP request on `req_id` and reassemble SF or FF+FC+CF reply from `0x7E8..=0x7EF`.
/// Any broadcast frames seen while waiting are fed to `telemetry`.
pub fn isotp_request(
    transport: &mut dyn CanTransport,
    req_id: u32,
    payload: &[u8],
    timeout_ms: u64,
    mut telemetry: Option<&mut LiveTelemetry>,
) -> Result<Option<Vec<u8>>> {
    if payload.is_empty() || payload.len() > 7 {
        return Err(M3cError::Protocol("Single-frame ISO-TP payload must be 1..=7 bytes".into()));
    }
    let mut tx = [0u8; 8];
    tx[0] = payload.len() as u8;
    tx[1..1 + payload.len()].copy_from_slice(payload);
    transport.send_frame(&CanFrame::new(req_id, tx))?;

    let mut deadline = Instant::now() + Duration::from_millis(timeout_ms);
    let mut out = Vec::new();
    let mut expected: Option<usize> = None;

    while Instant::now() < deadline {
        let rem = deadline.saturating_duration_since(Instant::now());
        let Some(frame) = transport.recv_frame(rem.min(Duration::from_millis(10)))? else {
            continue;
        };
        if !(CAN_ID_ECU_RESP..=0x7EF).contains(&frame.id) {
            if let Some(ref mut t) = telemetry {
                t.ingest_broadcast(&frame);
            }
            continue;
        }
        let d = frame.data;
        match d[0] & 0xF0 {
            0x00 => {
                let len = (d[0] & 0x0F) as usize;
                // Handle KWP/UDS NRC 0x78 (ResponsePending)
                if len >= 3 && d[1] == 0x7F && d[3] == 0x78 {
                    deadline = Instant::now() + Duration::from_millis(3000);
                    continue;
                }
                out.extend_from_slice(&d[1..1 + len.min(7)]);
                return Ok(Some(out));
            }
            0x10 => {
                let total = ((((d[0] & 0x0F) as usize) << 8) | d[1] as usize).min(256);
                expected = Some(total);
                let first = total.min(6);
                out.extend_from_slice(&d[2..2 + first]);
                let fc = [0x30, 0x00, 0x00, 0, 0, 0, 0, 0];
                transport.send_frame(&CanFrame::new(CAN_ID_ECU_REQ, fc))?;
                deadline = Instant::now() + Duration::from_millis(timeout_ms);
            }
            0x20 => {
                if let Some(total) = expected {
                    let take = (total.saturating_sub(out.len())).min(7);
                    out.extend_from_slice(&d[1..1 + take]);
                    deadline = Instant::now() + Duration::from_millis(timeout_ms);
                    if out.len() >= total {
                        return Ok(Some(out));
                    }
                }
            }
            _ => {}
        }
    }

    if out.is_empty() {
        Ok(None)
    } else {
        Ok(Some(out))
    }
}

/// Poll a single OBD-II Mode `01` PID and update `telemetry`.
pub fn poll_obd_pid(
    transport: &mut dyn CanTransport,
    pid: u8,
    telemetry: &mut LiveTelemetry,
) -> Result<bool> {
    if let Some(resp) = isotp_request(transport, CAN_ID_ECU_REQ, &[0x01, pid], 150, Some(telemetry))? {
        if resp.len() >= 3 && resp[0] == 0x41 && resp[1] == pid {
            telemetry.ingest_obd_pid(pid, &resp[2..]);
            return Ok(true);
        }
    }
    Ok(false)
}

/// Standard OBD-II PIDs polled in round-robin on the M3C Live Dash.
pub const LIVE_OBD_PIDS: &[u8] = &[0x0C, 0x11, 0x05, 0x0B, 0x0E, 0x0F, 0x33, 0x42, 0x04, 0x01];

/// Trigger a KWP2000 Service Actuator Test or ECU Power Relay Off.
pub fn run_service_action(
    transport: &mut dyn CanTransport,
    action: ServiceAction,
    stop: bool,
) -> Result<String> {
    let _ = isotp_request(transport, CAN_ID_ECU_REQ, &[0x3E, 0x01], 400, None)?;

    if action == ServiceAction::EcuPowerOff {
        let resp = isotp_request(transport, CAN_ID_ECU_REQ, &[0x11, 0x02], 1200, None)?;
        return match resp {
            Some(r) if r.first() == Some(&0x51) => Ok("ECU accepted power-off reset (0x11 0x02)".into()),
            Some(r) if r.first() == Some(&0x7F) => Err(M3cError::Protocol(format!(
                "ECU rejected 0x11 0x02 with NRC 0x{:02X}",
                r.get(2).copied().unwrap_or(0)
            ))),
            Some(r) => Ok(format!("ECU replied: {:02X?}", r)),
            None => Ok("Sent ECU Power Off (0x11 0x02) — relay may have powered down immediately.".into()),
        };
    }

    let lid = action.kwp30_lid().unwrap();
    // 0x07 = ShortTermAdjustment (activate), 0x08 = Stop/Freeze, 0x00 = ReturnControlToECU
    let payload: [u8; 4] = if stop {
        [0x30, lid, 0x00, 0x00]
    } else {
        [0x30, lid, 0x07, 0x01]
    };

    let resp = isotp_request(transport, CAN_ID_ECU_REQ, &payload, 1500, None)?
        .ok_or_else(|| M3cError::NoResponse(format!("{} (KWP 0x30 LID 0x{:02X})", action.label(), lid)))?;

    if resp.first() == Some(&0x70) {
        Ok(format!(
            "{} {} (KWP 0x30 LID 0x{:02X} OK)",
            action.label(),
            if stop { "stopped" } else { "activated" },
            lid
        ))
    } else if resp.first() == Some(&0x7F) {
        Err(M3cError::Protocol(format!(
            "{} rejected with NRC 0x{:02X} (check engine OFF & ignition ON)",
            action.label(),
            resp.get(2).copied().unwrap_or(0)
        )))
    } else {
        Ok(format!("Unexpected reply: {:02X?}", resp))
    }
}
