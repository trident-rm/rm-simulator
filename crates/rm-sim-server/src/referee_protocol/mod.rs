// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Transport-independent referee data from the official 2027 University Series
//! Communication Protocol V1.0.0 (2026-10-29). See `docs/referee-link.md` for
//! source conflicts and fields the simulator does not model.
//!
//! Rust layout and serde JSON are **not** the UART or Protobuf wire format.
//! Callers own encoding, framing, CRC, transport, cadence and visibility policy.
//! Templates are synthetic; live projections expose only modeled telemetry and
//! leave unsupported custom-client fields absent.
pub mod client;
pub mod projection;
pub mod serial;

/// Exact communication schema identity.
pub const SCHEMA: &str =
    "RoboMaster 2027 University Series Communication Protocol V1.0.0 (2026-10-29)";

/// Sending rate documented in Table 1-5 or Table 2-1. Callers own the schedule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rate {
    /// Sent continuously at this frequency.
    Hz(u32),
    /// Sent by its originator when needed, at most this often per second.
    AtMostHz(u32),
    /// Sent once per event. Map clicks have the intervals and repeats of §1.3.1.
    Triggered,
    /// Sent on the event and otherwise at this frequency.
    TriggeredThenHz(u32),
}

/// A caller-configurable collection covering every top-level message and UI submessage.
/// No template implies that the corresponding gameplay mechanism is simulated.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MockData {
    /// One zero-valued, structurally valid payload per serial command ID.
    pub serial: Vec<serial::Message>,
    /// One custom-client message per topic; optional fields start absent.
    pub client: Vec<client::Message>,
    /// Every 0x0301 interaction subtype, including bounded inter-robot data.
    pub interaction: Vec<serial::InteractionData>,
}
impl Default for MockData {
    fn default() -> Self {
        Self {
            serial: serial::Message::templates(),
            client: client::Message::templates(),
            interaction: serial::InteractionData::templates(),
        }
    }
}

impl MockData {
    /// Check payload bounds before handing a configured dataset to a transport.
    /// No rate scheduling, command execution or semantic admission is performed.
    ///
    /// ```
    /// use rm_sim_server::referee_protocol::{MockData, client};
    /// let mut mock = MockData::default();
    /// for message in &mut mock.client {
    ///     if let client::Message::RobotDynamicStatus(status) = message {
    ///         status.current_health = Some(200);
    ///     }
    /// }
    /// mock.validate()?;
    /// # Ok::<(), &'static str>(())
    /// ```
    pub fn validate(&self) -> Result<(), &'static str> {
        for data in &self.serial {
            data.validate()?;
        }
        for data in &self.client {
            data.validate()?;
        }
        for data in &self.interaction {
            data.validate()?;
        }
        Ok(())
    }
}
/// Custom-client HEVC fragment header, §2 (eight big-endian wire bytes). A whole
/// UDP packet is at most 1400 bytes, leaving 1392 for the fragment.
/// This logical DTO does not fragment, encode video or guarantee Rust layout.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct VideoHeader {
    /// Wrapping video frame number.
    pub frame_number: u16,
    /// Fragment index within this frame.
    pub fragment_index: u16,
    /// Total encoded frame length in bytes.
    pub total_frame_bytes: u32,
}

#[cfg(test)]
mod tests;
