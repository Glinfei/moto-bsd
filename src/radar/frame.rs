// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! AT6010 auto-report frame parser.
//!
//! The AT6010 sends auto-report frames with HEAD=0x5A, format:
//! `[HEAD: 0x5A][LEN: u8][TYPE: u8][PAYLOAD: len-1 bytes][CHECK: u8]`
//!
//! CHECK = wrapping sum of HEAD + LEN + TYPE + all PAYLOAD bytes.

use crate::radar::types::{self, BsdDetection, BsdObject};
use heapless::Vec;

/// Raw auto-report frame before type-specific decoding.
#[derive(Clone, PartialEq, Eq)]
#[derive(defmt::Format)]
pub struct RawFrame {
    pub head: u8,
    pub len: u8,
    pub typ: u8,
    pub payload: Vec<u8, { types::MAX_PAYLOAD_LEN }>,
}

/// Frame parser state machine.
pub struct FrameParser {
    state: ParserState,
}

#[derive(Clone, PartialEq, Eq)]
enum ParserState {
    WaitHead,
    WaitLen { head: u8 },
    WaitType { head: u8, len: u8 },
    WaitPayload { head: u8, len: u8, typ: u8, payload: Vec<u8, { types::MAX_PAYLOAD_LEN }> },
    WaitCheck { head: u8, len: u8, typ: u8, payload: Vec<u8, { types::MAX_PAYLOAD_LEN }> },
}

impl FrameParser {
    pub fn new() -> Self {
        Self { state: ParserState::WaitHead }
    }

    pub fn reset(&mut self) {
        self.state = ParserState::WaitHead;
    }

    /// Feed one byte; returns `Some(RawFrame)` when a valid frame is assembled.
    pub fn feed(&mut self, byte: u8) -> Option<RawFrame> {
        // Take ownership of the state (replacing with WaitHead temporarily),
        // process the byte, then write back the new state. This avoids cloning
        // the payload Vec on every byte.
        let state = core::mem::replace(&mut self.state, ParserState::WaitHead);
        let (new_state, result) = Self::process(state, byte);
        self.state = new_state;
        result
    }

    fn process(state: ParserState, byte: u8) -> (ParserState, Option<RawFrame>) {
        match state {
            ParserState::WaitHead => {
                if byte == types::AUTO_REPORT_HEAD {
                    (ParserState::WaitLen { head: byte }, None)
                } else {
                    (ParserState::WaitHead, None)
                }
            }
            ParserState::WaitLen { head } => {
                if byte >= 1 && (byte as usize) <= types::MAX_PAYLOAD_LEN {
                    (ParserState::WaitType { head, len: byte }, None)
                } else {
                    (ParserState::WaitHead, None)
                }
            }
            ParserState::WaitType { head, len } => {
                let payload_remaining = len.saturating_sub(1);
                let empty = Vec::new();
                if payload_remaining == 0 {
                    (ParserState::WaitCheck { head, len, typ: byte, payload: empty }, None)
                } else {
                    (ParserState::WaitPayload { head, len, typ: byte, payload: empty }, None)
                }
            }
            ParserState::WaitPayload { head, len, typ, mut payload } => {
                let _ = payload.push(byte);
                let expected = (len as usize).saturating_sub(1);
                if payload.len() >= expected {
                    (ParserState::WaitCheck { head, len, typ, payload }, None)
                } else {
                    (ParserState::WaitPayload { head, len, typ, payload }, None)
                }
            }
            ParserState::WaitCheck { head, len, typ, payload } => {
                let mut sum: u8 = head.wrapping_add(len).wrapping_add(typ);
                for &b in payload.iter() {
                    sum = sum.wrapping_add(b);
                }
                let frame = if byte == sum {
                    Some(RawFrame { head, len, typ, payload })
                } else {
                    None
                };
                (ParserState::WaitHead, frame)
            }
        }
    }
}

impl RawFrame {
    /// Decode a BSD detection frame (TYPE=7).
    ///
    /// Payload layout (little-endian):
    ///   u16 obj_num, u16 reserved, then obj_num × (s8 range, s8 angle, s8 velo, s8 objId)
    pub fn decode_bsd(&self) -> Option<BsdDetection> {
        if self.typ != types::report_type::BSD {
            return None;
        }
        let data = &self.payload;
        if data.len() < 4 {
            return None;
        }
        let obj_num = u16::from_le_bytes([data[0], data[1]]) as usize;
        let obj_num = obj_num.min(8);
        let mut objects: Vec<BsdObject, 8> = Vec::new();

        for i in 0..obj_num {
            let offset = 4 + i * 4;
            if offset + 4 > data.len() {
                break;
            }
            let _ = objects.push(BsdObject {
                range_m: data[offset] as i8,
                angle_deg: data[offset + 1] as i8,
                velocity_ms: data[offset + 2] as i8,
                obj_id: data[offset + 3],
            });
        }
        Some(BsdDetection { objects })
    }
}
