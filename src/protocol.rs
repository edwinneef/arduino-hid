//! Arduino Protocol 2 ASCII wire framer and `REL\n` release-all command.
//!
//! Protocol 2 runs at `115200 8N1` using newline-delimited decimal ASCII:
//! - Handshake request: `P\n`; device reply: `A2\n` or `A2\r\n`.
//! - Keypress packet: `K:<mod>:<usage>:<ms>\n` where `mod` is `0` (none) or
//!   `2` (left Shift), `usage` is a non-zero USB HID keyboard usage byte
//!   (`1..=255`), and `ms` is the hold duration in `1..=1000`.
//! - Release-all packet: `REL\n`.
//!
//! All encoding and decoding operates strictly on stack buffers with zero heap
//! allocations and zero panicking unwrap calls.

use std::fmt;

use crate::{HidError, KeyCode, KeyPress, Modifiers};

/// Serial baud rate for Arduino Protocol 2 (`115200 8N1`).
pub const BAUD_RATE: u32 = 115_200;

/// Protocol version number acknowledged by the Arduino firmware (`A2`).
pub const PROTOCOL_VERSION: u8 = 2;

/// Fixed stack buffer capacity for an encoded Protocol 2 frame.
///
/// The longest legal frame (`K:2:255:1000\n`) is 13 bytes; 32 bytes provides
/// ample headroom on the stack with zero heap allocation.
pub const MAX_FRAME_LEN: usize = 32;

/// Minimum legal keypress hold duration in milliseconds.
pub const MIN_HOLD_MS: u16 = 1;

/// Maximum legal keypress hold duration in milliseconds.
pub const MAX_HOLD_MS: u16 = 1_000;

/// Protocol 2 wire modifier value for no modifier keys held.
pub const WIRE_MOD_NONE: u8 = 0;

/// Protocol 2 wire modifier value for left Shift held.
pub const WIRE_MOD_LEFT_SHIFT: u8 = 2;

/// Protocol 2 handshake request bytes (`P\n`).
pub const HANDSHAKE_REQUEST: &[u8] = b"P\n";

/// Protocol 2 handshake reply with LF terminator (`A2\n`).
pub const HANDSHAKE_ACK_LF: &[u8] = b"A2\n";

/// Protocol 2 handshake reply with CRLF terminator (`A2\r\n`).
pub const HANDSHAKE_ACK_CRLF: &[u8] = b"A2\r\n";

/// Release-all command bytes (`REL\n`).
pub const RELEASE_ALL_FRAME: &[u8] = b"REL\n";

/// Fixed-capacity stack buffer holding one complete Protocol 2 ASCII frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EncodedFrame {
    buf: [u8; MAX_FRAME_LEN],
    len: u8,
}

impl EncodedFrame {
    /// Creates an empty buffer.
    const fn empty() -> Self {
        Self {
            buf: [0u8; MAX_FRAME_LEN],
            len: 0,
        }
    }

    /// Appends a single byte into the stack buffer.
    ///
    /// Callers guarantee encoded Protocol 2 frames never exceed `MAX_FRAME_LEN`.
    fn push_byte(&mut self, byte: u8) {
        let idx = usize::from(self.len);
        if idx < MAX_FRAME_LEN {
            self.buf[idx] = byte;
            self.len += 1;
        }
    }

    /// Appends a byte slice into the stack buffer.
    fn push_bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.push_byte(b);
        }
    }

    /// Appends an unsigned integer formatted as canonical decimal ASCII.
    fn push_u16_decimal(&mut self, mut value: u16) {
        let mut digits = [0u8; 5];
        let mut count = 0usize;
        loop {
            digits[count] = b'0' + (value % 10) as u8;
            count += 1;
            value /= 10;
            if value == 0 {
                break;
            }
        }
        while count > 0 {
            count -= 1;
            self.push_byte(digits[count]);
        }
    }

    /// Returns the encoded wire bytes (including trailing `\n`).
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..usize::from(self.len)]
    }

    /// Returns the encoded frame length in bytes.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Returns `true` when the frame contains zero bytes.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl AsRef<[u8]> for EncodedFrame {
    fn as_ref(&self) -> &[u8] {
        self.as_bytes()
    }
}

/// Decoded host-to-Arduino Protocol 2 command frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HostFrame {
    /// Handshake probe (`P\n`).
    Handshake,
    /// Key press with modifier, USB HID usage ID, and hold duration (`K:<mod>:<usage>:<ms>\n`).
    KeyPress {
        /// Logical key and modifier set.
        press: KeyPress,
        /// Key hold duration in milliseconds (`1..=1000`).
        hold_ms: u16,
    },
    /// Release every held key and modifier (`REL\n`).
    ReleaseAll,
}

/// Typed validation and parse errors for Protocol 2 wire framing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ProtocolError {
    /// Input slice was empty.
    EmptyFrame,
    /// Host wire line did not terminate with a trailing LF (`\n`).
    MissingNewline,
    /// Frame opcode was not `P`, `REL`, or `K:...`.
    UnknownOpcode,
    /// Frame structure did not match `K:<mod>:<usage>:<ms>\n`.
    MalformedFrame,
    /// Decimal ASCII field was empty, had non-digits, had a leading zero, or overflowed.
    InvalidDecimalField,
    /// Modifier value was outside Protocol 2's `{0, 2}` set.
    UnsupportedModifier(u8),
    /// USB HID usage code was invalid (e.g., `0`).
    InvalidUsage(u8),
    /// Hold duration fell outside `1..=1000` ms.
    HoldOutOfRange(u16),
    /// Device handshake response was neither `A2\n` nor `A2\r\n`.
    InvalidHandshakeReply,
}

impl ProtocolError {
    /// Static reason string suitable for [`HidError::Protocol`].
    #[must_use]
    pub const fn reason_str(self) -> &'static str {
        match self {
            Self::EmptyFrame => "empty protocol frame",
            Self::MissingNewline => "protocol frame missing trailing LF",
            Self::UnknownOpcode => "unknown protocol opcode",
            Self::MalformedFrame => "malformed protocol frame",
            Self::InvalidDecimalField => "invalid decimal ASCII field",
            Self::UnsupportedModifier(_) => "unsupported modifier for Protocol 2",
            Self::InvalidUsage(_) => "invalid USB HID usage code",
            Self::HoldOutOfRange(_) => "hold duration out of 1..=1000 ms range",
            Self::InvalidHandshakeReply => "invalid Protocol 2 handshake reply",
        }
    }
}

impl fmt::Display for ProtocolError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::EmptyFrame => f.write_str("empty Protocol 2 frame"),
            Self::MissingNewline => f.write_str("Protocol 2 frame missing trailing LF"),
            Self::UnknownOpcode => f.write_str("unknown Protocol 2 opcode"),
            Self::MalformedFrame => f.write_str("malformed Protocol 2 frame"),
            Self::InvalidDecimalField => {
                f.write_str("invalid decimal ASCII field in Protocol 2 frame")
            }
            Self::UnsupportedModifier(bits) => {
                write!(
                    f,
                    "unsupported Protocol 2 modifier value: {bits} (only 0 or 2 allowed)"
                )
            }
            Self::InvalidUsage(usage) => {
                write!(f, "invalid USB HID usage code: {usage} (must be non-zero)")
            }
            Self::HoldOutOfRange(ms) => write!(
                f,
                "key hold duration {ms} ms out of Protocol 2 bounds ({MIN_HOLD_MS}..={MAX_HOLD_MS})"
            ),
            Self::InvalidHandshakeReply => f.write_str(
                "invalid Protocol 2 handshake reply (expected \"A2\\n\" or \"A2\\r\\n\")",
            ),
        }
    }
}

impl std::error::Error for ProtocolError {}

impl From<ProtocolError> for HidError {
    fn from(err: ProtocolError) -> Self {
        HidError::Protocol(err.reason_str())
    }
}

/// Maps host [`Modifiers`] to the Protocol 2 decimal modifier byte.
///
/// Protocol 2 permits only `0` ([`Modifiers::NONE`]) and `2`
/// ([`Modifiers::SHIFT`], left Shift). Any other modifier combination is
/// rejected.
pub fn encode_modifiers(modifiers: Modifiers) -> Result<u8, ProtocolError> {
    if modifiers == Modifiers::NONE {
        Ok(WIRE_MOD_NONE)
    } else if modifiers == Modifiers::SHIFT {
        Ok(WIRE_MOD_LEFT_SHIFT)
    } else {
        Err(ProtocolError::UnsupportedModifier(modifiers.bits()))
    }
}

/// Maps a Protocol 2 decimal modifier byte back to host [`Modifiers`].
pub fn decode_modifiers(wire_mod: u8) -> Result<Modifiers, ProtocolError> {
    match wire_mod {
        WIRE_MOD_NONE => Ok(Modifiers::NONE),
        WIRE_MOD_LEFT_SHIFT => Ok(Modifiers::SHIFT),
        other => Err(ProtocolError::UnsupportedModifier(other)),
    }
}

/// Encodes the Protocol 2 handshake request (`P\n`).
#[must_use]
pub fn encode_handshake() -> EncodedFrame {
    let mut frame = EncodedFrame::empty();
    frame.push_bytes(HANDSHAKE_REQUEST);
    frame
}

/// Encodes the `RELEASE_ALL` command (`REL\n`).
#[must_use]
pub fn encode_release_all() -> EncodedFrame {
    let mut frame = EncodedFrame::empty();
    frame.push_bytes(RELEASE_ALL_FRAME);
    frame
}

/// Encodes a Protocol 2 keypress packet (`K:<mod>:<usage>:<ms>\n`).
///
/// Validates:
/// - `press.modifiers` is `NONE` (`0`) or `SHIFT` (`2`),
/// - `press.key.0` is non-zero (`1..=255`),
/// - `hold_ms` is within `1..=1000`.
pub fn encode_keypress(press: KeyPress, hold_ms: u16) -> Result<EncodedFrame, ProtocolError> {
    let wire_mod = encode_modifiers(press.modifiers)?;
    let usage = press.key.0;
    if usage == 0 {
        return Err(ProtocolError::InvalidUsage(0));
    }
    if !(MIN_HOLD_MS..=MAX_HOLD_MS).contains(&hold_ms) {
        return Err(ProtocolError::HoldOutOfRange(hold_ms));
    }

    let mut frame = EncodedFrame::empty();
    frame.push_bytes(b"K:");
    frame.push_u16_decimal(u16::from(wire_mod));
    frame.push_byte(b':');
    frame.push_u16_decimal(u16::from(usage));
    frame.push_byte(b':');
    frame.push_u16_decimal(hold_ms);
    frame.push_byte(b'\n');
    Ok(frame)
}

/// Encodes any [`HostFrame`] into its Protocol 2 wire bytes.
pub fn encode_frame(frame: HostFrame) -> Result<EncodedFrame, ProtocolError> {
    match frame {
        HostFrame::Handshake => Ok(encode_handshake()),
        HostFrame::KeyPress { press, hold_ms } => encode_keypress(press, hold_ms),
        HostFrame::ReleaseAll => Ok(encode_release_all()),
    }
}

/// Validates a Protocol 2 device handshake response line.
///
/// Accepts strictly `b"A2\n"` or `b"A2\r\n"` and rejects every other byte
/// sequence.
pub fn parse_handshake_reply(reply: &[u8]) -> Result<(), ProtocolError> {
    if reply == HANDSHAKE_ACK_LF || reply == HANDSHAKE_ACK_CRLF {
        Ok(())
    } else {
        Err(ProtocolError::InvalidHandshakeReply)
    }
}

/// Decodes one LF-terminated host-to-Arduino Protocol 2 wire line.
///
/// Enforces canonical decimal ASCII fields (no whitespace, no signs, no leading
/// zeros on multi-digit integers) so every accepted line re-encodes
/// byte-for-byte identically.
pub fn decode_host_line(line: &[u8]) -> Result<HostFrame, ProtocolError> {
    if line.is_empty() {
        return Err(ProtocolError::EmptyFrame);
    }
    let Some(body) = line.strip_suffix(b"\n") else {
        return Err(ProtocolError::MissingNewline);
    };

    if body == b"P" {
        return Ok(HostFrame::Handshake);
    }
    if body == b"REL" {
        return Ok(HostFrame::ReleaseAll);
    }

    let Some(rest) = body.strip_prefix(b"K:") else {
        return Err(ProtocolError::UnknownOpcode);
    };

    let (mod_field, after_mod) = split_once_colon(rest).ok_or(ProtocolError::MalformedFrame)?;
    let (usage_field, ms_field) =
        split_once_colon(after_mod).ok_or(ProtocolError::MalformedFrame)?;
    if ms_field.contains(&b':') {
        return Err(ProtocolError::MalformedFrame);
    }

    let wire_mod = parse_canonical_u8(mod_field)?;
    let modifiers = decode_modifiers(wire_mod)?;

    let usage = parse_canonical_u8(usage_field)?;
    if usage == 0 {
        return Err(ProtocolError::InvalidUsage(0));
    }

    let hold_ms = parse_canonical_u16(ms_field)?;
    if !(MIN_HOLD_MS..=MAX_HOLD_MS).contains(&hold_ms) {
        return Err(ProtocolError::HoldOutOfRange(hold_ms));
    }

    Ok(HostFrame::KeyPress {
        press: KeyPress {
            key: KeyCode(usage),
            modifiers,
        },
        hold_ms,
    })
}

/// Splits `bytes` at the first `:` delimiter.
fn split_once_colon(bytes: &[u8]) -> Option<(&[u8], &[u8])> {
    let pos = bytes.iter().position(|&b| b == b':')?;
    let (head, tail) = bytes.split_at(pos);
    Some((head, &tail[1..]))
}

/// Parses a canonical unsigned decimal ASCII `u8` (no signs, whitespace, or leading zeros).
fn parse_canonical_u8(bytes: &[u8]) -> Result<u8, ProtocolError> {
    let value = parse_canonical_u16(bytes)?;
    u8::try_from(value).map_err(|_| ProtocolError::InvalidDecimalField)
}

/// Parses a canonical unsigned decimal ASCII `u16` (no signs, whitespace, or leading zeros).
fn parse_canonical_u16(bytes: &[u8]) -> Result<u16, ProtocolError> {
    if bytes.is_empty() {
        return Err(ProtocolError::InvalidDecimalField);
    }
    if bytes.len() > 1 && bytes[0] == b'0' {
        return Err(ProtocolError::InvalidDecimalField);
    }
    let mut acc: u16 = 0;
    for &b in bytes {
        if !b.is_ascii_digit() {
            return Err(ProtocolError::InvalidDecimalField);
        }
        acc = acc
            .checked_mul(10)
            .and_then(|v| v.checked_add(u16::from(b - b'0')))
            .ok_or(ProtocolError::InvalidDecimalField)?;
    }
    Ok(acc)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_handshake_and_release_all_exact_bytes() {
        let handshake = encode_handshake();
        assert_eq!(handshake.as_bytes(), b"P\n");
        assert_eq!(handshake.len(), 2);
        assert!(!handshake.is_empty());

        let release = encode_release_all();
        assert_eq!(release.as_bytes(), b"REL\n");
        assert_eq!(release.len(), 4);
        assert!(!release.is_empty());
    }

    #[test]
    fn encode_keypress_exact_bytes_plain_and_shift() {
        let plain = encode_keypress(KeyPress::plain(KeyCode(30)), 70).expect("valid plain press");
        assert_eq!(plain.as_bytes(), b"K:0:30:70\n");

        let shifted = encode_keypress(
            KeyPress {
                key: KeyCode(4),
                modifiers: Modifiers::SHIFT,
            },
            1000,
        )
        .expect("valid shifted press");
        assert_eq!(shifted.as_bytes(), b"K:2:4:1000\n");

        let min_bounds = encode_keypress(KeyPress::plain(KeyCode(1)), 1).expect("min legal bounds");
        assert_eq!(min_bounds.as_bytes(), b"K:0:1:1\n");

        let max_bounds = encode_keypress(
            KeyPress {
                key: KeyCode(255),
                modifiers: Modifiers::SHIFT,
            },
            1000,
        )
        .expect("max legal bounds");
        assert_eq!(max_bounds.as_bytes(), b"K:2:255:1000\n");
    }

    #[test]
    fn encode_keypress_rejects_out_of_bounds_and_invalid_fields() {
        assert_eq!(
            encode_keypress(KeyPress::plain(KeyCode(30)), 0),
            Err(ProtocolError::HoldOutOfRange(0))
        );
        assert_eq!(
            encode_keypress(KeyPress::plain(KeyCode(30)), 1001),
            Err(ProtocolError::HoldOutOfRange(1001))
        );
        assert_eq!(
            encode_keypress(KeyPress::plain(KeyCode(30)), u16::MAX),
            Err(ProtocolError::HoldOutOfRange(u16::MAX))
        );
        assert_eq!(
            encode_keypress(KeyPress::plain(KeyCode(0)), 70),
            Err(ProtocolError::InvalidUsage(0))
        );
        assert_eq!(
            encode_keypress(
                KeyPress {
                    key: KeyCode(30),
                    modifiers: Modifiers::CTRL,
                },
                70
            ),
            Err(ProtocolError::UnsupportedModifier(Modifiers::CTRL.bits()))
        );
        assert_eq!(
            encode_keypress(
                KeyPress {
                    key: KeyCode(30),
                    modifiers: Modifiers::ALT,
                },
                70
            ),
            Err(ProtocolError::UnsupportedModifier(Modifiers::ALT.bits()))
        );
        assert_eq!(
            encode_keypress(
                KeyPress {
                    key: KeyCode(30),
                    modifiers: Modifiers::CTRL.with(Modifiers::SHIFT),
                },
                70
            ),
            Err(ProtocolError::UnsupportedModifier(
                Modifiers::CTRL.with(Modifiers::SHIFT).bits()
            ))
        );
    }

    #[test]
    fn handshake_reply_accepts_only_a2_lf_or_crlf() {
        assert_eq!(parse_handshake_reply(b"A2\n"), Ok(()));
        assert_eq!(parse_handshake_reply(b"A2\r\n"), Ok(()));

        let invalid_replies: &[&[u8]] = &[
            b"",
            b"A2",
            b"A1\n",
            b"A3\n",
            b"a2\n",
            b"A2 \n",
            b" A2\n",
            b"A2\r\r\n",
            b"A2\n\n",
            b"OK\n",
            b"P\n",
        ];
        for &bad in invalid_replies {
            assert_eq!(
                parse_handshake_reply(bad),
                Err(ProtocolError::InvalidHandshakeReply),
                "reply {bad:?} must be rejected"
            );
        }
    }

    #[test]
    fn decode_and_round_trip_all_host_frame_variants() {
        let frames = [
            HostFrame::Handshake,
            HostFrame::ReleaseAll,
            HostFrame::KeyPress {
                press: KeyPress::plain(KeyCode(4)),
                hold_ms: 45,
            },
            HostFrame::KeyPress {
                press: KeyPress {
                    key: KeyCode(39),
                    modifiers: Modifiers::SHIFT,
                },
                hold_ms: 110,
            },
            HostFrame::KeyPress {
                press: KeyPress::plain(KeyCode(255)),
                hold_ms: 1000,
            },
            HostFrame::KeyPress {
                press: KeyPress {
                    key: KeyCode(1),
                    modifiers: Modifiers::NONE,
                },
                hold_ms: 1,
            },
        ];

        for frame in frames {
            let encoded = encode_frame(frame).expect("valid frame encodes");
            let decoded = decode_host_line(encoded.as_bytes()).expect("encoded line decodes");
            assert_eq!(decoded, frame);
            let reencoded = encode_frame(decoded).expect("decoded frame re-encodes");
            assert_eq!(reencoded.as_bytes(), encoded.as_bytes());
        }
    }

    #[test]
    fn decode_rejects_malformed_and_boundary_lines() {
        assert_eq!(decode_host_line(b""), Err(ProtocolError::EmptyFrame));
        assert_eq!(decode_host_line(b"P"), Err(ProtocolError::MissingNewline));
        assert_eq!(decode_host_line(b"REL"), Err(ProtocolError::MissingNewline));
        assert_eq!(
            decode_host_line(b"P\r\n"),
            Err(ProtocolError::UnknownOpcode)
        );
        assert_eq!(
            decode_host_line(b"REL\r\n"),
            Err(ProtocolError::UnknownOpcode)
        );
        assert_eq!(
            decode_host_line(b"K:0:30:70\r\n"),
            Err(ProtocolError::InvalidDecimalField)
        );
        assert_eq!(
            decode_host_line(b"X:0:30:70\n"),
            Err(ProtocolError::UnknownOpcode)
        );
        assert_eq!(
            decode_host_line(b"K:0:30\n"),
            Err(ProtocolError::MalformedFrame)
        );
        assert_eq!(
            decode_host_line(b"K:0:30:70:1\n"),
            Err(ProtocolError::MalformedFrame)
        );
        assert_eq!(
            decode_host_line(b"K:1:30:70\n"),
            Err(ProtocolError::UnsupportedModifier(1))
        );
        assert_eq!(
            decode_host_line(b"K:4:30:70\n"),
            Err(ProtocolError::UnsupportedModifier(4))
        );
        assert_eq!(
            decode_host_line(b"K:0:0:70\n"),
            Err(ProtocolError::InvalidUsage(0))
        );
        assert_eq!(
            decode_host_line(b"K:0:30:0\n"),
            Err(ProtocolError::HoldOutOfRange(0))
        );
        assert_eq!(
            decode_host_line(b"K:0:30:1001\n"),
            Err(ProtocolError::HoldOutOfRange(1001))
        );
        assert_eq!(
            decode_host_line(b"K:00:30:70\n"),
            Err(ProtocolError::InvalidDecimalField)
        );
        assert_eq!(
            decode_host_line(b"K:0:030:70\n"),
            Err(ProtocolError::InvalidDecimalField)
        );
        assert_eq!(
            decode_host_line(b"K:0:256:70\n"),
            Err(ProtocolError::InvalidDecimalField)
        );
        assert_eq!(
            decode_host_line(b"K:0:30:70000\n"),
            Err(ProtocolError::InvalidDecimalField)
        );
        assert_eq!(
            decode_host_line(b"K:0:30:+70\n"),
            Err(ProtocolError::InvalidDecimalField)
        );
        assert_eq!(
            decode_host_line(b"K:0:30: 70\n"),
            Err(ProtocolError::InvalidDecimalField)
        );
    }

    #[test]
    fn protocol_error_converts_to_hid_error_and_displays() {
        let err = ProtocolError::HoldOutOfRange(1001);
        let msg = err.to_string();
        assert!(msg.contains("1001"));
        let hid_err: HidError = err.into();
        assert!(!hid_err.is_fatal());
        assert_eq!(hid_err, HidError::Protocol(err.reason_str()));
    }
}
