//! Protocol 2 golden transcript replay verifier asserting 100% byte-for-byte
//! TX/RX wire parity with `arduino_hid::protocol`.
#![forbid(unsafe_code)]

use arduino_hid::protocol::{
    HostFrame, decode_host_line, encode_frame, encode_handshake, encode_keypress,
    encode_release_all, parse_handshake_reply,
};
use arduino_hid::timing::{DelaySampler, HOLD_MAX_MS, HOLD_MIN_MS};
use arduino_hid::{KeyCode, KeyPress, Modifiers};

/// Direction of a line recorded in a host-side serial transcript.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Direction {
    Tx,
    Rx,
}

/// Summary metrics produced by [`verify_transcript`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct TranscriptSummary {
    handshakes_tx: usize,
    handshakes_rx: usize,
    keypresses: usize,
    shifted_keypresses: usize,
    release_alls: usize,
    min_hold_ms: Option<u16>,
    max_hold_ms: Option<u16>,
}

/// Splits a raw byte transcript into lines while preserving each line's exact
/// trailing bytes (`\n`, `\r\n`, or none at EOF).
fn split_raw_lines(data: &[u8]) -> Vec<&[u8]> {
    let mut lines = Vec::new();
    let mut start = 0usize;
    for (idx, &byte) in data.iter().enumerate() {
        if byte == b'\n' {
            lines.push(&data[start..=idx]);
            start = idx + 1;
        }
    }
    if start < data.len() {
        lines.push(&data[start..]);
    }
    lines
}

/// Skips horizontal ASCII whitespace (`' '` and `'\t'`) without touching `\r` or `\n`.
fn skip_hspace(mut bytes: &[u8]) -> &[u8] {
    while let Some((&first, rest)) = bytes.split_first() {
        if first == b' ' || first == b'\t' {
            bytes = rest;
        } else {
            break;
        }
    }
    bytes
}

/// Reads the next whitespace-delimited token (stopping on space, tab, CR, or LF).
fn take_token(bytes: &[u8]) -> (&[u8], &[u8]) {
    let end = bytes
        .iter()
        .position(|&b| b == b' ' || b == b'\t' || b == b'\r' || b == b'\n')
        .unwrap_or(bytes.len());
    bytes.split_at(end)
}

/// Matches a `TX` / `TX:` or `RX` / `RX:` direction token.
fn parse_direction_token(token: &[u8]) -> Option<Direction> {
    match token {
        b"TX" | b"TX:" => Some(Direction::Tx),
        b"RX" | b"RX:" => Some(Direction::Rx),
        _ => None,
    }
}

/// Unescapes literal `\r` and `\n` sequences in escaped log lines.
fn unescape_wire_bytes(escaped: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::with_capacity(escaped.len());
    let mut i = 0usize;
    while i < escaped.len() {
        if escaped[i] == b'\\' {
            let Some(&next) = escaped.get(i + 1) else {
                return Err("dangling trailing backslash in escaped transcript line".to_owned());
            };
            match next {
                b'n' => out.push(b'\n'),
                b'r' => out.push(b'\r'),
                b'\\' => out.push(b'\\'),
                other => {
                    return Err(format!(
                        "unsupported escape sequence \\{} in transcript",
                        char::from(other)
                    ));
                }
            }
            i += 2;
        } else {
            out.push(escaped[i]);
            i += 1;
        }
    }
    Ok(out)
}

/// Parses one non-empty, non-comment transcript line into `(Direction, exact wire bytes)`.
fn parse_transcript_line(
    raw_line: &[u8],
    line_no: usize,
) -> Result<Option<(Direction, Vec<u8>)>, String> {
    let trimmed_for_check = raw_line.trim_ascii();
    if trimmed_for_check.is_empty() || trimmed_for_check.starts_with(b"#") {
        return Ok(None);
    }

    let after_indent = skip_hspace(raw_line);
    let (tok1, rest1) = take_token(after_indent);
    let (dir, after_dir) = if let Some(d) = parse_direction_token(tok1) {
        (d, rest1)
    } else {
        // Treat first token as a timestamp prefix, followed by TX/RX.
        let after_ts = skip_hspace(rest1);
        let (tok2, rest2) = take_token(after_ts);
        let Some(d) = parse_direction_token(tok2) else {
            return Err(format!(
                "line {line_no}: expected TX or RX direction marker"
            ));
        };
        (d, rest2)
    };

    let raw_payload = skip_hspace(after_dir);
    let without_log_eol = raw_payload
        .strip_suffix(b"\r\n")
        .or_else(|| raw_payload.strip_suffix(b"\n"))
        .unwrap_or(raw_payload);

    let wire_bytes = if without_log_eol.ends_with(b"\\n") {
        unescape_wire_bytes(without_log_eol).map_err(|err| format!("line {line_no}: {err}"))?
    } else {
        raw_payload.to_vec()
    };

    Ok(Some((dir, wire_bytes)))
}

/// Replays every TX/RX frame in a Protocol 2 transcript and asserts 100%
/// byte-for-byte parity with `arduino_hid::protocol`.
fn verify_transcript(transcript_bytes: &[u8]) -> Result<TranscriptSummary, String> {
    let mut summary = TranscriptSummary::default();
    let mut pending_handshakes = 0usize;

    for (idx, raw_line) in split_raw_lines(transcript_bytes).into_iter().enumerate() {
        let line_no = idx + 1;
        let Some((dir, wire_bytes)) = parse_transcript_line(raw_line, line_no)? else {
            continue;
        };

        match dir {
            Direction::Tx => {
                let decoded = decode_host_line(&wire_bytes).map_err(|err| {
                    format!(
                        "line {line_no}: TX decode failed for {:?}: {err}",
                        String::from_utf8_lossy(&wire_bytes)
                    )
                })?;
                let reencoded = encode_frame(decoded)
                    .map_err(|err| format!("line {line_no}: TX re-encode failed: {err}"))?;
                if reencoded.as_bytes() != wire_bytes.as_slice() {
                    return Err(format!(
                        "line {line_no}: TX byte mismatch: expected {:?}, got {:?}",
                        String::from_utf8_lossy(&wire_bytes),
                        String::from_utf8_lossy(reencoded.as_bytes())
                    ));
                }

                match decoded {
                    HostFrame::Handshake => {
                        summary.handshakes_tx += 1;
                        pending_handshakes += 1;
                    }
                    HostFrame::KeyPress { press, hold_ms } => {
                        summary.keypresses += 1;
                        if press.modifiers == Modifiers::SHIFT {
                            summary.shifted_keypresses += 1;
                        }
                        summary.min_hold_ms = Some(
                            summary
                                .min_hold_ms
                                .map_or(hold_ms, |prev| prev.min(hold_ms)),
                        );
                        summary.max_hold_ms = Some(
                            summary
                                .max_hold_ms
                                .map_or(hold_ms, |prev| prev.max(hold_ms)),
                        );
                    }
                    HostFrame::ReleaseAll => {
                        summary.release_alls += 1;
                    }
                }
            }
            Direction::Rx => {
                if pending_handshakes == 0 {
                    return Err(format!(
                        "line {line_no}: unexpected RX {:?} with no pending TX handshake",
                        String::from_utf8_lossy(&wire_bytes)
                    ));
                }
                parse_handshake_reply(&wire_bytes).map_err(|err| {
                    format!(
                        "line {line_no}: RX handshake reply invalid for {:?}: {err}",
                        String::from_utf8_lossy(&wire_bytes)
                    )
                })?;
                pending_handshakes -= 1;
                summary.handshakes_rx += 1;
            }
        }
    }

    if pending_handshakes != 0 {
        return Err(format!(
            "transcript ended with {pending_handshakes} unacknowledged handshake request(s)"
        ));
    }

    Ok(summary)
}

#[test]
fn synthetic_golden_protocol2_transcript_lf_byte_parity() {
    let synthetic_transcript = concat!(
        "# Synthetic Protocol 2 golden transcript (115200 8N1)\n",
        "0.000 TX P\n",
        "0.004 RX A2\n",
        "0.220 TX K:0:30:45\n",
        "0.465 TX K:0:31:52\n",
        "0.710 TX K:2:30:58\n",
        "0.930 TX K:0:32:63\n",
        "1.180 TX K:2:31:67\n",
        "1.410 TX K:0:20:70\n",
        "1.655 TX K:0:8:72\n",
        "1.910 TX K:2:21:75\n",
        "2.140 TX K:0:9:78\n",
        "2.590 TX REL\n",
        "2.810 TX K:0:33:81\n",
        "3.050 TX K:2:32:84\n",
        "3.290 TX K:0:34:88\n",
        "3.560 TX K:2:20:91\n",
        "3.810 TX K:0:35:95\n",
        "4.060 TX K:2:8:99\n",
        "4.320 TX K:0:43:104\n",
        "4.580 TX K:2:58:107\n",
        "4.850 TX K:0:59:110\n",
        "5.100 TX REL\n",
    );

    let summary = verify_transcript(synthetic_transcript.as_bytes())
        .expect("synthetic golden transcript must pass with 100% byte-for-byte parity");

    assert_eq!(summary.handshakes_tx, 1);
    assert_eq!(summary.handshakes_rx, 1);
    assert_eq!(summary.keypresses, 18);
    assert_eq!(summary.shifted_keypresses, 7);
    assert_eq!(summary.release_alls, 2);
    assert_eq!(summary.min_hold_ms, Some(45));
    assert_eq!(summary.max_hold_ms, Some(110));
}

#[test]
fn synthetic_golden_protocol2_transcript_crlf_ack_and_escaped_format() {
    let raw_crlf_ack =
        b"0.000 TX P\n0.003 RX A2\r\n0.215 TX K:0:30:68\n0.450 TX K:2:31:74\n0.700 TX REL\n";
    let summary = verify_transcript(raw_crlf_ack)
        .expect("CRLF handshake reply transcript must verify cleanly");
    assert_eq!(summary.handshakes_tx, 1);
    assert_eq!(summary.handshakes_rx, 1);
    assert_eq!(summary.keypresses, 2);
    assert_eq!(summary.shifted_keypresses, 1);
    assert_eq!(summary.release_alls, 1);

    let escaped_transcript = concat!(
        "[000000ms] TX: P\\n\r\n",
        "[000004ms] RX: A2\\r\\n\r\n",
        "[000230ms] TX: K:0:30:65\\n\r\n",
        "[000490ms] TX: K:2:4:79\\n\r\n",
        "[000720ms] TX: REL\\n\r\n",
    );
    let escaped_summary = verify_transcript(escaped_transcript.as_bytes())
        .expect("escaped transcript format must verify cleanly");
    assert_eq!(escaped_summary.handshakes_tx, 1);
    assert_eq!(escaped_summary.handshakes_rx, 1);
    assert_eq!(escaped_summary.keypresses, 2);
    assert_eq!(escaped_summary.shifted_keypresses, 1);
    assert_eq!(escaped_summary.release_alls, 1);
}

#[test]
fn synthetic_sampler_generated_transcript_round_trips_byte_exact() {
    let mut sampler = DelaySampler::from_seed(0x0025_0025_C0DE_CAFE);
    let mut transcript = Vec::new();
    let mut timestamp_ms: u64 = 0;

    transcript.extend_from_slice(b"0.000 TX ");
    transcript.extend_from_slice(encode_handshake().as_bytes());
    transcript.extend_from_slice(b"0.003 RX A2\n");

    let usages: [u8; 10] = [30, 31, 32, 33, 34, 20, 8, 21, 9, 43];
    for step in 0..24usize {
        let timing = sampler.sample_pair();
        assert!((HOLD_MIN_MS..=HOLD_MAX_MS).contains(&timing.hold_ms));
        timestamp_ms += u64::from(timing.reaction_ms);
        let modifiers = if step % 3 == 0 {
            Modifiers::SHIFT
        } else {
            Modifiers::NONE
        };
        let press = KeyPress {
            key: KeyCode(usages[step % usages.len()]),
            modifiers,
        };
        let frame = encode_keypress(press, timing.hold_ms)
            .expect("sampler hold duration must always be valid in Protocol 2");

        let prefix = format!("{}.{:03} TX ", timestamp_ms / 1000, timestamp_ms % 1000);
        transcript.extend_from_slice(prefix.as_bytes());
        transcript.extend_from_slice(frame.as_bytes());

        if step == 11 {
            timestamp_ms += 200;
            let rel_prefix = format!("{}.{:03} TX ", timestamp_ms / 1000, timestamp_ms % 1000);
            transcript.extend_from_slice(rel_prefix.as_bytes());
            transcript.extend_from_slice(encode_release_all().as_bytes());
        }
    }

    timestamp_ms += 250;
    let end_prefix = format!("{}.{:03} TX ", timestamp_ms / 1000, timestamp_ms % 1000);
    transcript.extend_from_slice(end_prefix.as_bytes());
    transcript.extend_from_slice(encode_release_all().as_bytes());

    let summary = verify_transcript(&transcript)
        .expect("sampler-generated transcript must verify byte-for-byte");
    assert_eq!(summary.handshakes_tx, 1);
    assert_eq!(summary.handshakes_rx, 1);
    assert_eq!(summary.keypresses, 24);
    assert_eq!(summary.shifted_keypresses, 8);
    assert_eq!(summary.release_alls, 2);
}

#[test]
fn synthetic_golden_protocol3_transcript_all_modifiers() {
    let transcript = concat!(
        "# Synthetic Protocol 3 transcript with CTRL/SHIFT/ALT combos\n",
        "0.000 TX P\n",
        "0.003 RX A3\r\n",
        "0.200 TX K:0:30:60\n",
        "0.400 TX K:1:30:60\n",
        "0.600 TX K:2:30:60\n",
        "0.800 TX K:3:30:60\n",
        "1.000 TX K:4:30:60\n",
        "1.200 TX K:5:30:60\n",
        "1.400 TX K:6:30:60\n",
        "1.600 TX K:7:255:1000\n",
        "1.800 TX K:0:226:50\n",
        "2.000 TX REL\n",
    );
    let summary = verify_transcript(transcript.as_bytes())
        .expect("Protocol 3 transcript must verify byte-exact");
    assert_eq!(summary.handshakes_tx, 1);
    assert_eq!(summary.handshakes_rx, 1);
    assert_eq!(summary.keypresses, 9);
    assert_eq!(summary.shifted_keypresses, 1);
    assert_eq!(summary.release_alls, 1);
}

#[test]
fn tampered_transcripts_are_rejected() {
    let invalid_cases: &[(&str, &[u8])] = &[
        ("wrong handshake ack", b"0.000 TX P\n0.004 RX A1\n"),
        ("unprompted rx", b"0.000 RX A2\n"),
        ("unacknowledged handshake", b"0.000 TX P\n"),
        ("unsupported modifier", b"0.000 TX K:8:30:70\n"),
        ("modifier on standalone modifier", b"0.000 TX K:1:226:70\n"),
        ("hold above 1000ms", b"0.000 TX K:0:30:1001\n"),
        ("hold 0ms", b"0.000 TX K:0:30:0\n"),
        ("zero hid usage", b"0.000 TX K:0:0:70\n"),
        ("unknown opcode", b"0.000 TX B:0:30:70\n"),
        ("host crlf violation", b"0.000 TX K:0:30:70\r\n"),
        ("leading zero non-canonical", b"0.000 TX K:0:030:70\n"),
    ];

    for &(label, bytes) in invalid_cases {
        assert!(
            verify_transcript(bytes).is_err(),
            "tampered transcript `{label}` should have been rejected"
        );
    }
}
