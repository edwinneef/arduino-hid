//! Offline integration tests for `SerialDispatcher`, RAII `REL\n` drop safety,
//! urgent preemption, fatal `PortLost` propagation, `NullDispatcher` parity,
//! busy tracking, and wire observer telemetry.
#![forbid(unsafe_code)]

use std::collections::VecDeque;
use std::io;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use arduino_hid::protocol::{HostFrame, decode_host_line, encode_keypress};
use arduino_hid::serial_bridge::{SerialDispatcher, SerialDispatcherConfig, WireEvent};
use arduino_hid::timing::{DelaySampler, REACTION_MIN_MS};
use arduino_hid::{
    Dispatcher, HandshakeVersion, HidError, KeyCode, KeyPress, Modifiers, MonotonicBase,
    NullDispatcher,
};

/// Shared mock transport state inspected by tests after worker transmission.
struct MockTransportState {
    rx_bytes: VecDeque<u8>,
    rx_error_on_empty: Option<io::ErrorKind>,
    tx_log: Vec<u8>,
    flush_count: usize,
    fail_write_after_n: Option<(usize, io::ErrorKind)>,
    write_count: usize,
    /// Optional gate that blocks the Nth write until released by the test.
    gate_write_index: Option<usize>,
    gate_reached: bool,
    gate_released: bool,
    /// Optional canned RX reply injected once `write_count` reaches threshold.
    reply_after_writes: Option<(usize, Vec<u8>)>,
}

impl MockTransportState {
    fn with_rx(reply: &[u8]) -> Self {
        Self {
            rx_bytes: reply.iter().copied().collect(),
            rx_error_on_empty: None,
            tx_log: Vec::new(),
            flush_count: 0,
            fail_write_after_n: None,
            write_count: 0,
            gate_write_index: None,
            gate_reached: false,
            gate_released: false,
            reply_after_writes: None,
        }
    }
}

#[derive(Clone)]
struct MockTransport {
    inner: Arc<(Mutex<MockTransportState>, Condvar)>,
}

impl MockTransport {
    fn with_rx(reply: &[u8]) -> Self {
        Self {
            inner: Arc::new((
                Mutex::new(MockTransportState::with_rx(reply)),
                Condvar::new(),
            )),
        }
    }

    fn silent_timeout() -> Self {
        let mut st = MockTransportState::with_rx(b"");
        st.rx_error_on_empty = Some(io::ErrorKind::TimedOut);
        Self {
            inner: Arc::new((Mutex::new(st), Condvar::new())),
        }
    }

    fn set_reply_after_writes(&self, write_count: usize, reply: &[u8]) {
        let mut st = self.inner.0.lock().expect("lock mock");
        st.reply_after_writes = Some((write_count, reply.to_vec()));
    }

    fn set_fail_write_after(&self, successes_before_fail: usize, kind: io::ErrorKind) {
        let mut st = self.inner.0.lock().expect("lock mock");
        st.fail_write_after_n = Some((successes_before_fail, kind));
    }

    fn arm_write_gate(&self, write_index: usize) {
        let mut st = self.inner.0.lock().expect("lock mock");
        st.gate_write_index = Some(write_index);
        st.gate_reached = false;
        st.gate_released = false;
    }

    fn wait_until_gate_reached(&self, timeout: Duration) -> bool {
        let mut st = self.inner.0.lock().expect("lock mock");
        let start = Instant::now();
        while !st.gate_reached {
            let Some(rem) = timeout.checked_sub(start.elapsed()) else {
                return false;
            };
            let (guard, _) = self.inner.1.wait_timeout(st, rem).expect("condvar wait");
            st = guard;
        }
        true
    }

    fn release_gate(&self) {
        let mut st = self.inner.0.lock().expect("lock mock");
        st.gate_released = true;
        self.inner.1.notify_all();
    }

    fn tx_bytes(&self) -> Vec<u8> {
        self.inner.0.lock().expect("lock mock").tx_log.clone()
    }

    fn tx_lines(&self) -> Vec<Vec<u8>> {
        let bytes = self.tx_bytes();
        let mut lines = Vec::new();
        let mut start = 0usize;
        for (idx, &b) in bytes.iter().enumerate() {
            if b == b'\n' {
                lines.push(bytes[start..=idx].to_vec());
                start = idx + 1;
            }
        }
        if start < bytes.len() {
            lines.push(bytes[start..].to_vec());
        }
        lines
    }

    fn flush_count(&self) -> usize {
        self.inner.0.lock().expect("lock mock").flush_count
    }
}

impl io::Read for MockTransport {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let mut st = self.inner.0.lock().expect("lock mock");
        if st.rx_bytes.is_empty() {
            return match st.rx_error_on_empty {
                Some(kind) => Err(io::Error::from(kind)),
                None => Ok(0),
            };
        }
        let mut n = 0usize;
        while n < buf.len() {
            let Some(byte) = st.rx_bytes.pop_front() else {
                break;
            };
            buf[n] = byte;
            n += 1;
        }
        Ok(n)
    }
}

impl io::Write for MockTransport {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let mut st = self.inner.0.lock().expect("lock mock");
        let idx = st.write_count;

        if st.gate_write_index == Some(idx) {
            st.gate_reached = true;
            self.inner.1.notify_all();
            while !st.gate_released {
                st = self.inner.1.wait(st).expect("gate wait");
            }
        }

        if let Some((limit, kind)) = st.fail_write_after_n
            && idx >= limit
        {
            return Err(io::Error::from(kind));
        }

        st.write_count += 1;
        st.tx_log.extend_from_slice(buf);
        if let Some((threshold, ref reply)) = st.reply_after_writes
            && st.write_count >= threshold
        {
            let bytes = reply.clone();
            st.rx_bytes.extend(bytes);
            st.reply_after_writes = None;
        }
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        let mut st = self.inner.0.lock().expect("lock mock");
        st.flush_count += 1;
        Ok(())
    }
}

fn fast_config(seed: u64) -> SerialDispatcherConfig {
    let mut cfg = SerialDispatcherConfig::new("MOCK");
    cfg.timing_seed = seed;
    cfg.handshake_timeout = Duration::from_millis(250);
    cfg.pace_reaction_delays = false;
    cfg
}

#[test]
fn handshake_accepts_a2_and_a3_lf_and_crlf_and_flushes_rel_on_drop() {
    for (ack, expected_ver) in [
        (b"A2\n".as_slice(), HandshakeVersion::V2),
        (b"A2\r\n".as_slice(), HandshakeVersion::V2),
        (b"A3\n".as_slice(), HandshakeVersion::V3),
        (b"A3\r\n".as_slice(), HandshakeVersion::V3),
    ] {
        let mock = MockTransport::with_rx(ack);
        {
            let dispatcher = SerialDispatcher::from_transport(mock.clone(), fast_config(1))
                .expect("handshake should succeed");
            assert_eq!(dispatcher.protocol_version(), expected_ver);
            assert!(!dispatcher.is_port_lost());
        }
        // Scope exit triggers Drop -> guaranteed REL\n flush before returning.
        assert_eq!(mock.tx_lines(), vec![b"P\n".to_vec(), b"REL\n".to_vec()]);
        assert!(mock.flush_count() >= 2);
    }
}

#[test]
fn handshake_fails_loud_on_bad_reply_timeout_or_disconnect() {
    for bad_reply in [
        b"A1\n".as_slice(),
        b"A4\r\n".as_slice(),
        b"OK\n".as_slice(),
        b"A2".as_slice(),
        b"A3".as_slice(),
    ] {
        let mock = MockTransport::with_rx(bad_reply);
        let res = SerialDispatcher::from_transport(mock, fast_config(2));
        assert!(
            matches!(res, Err(HidError::Protocol(_))),
            "bad reply {bad_reply:?} must fail with Protocol error"
        );
    }

    // Silent device times out.
    let mut cfg = fast_config(3);
    cfg.handshake_timeout = Duration::from_millis(30);
    let silent = MockTransport::silent_timeout();
    let res = SerialDispatcher::from_transport(silent, cfg);
    assert!(matches!(res, Err(HidError::Timeout)));

    // Immediate EOF / closed port surfaces PortLost.
    let closed = MockTransport::with_rx(b"");
    let res = SerialDispatcher::from_transport(closed, fast_config(4));
    assert!(matches!(res, Err(HidError::PortLost)));
}

#[test]
fn keypress_framing_matches_timing_sampler_and_protocol_verbatim() {
    const SEED: u64 = 0xCAFE_BABE_0026;
    let presses = [
        KeyPress::plain(KeyCode(30)), // '1'
        KeyPress {
            key: KeyCode(4), // 'a' + Shift
            modifiers: Modifiers::SHIFT,
        },
        KeyPress::plain(KeyCode(39)), // '0'
    ];

    let mut expected_sampler = DelaySampler::from_seed(SEED);
    let mut expected_lines: Vec<Vec<u8>> = vec![b"P\n".to_vec()];
    for &press in &presses {
        let sample = expected_sampler.sample_pair();
        let frame = encode_keypress(press, sample.hold_ms).expect("valid keypress");
        expected_lines.push(frame.as_bytes().to_vec());
    }
    expected_lines.push(b"REL\n".to_vec());

    let mock = MockTransport::with_rx(b"A2\n");
    {
        let mut dispatcher = SerialDispatcher::from_transport(mock.clone(), fast_config(SEED))
            .expect("handshake ok");
        for &press in &presses {
            dispatcher.dispatch(press).expect("enqueue ok");
        }
        dispatcher
            .wait_idle(Duration::from_secs(2))
            .expect("all keypresses sent");
        let stats = dispatcher.stats();
        assert_eq!(stats.keypresses_sent, 3);
        assert_eq!(stats.keypresses_discarded, 0);
    }

    let lines = mock.tx_lines();
    assert_eq!(lines, expected_lines);
    for line in &lines {
        assert!(decode_host_line(line).is_ok());
    }
}

#[test]
fn release_all_preempts_delayed_and_queued_keypresses_immediately() {
    let mock = MockTransport::with_rx(b"A2\n");
    let mut cfg = SerialDispatcherConfig::new("MOCK");
    cfg.timing_seed = 0x1234;
    cfg.pace_reaction_delays = true; // real >= 130 ms reaction floor

    {
        let mut dispatcher =
            SerialDispatcher::from_transport(mock.clone(), cfg).expect("handshake ok");

        for usage in [30u8, 31, 32, 33] {
            dispatcher
                .dispatch(KeyPress::plain(KeyCode(usage)))
                .expect("enqueue ok");
        }

        let start = Instant::now();
        dispatcher.release_all().expect("urgent REL\\n ok");
        let elapsed = start.elapsed();

        // Preemption must wake immediately and never wait for the >=130 ms
        // reaction delay of the first keypress.
        assert!(
            elapsed < Duration::from_millis(u64::from(REACTION_MIN_MS)),
            "release_all took {elapsed:?}, expected immediate preemption below {REACTION_MIN_MS} ms"
        );

        let stats = dispatcher.stats();
        assert_eq!(stats.keypresses_sent, 0);
        assert_eq!(stats.keypresses_discarded, 4);
        assert_eq!(stats.release_all_sent, 1);
    }

    // Only P\n, urgent REL\n, and Drop REL\n hit the wire; ZERO K:... frames.
    let lines = mock.tx_lines();
    assert_eq!(
        lines,
        vec![b"P\n".to_vec(), b"REL\n".to_vec(), b"REL\n".to_vec()]
    );
}

#[test]
fn release_all_preempts_queued_keypresses_behind_in_flight_write() {
    let mock = MockTransport::with_rx(b"A2\n");
    // Write 0 is P\n (handshake). Gate write 1 (first keypress) deterministically.
    mock.arm_write_gate(1);

    let mut dispatcher =
        SerialDispatcher::from_transport(mock.clone(), fast_config(99)).expect("handshake ok");

    // Enqueue 5 keypresses; worker blocks inside write 1 (key 30) while keys
    // 31..=34 sit buffered in the bounded queue.
    for usage in 30u8..=34 {
        dispatcher
            .dispatch(KeyPress::plain(KeyCode(usage)))
            .expect("enqueue ok");
    }
    assert!(
        mock.wait_until_gate_reached(Duration::from_secs(2)),
        "worker never reached write gate"
    );

    // Release the gate from a helper thread slightly after release_all() sets
    // the urgent flag, proving keys 31..=34 are discarded before hitting wire.
    let releaser_mock = mock.clone();
    let releaser = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(10));
        releaser_mock.release_gate();
    });

    dispatcher.release_all().expect("preemptive release_all ok");
    releaser.join().expect("releaser joined");

    let stats = dispatcher.stats();
    assert_eq!(stats.keypresses_sent, 1);
    assert_eq!(stats.keypresses_discarded, 4);
    assert_eq!(stats.release_all_sent, 1);

    drop(dispatcher);

    let decoded: Vec<HostFrame> = mock
        .tx_lines()
        .iter()
        .map(|l| decode_host_line(l).expect("valid frame"))
        .collect();
    assert_eq!(decoded.len(), 4);
    assert_eq!(decoded[0], HostFrame::Handshake);
    assert!(matches!(
        decoded[1],
        HostFrame::KeyPress {
            press: KeyPress {
                key: KeyCode(30),
                ..
            },
            ..
        }
    ));
    assert_eq!(decoded[2], HostFrame::ReleaseAll);
    assert_eq!(decoded[3], HostFrame::ReleaseAll);
}

#[test]
fn drop_flushes_release_all_across_simulated_panic_unwind() {
    let mock = MockTransport::with_rx(b"A2\n");
    let mut cfg = SerialDispatcherConfig::new("MOCK");
    cfg.pace_reaction_delays = true;

    let outcome = catch_unwind(AssertUnwindSafe(|| {
        let mut dispatcher =
            SerialDispatcher::from_transport(mock.clone(), cfg).expect("handshake ok");
        dispatcher
            .dispatch(KeyPress::plain(KeyCode(30)))
            .expect("enqueue ok");
        panic!("simulated fatal bug in caller loop");
    }));
    assert!(outcome.is_err(), "panic must unwind");

    // RAII Drop must have flushed REL\n and discarded the delayed keypress.
    let lines = mock.tx_lines();
    assert_eq!(lines, vec![b"P\n".to_vec(), b"REL\n".to_vec()]);
}

#[test]
fn serial_port_disconnect_propagates_fatal_port_lost() {
    let mock = MockTransport::with_rx(b"A2\n");
    // Write 0 is P\n (handshake succeeds); write 1 fails with BrokenPipe.
    mock.set_fail_write_after(1, io::ErrorKind::BrokenPipe);

    let mut dispatcher =
        SerialDispatcher::from_transport(mock.clone(), fast_config(7)).expect("handshake ok");

    dispatcher
        .dispatch(KeyPress::plain(KeyCode(30)))
        .expect("enqueue ok");

    let wait_err = dispatcher
        .wait_idle(Duration::from_secs(2))
        .expect_err("port loss must surface");
    assert_eq!(wait_err, HidError::PortLost);
    assert!(wait_err.is_fatal());
    assert!(dispatcher.is_port_lost());

    // Subsequent calls fail fast with fatal PortLost.
    assert_eq!(
        dispatcher.dispatch(KeyPress::plain(KeyCode(31))),
        Err(HidError::PortLost)
    );
    assert_eq!(dispatcher.release_all(), Err(HidError::PortLost));
    drop(dispatcher); // must not hang or panic when port is already lost
}

#[test]
fn invalid_keypress_rejected_synchronously_without_poisoning_bridge() {
    let mock = MockTransport::with_rx(b"A2\n");
    {
        let mut dispatcher =
            SerialDispatcher::from_transport(mock.clone(), fast_config(11)).expect("handshake ok");

        let bad_mod = KeyPress {
            key: KeyCode(30),
            modifiers: Modifiers::CTRL,
        };
        let err = dispatcher
            .dispatch(bad_mod)
            .expect_err("Ctrl unsupported by Protocol 2");
        assert!(matches!(err, HidError::Protocol(_)));
        assert!(!err.is_fatal());

        let zero_usage = KeyPress::plain(KeyCode(0));
        assert!(matches!(
            dispatcher.dispatch(zero_usage),
            Err(HidError::Protocol(_))
        ));

        // Bridge remains healthy for subsequent valid keypresses.
        dispatcher
            .dispatch(KeyPress::plain(KeyCode(30)))
            .expect("valid press succeeds");
        dispatcher
            .wait_idle(Duration::from_secs(2))
            .expect("valid press sent");
        assert_eq!(dispatcher.stats().keypresses_sent, 1);
    }
    assert_eq!(mock.tx_lines().len(), 3); // P\n, K:..., REL\n
}

#[test]
fn a3_dispatches_all_modifiers_and_a2_rejects_ctrl_alt_without_wire_write() {
    // A2 rejects CTRL, ALT, and combos synchronously without hitting the wire.
    let a2_mock = MockTransport::with_rx(b"A2\n");
    {
        let mut d =
            SerialDispatcher::from_transport(a2_mock.clone(), fast_config(21)).expect("A2 ok");
        assert_eq!(d.protocol_version(), HandshakeVersion::V2);
        for mods in [
            Modifiers::CTRL,
            Modifiers::ALT,
            Modifiers::CTRL.with(Modifiers::SHIFT),
            Modifiers::CTRL.with(Modifiers::ALT),
            Modifiers::SHIFT.with(Modifiers::ALT),
            Modifiers::CTRL.with(Modifiers::SHIFT).with(Modifiers::ALT),
        ] {
            let err = d
                .dispatch(KeyPress::new(KeyCode(30), mods))
                .expect_err("A2 must reject CTRL/ALT/combos");
            assert!(matches!(err, HidError::Protocol(_)));
        }
        d.dispatch(KeyPress::new(KeyCode(30), Modifiers::SHIFT))
            .expect("A2 still accepts SHIFT");
        d.wait_idle(Duration::from_secs(2)).expect("shift sent");
    }
    assert_eq!(a2_mock.tx_lines().len(), 3); // P\n, K:2:30:..., REL\n

    // A3 accepts all 0..=7 modifier bitmasks and rejects standalone modifier + mod != 0.
    let a3_mock = MockTransport::with_rx(b"A3\n");
    {
        let mut d =
            SerialDispatcher::from_transport(a3_mock.clone(), fast_config(22)).expect("A3 ok");
        assert_eq!(d.protocol_version(), HandshakeVersion::V3);
        let err = d
            .dispatch(KeyPress::new(KeyCode(226), Modifiers::CTRL))
            .expect_err("modifier + standalone modifier usage must fail");
        assert!(matches!(err, HidError::Protocol(_)));
        for mods in [
            Modifiers::NONE,
            Modifiers::CTRL,
            Modifiers::SHIFT,
            Modifiers::CTRL.with(Modifiers::SHIFT),
            Modifiers::ALT,
            Modifiers::CTRL.with(Modifiers::ALT),
            Modifiers::SHIFT.with(Modifiers::ALT),
            Modifiers::CTRL.with(Modifiers::SHIFT).with(Modifiers::ALT),
        ] {
            d.dispatch(KeyPress::new(KeyCode(30), mods))
                .expect("A3 accepts all 0..=7");
        }
        d.wait_idle(Duration::from_secs(2)).expect("all 8 sent");
    }
    let lines = a3_mock.tx_lines();
    assert_eq!(lines.len(), 10); // P\n + 8 K:... + REL\n
    for (expected_mod, line) in lines[1..9].iter().enumerate() {
        let decoded = decode_host_line(line).expect("valid A3 frame");
        assert!(matches!(
            decoded,
            HostFrame::KeyPress { press, .. } if press.modifiers.bits() as usize == expected_mod
        ));
    }
}

#[test]
fn null_dispatcher_and_serial_dispatcher_share_trait_parity() {
    fn drive_sequence(dispatcher: &mut dyn Dispatcher) -> Result<(), HidError> {
        dispatcher.dispatch(KeyPress::plain(KeyCode(30)))?;
        dispatcher.dispatch(KeyPress {
            key: KeyCode(31),
            modifiers: Modifiers::SHIFT,
        })?;
        dispatcher.release_all()?;
        Ok(())
    }

    let mut null = NullDispatcher::new();
    drive_sequence(&mut null).expect("null dispatcher ok");
    assert_eq!(null.dispatched().len(), 2);
    assert_eq!(null.release_all_calls(), 1);

    let mock = MockTransport::with_rx(b"A2\n");
    let mut serial =
        SerialDispatcher::from_transport(mock.clone(), fast_config(42)).expect("handshake ok");
    drive_sequence(&mut serial).expect("serial dispatcher ok");
    assert_eq!(serial.stats().release_all_sent, 1);
    drop(serial);
    assert_eq!(mock.tx_lines().last(), Some(&b"REL\n".to_vec()));
}

#[test]
fn monotonic_reaction_pacing_obeys_floor_and_bounded_queue_never_blocks_caller() {
    // 1. Verify reaction-delay pacing respects the >= 130 ms floor.
    let mock = MockTransport::with_rx(b"A2\n");
    let mut cfg = SerialDispatcherConfig::new("MOCK");
    cfg.timing_seed = 0x0026_0001;
    cfg.pace_reaction_delays = true;
    {
        let mut dispatcher =
            SerialDispatcher::from_transport(mock.clone(), cfg).expect("handshake ok");
        let start = Instant::now();
        dispatcher
            .dispatch(KeyPress::plain(KeyCode(30)))
            .expect("enqueue ok");
        dispatcher
            .wait_idle(Duration::from_secs(2))
            .expect("paced keypress sent");
        let elapsed = start.elapsed();
        assert!(
            elapsed >= Duration::from_millis(u64::from(REACTION_MIN_MS).saturating_sub(15)),
            "expected humanized reaction delay near/above {REACTION_MIN_MS} ms, got {elapsed:?}"
        );
        assert_eq!(dispatcher.stats().keypresses_sent, 1);
    }

    // 2. Verify bounded queue returns non-fatal Timeout immediately when full
    //    instead of blocking the caller thread.
    let gated = MockTransport::with_rx(b"A2\n");
    gated.arm_write_gate(1);
    let mut small_cfg = fast_config(13);
    small_cfg.queue_capacity = 1;
    let mut dispatcher =
        SerialDispatcher::from_transport(gated.clone(), small_cfg).expect("handshake ok");

    // Key 1 enters the gated write on the worker thread.
    dispatcher
        .dispatch(KeyPress::plain(KeyCode(30)))
        .expect("key 1 ok");
    assert!(gated.wait_until_gate_reached(Duration::from_secs(2)));

    // Key 2 fills the capacity-1 queue.
    dispatcher
        .dispatch(KeyPress::plain(KeyCode(31)))
        .expect("key 2 fills queue");

    // Key 3 must fail non-blocking with Timeout (never stall caller loop).
    let start = Instant::now();
    let full_err = dispatcher
        .dispatch(KeyPress::plain(KeyCode(32)))
        .expect_err("full queue must fail non-blocking");
    assert_eq!(full_err, HidError::Timeout);
    assert!(!full_err.is_fatal());
    assert!(start.elapsed() < Duration::from_millis(50));

    gated.release_gate();
    dispatcher
        .wait_idle(Duration::from_secs(2))
        .expect("drain ok");
    drop(dispatcher);
}

#[test]
fn is_busy_tracks_in_flight_reaction_wait_hold_window_and_release_all() {
    const SEED: u64 = 0x574F_5742_4F54_9999;
    let expected_hold_ms = DelaySampler::from_seed(SEED).sample_pair().hold_ms;

    // 1. Paced press stays busy during reaction wait and hold window, then clears.
    let mock = MockTransport::with_rx(b"A2\n");
    let mut cfg = SerialDispatcherConfig::new("MOCK");
    cfg.timing_seed = SEED;
    cfg.pace_reaction_delays = true;
    let mut dispatcher = SerialDispatcher::from_transport(mock, cfg).expect("handshake ok");
    assert!(!dispatcher.is_busy(), "fresh dispatcher must start idle");

    dispatcher
        .dispatch(KeyPress::plain(KeyCode(30)))
        .expect("enqueue ok");
    assert!(
        dispatcher.is_busy(),
        "dispatcher must report busy immediately while awaiting reaction delay"
    );

    dispatcher
        .wait_idle(Duration::from_secs(2))
        .expect("paced press finishes transmitting");
    let tx_at = dispatcher.stats().last_tx_at;
    assert!(
        dispatcher.is_busy_at(tx_at),
        "dispatcher must remain busy during post-TX key-hold window"
    );
    let mid_hold = tx_at.saturating_add(Duration::from_millis(u64::from(expected_hold_ms) / 2));
    assert!(
        dispatcher.is_busy_at(mid_hold),
        "dispatcher must remain busy mid-hold"
    );
    let after_hold = tx_at.saturating_add(Duration::from_millis(u64::from(expected_hold_ms)));
    assert!(
        !dispatcher.is_busy_at(after_hold),
        "dispatcher must clear once hold_ms has elapsed"
    );

    // 2. Urgent release_all preempts an in-flight delay and clears busy immediately.
    dispatcher
        .dispatch(KeyPress::plain(KeyCode(31)))
        .expect("enqueue second key");
    assert!(dispatcher.is_busy());
    dispatcher.release_all().expect("release_all ok");
    assert!(
        !dispatcher.is_busy(),
        "release_all must clear busy state immediately after preemption"
    );
    drop(dispatcher);
}

#[test]
fn handshake_retries_ping_when_initial_probe_times_out() {
    let mock = MockTransport::silent_timeout();
    mock.set_reply_after_writes(2, b"A2\r\n");
    let mut cfg = fast_config(14);
    cfg.handshake_timeout = Duration::from_millis(900);
    let dispatcher = SerialDispatcher::from_transport(mock.clone(), cfg)
        .expect("re-ping handshake should recover after initial timeout");
    assert!(!dispatcher.is_port_lost());
    drop(dispatcher);
    assert_eq!(
        mock.tx_lines(),
        vec![b"P\n".to_vec(), b"P\n".to_vec(), b"REL\n".to_vec()]
    );
}

#[test]
#[ignore = "opens physical Arduino COM port; sends only P/REL (zero keypresses)"]
fn live_com_port_handshake_and_release_all_only() {
    let port = std::env::var("ARDUINO_HID_LIVE_PORT").unwrap_or_else(|_| "COM5".to_owned());
    let dispatcher =
        SerialDispatcher::open(SerialDispatcherConfig::new(port)).expect("live COM handshake");
    assert!(!dispatcher.is_port_lost());
    drop(dispatcher);
}

#[test]
fn wire_observer_reports_keypress_discard_and_release_all() {
    let mock = MockTransport::with_rx(b"A2\n");
    let events: Arc<Mutex<Vec<WireEvent>>> = Arc::new(Mutex::new(Vec::new()));
    let events_tx = Arc::clone(&events);
    let mut cfg = fast_config(42);
    cfg.pace_reaction_delays = false;

    let mut dispatcher = SerialDispatcher::from_transport_with_observer(
        mock.clone(),
        cfg,
        MonotonicBase::start(),
        Some(Box::new(move |ev| {
            events_tx.lock().expect("events").push(ev);
        })),
    )
    .expect("handshake ok");

    dispatcher
        .dispatch(KeyPress::plain(KeyCode(30)))
        .expect("dispatch ok");
    dispatcher
        .wait_idle(Duration::from_secs(2))
        .expect("wait_idle");
    dispatcher.release_all().expect("release_all");
    drop(dispatcher);

    let log = events.lock().expect("events").clone();
    assert!(
        log.iter().any(
            |ev| matches!(ev, WireEvent::KeyPressSent { press, .. } if press.key == KeyCode(30))
        ),
        "expected KeyPressSent for key 30 in {log:?}"
    );
    assert!(
        log.iter()
            .any(|ev| matches!(ev, WireEvent::ReleaseAll { ok: true, .. })),
        "expected ReleaseAll(ok=true) in {log:?}"
    );

    // Also verify KeyPressesDiscarded is emitted when release_all preempts a paced keypress.
    let mock2 = MockTransport::with_rx(b"A2\n");
    let discard_events: Arc<Mutex<Vec<WireEvent>>> = Arc::new(Mutex::new(Vec::new()));
    let discard_tx = Arc::clone(&discard_events);
    let mut paced_cfg = fast_config(43);
    paced_cfg.pace_reaction_delays = true;

    let mut paced = SerialDispatcher::from_transport_with_observer(
        mock2,
        paced_cfg,
        MonotonicBase::start(),
        Some(Box::new(move |ev| {
            discard_tx.lock().expect("discard events").push(ev);
        })),
    )
    .expect("handshake ok");
    paced
        .dispatch(KeyPress::plain(KeyCode(31)))
        .expect("enqueue ok");
    paced.release_all().expect("preempt release_all");
    drop(paced);

    let discard_log = discard_events.lock().expect("discard events");
    assert!(
        discard_log
            .iter()
            .any(|ev| matches!(ev, WireEvent::KeyPressesDiscarded { count: 1, .. })),
        "expected KeyPressesDiscarded(count=1) in {discard_log:?}"
    );

    // Also verify KeyPressFailed is emitted when serial write returns an error.
    let mock3 = MockTransport::with_rx(b"A2\n");
    let fail_events: Arc<Mutex<Vec<WireEvent>>> = Arc::new(Mutex::new(Vec::new()));
    let fail_tx = Arc::clone(&fail_events);
    let mut fail_cfg = fast_config(44);
    fail_cfg.pace_reaction_delays = false;

    let mut failing = SerialDispatcher::from_transport_with_observer(
        mock3.clone(),
        fail_cfg,
        MonotonicBase::start(),
        Some(Box::new(move |ev| {
            fail_tx.lock().expect("fail events").push(ev);
        })),
    )
    .expect("handshake ok");
    mock3.set_fail_write_after(1, io::ErrorKind::BrokenPipe);
    failing
        .dispatch(KeyPress::plain(KeyCode(32)))
        .expect("enqueue ok");
    let _ = failing.wait_idle(Duration::from_secs(2));
    drop(failing);

    let fail_log = fail_events.lock().expect("fail events");
    assert!(
        fail_log.iter().any(
            |ev| matches!(ev, WireEvent::KeyPressFailed { press, .. } if press.key == KeyCode(32))
        ),
        "expected KeyPressFailed for key 32 in {fail_log:?}"
    );
}
