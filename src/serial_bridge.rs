//! Dedicated-thread Arduino [`SerialDispatcher`] with urgent `REL\n`
//! preemption and unbypassable RAII `Drop` release safety.
//!
//! Architecture:
//! - One dedicated OS thread named `"arduino-serial"` owns the serial
//!   transport (`115200 8N1`). Callers never block on serial writes.
//! - Normal keypresses flow through a bounded `VecDeque` inside the shared
//!   control state, protected by a single `Mutex` + `Condvar`.
//! - `release_all()` sets an `Arc<AtomicBool>` high-priority flag, wakes the
//!   worker's `Condvar`, aborts any in-flight reaction-delay wait, discards
//!   all queued keypresses, and synchronously flushes `REL\n` before
//!   returning.
//! - `Drop` guarantees `REL\n` flush (unless the port is already lost) and
//!   joins the worker thread cleanly, including across panic unwinds, without
//!   ever calling `process::exit`.
//! - Startup runs the Protocol 2 handshake (`P\n` -> `A2\n` / `A2\r\n`) and
//!   fails loud on timeout or mismatch.
//! - Keypress pacing applies [`DelaySampler`] monotonically relative to a
//!   captured [`MonotonicBase`] (no wall-clock drift).

use std::collections::VecDeque;
use std::io;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use serialport::{DataBits, FlowControl, Parity, StopBits};

use crate::protocol::{
    BAUD_RATE, HandshakeVersion, MIN_HOLD_MS, ProtocolError, encode_handshake, encode_keypress_for,
    encode_release_all, parse_handshake_version,
};
use crate::timing::{DelaySampler, TimingConfig};
use crate::{Dispatcher, HidError, KeyPress, MonotonicBase, MonotonicTimestamp};

/// Maximum handshake reply line length accepted before failing loud.
const MAX_HANDSHAKE_REPLY_BYTES: usize = 32;

/// Default bounded command queue capacity between callers and the serial worker.
pub const DEFAULT_QUEUE_CAPACITY: usize = 16;

/// Default startup Protocol 2 handshake timeout.
pub const DEFAULT_HANDSHAKE_TIMEOUT: Duration = Duration::from_millis(1_500);

/// Default per-call serial port I/O timeout.
pub const DEFAULT_IO_TIMEOUT: Duration = Duration::from_millis(250);

/// Default deterministic seed used if the caller does not supply one.
pub const DEFAULT_TIMING_SEED: u64 = 0x574F_5742_4F54_0026;

/// Poll slice used when retrying transient `WouldBlock` reads during handshake.
const HANDSHAKE_RETRY_SLEEP: Duration = Duration::from_millis(2);

/// Settle delay after asserting DTR on ATmega32U4 USB CDC (Arduino Leonardo)
/// so `SET_CONTROL_LINE_STATE` reaches the MCU before sending `P\n`.
const LEONARDO_DTR_SETTLE: Duration = Duration::from_millis(50);

/// Re-send `P\n` at this cadence if zero reply bytes have arrived yet.
const HANDSHAKE_REPING_INTERVAL: Duration = Duration::from_millis(300);

/// Windows Win32 error codes indicating USB/COM device removal or disconnect.
#[cfg(windows)]
const WIN32_PORT_LOST_CODES: &[i32] = &[
    22,   // ERROR_BAD_COMMAND (common on USB CDC unplug)
    31,   // ERROR_GEN_FAILURE
    995,  // ERROR_OPERATION_ABORTED
    1167, // ERROR_DEVICE_NOT_CONNECTED
    1617, // ERROR_DEVICE_REMOVED
];

/// Opens a physical USB-serial Arduino port configured strictly for Protocol 2
/// (`115200 8N1`, no flow control).
fn open_serial_port(
    port_name: &str,
    io_timeout: Duration,
) -> Result<Box<dyn serialport::SerialPort>, HidError> {
    let mut port = serialport::new(port_name, BAUD_RATE)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .flow_control(FlowControl::None)
        .dtr_on_open(true)
        .timeout(io_timeout)
        .open()
        .map_err(classify_serialport_error)?;
    // ATmega32U4 USB CDC (Arduino Leonardo / Pro Micro) drops outgoing
    // Serial writes until the host asserts DTR = true.
    port.write_data_terminal_ready(true)
        .map_err(classify_serialport_error)?;
    let _ = port.write_request_to_send(true);
    thread::sleep(LEONARDO_DTR_SETTLE);
    let _ = port.clear(serialport::ClearBuffer::All);
    Ok(port)
}

/// Configuration for [`SerialDispatcher`].
#[derive(Debug, Clone, PartialEq)]
pub struct SerialDispatcherConfig {
    /// Serial port path (used by [`SerialDispatcher::open`], e.g. `"COM3"`).
    pub port_name: String,
    /// Bounded queue size between callers and the serial worker thread.
    /// Values `< 1` are clamped to `1`.
    pub queue_capacity: usize,
    /// Startup Protocol 2 handshake (`P\n` -> `A2`) deadline.
    pub handshake_timeout: Duration,
    /// Per-operation serial read/write timeout.
    pub io_timeout: Duration,
    /// Seed for the humanized [`DelaySampler`].
    pub timing_seed: u64,
    /// Humanized reaction-delay and key-hold curve parameters.
    pub timing: TimingConfig,
    /// When `true` (production default), the worker waits for the sampled
    /// humanized reaction delay monotonically before writing each keypress.
    /// Set `false` only in fast offline tests that verify wire framing / hold
    /// durations without sleeping hundreds of milliseconds.
    pub pace_reaction_delays: bool,
}

impl SerialDispatcherConfig {
    /// Production defaults for `port_name`.
    #[must_use]
    pub fn new(port_name: impl Into<String>) -> Self {
        Self {
            port_name: port_name.into(),
            queue_capacity: DEFAULT_QUEUE_CAPACITY,
            handshake_timeout: DEFAULT_HANDSHAKE_TIMEOUT,
            io_timeout: DEFAULT_IO_TIMEOUT,
            timing_seed: DEFAULT_TIMING_SEED,
            timing: TimingConfig::default(),
            pace_reaction_delays: true,
        }
    }
}

/// Fixed-size wire telemetry event emitted from the serial worker thread
/// without allocating or blocking the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireEvent {
    /// A `K:<mod>:<usage>:<ms>\n` frame was written and flushed.
    KeyPressSent {
        tx_at: MonotonicTimestamp,
        enqueued_at: MonotonicTimestamp,
        press: KeyPress,
        reaction_ms: u32,
        hold_ms: u16,
    },
    /// Writing a `K:...` frame returned an error.
    KeyPressFailed {
        tx_at: MonotonicTimestamp,
        press: KeyPress,
    },
    /// Pending or delayed keypresses were discarded by `release_all` or shutdown.
    KeyPressesDiscarded { at: MonotonicTimestamp, count: u64 },
    /// A `REL\n` frame was attempted.
    ReleaseAll { tx_at: MonotonicTimestamp, ok: bool },
}

/// Non-blocking callback invoked by [`SerialDispatcher`] when wire events occur.
pub type WireObserver = Box<dyn Fn(WireEvent) + Send + 'static>;

/// Snapshot of monotonic dispatch diagnostics (for tests and telemetry logs).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BridgeStats {
    /// Total `K:...` frames successfully written and flushed.
    pub keypresses_sent: u64,
    /// Total queued or delayed keypresses discarded due to `release_all` or shutdown.
    pub keypresses_discarded: u64,
    /// Total `REL\n` frames successfully written and flushed.
    pub release_all_sent: u64,
    /// Monotonic timestamp of the most recent transmitted frame.
    pub last_tx_at: MonotonicTimestamp,
}

/// Mutable state coordinated under `SharedControl::state`.
#[derive(Debug)]
struct ControlState {
    /// Bounded FIFO queue of pending keypresses awaiting pacing/transmission.
    queue: VecDeque<(KeyPress, MonotonicTimestamp)>,
    /// Maximum number of queued keypresses allowed in `queue`.
    queue_capacity: usize,
    /// Requested `release_all` generation.
    requested_release_gen: u64,
    /// Highest `release_all` generation processed by the worker.
    completed_release_gen: u64,
    /// Result of the most recent `release_all` flush.
    last_release_result: Result<(), HidError>,
    /// True once `Drop` requests shutdown.
    shutdown: bool,
    /// True once the worker thread has terminated.
    worker_exited: bool,
    /// Most recent error observed by the worker.
    last_error: Option<HidError>,
    /// Number of queued/in-flight keypresses awaiting completion.
    in_flight_keypresses: usize,
    /// Monotonic runtime counters.
    stats: BridgeStats,
}

impl ControlState {
    fn new(queue_capacity: usize) -> Self {
        Self {
            queue: VecDeque::with_capacity(queue_capacity),
            queue_capacity,
            requested_release_gen: 0,
            completed_release_gen: 0,
            last_release_result: Ok(()),
            shutdown: false,
            worker_exited: false,
            last_error: None,
            in_flight_keypresses: 0,
            stats: BridgeStats::default(),
        }
    }
}

/// Lock-free urgent flags paired with condition variables for instant wakeup
/// and synchronous `release_all()` completion.
struct SharedControl {
    /// High-priority flag checked before every queue pop and during delay waits.
    release_all_urgent: AtomicBool,
    /// Sticky fatal flag set once the serial port disconnects.
    port_lost: AtomicBool,
    /// Lock-free mirror of `ControlState::in_flight_keypresses` for `is_busy_at()`.
    in_flight_count: AtomicUsize,
    /// Monotonic microsecond deadline until active key hold completes (`0` when idle).
    busy_until_us: AtomicU64,
    state: Mutex<ControlState>,
    wake_cv: Condvar,
    done_cv: Condvar,
}

impl SharedControl {
    fn new(queue_capacity: usize) -> Self {
        Self {
            release_all_urgent: AtomicBool::new(false),
            port_lost: AtomicBool::new(false),
            in_flight_count: AtomicUsize::new(0),
            busy_until_us: AtomicU64::new(0),
            state: Mutex::new(ControlState::new(queue_capacity)),
            wake_cv: Condvar::new(),
            done_cv: Condvar::new(),
        }
    }

    fn lock_state(&self) -> std::sync::MutexGuard<'_, ControlState> {
        self.state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }
}

/// Ensures callers waiting on `done_cv` never deadlock even if the transport
/// panics inside the worker thread.
struct WorkerExitGuard {
    control: Arc<SharedControl>,
}

impl Drop for WorkerExitGuard {
    fn drop(&mut self) {
        self.control.busy_until_us.store(0, Ordering::Release);
        let mut st = self.control.lock_state();
        st.worker_exited = true;
        st.queue.clear();
        st.in_flight_keypresses = 0;
        self.control.in_flight_count.store(0, Ordering::Release);
        self.control.done_cv.notify_all();
    }
}

/// Dedicated-thread Arduino [`Dispatcher`] implementing Protocol 2 with
/// urgent `REL\n` preemption and RAII `Drop` release safety.
pub struct SerialDispatcher {
    control: Arc<SharedControl>,
    monotonic_base: MonotonicBase,
    protocol_version: HandshakeVersion,
    worker: Option<JoinHandle<()>>,
}

impl SerialDispatcher {
    /// Opens the physical Arduino serial port (`115200 8N1`), performs the
    /// Protocol 2 handshake (`P\n` -> `A2`), and spawns the dedicated
    /// `"arduino-serial"` OS thread.
    pub fn open(config: SerialDispatcherConfig) -> Result<Self, HidError> {
        Self::open_with_observer(config, MonotonicBase::start(), None)
    }

    /// Opens the physical Arduino serial port (`115200 8N1`) anchored to
    /// `monotonic_base`, performs the Protocol 2 handshake, and forwards
    /// non-blocking wire telemetry events to `observer`.
    pub fn open_with_observer(
        config: SerialDispatcherConfig,
        monotonic_base: MonotonicBase,
        observer: Option<WireObserver>,
    ) -> Result<Self, HidError> {
        let transport = open_serial_port(&config.port_name, config.io_timeout)?;
        Self::from_transport_with_observer(transport, config, monotonic_base, observer)
    }

    /// Builds a [`SerialDispatcher`] over an arbitrary byte transport using a
    /// fresh [`MonotonicBase`]. Performs the Protocol 2 handshake before
    /// spawning the worker thread.
    pub fn from_transport(
        transport: impl io::Read + io::Write + Send + 'static,
        config: SerialDispatcherConfig,
    ) -> Result<Self, HidError> {
        Self::from_transport_with_base(transport, config, MonotonicBase::start())
    }

    /// Builds a [`SerialDispatcher`] over an arbitrary byte transport tied
    /// to a caller-supplied [`MonotonicBase`].
    pub fn from_transport_with_base(
        transport: impl io::Read + io::Write + Send + 'static,
        config: SerialDispatcherConfig,
        monotonic_base: MonotonicBase,
    ) -> Result<Self, HidError> {
        Self::from_transport_with_observer(transport, config, monotonic_base, None)
    }

    /// Builds a [`SerialDispatcher`] over an arbitrary byte transport tied
    /// to a caller-supplied [`MonotonicBase`], forwarding non-blocking wire
    /// telemetry events to `observer`.
    pub fn from_transport_with_observer(
        mut transport: impl io::Read + io::Write + Send + 'static,
        config: SerialDispatcherConfig,
        monotonic_base: MonotonicBase,
        observer: Option<WireObserver>,
    ) -> Result<Self, HidError> {
        let protocol_version =
            perform_handshake(&mut transport, config.handshake_timeout, monotonic_base)?;

        let queue_cap = config.queue_capacity.max(1);
        let control = Arc::new(SharedControl::new(queue_cap));
        let worker_control = Arc::clone(&control);
        let sampler = DelaySampler::from_config(config.timing_seed, config.timing);
        let pace_reaction_delays = config.pace_reaction_delays;

        let handle = thread::Builder::new()
            .name("arduino-serial".to_owned())
            .spawn(move || {
                run_worker(
                    transport,
                    worker_control,
                    monotonic_base,
                    protocol_version,
                    sampler,
                    pace_reaction_delays,
                    observer,
                );
            })
            .map_err(|err| HidError::Io(err.kind()))?;

        Ok(Self {
            control,
            monotonic_base,
            protocol_version,
            worker: Some(handle),
        })
    }

    /// Enqueues one key press for humanized pacing and transmission.
    ///
    /// Never blocks on serial I/O; returns `Err(HidError::Timeout)` immediately
    /// if the bounded queue is full, `Err(HidError::Protocol(_))` for invalid
    /// key/modifier fields, or `Err(HidError::PortLost)` if the port has failed.
    pub fn dispatch(&mut self, press: KeyPress) -> Result<(), HidError> {
        if self.control.port_lost.load(Ordering::Acquire) {
            return Err(HidError::PortLost);
        }

        // Validate key/modifier constraints synchronously against the negotiated
        // board handshake version (A2 allows {0, 2}; A3 allows 0..=7).
        let _ = encode_keypress_for(self.protocol_version, press, MIN_HOLD_MS)
            .map_err(HidError::from)?;

        let enqueued_at = self.monotonic_base.now();
        let mut st = self.control.lock_state();
        if self.control.port_lost.load(Ordering::Acquire) || st.worker_exited || st.shutdown {
            return Err(HidError::PortLost);
        }
        if st.queue.len() >= st.queue_capacity {
            return Err(HidError::Timeout);
        }

        st.queue.push_back((press, enqueued_at));
        st.in_flight_keypresses = st.in_flight_keypresses.saturating_add(1);
        self.control
            .in_flight_count
            .store(st.in_flight_keypresses, Ordering::Release);
        self.control.wake_cv.notify_one();
        Ok(())
    }

    /// Immediately preempts any delayed or queued keypresses, discards them,
    /// and synchronously flushes `REL\n` to the device before returning.
    pub fn release_all(&mut self) -> Result<(), HidError> {
        if self.control.port_lost.load(Ordering::Acquire) {
            return Err(HidError::PortLost);
        }

        self.control
            .release_all_urgent
            .store(true, Ordering::Release);

        let mut st = self.control.lock_state();
        if st.worker_exited {
            return Err(st.last_error.unwrap_or(HidError::PortLost));
        }

        st.requested_release_gen = st.requested_release_gen.saturating_add(1);
        let target_gen = st.requested_release_gen;
        self.control.wake_cv.notify_all();

        while st.completed_release_gen < target_gen && !st.worker_exited {
            st = self
                .control
                .done_cv
                .wait(st)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }

        if st.completed_release_gen >= target_gen {
            st.last_release_result
        } else {
            Err(st.last_error.unwrap_or(HidError::PortLost))
        }
    }

    /// Returns the Arduino protocol version negotiated at handshake (`V2` or `V3`).
    #[must_use]
    pub const fn protocol_version(&self) -> HandshakeVersion {
        self.protocol_version
    }

    /// Returns `true` once the worker has observed a fatal serial port loss.
    #[must_use]
    pub fn is_port_lost(&self) -> bool {
        self.control.port_lost.load(Ordering::Acquire)
    }

    /// Returns `true` while any keypress is queued/awaiting reaction delay OR within
    /// the post-transmission key-hold window at monotonic timestamp `now`.
    #[must_use]
    pub fn is_busy_at(&self, now: MonotonicTimestamp) -> bool {
        if self.control.in_flight_count.load(Ordering::Acquire) > 0 {
            return true;
        }
        let until_us = self.control.busy_until_us.load(Ordering::Acquire);
        until_us > 0 && now.as_micros() < until_us
    }

    /// Returns `true` while any keypress is queued/awaiting reaction delay OR within
    /// its active hold window against this dispatcher's [`MonotonicBase`].
    #[must_use]
    pub fn is_busy(&self) -> bool {
        self.is_busy_at(self.monotonic_base.now())
    }

    /// Returns a copy of the monotonic bridge statistics.
    #[must_use]
    pub fn stats(&self) -> BridgeStats {
        self.control.lock_state().stats
    }

    /// Returns the most recent worker error, if any.
    #[must_use]
    pub fn last_error(&self) -> Option<HidError> {
        self.control.lock_state().last_error
    }

    /// Waits up to `timeout` for all currently queued keypresses to finish
    /// transmitting (or fail). Returns `Err(HidError::PortLost)` if the
    /// transport has failed fatally, or `Err(HidError::Timeout)` if work
    /// remains after `timeout`.
    pub fn wait_idle(&self, timeout: Duration) -> Result<(), HidError> {
        let start = self.monotonic_base.now();
        let mut st = self.control.lock_state();
        loop {
            if self.control.port_lost.load(Ordering::Acquire) {
                return Err(HidError::PortLost);
            }
            if st.in_flight_keypresses == 0 || st.worker_exited {
                if let Some(err) = st.last_error {
                    return Err(err);
                }
                return Ok(());
            }
            let elapsed = self.monotonic_base.now().saturating_since(start);
            let Some(remaining) = timeout.checked_sub(elapsed) else {
                return Err(HidError::Timeout);
            };
            if remaining.is_zero() {
                return Err(HidError::Timeout);
            }
            let (guard, wait_res) = self
                .control
                .done_cv
                .wait_timeout(st, remaining)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            st = guard;
            if wait_res.timed_out() && st.in_flight_keypresses > 0 && !st.worker_exited {
                return Err(HidError::Timeout);
            }
        }
    }
}

impl Dispatcher for SerialDispatcher {
    fn dispatch(&mut self, press: KeyPress) -> Result<(), HidError> {
        SerialDispatcher::dispatch(self, press)
    }

    fn release_all(&mut self) -> Result<(), HidError> {
        SerialDispatcher::release_all(self)
    }

    fn is_port_lost(&self) -> bool {
        SerialDispatcher::is_port_lost(self)
    }

    fn is_busy_at(&self, now: MonotonicTimestamp) -> bool {
        SerialDispatcher::is_busy_at(self, now)
    }
}

impl Drop for SerialDispatcher {
    fn drop(&mut self) {
        // Guarantee unbypassable RELEASE_ALL + clean thread join on normal
        // exit, early error return, and panic unwind.
        self.control
            .release_all_urgent
            .store(true, Ordering::Release);
        {
            let mut st = self.control.lock_state();
            st.shutdown = true;
            self.control.wake_cv.notify_all();
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

/// Executes the Arduino startup handshake (`P\n` -> `A2`/`A3` with LF or CRLF).
fn perform_handshake<T: io::Read + io::Write>(
    transport: &mut T,
    timeout: Duration,
    base: MonotonicBase,
) -> Result<HandshakeVersion, HidError> {
    let start = base.now();
    let req = encode_handshake();
    write_and_flush(transport, req.as_bytes())?;
    let mut last_ping = Duration::ZERO;

    let mut reply = [0u8; MAX_HANDSHAKE_REPLY_BYTES];
    let mut len = 0usize;

    loop {
        let elapsed = base.now().saturating_since(start);
        if elapsed >= timeout {
            return Err(HidError::Timeout);
        }

        let mut byte = [0u8; 1];
        match transport.read(&mut byte) {
            Ok(0) => {
                if len == 0 {
                    return Err(HidError::PortLost);
                }
                return parse_handshake_version(&reply[..len]).map_err(HidError::from);
            }
            Ok(_) => {
                if len >= MAX_HANDSHAKE_REPLY_BYTES {
                    return Err(HidError::Protocol(
                        ProtocolError::InvalidHandshakeReply.reason_str(),
                    ));
                }
                reply[len] = byte[0];
                len += 1;
                if byte[0] == b'\n' {
                    return parse_handshake_version(&reply[..len]).map_err(HidError::from);
                }
            }
            Err(err) if err.kind() == io::ErrorKind::Interrupted => continue,
            Err(err)
                if matches!(
                    err.kind(),
                    io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock
                ) =>
            {
                let after = base.now().saturating_since(start);
                if after >= timeout {
                    return Err(HidError::Timeout);
                }
                if len == 0 && after.saturating_sub(last_ping) >= HANDSHAKE_REPING_INTERVAL {
                    write_and_flush(transport, req.as_bytes())?;
                    last_ping = after;
                }
                let sleep_for = timeout.saturating_sub(after).min(HANDSHAKE_RETRY_SLEEP);
                if !sleep_for.is_zero() {
                    thread::sleep(sleep_for);
                }
            }
            Err(err) => return Err(classify_io_error(&err)),
        }
    }
}

fn emit_wire(observer: Option<&(dyn Fn(WireEvent) + Send + 'static)>, ev: WireEvent) {
    if let Some(cb) = observer {
        cb(ev);
    }
}

/// Worker loop running on the single dedicated `"arduino-serial"` OS thread.
fn run_worker<T: io::Read + io::Write + Send + 'static>(
    mut transport: T,
    control: Arc<SharedControl>,
    base: MonotonicBase,
    protocol_version: HandshakeVersion,
    mut sampler: DelaySampler,
    pace_reaction_delays: bool,
    observer: Option<WireObserver>,
) {
    let _exit_guard = WorkerExitGuard {
        control: Arc::clone(&control),
    };

    let mut next_earliest_tx = MonotonicTimestamp::ZERO;

    loop {
        // 1. Check urgent RELEASE_ALL / shutdown, pop next queued keypress, or
        //    park on Condvar with zero busy-spin.
        let next_item = {
            let mut st = control.lock_state();
            loop {
                if control.release_all_urgent.load(Ordering::Acquire) || st.shutdown {
                    break None;
                }
                if let Some(item) = st.queue.pop_front() {
                    break Some(item);
                }
                st = control
                    .wake_cv
                    .wait(st)
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
            }
        };

        let Some((press, enqueued_at)) = next_item else {
            let shutting_down =
                handle_urgent_release(&mut transport, &control, base, observer.as_deref());
            next_earliest_tx = base.now();
            if shutting_down {
                return;
            }
            continue;
        };

        let sample = sampler.sample_pair();
        let scheduled_at = enqueued_at
            .saturating_add(Duration::from_millis(u64::from(sample.reaction_ms)))
            .max(next_earliest_tx);

        if pace_reaction_delays && !wait_until_monotonic_or_preempt(&control, base, scheduled_at) {
            // Preempted by urgent release_all or shutdown: discard this
            // keypress without writing anything to the wire.
            emit_wire(
                observer.as_deref(),
                WireEvent::KeyPressesDiscarded {
                    at: base.now(),
                    count: 1,
                },
            );
            let mut st = control.lock_state();
            st.in_flight_keypresses = st.in_flight_keypresses.saturating_sub(1);
            control
                .in_flight_count
                .store(st.in_flight_keypresses, Ordering::Release);
            st.stats.keypresses_discarded = st.stats.keypresses_discarded.saturating_add(1);
            control.done_cv.notify_all();
            continue;
        }

        // Final preemption check immediately before hitting the wire.
        if control.release_all_urgent.load(Ordering::Acquire) || control.lock_state().shutdown {
            emit_wire(
                observer.as_deref(),
                WireEvent::KeyPressesDiscarded {
                    at: base.now(),
                    count: 1,
                },
            );
            let mut st = control.lock_state();
            st.in_flight_keypresses = st.in_flight_keypresses.saturating_sub(1);
            control
                .in_flight_count
                .store(st.in_flight_keypresses, Ordering::Release);
            st.stats.keypresses_discarded = st.stats.keypresses_discarded.saturating_add(1);
            control.done_cv.notify_all();
            continue;
        }

        let tx_result = match encode_keypress_for(protocol_version, press, sample.hold_ms) {
            Ok(frame) => write_and_flush(&mut transport, frame.as_bytes()),
            Err(err) => Err(HidError::from(err)),
        };
        let tx_now = base.now();

        if tx_result.is_ok() {
            if pace_reaction_delays {
                next_earliest_tx =
                    tx_now.saturating_add(Duration::from_millis(u64::from(sample.hold_ms)));
                control
                    .busy_until_us
                    .store(next_earliest_tx.as_micros(), Ordering::Release);
            } else {
                next_earliest_tx = tx_now;
            }
            emit_wire(
                observer.as_deref(),
                WireEvent::KeyPressSent {
                    tx_at: tx_now,
                    enqueued_at,
                    press,
                    reaction_ms: sample.reaction_ms,
                    hold_ms: sample.hold_ms,
                },
            );
        } else {
            emit_wire(
                observer.as_deref(),
                WireEvent::KeyPressFailed {
                    tx_at: tx_now,
                    press,
                },
            );
        }

        let mut st = control.lock_state();
        st.in_flight_keypresses = st.in_flight_keypresses.saturating_sub(1);
        control
            .in_flight_count
            .store(st.in_flight_keypresses, Ordering::Release);
        match tx_result {
            Ok(()) => {
                st.stats.keypresses_sent = st.stats.keypresses_sent.saturating_add(1);
                st.stats.last_tx_at = tx_now;
            }
            Err(err) => {
                st.last_error = Some(err);
                if err.is_fatal() {
                    control.port_lost.store(true, Ordering::Release);
                }
            }
        }
        control.done_cv.notify_all();
    }
}

/// Drains all queued keypresses, immediately flushes `REL\n` (unless the port
/// is already lost), and wakes any caller waiting on `release_all()`.
///
/// Returns `true` if shutdown was requested and the worker should exit.
fn handle_urgent_release<T: io::Write>(
    transport: &mut T,
    control: &SharedControl,
    base: MonotonicBase,
    observer: Option<&(dyn Fn(WireEvent) + Send + 'static)>,
) -> bool {
    let (discarded, target_gen, shutting_down) = {
        let mut st = control.lock_state();
        let discarded = st.queue.len();
        st.queue.clear();
        st.in_flight_keypresses = st.in_flight_keypresses.saturating_sub(discarded);
        control
            .in_flight_count
            .store(st.in_flight_keypresses, Ordering::Release);
        let discarded_u64 = u64::try_from(discarded).unwrap_or(u64::MAX);
        st.stats.keypresses_discarded = st.stats.keypresses_discarded.saturating_add(discarded_u64);
        (discarded_u64, st.requested_release_gen, st.shutdown)
    };

    let result = if control.port_lost.load(Ordering::Acquire) {
        Err(HidError::PortLost)
    } else {
        let frame = encode_release_all();
        write_and_flush(transport, frame.as_bytes())
    };
    let tx_now = base.now();

    if discarded > 0 {
        emit_wire(
            observer,
            WireEvent::KeyPressesDiscarded {
                at: tx_now,
                count: discarded,
            },
        );
    }
    emit_wire(
        observer,
        WireEvent::ReleaseAll {
            tx_at: tx_now,
            ok: result.is_ok(),
        },
    );

    control.busy_until_us.store(0, Ordering::Release);
    let mut st = control.lock_state();

    match result {
        Ok(()) => {
            st.stats.release_all_sent = st.stats.release_all_sent.saturating_add(1);
            st.stats.last_tx_at = tx_now;
        }
        Err(err) => {
            st.last_error = Some(err);
            if err.is_fatal() {
                control.port_lost.store(true, Ordering::Release);
            }
        }
    }

    st.last_release_result = result;
    if target_gen > st.completed_release_gen {
        st.completed_release_gen = target_gen;
    }

    // Clear the urgent flag only when no newer release_all request arrived
    // while we were writing to the serial port.
    if st.requested_release_gen <= st.completed_release_gen && !st.shutdown {
        control.release_all_urgent.store(false, Ordering::Release);
    }

    let exit_now = st.shutdown || shutting_down;
    control.done_cv.notify_all();
    exit_now
}

/// Sleeps monotonically until `target`, waking immediately if `release_all` or
/// `shutdown` is requested. Returns `true` if `target` was reached without
/// preemption, `false` if preempted.
fn wait_until_monotonic_or_preempt(
    control: &SharedControl,
    base: MonotonicBase,
    target: MonotonicTimestamp,
) -> bool {
    let mut st = control.lock_state();
    loop {
        if control.release_all_urgent.load(Ordering::Acquire) || st.shutdown {
            return false;
        }
        let now = base.now();
        if now >= target {
            return true;
        }
        let remaining = target.saturating_since(now);
        let (guard, _) = control
            .wake_cv
            .wait_timeout(st, remaining)
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        st = guard;
    }
}

/// Writes `bytes` in full and flushes `transport`, retrying `Interrupted` and
/// mapping fatal disconnect errors to [`HidError::PortLost`].
fn write_and_flush<T: io::Write>(transport: &mut T, bytes: &[u8]) -> Result<(), HidError> {
    let mut offset = 0usize;
    while offset < bytes.len() {
        match transport.write(&bytes[offset..]) {
            Ok(0) => return Err(HidError::PortLost),
            Ok(n) => offset += n,
            Err(err) if err.kind() == io::ErrorKind::Interrupted => continue,
            Err(err) => return Err(classify_io_error(&err)),
        }
    }
    loop {
        match transport.flush() {
            Ok(()) => return Ok(()),
            Err(err) if err.kind() == io::ErrorKind::Interrupted => continue,
            Err(err) => return Err(classify_io_error(&err)),
        }
    }
}

/// Classifies an `io::Error` into [`HidError`].
pub(crate) fn classify_io_error(err: &io::Error) -> HidError {
    #[cfg(windows)]
    if let Some(code) = err.raw_os_error()
        && WIN32_PORT_LOST_CODES.contains(&code)
    {
        return HidError::PortLost;
    }

    match err.kind() {
        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock => HidError::Timeout,
        io::ErrorKind::BrokenPipe
        | io::ErrorKind::NotConnected
        | io::ErrorKind::ConnectionReset
        | io::ErrorKind::ConnectionAborted
        | io::ErrorKind::UnexpectedEof
        | io::ErrorKind::NotFound
        | io::ErrorKind::PermissionDenied => HidError::PortLost,
        other => HidError::Io(other),
    }
}

/// Classifies a `serialport::Error` when opening a physical COM port.
fn classify_serialport_error(err: serialport::Error) -> HidError {
    match err.kind() {
        serialport::ErrorKind::NoDevice => HidError::PortLost,
        serialport::ErrorKind::InvalidInput => {
            HidError::Protocol("invalid serial port configuration")
        }
        serialport::ErrorKind::Io(kind) => {
            let io_err = io::Error::from(kind);
            classify_io_error(&io_err)
        }
        serialport::ErrorKind::Unknown => HidError::PortLost,
    }
}

/// Known ATmega32U4 USB HID board `(VID, PID)` pairs for zero-I/O port auto-detection.
const KNOWN_ARDUINO_USB_IDS: &[(u16, u16)] = &[
    (0x2341, 0x8036), // Arduino LLC Leonardo
    (0x2341, 0x8037), // Arduino LLC Micro
    (0x2341, 0x803C), // Arduino LLC Esplora
    (0x2A03, 0x8036), // Arduino.org Leonardo
    (0x2A03, 0x8037), // Arduino.org Micro
    (0x1B4F, 0x9204), // SparkFun Pro Micro 3.3V
    (0x1B4F, 0x9206), // SparkFun Pro Micro 5V
    (0x239A, 0x800C), // Adafruit Feather 32u4
    (0x239A, 0x800E), // Adafruit ItsyBitsy 32u4
];

/// Timeout used per candidate USB port when probing Protocol 2 (`P\n` -> `A2`)
/// during fallback auto-detection.
const AUTO_PROBE_HANDSHAKE_TIMEOUT: Duration = Duration::from_millis(450);

/// Partitions enumerated serial ports into `(known_arduino_usb, other_usb)`,
/// ignoring non-USB ports (such as motherboard ACPI `COM1`).
fn select_candidate_ports(ports: &[serialport::SerialPortInfo]) -> (Vec<String>, Vec<String>) {
    let mut known = Vec::new();
    let mut other_usb = Vec::new();
    for info in ports {
        if let serialport::SerialPortType::UsbPort(usb) = &info.port_type {
            if KNOWN_ARDUINO_USB_IDS.contains(&(usb.vid, usb.pid)) {
                known.push(info.port_name.clone());
            } else {
                other_usb.push(info.port_name.clone());
            }
        }
    }
    known.sort();
    other_usb.sort();
    (known, other_usb)
}

/// Auto-detects the Arduino Leonardo/Micro serial port.
///
/// 1. Fast path (zero I/O): if exactly one USB serial port matches a known
///    ATmega32U4 `(VID, PID)` pair, returns it immediately.
/// 2. Fallback path: probes known ATmega32U4 ports (when multiple are attached)
///    and then remaining USB serial ports with a Protocol 2 `P\n` -> `A2`
///    handshake (flushing `REL\n` on drop).
pub fn discover_arduino_port() -> Result<String, String> {
    let ports = serialport::available_ports()
        .map_err(|e| format!("failed to enumerate serial ports: {e}"))?;
    let (known, other_usb) = select_candidate_ports(&ports);

    if known.len() == 1 {
        return Ok(known[0].clone());
    }

    let candidates: Vec<String> = known.into_iter().chain(other_usb).collect();
    if candidates.is_empty() {
        let all_names: Vec<&str> = ports.iter().map(|p| p.port_name.as_str()).collect();
        return Err(format!(
            "no USB serial Arduino port found (visible ports: {:?}); plug in the Leonardo or pass --port <NAME>",
            all_names
        ));
    }

    for port_name in &candidates {
        let mut cfg = SerialDispatcherConfig::new(port_name.clone());
        cfg.handshake_timeout = AUTO_PROBE_HANDSHAKE_TIMEOUT;
        if let Ok(serial) = SerialDispatcher::open(cfg) {
            drop(serial);
            return Ok(port_name.clone());
        }
    }

    Err(format!(
        "no USB serial port answered Protocol 2 handshake (`P` -> `A2`); probed {:?} — pass --port <NAME> explicitly",
        candidates
    ))
}

/// Resolves a configured serial port name, auto-detecting when set to `"auto"`
/// (case-insensitive) or empty.
pub fn resolve_port_name(configured: &str) -> Result<String, String> {
    let trimmed = configured.trim();
    if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("auto") {
        discover_arduino_port()
    } else {
        Ok(trimmed.to_owned())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn select_candidate_ports_prefers_known_arduino_and_skips_non_usb() {
        let ports = vec![
            serialport::SerialPortInfo {
                port_name: "COM1".to_owned(),
                port_type: serialport::SerialPortType::Unknown,
            },
            serialport::SerialPortInfo {
                port_name: "COM7".to_owned(),
                port_type: serialport::SerialPortType::UsbPort(serialport::UsbPortInfo {
                    vid: 0x1A86,
                    pid: 0x7523,
                    serial_number: None,
                    manufacturer: None,
                    product: None,
                }),
            },
            serialport::SerialPortInfo {
                port_name: "COM5".to_owned(),
                port_type: serialport::SerialPortType::UsbPort(serialport::UsbPortInfo {
                    vid: 0x2341,
                    pid: 0x8036,
                    serial_number: None,
                    manufacturer: None,
                    product: None,
                }),
            },
        ];
        let (known, other) = select_candidate_ports(&ports);
        assert_eq!(known, vec!["COM5".to_owned()]);
        assert_eq!(other, vec!["COM7".to_owned()]);
    }

    #[test]
    fn resolve_port_name_preserves_explicit_port() {
        assert_eq!(resolve_port_name("COM9").as_deref(), Ok("COM9"));
    }

    #[test]
    fn io_disconnect_errors_map_to_fatal_port_lost() {
        for kind in [
            io::ErrorKind::BrokenPipe,
            io::ErrorKind::NotConnected,
            io::ErrorKind::ConnectionReset,
            io::ErrorKind::ConnectionAborted,
            io::ErrorKind::UnexpectedEof,
            io::ErrorKind::NotFound,
            io::ErrorKind::PermissionDenied,
        ] {
            let err = classify_io_error(&io::Error::from(kind));
            assert_eq!(err, HidError::PortLost);
            assert!(err.is_fatal());
        }

        let timeout = classify_io_error(&io::Error::from(io::ErrorKind::TimedOut));
        assert_eq!(timeout, HidError::Timeout);
        assert!(!timeout.is_fatal());
    }

    #[test]
    fn config_defaults_are_sane() {
        let cfg = SerialDispatcherConfig::new("COM3");
        assert_eq!(cfg.port_name, "COM3");
        assert_eq!(cfg.queue_capacity, DEFAULT_QUEUE_CAPACITY);
        assert_eq!(cfg.timing, TimingConfig::default());
        assert!(cfg.pace_reaction_delays);
    }
}
