//! Standalone Arduino Protocol 2 USB HID serial bridge and humanized timing
//! library.
//!
//! This crate owns the generic hardware keyboard input layer paired with the
//! ATmega32U4 sketch in `firmware/hid_bridge/hid_bridge.ino`:
//! - [`protocol`]: zero-allocation Protocol 2 ASCII wire framing (`P\n`,
//!   `K:<mod>:<usage>:<ms>\n`, `REL\n`).
//! - [`timing`]: deterministic, allocation-free humanized reaction-delay and
//!   key-hold sampler ([`TimingConfig`], [`DelaySampler`]).
//! - [`serial_bridge`]: dedicated-thread [`SerialDispatcher`] with bounded
//!   queuing, urgent `REL\n` preemption, RAII `Drop` release safety, port-loss
//!   detection, and an offline `from_transport` test seam.
#![forbid(unsafe_code)]
#![cfg_attr(not(test), deny(clippy::unwrap_used))]

use std::fmt;
use std::time::{Duration, Instant};

pub mod protocol;
pub mod serial_bridge;
pub mod timing;

pub use protocol::{EncodedFrame, HandshakeVersion, HostFrame, ProtocolError};
pub use serial_bridge::{
    BridgeStats, SerialDispatcher, SerialDispatcherConfig, WireEvent, WireObserver,
};
pub use timing::{DelaySampler, TimingConfig, TimingSample, Xoshiro256PlusPlus};

/// Key identifier as a USB HID keyboard usage ID (HID Usage Tables, page 0x07).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct KeyCode(pub u8);

/// Modifier bitset held for the duration of a [`KeyPress`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Modifiers(u8);

impl Modifiers {
    /// No modifiers.
    pub const NONE: Modifiers = Modifiers(0);
    /// Control.
    pub const CTRL: Modifiers = Modifiers(0b001);
    /// Shift.
    pub const SHIFT: Modifiers = Modifiers(0b010);
    /// Alt.
    pub const ALT: Modifiers = Modifiers(0b100);

    /// Returns the union of two modifier sets.
    #[must_use]
    pub const fn with(self, other: Modifiers) -> Modifiers {
        Modifiers(self.0 | other.0)
    }

    /// Returns `true` when every modifier in `other` is set.
    #[must_use]
    pub const fn contains(self, other: Modifiers) -> bool {
        self.0 & other.0 == other.0
    }

    /// Raw bit representation (bit 0 = Ctrl, bit 1 = Shift, bit 2 = Alt).
    #[must_use]
    pub const fn bits(self) -> u8 {
        self.0
    }
}

/// One logical key press dispatched to the Arduino HID bridge.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct KeyPress {
    /// USB HID keyboard usage code to press.
    pub key: KeyCode,
    /// Modifier keys held around `key`.
    pub modifiers: Modifiers,
}

impl KeyPress {
    /// Creates a key press with explicit modifiers.
    #[must_use]
    pub const fn new(key: KeyCode, modifiers: Modifiers) -> Self {
        Self { key, modifiers }
    }

    /// Creates a key press with no modifiers.
    #[must_use]
    pub const fn plain(key: KeyCode) -> Self {
        Self {
            key,
            modifiers: Modifiers::NONE,
        }
    }
}

/// Typed failures produced by the Arduino HID bridge and wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HidError {
    /// Serial port disappeared or stopped accepting writes (fatal).
    PortLost,
    /// Handshake, queue capacity, or idle wait deadline elapsed.
    Timeout,
    /// A non-fatal I/O error reported by the underlying transport.
    Io(std::io::ErrorKind),
    /// Wire framing or device handshake validation failed.
    Protocol(&'static str),
}

impl HidError {
    /// Returns `true` when the error is a fatal transport loss.
    #[must_use]
    pub const fn is_fatal(&self) -> bool {
        matches!(self, HidError::PortLost)
    }
}

impl fmt::Display for HidError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            HidError::PortLost => f.write_str("serial port lost"),
            HidError::Timeout => f.write_str("hid dispatch timed out"),
            HidError::Io(kind) => write!(f, "hid transport i/o error: {kind}"),
            HidError::Protocol(reason) => write!(f, "hid protocol error: {reason}"),
        }
    }
}

impl std::error::Error for HidError {}

/// Microseconds elapsed since a [`MonotonicBase`] origin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct MonotonicTimestamp {
    micros: u64,
}

impl MonotonicTimestamp {
    /// The origin of a monotonic clock base.
    pub const ZERO: MonotonicTimestamp = MonotonicTimestamp { micros: 0 };

    /// Constructs a timestamp from microseconds since the base origin.
    #[must_use]
    pub const fn from_micros(micros: u64) -> Self {
        Self { micros }
    }

    /// Microseconds elapsed since the base origin.
    #[must_use]
    pub const fn as_micros(self) -> u64 {
        self.micros
    }

    /// Elapsed duration since `earlier`, saturating to zero if `earlier` is later.
    #[must_use]
    pub const fn saturating_since(self, earlier: MonotonicTimestamp) -> Duration {
        Duration::from_micros(self.micros.saturating_sub(earlier.micros))
    }

    /// Advances this timestamp by `delta`, saturating at `u64::MAX` microseconds.
    #[must_use]
    pub fn saturating_add(self, delta: Duration) -> Self {
        let add = u64::try_from(delta.as_micros()).unwrap_or(u64::MAX);
        Self {
            micros: self.micros.saturating_add(add),
        }
    }
}

/// Monotonic clock anchor backed by [`std::time::Instant`].
#[derive(Debug, Clone, Copy)]
pub struct MonotonicBase {
    origin: Instant,
}

impl MonotonicBase {
    /// Anchors a new monotonic base at `Instant::now()`.
    #[must_use]
    pub fn start() -> Self {
        Self {
            origin: Instant::now(),
        }
    }

    /// Anchors a monotonic base at a caller-supplied [`Instant`].
    #[must_use]
    pub const fn from_instant(origin: Instant) -> Self {
        Self { origin }
    }

    /// Returns the underlying origin [`Instant`].
    #[must_use]
    pub const fn origin(&self) -> Instant {
        self.origin
    }

    /// Captures the current monotonic timestamp relative to this base.
    #[must_use]
    pub fn now(&self) -> MonotonicTimestamp {
        self.stamp(Instant::now())
    }

    /// Converts `instant` into a timestamp relative to this base, saturating at
    /// zero for instants earlier than [`Self::origin`].
    #[must_use]
    pub fn stamp(&self, instant: Instant) -> MonotonicTimestamp {
        let elapsed = instant.saturating_duration_since(self.origin);
        MonotonicTimestamp::from_micros(u64::try_from(elapsed.as_micros()).unwrap_or(u64::MAX))
    }
}

/// Host-side keyboard input sink implemented by [`SerialDispatcher`] and
/// [`NullDispatcher`].
pub trait Dispatcher {
    /// Enqueues or sends one key press.
    fn dispatch(&mut self, press: KeyPress) -> Result<(), HidError>;

    /// Releases every held key and modifier (`REL\n`) immediately.
    fn release_all(&mut self) -> Result<(), HidError>;

    /// Returns `true` once the underlying transport has suffered a fatal port loss.
    fn is_port_lost(&self) -> bool {
        false
    }

    /// Returns `true` while a keypress is queued/pacing or still within its active
    /// key-hold window at monotonic timestamp `now`.
    fn is_busy_at(&self, _now: MonotonicTimestamp) -> bool {
        false
    }
}

/// In-memory recorder implementing [`Dispatcher`] without touching hardware.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NullDispatcher {
    dispatched: Vec<KeyPress>,
    release_all_calls: u32,
}

impl NullDispatcher {
    /// Creates an empty recorder.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns every dispatched press in order.
    #[must_use]
    pub fn dispatched(&self) -> &[KeyPress] {
        &self.dispatched
    }

    /// Returns how many times [`Dispatcher::release_all`] was called.
    #[must_use]
    pub const fn release_all_calls(&self) -> u32 {
        self.release_all_calls
    }
}

impl Dispatcher for NullDispatcher {
    fn dispatch(&mut self, press: KeyPress) -> Result<(), HidError> {
        self.dispatched.push(press);
        Ok(())
    }

    fn release_all(&mut self) -> Result<(), HidError> {
        self.release_all_calls = self.release_all_calls.saturating_add(1);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn null_dispatcher_records_calls() {
        let mut d = NullDispatcher::new();
        let press = KeyPress::new(KeyCode(0x04), Modifiers::CTRL.with(Modifiers::SHIFT));
        d.dispatch(press).expect("dispatch ok");
        d.release_all().expect("release ok");
        assert_eq!(d.dispatched(), &[press]);
        assert_eq!(d.release_all_calls(), 1);
        assert!(press.modifiers.contains(Modifiers::SHIFT));
        assert!(!press.modifiers.contains(Modifiers::ALT));
    }

    #[test]
    fn only_port_loss_is_fatal() {
        assert!(HidError::PortLost.is_fatal());
        assert!(!HidError::Timeout.is_fatal());
        assert!(!HidError::Io(std::io::ErrorKind::Other).is_fatal());
        assert!(!HidError::Protocol("bad").is_fatal());
    }

    #[test]
    fn dispatcher_is_object_safe() {
        let mut boxed: Box<dyn Dispatcher> = Box::new(NullDispatcher::new());
        boxed.release_all().expect("release ok");
    }

    #[test]
    fn monotonic_timestamp_arithmetic_saturates() {
        let a = MonotonicTimestamp::from_micros(1_000);
        let b = a.saturating_add(Duration::from_millis(5));
        assert_eq!(b.as_micros(), 6_000);
        assert_eq!(b.saturating_since(a), Duration::from_millis(5));
        assert_eq!(a.saturating_since(b), Duration::ZERO);
    }
}
