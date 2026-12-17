# `arduino-hid`

Standalone Windows-friendly Rust library and ATmega32U4 Arduino firmware for a hardware USB HID keyboard bridge over serial (Protocol 2).

## Scope

- **Firmware:** [`firmware/hid_bridge/hid_bridge.ino`](firmware/hid_bridge/hid_bridge.ino) — Arduino Leonardo / Pro Micro (ATmega32U4) USB HID keyboard sketch.
- **Host Library (`arduino-hid`):**
  - `protocol`: zero-allocation stack-buffered Protocol 2 ASCII framer and parser.
  - `timing`: deterministic, allocation-free humanized reaction-delay and key-hold sampler (`TimingConfig`, `DelaySampler`).
  - `serial_bridge`: dedicated-thread `SerialDispatcher` with a bounded `VecDeque` queue, lock-free urgent `release_all()` (`REL\n`) preemption, RAII `Drop` release flush, fatal port-loss detection, busy-window tracking, and an offline `from_transport` seam.

No game-specific logic, hotkeys, capture, or Win32/DXGI code lives in this repository.

## Serial Wire Protocol (Protocol 2 / 2.1)

- **Port parameters:** `115200 8N1`, no flow control, `DTR = true` (required on ATmega32U4 USB CDC before the MCU emits serial bytes; `SerialDispatcher::open` asserts DTR/RTS and waits 50 ms to settle).
- **Framing:** Newline-delimited (`\n`), canonical decimal ASCII (no leading zeros on multi-digit integers, no whitespace; signed `dx`/`dy` in `MM` allow a leading `-`).
- **Protocol 2.1 note:** Firmware v2.1 extends Protocol 2 with non-blocking mouse movement (`MM`), atomic mouse clicks (`MB`), and mouse release/cancel (`MR`) while keeping the `P\n` → `A2` handshake and all existing keyboard behavior byte-identical.

| Direction | Frame | Description |
| --- | --- | --- |
| Host → MCU | `P\n` | Handshake ping / version probe. |
| MCU → Host | `A2\n` or `A2\r\n` | Handshake acknowledgement for Protocol 2 / 2.1. |
| Host → MCU | `K:<mod>:<usage>:<ms>\n` | Press USB HID usage `<usage>` (the firmware allows `4..=56` a–z/1–0/enter/escape/tab/space/punctuation, `58..=69` F1–F12, and `224..=231` modifiers pressed alone, e.g. `226` = left Alt) with modifier `<mod>` (`0` = none, `2` = left Shift), holding for `<ms>` (`1..=1000` ms) on the device. |
| Host → MCU | `REL\n` | Immediately release all held keys and modifiers. |
| Host → MCU | `MM:<dx>:<dy>\n` | Queue a relative mouse move (`dx`, `dy` in `-127..=127`) into the 48-entry firmware queue; plays non-blocking with randomized inter-step spacing (600–1800 µs) and falls back to immediate execution if the queue is full. |
| Host → MCU | `MB:<btn>:<ms>\n` | Atomic mouse click: press button (`1` = left, `2` = right, `4` = middle), delay `<ms>` (clamped to `1..=1000` ms), release, and emit `AD\n`. |
| Host → MCU | `MR\n` | Immediately release all held mouse buttons, cancel any queued/playing `MM` path, and emit `AD\n`. |
| MCU → Host | `AD\n` | Mouse acknowledgement emitted once when a queued `MM` path drains, or after `MB` / `MR` completes. |

### Safety Guarantees

- **MCU-side safety (`hid_bridge.ino`):** Releases all keys and mouse state in `setup()`, on any malformed or oversized line (> 24 bytes), and after any 1-second gap without serial input. Keyboard hold expiry and `REL\n` / `K:` only release keys; `MR\n` only releases mouse buttons and cancels queued mouse movement.
- **Host-side safety (`SerialDispatcher`):**
  - `release_all()` sets an atomic urgent flag, wakes the serial worker thread immediately, aborts any in-flight reaction delay, discards queued keypresses, and synchronously flushes `REL\n`.
  - `Drop` guarantees a `REL\n` flush (unless the port is already lost) and joins the worker thread cleanly, including across panic unwinds.
  - Fatal USB/COM disconnects surface as `HidError::PortLost` and set `is_port_lost() == true` without panicking.

## Flashing the Arduino Firmware

Hardware: **Arduino Leonardo** or **SparkFun Pro Micro** (ATmega32U4 with native USB HID).

> [!NOTE]
> One physical board is shared by this repository and the `reeltime` fishing bot. The
> `reeltime` branch of `hid_bridge.ino` is a superset of Protocol 2.1 (it also accepts
> usages `40..56` and modifiers `224..231`), so flashing it once keeps every host working.
> Re-flash after pulling firmware changes:
>
> ```powershell
> arduino-cli upload -p COM6 --fqbn arduino:avr:leonardo firmware/hid_bridge
> ```

### Option A: `arduino-cli`

```powershell
# Install AVR core and standard Keyboard/Mouse libraries (one-time)
arduino-cli core install arduino:avr
arduino-cli lib install Keyboard
arduino-cli lib install Mouse

# Compile
arduino-cli compile --fqbn arduino:avr:leonardo firmware/hid_bridge

# Flash (replace COM6 with your board's current COM port from `arduino-cli board list`)
arduino-cli upload -p COM6 --fqbn arduino:avr:leonardo firmware/hid_bridge
```

> **Windows COM port re-enumeration note:** Upgrading from v2.0 (Keyboard-only) to v2.1 (Keyboard + Mouse composite USB HID) changes the USB descriptor, so Windows typically assigns a new COM port after flashing (e.g., `COM5` → `COM6`). Run `arduino-cli board list` after upload to confirm the active port before running `smoke_test`.

### Option B: Arduino IDE

1. Open `firmware/hid_bridge/hid_bridge.ino` in Arduino IDE.
2. Select **Tools → Board → Arduino AVR Boards → Arduino Leonardo**.
3. Select the board's **Port** (e.g., `COM6`).
4. Click **Upload**.

## Running the Smoke Test

`examples/smoke_test.rs` opens a COM port, verifies the `P\n` → `A2` handshake without emitting any keypresses, and sends a clean `REL\n` on exit:

```powershell
cargo run --example smoke_test -- COM6
# or
$env:ARDUINO_HID_PORT = "COM6"; cargo run --example smoke_test
```

## Depending on `arduino-hid` from Sibling Projects

Add `arduino-hid` as a local path dependency (or git dependency) in a sibling project's `Cargo.toml`:

```toml
[dependencies]
arduino-hid = { path = "../arduino-hid" }
```

Minimal host usage:

```rust
use arduino_hid::{KeyCode, KeyPress, Modifiers, SerialDispatcher, SerialDispatcherConfig};

let mut hid = SerialDispatcher::open(SerialDispatcherConfig::new("COM5"))?;
hid.dispatch(KeyPress::plain(KeyCode(30)))?; // '1'
hid.dispatch(KeyPress::new(KeyCode(4), Modifiers::SHIFT))?; // Shift + 'a'
hid.release_all()?; // urgent REL\n preemption
// Dropping `hid` guarantees a final REL\n flush and clean thread join.
```

## Development & Verification

All unit and integration tests run completely offline via `SerialDispatcher::from_transport`:

```powershell
cargo test
cargo clippy --all-targets
```
