# AGENTS.md — `arduino-hid`

## Scope
- Standalone generic Arduino HID firmware (`firmware/hid_bridge/hid_bridge.ino`) and host Rust serial bridge (`src/`).
- Keep this repository strictly generic: **no game-specific logic, no Win32/DXGI APIs, no hotkey hooks, no capture/vision/watchdog code**.

## Non-Negotiable Invariants
1. **Urgent `release_all()` preemption:** `SerialDispatcher::release_all()` must set the lock-free urgent flag, wake the worker thread immediately, abort any in-flight reaction delay, discard queued keypresses, and synchronously flush `REL\n` before returning.
2. **Unbypassable `Drop` `REL\n` flush:** `Drop for SerialDispatcher` must always flush `REL\n` (unless the port is already lost) and join the `"arduino-serial"` worker thread cleanly, including across panic unwinds. Never call `std::process::exit` (denied via `clippy::exit`).
3. **Graceful port-loss handling without panics:** Disconnects and fatal I/O errors must map to `HidError::PortLost`, flip `is_port_lost()`, and never panic or hang on subsequent calls or `Drop`. Keep `#![forbid(unsafe_code)]` and `#![cfg_attr(not(test), deny(clippy::unwrap_used))]`.
4. **Offline testability seam:** Preserve `SerialDispatcher::from_transport(impl Read + Write + Send + 'static, ...)` (plus `_with_base` / `_with_observer`) so the entire test suite runs deterministically offline without physical hardware.
5. **Wire protocol compatibility:** Protocol 2 framing (`115200 8N1`, `P\n` → `A2\n`/`A2\r\n`, `K:<mod>:<usage>:<ms>\n`, `REL\n`) must remain byte-exact with `firmware/hid_bridge/hid_bridge.ino`.

## Required Verification
Before finishing any change, run and pass both:
- `cargo test`
- `cargo clippy --all-targets`

## Delegation Rules
- For code reviews, audits, and read-only verifications, always target `claude-opus-5-5` when calling `delegate_task`.
- Never delegate review, audit, or verification tasks to Claude Sonnet 5.5.
