//! Minimal hardware smoke test for an Arduino Protocol 2 HID bridge.
//!
//! Opens the requested COM port, verifies the `P\n` -> `A2` handshake without
//! emitting any keystrokes, and flushes `REL\n` cleanly on exit.
//!
//! Usage:
//!   cargo run --example smoke_test -- COM5
//!   ARDUINO_HID_PORT=COM5 cargo run --example smoke_test
#![forbid(unsafe_code)]

use std::env;
use std::process::ExitCode;

use arduino_hid::{SerialDispatcher, SerialDispatcherConfig};

fn main() -> ExitCode {
    let port = match env::args()
        .nth(1)
        .or_else(|| env::var("ARDUINO_HID_PORT").ok())
    {
        Some(port) if !port.trim().is_empty() => port,
        _ => {
            eprintln!("Usage: cargo run --example smoke_test -- <COM_PORT>");
            eprintln!("   or: ARDUINO_HID_PORT=COM5 cargo run --example smoke_test");
            return ExitCode::FAILURE;
        }
    };

    println!("Opening Arduino HID bridge on {port} (115200 8N1)...");
    let mut dispatcher = match SerialDispatcher::open(SerialDispatcherConfig::new(&port)) {
        Ok(dispatcher) => dispatcher,
        Err(err) => {
            eprintln!("Handshake failed on {port}: {err}");
            return ExitCode::FAILURE;
        }
    };

    println!(
        "Handshake OK (P -> A2). port_lost={}",
        dispatcher.is_port_lost()
    );

    if let Err(err) = dispatcher.release_all() {
        eprintln!("release_all() failed on {port}: {err}");
        return ExitCode::FAILURE;
    }

    let stats = dispatcher.stats();
    println!(
        "Sent REL cleanly (release_all_sent={}). Dropping dispatcher for final REL flush.",
        stats.release_all_sent
    );

    // Dropping `dispatcher` sends one final `REL\n` and joins the worker thread.
    drop(dispatcher);
    ExitCode::SUCCESS
}
