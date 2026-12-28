// Copyright (C) 2026 David "Buzz" Bussenschutt
//
// This file is part of MissionPlannerRust, a Rust implementation derived from
// Mission Planner (Copyright (C) 2010-2024 Michael Oborne and contributors,
// https://github.com/ArduPilot/MissionPlanner); NOTICE records the changes.
//
// MissionPlannerRust is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by the
// Free Software Foundation, version 3 of the License.
//
// MissionPlannerRust is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY
// or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along with
// MissionPlannerRust. If not, see <https://www.gnu.org/licenses/>.
//
// SPDX-License-Identifier: GPL-3.0-only

//! A link whose transport closes under it opens another and keeps what it knew (the owner's
//! ruling, PLAN.md section 12 D23): the vehicle stays listed, the link stays running, nothing is
//! asked; without a way to open again - an in-memory double, a replay - the link ends as it did.

#![allow(clippy::unwrap_used, clippy::expect_used)]

use mp_os::Lock as _;
use std::io;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use web_time::{Duration, Instant};

use mp_link::testing::heartbeat;
use mp_link::{Link, LinkConfig, RECONNECT_INTERVAL, Reopen};
use mp_transport::testing::{Loopback, LoopbackEnd};
use mp_transport::{OpenError, Transport};

/// Polls `what` every 10 ms until it holds or `patience` runs out.
fn within(patience: Duration, what: impl Fn() -> bool) -> bool {
    let deadline = Instant::now() + patience;
    while Instant::now() < deadline {
        if what() {
            return true;
        }
        wasm_thread::sleep(Duration::from_millis(10));
    }
    what()
}

/// A factory that fails `refusals` times - "not yet", as a port that is still gone - and then
/// hands over `fresh`, once.
fn reopening_after(refusals: u32, fresh: LoopbackEnd, attempts: &Arc<AtomicU32>) -> Reopen {
    let attempts = Arc::clone(attempts);
    let fresh = Arc::new(Mutex::new(Some(fresh)));
    Box::new(move || {
        let attempt = attempts.fetch_add(1, Ordering::AcqRel) + 1;
        if attempt <= refusals {
            return Err(OpenError::io(
                "opening again",
                io::Error::new(io::ErrorKind::NotFound, "not yet"),
            ));
        }
        fresh
            .os_lock()
            .unwrap()
            .take()
            .map(|end| Box::new(end) as Box<dyn Transport>)
            .ok_or_else(|| {
                OpenError::io(
                    "opening again",
                    io::Error::new(io::ErrorKind::NotFound, "already taken"),
                )
            })
    })
}

fn quiet() -> LinkConfig {
    LinkConfig {
        send_heartbeat: false,
        record_path: None,
        ..LinkConfig::default()
    }
}

#[test]
fn a_closed_transport_is_opened_again_and_the_vehicle_kept() {
    let (first, mut vehicle_first) = Loopback::pair();
    let (second, mut vehicle_second) = Loopback::pair();
    let attempts = Arc::new(AtomicU32::new(0));
    let link = Link::from_transport_reopening(
        Box::new(first),
        quiet(),
        Some(reopening_after(2, second, &attempts)),
    );

    vehicle_first.write_all(&heartbeat(0)).unwrap();
    assert!(
        within(Duration::from_secs(3), || !link.vehicles().is_empty()),
        "the vehicle is heard over the first transport"
    );
    assert!(!link.reconnecting());
    assert_eq!(link.reconnects(), 0);

    // The cable out: the link's next read fails, and it says so while it tries again.
    let started = Instant::now();
    vehicle_first.disconnect();
    assert!(
        within(Duration::from_secs(2), || link.reconnecting()),
        "the loss is noticed"
    );
    assert!(link.is_running(), "a reconnecting link is still a link");
    assert!(
        !link.vehicles().is_empty(),
        "what the link knew is kept while it reconnects"
    );
    assert!(
        within(Duration::from_secs(1), || link.reconnect_error().is_some()),
        "the refused open is reported"
    );
    assert!(link.reconnect_error().unwrap().contains("not yet"));

    // Two refusals a second apart, then the second transport takes over.
    assert!(
        within(RECONNECT_INTERVAL * 4, || link.reconnects() == 1),
        "the third try opens: attempts {}",
        attempts.load(Ordering::Acquire)
    );
    let took = started.elapsed();
    assert!(
        took >= RECONNECT_INTERVAL * 2 && took < RECONNECT_INTERVAL * 4,
        "two intervals waited between the three tries, not {took:?}"
    );
    assert_eq!(attempts.load(Ordering::Acquire), 3);
    assert!(!link.reconnecting());
    assert_eq!(link.reconnect_attempts(), 0);
    assert!(link.reconnect_error().is_none());
    assert!(link.is_running());

    // Frames flow again over the fresh transport, to the same vehicle entry.
    let before = link.frames_received();
    vehicle_second.write_all(&heartbeat(1)).unwrap();
    vehicle_second.write_all(&heartbeat(2)).unwrap();
    assert!(
        within(Duration::from_secs(3), || link.frames_received()
            >= before + 2),
        "frames arrive over the second transport"
    );
    assert_eq!(
        link.vehicles().len(),
        1,
        "the same vehicle, not a second entry"
    );
    assert_eq!(link.reconnects(), 1);
}

#[test]
fn a_link_with_nothing_to_reopen_ends_as_before() {
    let (end, mut vehicle) = Loopback::pair();
    let link = Link::from_transport(Box::new(end), quiet());
    vehicle.write_all(&heartbeat(0)).unwrap();
    assert!(within(Duration::from_secs(3), || !link
        .vehicles()
        .is_empty()));
    vehicle.disconnect();
    assert!(
        within(Duration::from_secs(2), || !link.is_running()),
        "a replay or an in-memory link ends when its transport closes"
    );
    assert!(!link.reconnecting());
    assert_eq!(link.reconnects(), 0);
}

#[test]
fn closing_a_reconnecting_link_does_not_wait_for_the_next_try() {
    let (end, mut vehicle) = Loopback::pair();
    let attempts = Arc::new(AtomicU32::new(0));
    let attempts_seen = Arc::clone(&attempts);
    // Every try refused: the link would wait for ever.
    let never: Reopen = Box::new(move || {
        attempts_seen.fetch_add(1, Ordering::AcqRel);
        Err(OpenError::io(
            "opening again",
            io::Error::new(io::ErrorKind::NotFound, "gone"),
        ))
    });
    let mut link = Link::from_transport_reopening(Box::new(end), quiet(), Some(never));
    vehicle.disconnect();
    assert!(within(Duration::from_secs(2), || link.reconnecting()));
    let started = Instant::now();
    link.close();
    assert!(
        started.elapsed() < RECONNECT_INTERVAL,
        "the close returned within the interval, after {:?}",
        started.elapsed()
    );
    assert!(!link.is_running());
    assert!(!link.reconnecting(), "a closed link is not reconnecting");
    assert!(attempts.load(Ordering::Acquire) >= 1);
}

/// A mock transport behaving like an errant, non-responsive USB/UART (such as an ESP32-S3
/// USB-JTAG/CDC whose firmware isn't draining RX): reads always time out with zero bytes, the
/// first write fits in the USB OUT FIFO and every later write hits `TimedOut` without dropping
/// the port, and closing the OS handle stalls for `close_stall` (as Linux `cdc_acm`'s
/// `tty_wait_until_sent` can).
struct NonResponsiveUart {
    open: bool,
    writes: u32,
    fail_read_after: Option<u32>,
    reads: u32,
    close_stall: Duration,
    timed_out_writes: Arc<AtomicU32>,
}

impl Transport for NonResponsiveUart {
    fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
        self.reads += 1;
        if self.fail_read_after.is_some_and(|n| self.reads >= n) {
            self.open = false;
            return Err(io::Error::new(io::ErrorKind::BrokenPipe, "usb vanished"));
        }
        wasm_thread::sleep(Duration::from_millis(15));
        Ok(0)
    }

    fn write_all(&mut self, _buf: &[u8]) -> io::Result<()> {
        self.writes += 1;
        if self.writes == 1 {
            return Ok(());
        }
        // Backpressure on an unresponsive UART: write times out, cable is still connected.
        self.timed_out_writes.fetch_add(1, Ordering::AcqRel);
        Err(io::Error::new(
            io::ErrorKind::TimedOut,
            "uart tx buffer full",
        ))
    }

    fn description(&self) -> &'static str {
        "serial:/dev/ttyACM0:115200"
    }

    fn is_open(&self) -> bool {
        self.open
    }

    fn set_read_timeout(&mut self, _timeout: Duration) -> io::Result<()> {
        Ok(())
    }

    fn close(&mut self) {
        self.open = false;
        if !self.close_stall.is_zero() {
            wasm_thread::sleep(self.close_stall);
        }
    }
}

impl Drop for NonResponsiveUart {
    fn drop(&mut self) {
        if self.open && !self.close_stall.is_zero() {
            wasm_thread::sleep(self.close_stall);
        }
    }
}

#[test]
fn a_non_responsive_uart_stays_open_and_disconnects_without_blocking() {
    let timed_out_writes = Arc::new(AtomicU32::new(0));
    let reopen_calls = Arc::new(AtomicU32::new(0));
    let reopen_seen = Arc::clone(&reopen_calls);
    let reopen: Reopen = Box::new(move || {
        reopen_seen.fetch_add(1, Ordering::AcqRel);
        Err(OpenError::io(
            "opening again",
            io::Error::other("device busy"),
        ))
    });
    let uart = NonResponsiveUart {
        open: true,
        writes: 0,
        fail_read_after: None,
        reads: 0,
        // Simulates a Linux cdc_acm close(fd) blocked for 3 s draining unsent bytes.
        close_stall: Duration::from_secs(3),
        timed_out_writes: Arc::clone(&timed_out_writes),
    };
    let config = LinkConfig {
        send_heartbeat: true,
        heartbeat_interval: Duration::from_millis(40),
        record_path: None,
        ..LinkConfig::default()
    };
    let mut link = Link::from_transport_reopening(Box::new(uart), config, Some(reopen));

    // Wait until multiple heartbeats have hit write timeout against the silent UART.
    assert!(
        within(Duration::from_secs(2), || {
            timed_out_writes.load(Ordering::Acquire) >= 3
        }),
        "expected repeated heartbeat write timeouts against the non-responsive UART"
    );
    assert!(link.is_running());
    assert!(
        !link.reconnecting(),
        "write timeouts on a live silent UART must not trigger a reconnect loop"
    );
    assert_eq!(reopen_calls.load(Ordering::Acquire), 0);

    // GUI disconnect path: must return immediately rather than waiting 3 s on close(fd).
    let started = Instant::now();
    link.stop_nonblocking();
    drop(link);
    assert!(
        started.elapsed() < Duration::from_millis(100),
        "non-blocking disconnect hung for {:?} on a 3 s stalled UART close",
        started.elapsed()
    );
}

#[test]
fn closing_a_link_stuck_in_reopen_or_close_does_not_hang() {
    let timed_out_writes = Arc::new(AtomicU32::new(0));
    let reopen: Reopen = Box::new(|| {
        // Simulates a wedged USB open() or 5 s TCP connect timeout inside reopen_transport().
        wasm_thread::sleep(Duration::from_secs(3));
        Err(OpenError::io(
            "opening again",
            io::Error::new(io::ErrorKind::TimedOut, "stalled"),
        ))
    });
    let uart = NonResponsiveUart {
        open: true,
        writes: 0,
        fail_read_after: Some(1),
        reads: 0,
        close_stall: Duration::from_secs(3),
        timed_out_writes,
    };
    let mut link = Link::from_transport_reopening(Box::new(uart), quiet(), Some(reopen));
    // Give the link thread a moment to enter `close()` / `reopen_transport()`.
    wasm_thread::sleep(Duration::from_millis(80));

    // Even synchronous `close()` (used by `Drop`) must bound its wait at CLOSE_WAIT, not 3-6 s.
    let started = Instant::now();
    link.close();
    let elapsed = started.elapsed();
    assert!(
        elapsed < mp_link::CLOSE_WAIT + Duration::from_millis(500),
        "Link::close() hung for {elapsed:?} instead of bounding at {:?}",
        mp_link::CLOSE_WAIT
    );
    assert!(!link.is_running());
    assert!(!link.reconnecting());
}
