# Developer tips and internal testing tools

Notes for developers working on this repository. Nothing in this file is shipped to end users —
releases, `.deb` packages, and installers contain `planner` alone.

## `headless-planner` (`crates/mp-cli`)

`headless-planner` is an **internal command-line testing and developer tool** (owner ruling,
2026-10-04: not part of the user-facing application, never packaged or released). It exercises the
same link, parameter, mission, log, firmware, and calibration crates as `planner` without opening a
GUI window, and is used by tests, scripts, and CI.

### Build

```sh
cargo build -p mp-cli --bin headless-planner
```

Windows cross-compile from Linux with MinGW (`gcc-mingw-w64-x86-64`), matching CI's
`cross-compile` job:

```sh
CARGO_PROFILE_DEV_DEBUG=0 cargo build --target x86_64-pc-windows-gnu \
  -p mp-gui --bin planner -p mp-cli --bin headless-planner
```

Both `planner.exe` and `headless-planner.exe` link against Windows's own DLLs with no MinGW runtime.

### Subcommands

```text
headless-planner watch | record | fly | params | param set|save|load|diff | mission | survey
  | log [bintolog|dflogtokml|matlab|loganalysis|fft] | logs | ftp | fields | kml
  | firmware info|detect|list | terrain | georef | magcal | command | ports
```

- `command` is bench scaffolding: sends one `COMMAND_LONG` and prints its `COMMAND_ACK`.
- `magcal` runs `MagCalib.cs`'s offboard sphere and ellipsoid fit over a log (held to class D rather
  than `1e-6` because alglib's path cannot be bit-matched).
- Every set and command `headless-planner` sends goes through `mp-link`'s retry/wait engine, the
  same path the GUI screens use.

### Common examples

```sh
./target/debug/headless-planner watch tcp:127.0.0.1:5760     # ArduPilot SITL
./target/debug/headless-planner watch udp:14550              # bind and wait for a vehicle
./target/debug/headless-planner watch file:flight.tlog       # replay a recording
./target/debug/headless-planner record udp:14550 flight.tlog
./target/debug/headless-planner param save tcp:127.0.0.1:5760 backup.param
./target/debug/headless-planner param diff backup.param proposed.param
./target/debug/headless-planner kml flight.tlog flight.kml
./target/debug/headless-planner magcal flight.bin
```

## Headless GUI tests (`tools/gui-headless.sh`)

`tools/gui-test.sh` and `tools/gui-suite.sh` drive the real `planner` window via `xdotool`. Running
them directly on a desktop session moves the real mouse cursor and steals focus.

Prefer `tools/gui-headless.sh` instead: it starts a virtual Xvfb display (`:99`, 2560x1440) and
draws `planner` through Mesa's software Vulkan driver (`lavapipe`,
`/usr/share/vulkan/icd.d/lvp_icd.json`), leaving your real desktop and pointer untouched.

```sh
# Start bundled ArduPilot SITL first if running scripts that connect to tcp:127.0.0.1:5760.
# Keep the wrapper alive (SITL exits if its parent dies):
tools/sitl/start-sitl.sh copter

# Run one or more GUI scripts headless:
tools/gui-headless.sh help help-devbuild
tools/gui-headless.sh -o target/gui-logs log-zoom tuning-graph-zoom

# Run every non-bench GUI script (excludes *-bench.gui CubeOrange hardware scripts):
tools/gui-headless.sh -o target/gui-logs --all
```

Notes:
- **Keep the machine quiet while GUI scripts run** — do not run `cargo` builds/tests in parallel
  with a GUI suite, or CPU load causes missed clicks and budget failures.
- **Timing budgets:** each `.gui` script carries a `budget N` line (measured on the slower of GPU
  and lavapipe, rounded up + 1 s) and is hard-stopped 3 s past its budget (`tools/gui-budgets.py`).
- **Layout test:** `crates/mp-gui/tests/layout.rs` is `#[ignore]`d because it opens four desktop
  windows; only run it deliberately when panel geometry changes.

## Local verification commands

```sh
# Clippy + workspace tests (matching CI)
RUSTFLAGS="-D warnings" cargo clippy --workspace --all-targets
RUSTFLAGS="-D warnings" cargo test --workspace --no-fail-fast

# Repository invariants (set MP_SRC to a Mission Planner checkout for reference checks)
MP_SRC=references/missionplanner cargo xtask ledger check
cargo xtask licences --check
MP_SRC=references/missionplanner cargo xtask verify-mavlink all
MP_SRC=references/missionplanner cargo xtask codegen all --check
MP_SRC=references/missionplanner cargo xtask codegen-resx --check

# Browser (wasm32) check
web/tools/planner-wasm.sh check

# MAVLink wire agreement against third_party/pymavlink
MP_SRC=references/missionplanner tools/wire-agreement/run.sh

# Live SITL integration tests (requires tools/sitl/start-sitl.sh copter running)
cargo test -p mp-link -- --ignored --test-threads=1 --skip the_whole_resume_sequence_takes_off

# Release / updater verification (read-only against GitHub; see how_to_do_a_beta_or_release.md)
python3 tools/release/check-github.py
python3 tools/release/sandbox-update-test.py --channel both
```

See also: [DEV_MACOS.md](DEV_MACOS.md), [win10_vm_setup.md](win10_vm_setup.md),
[how_to_do_a_beta_or_release.md](how_to_do_a_beta_or_release.md),
[perf.md](perf.md), and [../../web/README.md](../../web/README.md).
