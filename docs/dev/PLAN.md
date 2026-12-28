# MissionPlannerRust — Plan, Deliverables & Remaining Work

- **Goal:** Fast, GPU-accelerated Rust reimplementation of ArduPilot Mission Planner for Linux, Windows, macOS, and web.
- **Stack & Licence:** Zed `gpui` (`62e5991`), GPL-3.0-only, automated parity bookkeeping in `ledger/ledger.csv` and `ledger/coverage/`.
- **Rule:** One line per item, max 20 words per description; pre-2026-12-28 history lives in git.

## 1. Active Work Queue

| Area | Issue / Remaining Work (≤20 words) | Priority | Progress |
|---|---|---|---:|
| `mp-gui`, `mp-tailnet`, `web` | Tailscale UX phase 1 done; phase 2 built-in desktop node needs real tailnet test before enabling. | high | 75 |
| `web/www/index.html`, `probe.rs` | Android phone red CUT OFF bar fixed locally (1280x800 scrollable canvas); needs push and live phone check. | high | 90 |
| `web`, `mp-os`, `thread-worker.js` | OSM browser tile 403 fixed locally via same-origin worker referrer; needs push and live check. | high | 90 |
| `web`, `mp-os`, `mp-transport` | Browser planner live on Pages; remaining gaps tracked below (WebSerial, cache-busting deploy, size, odds and ends). | high | 90 |
| `mp-update`, `help.rs`, `release.yml` | Self-updater built and tested; needs Beta #1→#2 upgrade test across OSes, first tagged release, Defender/Finder checks. | high | 90 |
| `mp-gui` (`mavlink_inspector.rs`) | Convert MAVLink Inspector from small modal into an optionally-visible full-screen tab before HELP. | med | 0 |
| `tests/gui` (`fly-messages`, `experimental-takeoff`) | Make both GUI scripts independent of SITL boot age instead of assuming a fresh simulator. | med | 0 |
| `mp-gui` (`config/firmware.rs`) | Connected Install Firmware Bootloader Update merged; needs bench CubeOrange bootloader rewrite on owner's go. | med | 85 |
| `mp-gui` (`joystick.rs`) | Joystick Setup done on Linux; needs Windows device reader (`JoystickWindows.cs`) and clean reader-thread shutdown. | med | 85 |
| `mp-video` (`mediafoundation.rs`) | Windows Media Foundation capture implemented and unit-tested; needs real webcam passthrough verification on Windows. | med | 80 |
| `mp-gui`, `mp-plugin-host` | Ledger-audit gaps almost done (ZedGraph zoom added); leaves map rotation, popped-out pages, remaining 3 graphs. | med | 98 |
| `mp-gui` (`config/compass_mot.rs`) | Resolve owner's two open questions on firmware-refusal dialogs in Compass/Motor calibration. | med | 90 |
| `mp-gui` (`sitl`) | Verify a real SITL launch from the SIMULATION screen on macOS (Linux and Windows done). | med | 95 |
| `mp-gui` (`sitl`), `tools/sitl/wasm` | Local WASM SITL works on Linux/web via Node bridge; Node install on tridge's Mac is owner's call. | med | 95 |
| `web` (`serial.js`, `page_serial.rs`) | WebSerial telemetry and SiK radio pass tests; Install Firmware bootloader over WebSerial and CORS downloads remain. | med | 80 |
| `web/www/index.html`, `pages-site.sh` | Versioned per-build asset folders so browser reloads after a Pages deploy never serve stale cached bundles. | med | 0 |
| `mp-gui` (`setup.rs`) | Investigate why Windows debug builds occasionally drop first-frame clicks on the SETUP list (1 in 3). | low | 10 |
| `mp-plugin-host` | Support dynamically loading a plugin enabled at runtime without requiring a planner restart (if requested). | low | 0 |
| Deliverable 20 | Release installers and signing beyond `.deb`/archives: AppImage, Windows MSI (WiX), macOS `.dmg`, binary signing. | med | 65 |
| Deliverable 19 | Complete remaining macOS verification coverage for the cross-platform verification suite (Linux/Windows/fuzz done). | med | 98 |
| `mp-gui` (`experimental.rs`) | EXPERIMENTAL tab (`Ctrl+F`) remaining unported buttons tracked in the three rows below. | low | 38 |
| `mp-gui` (`experimental.rs`) | Most-used EXPERIMENTAL tools complete except Manage Command List (deferred by D29 until Commands grid exists). | low | 90 |
| `mp-gui` (`experimental.rs`) | Occasional EXPERIMENTAL tools complete except DEM (`GeoTiff.cs`, WGS 84 and UTM only per D4). | low | 90 |
| `mp-gui` (`experimental.rs`) | Low-urgency EXPERIMENTAL oddities: hex decode, structtest, streamcombiner, 3D Map, vlc, gimbal test, APJ Tool, etc. | low | 0 |
| `mp-gui` (`plan.rs`) | Rotate Map menu item blocked on `gpui` lacking tile/quad rotation transforms; kept dimmed. | low | 1 |
| `mp-gui` (`http_server.rs`) | Built-in HTTP server (port 56781) ported except `map.jpg`/`both.jpg` GPU map readback. | low | 95 |
| `mp-gui` (`config`) | Antenna Tracker page out of scope per D13; nothing to port unless ruling changes. | low | 1 |
| `mp-log` | `.ulg` ulog reader not ported per D16 (unused in upstream C#). | low | 1 |
| `tools/sitl/wasm` | Node bridge from WASM SITL `SERIAL0` to `tcp:5760` implemented in `bridge.mjs`. | low | 90 |
| `web` (odds and ends) | Browser CORS blocks on `firmware`/`terrain.ardupilot.org` and wasm download size optimization remain. | low | 60 |
| `mp-link` (`resume_sitl.rs`) | Diagnose flaky `the_whole_resume_sequence_takes_off` `getWPCount` timeout on hosted CI SITL (currently skipped). | low | 0 |
| Deliverable 18 | Translation factory beyond ledger: DSDL/screen-spec generators, `xtask next`, porting-agent dry run. | low | 33 |
| Deliverable 1 | Remaining crate splits (`mp-geo`, `mp-map`, `mp-ui`), PGO hook, `cargo-about` attribution, `cargo-deny` test. | low | 58 |
| `mp-gui` (row 73) | Extract `mp-ui` shared widget facade crate from `mp-gui`. | low | 30 |
| Deliverable 15 | Remaining outboard features: Swarm, HIL, and speech (`Utilities/Speech.cs`). | low | 5 |
| `mp-gui` (`fly.rs`) | HUD "Set aspect ratio 4:3" action awaiting owner's decision. | not | 1 |
| Deliverable 21 | Native in-process dynamic-library plugin host (after WASM plugins). | not | 1 |
| Deliverable 17, `assets/i18n` | Runtime i18n culture loading beyond flight screen (muted by owner ruling). | not | 50 |
| Deliverable 3 | BLE transport (not present in upstream C#). | not | 1 |

## 2. 21 Core Deliverables & Performance Contract

| # | Layer | Deliverable | Priority | Linux | Windows | macOS | Testing |
|---|---|---|---|---|---|---|---|
| D1 | 0 | Cargo workspace and crate graph | P0 | In progress (58%) | VM built/run | CI smoke | Unit |
| D2 | 0 | MAVLink protocol codec crate | P0 | In progress (90%) | CI | CI | Differential vs C# |
| D3 | 0 | Serial, TCP, UDP, BLE transports | P0 | In progress (75%) | VM SetupAPI | CI | Differential vs C# |
| D4 | 0 | Link engine, protocol machines | P0 | In progress (85%) | CI | CI | Differential vs C# |
| D5 | 0 | Vehicle state snapshot bus | P0 | In progress (90%) | CI | CI | Differential vs C# |
| D6 | 1 | gpui widget kit | P0 | In progress (35%) | VM GUI suite | CI | Unit + layout |
| D7 | 1 | Shared wgpu render core | P0 | In progress (40%) | VM D3D11 | CI Metal | Unit + paint smoke |
| D8 | 2 | GPU slippy map engine | P0 | In progress (65%) | VM GUI suite | CI | Differential vs C# |
| D9 | 2 | GPU HUD with video | P0 | In progress (80%) | VM GUI suite | CI | Unit + SITL |
| D10 | 2 | Flight Data operations screen | P0 | In progress (90%) | VM GUI suite | CI | Unit + SITL + HW |
| D11 | 2 | Mission and survey planner | P0 | In progress (90%) | VM GUI suite | CI | Differential vs C# |
| D12 | 2 | Parameter config and tuning | P1 | In progress (85%) | VM GUI suite | CI | Unit + SITL |
| D13 | 2 | Setup, calibration, firmware flashing | P1 | In progress (70%) | VM suite + flash | CI | Unit + SITL + HW |
| D14 | 2 | Dataflash log parsing, plots | P1 | In progress (80%) | VM GUI suite | CI | Differential vs C# |
| D15 | 2 | DroneCAN, peripherals, video, joystick | P2 | In progress (70%) | VM GUI suite | CI | Unit |
| D16 | 2 | Python scripting, WASM extensions | P2 | In progress (80%) | VM GUI suite | CI | Unit |
| D17 | 2 | i18n, settings, data compatibility | P1 | In progress (60%) | VM GUI suite | CI | Differential vs C# |
| D18 | 3 | Translation factory, file ledger | P0/P1 | In progress (33%) | CI | CI | Unit |
| D19 | 3 | Differential, SITL, fuzz verification | P0 | In progress (75%) | VM GUI suite | CI | Diff + fuzz |
| D20 | 3 | Installers, updates, crash reporting | P1 | In progress (65%) | CI release | CI release | Unit + sandbox |
| D21 | 2 | Native in-process plugin host | P3 | Not started (0%) | Not started | Not started | Not started |

### Acceptance & test rules

| Rule / Gate | Requirement (≤20 words) |
|---|---|
| Coded tests | Every deliverable needs automated unit, integration, bench, fuzz, or GUI tests in CI; manual checks do not count. |
| Differential & corpus | Compare C#-defined behaviour against golden fixtures in `testdata/` (referenced by path, never copied). |
| Deterministic & panic-free | No wall-clock sleep flakes; `#![deny(clippy::unwrap_used)]` and fuzzing guard telemetry, state, and render paths. |
| Platform & perf parity | Pass tests across Linux, Windows, and macOS; gate numeric budgets with criterion benchmarks. |
| Ledger & licences | Every replaced C# file is tracked in `ledger/ledger.csv`; GPLv3 and `deny.toml` compliance enforced. |

### Numeric performance targets

| Metric | Target | Measured |
|---|---|---|
| Cold start to connected UI | < 500 ms | 200 ms to 3rd frame, 465 ms start-to-exit (lavapipe, `cold-start.sh`). |
| Idle CPU (connected, 10 Hz) | < 1% of 1 core | Unmeasured. |
| Packet-to-pixel latency (p99) | < 16 ms | 14.7 ms at 200 Hz storm (frame alone p99 3.8 ms). |
| Stick input to wire (p99) | < 5 ms | 0.152 ms on fake device (no physical joystick tested). |
| MAVLink decode throughput | > 1 M msg/s, 0 alloc | 9.5 M frames/s; 0 allocations across 211,638 typed decodes. |
| 1 GB dataflash log open | < 2 s to first plot | 0.61–0.62 s on 1.07 GB log (`parse_1gb.rs`). |
| Log plot scrub (10 M pts) | 120 fps | CPU p99 3.41 ms (`scrub_10m.rs`); GPU unmeasured. |
| Map pan/zoom (1 M track + 10k) | 120 fps | CPU p99 5.42 ms (`pan_zoom.rs`); GPU unmeasured. |
| Resident memory (1 GB log) | < 1 GB | 1.62 GB peak on 1.07 GB log (over target). |
| Concurrent vehicles | ≥ 50, no drops | 50 systems / 56 components at 2.8 µs/frame (no render). |

## 3. Owner Decisions (D1–D30)

| # | Topic | Ruling (≤20 words) |
|---|---|---|
| D1 | Mobile platforms | Android out of scope; target Linux, Windows, macOS, with iOS kept in mind. |
| D2 | `gpui` sourcing | Use git-pinned Zed `gpui` (`62e5991`). |
| D3 | Degraded display targets | RDP, VMs, and basic adapters out of scope for initial port; prioritise performance. |
| D4 | Shapefile / GeoTIFF CRSs | No native libproj; support WGS 84 and UTM in Rust, refuse other CRSs by name. |
| D5 | `httpserver.cs` control routes | Very low priority in the initial port. |
| D6 | Python scripting | Low priority; use embedded RustPython (Python 3) and record edits to stock scripts. |
| D7 | Extension custom UI | Desirable, not essential; only shipped extensions supported, compiled-in allowed. |
| D8 | C# bugs vs fixes | Decide case-by-case: NTRIP harmless; HW ID airspeed label and MagCalib ellipsoid kept pending call. |
| D9 | Legacy hardware | APM1/APM2, 3DR Solo, Parrot, and VRBrain are all out of scope. |
| D10 | Windows shell integration | ProgIds, thumbnailer, `driver.msi`, Store channel, and signing identity are out of scope. |
| D11 | User-data directory | Use `$XDG_DATA_HOME/MissionPlannerRust` on Linux (never `~/MissionPlannerRust`) and `Documents\MissionPlannerRust` on Windows. |
| D12 | Staffing | Removed (human topic, not a technical decision). |
| D13 | Out-of-scope C# features | Dropped: PX4Flow, OptFlow, BT, Antenna Tracker, Ateryx, ESP8266, CubeID, NMEA2000, Dowding, Terminal, REPL, Swarm, FollowMe, MovingBase, AnonLog, Wings. |
| D14 | SITL screen | Launch native SITL on Windows/Linux and ArduPilot WASM SITL where available without compiling. |
| D15 | Binary names | Ship GUI as `planner`; keep `headless-planner` strictly as an internal testing binary. |
| D16 | Dead C# code | Never port `.cs` files or methods with no live callers; record them as dropped in `ledger/`. |
| D17 | Dialog boxes | Errors go to status bar; questions, confirmations, and "Show me again?" warnings keep modal boxes. |
| D18 | Passwords in InputBox | Remember password-flagged answers like normal answers; plain text acceptable for now. |
| D19 | Video streaming | Use `gstreamer-rs` with Mission Planner's pipelines and system/downloaded GStreamer runtime. |
| D20 | Scripts tab Python | Embed RustPython (Python 3); do not invent overloads missing from upstream C# signatures. |
| D21 | WASM SITL | Support local ArduPilot WASM SITL via Node bridge on desktop and Web Worker in browser. |
| D22 | Plugin system | Use Wasmtime component model (WIT) with host-drawn forms; no arbitrary plugin sockets. |
| D23 | Dropped links | Aggressively keep connected links active and auto-reconnect every second with no dialog boxes. |
| D24 | Take-off altitude prompt | Ask "Enter Takeoff Alt" once per session, reuse across take-offs, save `takeoff_alt`. |
| D25 | Multi-vehicle map re-fit | Open: currently re-fits map on vehicle switch instead of preserving zoom; kept pending call. |
| D26 | Reading C# tree in tests | Only for port measurement via `MP_SRC`; never hardcode paths; skip cleanly when unset. |
| D27 | GDAL overlays | Out of scope (heavy native dependency); keep GDAL Opacity menu item dimmed. |
| D28 | DroneCAN Compare/Reset | Keep Compare Params and Reset to Default dimmed in DroneCAN parameter window. |
| D29 | Manage Command List | Deferred until FLIGHT PLAN's Commands grid is ported. |
| D30 | View caching | Held until a real measurement on the owner's machine shows dropped frames. |
