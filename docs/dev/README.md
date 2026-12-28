# Developer documentation

Internal engineering docs, build/release runbooks, and project tracking for MissionPlannerRust.
User-facing documentation lives in the repository root ([README.md](../../README.md),
[using_tailscale.md](../../using_tailscale.md)) and [docs/migration-guide.md](../migration-guide.md).
Automated C# parity bookkeeping (`ledger.csv` and test-enforced coverage reports) lives in
[ledger/](../../ledger/).

## Active developer & release guides

- [DEV_TIPS.md](DEV_TIPS.md) — internal `headless-planner` CLI, headless GUI testing (`tools/gui-headless.sh`), and local test commands
- [DEV_MACOS.md](DEV_MACOS.md) — building, testing, and packaging on macOS
- [how_to_do_a_beta_or_release.md](how_to_do_a_beta_or_release.md) — beta and stable release runbook, plus in-app updater design and platform swap proofs
- [perf.md](perf.md) — rendering performance measurement and frame-budget methodology
- [../../web/README.md](../../web/README.md) — WebAssembly browser build and deployment
- [../../fuzz/README.md](../../fuzz/README.md) — libFuzzer targets and corpora

## Project tracking

- [PLAN.md](PLAN.md) — active work queue, 21 core deliverables & performance targets, and owner decisions (D1–D30)

## Architecture notes & historical logs

- [adr/](adr/) — early architecture decision records (gpui map viewport decimation; Windows/CI `MP_SMOKE` check)
- [How_much_of_zed_ecosystem_are_we_using.md](How_much_of_zed_ecosystem_are_we_using.md) — dependency audit of `gpui` / Zed crates
- [win10_vm_setup.md](win10_vm_setup.md) — local VirtualBox `tiny10` setup notes (superseded by CI for routine builds)
- [wasm_sitl_notes.md](wasm_sitl_notes.md) — ArduPilot WASM SITL build commands (see also [tools/sitl/wasm/README.md](../../tools/sitl/wasm/README.md))
- [audit-2026-09-25.md](audit-2026-09-25.md) — 2026-09-25 snapshot audit of README/deliverables claims
- [progress/](progress/README.md) — early Day-1 (2026-09-23) prototype screenshots
