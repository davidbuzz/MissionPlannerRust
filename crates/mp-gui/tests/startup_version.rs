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

//! The `planner` binary always emits its `--version` line as the very first line on stdout,
//! whether invoked with `--version`, `--help`, or any other invocation, while keeping `--version`
//! itself to that single line for `mp_update::install::trial`.

#![cfg(not(target_family = "wasm"))]
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing)]

use std::process::Command;

fn run_planner(args: &[&str], identity: Option<&str>) -> std::process::Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_planner"));
    cmd.args(args);
    match identity {
        Some(door) => {
            cmd.env(mp_update::identity::DOOR, door);
        }
        None => {
            cmd.env_remove(mp_update::identity::DOOR);
        }
    }
    cmd.output().expect("planner binary should run")
}

#[test]
fn version_line_is_always_emitted_first_on_every_invocation() {
    let dev_version = run_planner(&["--version"], None);
    assert!(dev_version.status.success(), "{dev_version:?}");
    let dev_stdout = String::from_utf8(dev_version.stdout).unwrap();
    let dev_lines: Vec<&str> = dev_stdout.lines().collect();
    assert_eq!(dev_lines.len(), 1, "expected a single --version line: {dev_stdout:?}");
    let expected_dev = dev_lines[0].to_owned();
    assert!(
        expected_dev.starts_with("planner ") && expected_dev.contains("(development build)"),
        "{expected_dev:?}"
    );

    // `--help` emits the exact same `--version` line first, followed by usage text.
    let help = run_planner(&["--help"], None);
    assert!(help.status.success(), "{help:?}");
    let help_stdout = String::from_utf8(help.stdout).unwrap();
    let help_lines: Vec<&str> = help_stdout.lines().collect();
    assert_eq!(help_lines.first().copied(), Some(expected_dev.as_str()));
    assert!(help_stdout.contains("USAGE:\n    planner"), "{help_stdout}");

    // Even a failing invocation emits the version line first before printing usage to stderr.
    let bad = run_planner(&["--nonsense-flag"], None);
    assert_eq!(bad.status.code(), Some(2));
    let bad_stdout = String::from_utf8(bad.stdout).unwrap();
    assert_eq!(bad_stdout.lines().next(), Some(expected_dev.as_str()));

    // A stamped release identity (as CI builds carry) is also emitted verbatim as line 1.
    let door = "0.0.1,beta,89e71ed2851dfb9da0be6328c567df5e23f4a34d,2026-11-18T11:42:11Z";
    let expected_beta = "planner 0.0.1 (beta, commit 89e71ed2851d, built 2026-11-18T11:42:11Z)";

    let beta_version = run_planner(&["--version"], Some(door));
    assert!(beta_version.status.success(), "{beta_version:?}");
    assert_eq!(
        String::from_utf8(beta_version.stdout).unwrap().trim(),
        expected_beta
    );

    let beta_help = run_planner(&["--help"], Some(door));
    assert!(beta_help.status.success(), "{beta_help:?}");
    let beta_help_stdout = String::from_utf8(beta_help.stdout).unwrap();
    assert_eq!(beta_help_stdout.lines().next(), Some(expected_beta));
}
