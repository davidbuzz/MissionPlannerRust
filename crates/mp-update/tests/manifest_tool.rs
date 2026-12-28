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

//! The release workflow's manifest tool, `tools/release/manifest.py`, held to the planner's
//! reader: what the tool writes from a release's four downloads is what `Manifest::parse` reads,
//! field by field, and what it checks of a published release is each download's size and hash.
//! The tool runs under Python, as it does in the workflow. updates.md, section 5.

#![cfg(unix)]
// A test file: its helpers fail a test by panicking, as its tests do.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use mp_update::download::sha256_hex;
use mp_update::identity::Channel;
use mp_update::manifest::{DEB, Manifest};

const REPOSITORY: &str = "https://github.com/davidbuzz/MissionPlannerRust";
const COMMIT: &str = "42992d086a789143682f2997adc737545e3d8c2e";
const BUILT: &str = "2026-11-20T03:10:00Z";
/// A release's downloads as `release.yml` names them, each with contents of its own.
const DOWNLOADS: [(&str, &str, &[u8]); 4] = [
    (
        "linux-x86_64",
        "missionplanner-rust_0_0_2_linux-x86_64.tar.gz",
        b"the linux archive",
    ),
    (
        DEB,
        "missionplanner-rust_0.0.2_amd64.deb",
        b"the debian package",
    ),
    (
        "windows-x86_64",
        "missionplanner-rust_0_0_2_windows-x86_64.zip",
        b"the windows zip",
    ),
    (
        "macos-universal",
        "missionplanner-rust_0_0_2_macos-universal.tar.gz",
        b"the macos archive",
    ),
];

fn scratch(test: &str) -> PathBuf {
    let dir = mp_os::temp_dir().join(format!("mp-update-tool-{test}-{}", mp_os::process_id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn downloads_in(dir: &Path) {
    std::fs::create_dir_all(dir).unwrap();
    for (_, name, bytes) in DOWNLOADS {
        std::fs::write(dir.join(name), bytes).unwrap();
    }
    // What else a release holds is not a download of the planner.
    std::fs::write(dir.join("SHA256SUMS.txt"), b"sums").unwrap();
}

fn tool(arguments: &[&str]) -> Output {
    tool_named("manifest.py", arguments)
}

/// One of `tools/release`'s Python tools, run as the workflow runs it.
fn tool_named(name: &str, arguments: &[&str]) -> Output {
    let script = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../tools/release")
        .join(name);
    Command::new("python3")
        .arg(script)
        .args(arguments)
        .output()
        .expect("python3, which the release workflow runs the tools under")
}

fn write(dir: &Path, channel: &str, tag: &str, more: &[&str]) -> Output {
    let dir = dir.to_string_lossy();
    let mut arguments = vec![
        "write",
        "--channel",
        channel,
        "--tag",
        tag,
        "--commit",
        COMMIT,
        "--built",
        BUILT,
        "--repository",
        REPOSITORY,
        "--dir",
        &dir,
    ];
    arguments.extend_from_slice(more);
    tool(&arguments)
}

#[test]
fn the_release_job_writes_a_manifest_the_planner_reads() {
    let dir = scratch("write");
    downloads_in(&dir);
    let output = write(&dir, "stable", "v0_0_2", &[]);
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let bytes = std::fs::read(dir.join("update.json")).unwrap();
    assert_eq!(
        output.stdout, bytes,
        "the manifest is printed as it is written"
    );
    let manifest = Manifest::parse(&bytes).unwrap();
    assert_eq!(manifest.channel, Channel::Stable);
    assert_eq!(
        manifest.version.to_string(),
        "0.0.2",
        "the tag's own numbers"
    );
    assert_eq!(manifest.tag, "v0_0_2");
    assert_eq!(manifest.commit, COMMIT);
    assert_eq!(manifest.built, BUILT);
    assert_eq!(
        manifest.notes_url,
        format!("{REPOSITORY}/releases/tag/v0_0_2")
    );
    assert_eq!(manifest.assets.len(), 4);
    for (platform, name, contents) in DOWNLOADS {
        let asset = manifest.asset(platform).unwrap();
        assert_eq!(asset.name, name);
        assert_eq!(
            asset.url,
            format!("{REPOSITORY}/releases/download/v0_0_2/{name}")
        );
        assert_eq!(asset.size, contents.len() as u64);
        assert_eq!(asset.sha256, sha256_hex(contents));
    }

    // The beta: its tag is no version, so the workflow says which release it follows.
    let out = dir.join("beta.json");
    let output = write(
        &dir,
        "beta",
        "beta",
        &["--version", "0.0.2", "--out", &out.to_string_lossy()],
    );
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let beta = Manifest::parse(&std::fs::read(&out).unwrap()).unwrap();
    assert_eq!((beta.channel, beta.tag.as_str()), (Channel::Beta, "beta"));
    assert_eq!(beta.version.to_string(), "0.0.2");
    assert!(
        beta.asset(DEB)
            .unwrap()
            .url
            .starts_with(&format!("{REPOSITORY}/releases/download/beta/"))
    );
    let output = write(&dir, "beta", "beta", &[]);
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("is not a release tag"));

    // A release short of a download, or with two for one platform, gets no manifest.
    std::fs::remove_file(dir.join("update.json")).unwrap();
    std::fs::rename(dir.join(DOWNLOADS[2].1), dir.join("elsewhere.bin")).unwrap();
    let output = write(&dir, "stable", "v0_0_2", &[]);
    assert!(!output.status.success());
    let said = String::from_utf8_lossy(&output.stderr).into_owned();
    assert!(
        said.contains("holds 0 downloads for windows-x86_64"),
        "{said}"
    );
    assert!(!dir.join("update.json").exists());
    std::fs::rename(dir.join("elsewhere.bin"), dir.join(DOWNLOADS[2].1)).unwrap();
    std::fs::write(
        dir.join("missionplanner-rust_0_0_1_windows-x86_64.zip"),
        b"an older one",
    )
    .unwrap();
    let output = write(&dir, "stable", "v0_0_2", &[]);
    assert!(!output.status.success());
    assert!(
        String::from_utf8_lossy(&output.stderr).contains("holds 2 downloads for windows-x86_64")
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_release_job_checks_what_it_published() {
    // A release as its addresses lay it out, on this machine's disk for GitHub.
    let root = scratch("verify");
    let release = root.join("releases/download/v0_0_2");
    downloads_in(&release);
    let repository = format!("file://{}", root.display());
    let manifest = root.join("update.json");
    let release_text = release.to_string_lossy();
    let manifest_text = manifest.to_string_lossy();
    let output = tool(&[
        "write",
        "--channel",
        "stable",
        "--tag",
        "v0_0_2",
        "--commit",
        COMMIT,
        "--built",
        BUILT,
        "--repository",
        &repository,
        "--dir",
        &release_text,
        "--out",
        &manifest_text,
    ]);
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );

    let output = tool(&["verify", &manifest_text]);
    let said = String::from_utf8_lossy(&output.stdout).into_owned();
    assert!(
        output.status.success(),
        "{said}{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        said.starts_with("stable 0.0.2 (v0_0_2, 42992d086a78, built 2026-11-20T03:10:00Z)"),
        "{said}"
    );
    assert_eq!(said.matches("  ok   ").count(), 4, "{said}");

    // One download changed after the manifest was written, and one gone.
    std::fs::write(release.join(DOWNLOADS[0].1), b"not the linux archive").unwrap();
    std::fs::remove_file(release.join(DOWNLOADS[3].1)).unwrap();
    let output = tool(&["verify", &manifest_text]);
    let said = String::from_utf8_lossy(&output.stdout).into_owned();
    assert!(!output.status.success(), "{said}");
    assert!(
        said.contains(
            "  FAIL linux-x86_64: missionplanner-rust_0_0_2_linux-x86_64.tar.gz is 21 bytes"
        ),
        "{said}"
    );
    assert!(said.contains("  FAIL macos-universal: "), "{said}");
    assert_eq!(said.matches("  ok   ").count(), 2, "{said}");
    let _ = std::fs::remove_dir_all(&root);
}

/// What a run of the release workflow builds, as `tools/release/what.sh` decides it from how the
/// run was started - the two cases that ask GitHub nothing.
#[test]
fn a_tag_is_a_stable_release_and_a_run_by_hand_is_no_release() {
    let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/release/what.sh");
    let run = |environment: &[(&str, &str)]| {
        let output = Command::new("bash")
            .arg(&script)
            .env_clear()
            .env("PATH", std::env::var_os("PATH").unwrap_or_default())
            .envs(environment.iter().copied())
            .output()
            .expect("bash");
        (
            output.status.success(),
            String::from_utf8_lossy(&output.stdout).into_owned(),
        )
    };
    let answer = |said: &str, name: &str| {
        said.lines()
            .find_map(|line| line.strip_prefix(&format!("{name}=")))
            .unwrap_or_else(|| panic!("{name} in {said}"))
            .to_owned()
    };

    // A release tag: the stable channel, its numbers with points for the version and the Debian
    // package, its own form for the downloads' names.
    let (ok, said) = run(&[
        ("GITHUB_REF_TYPE", "tag"),
        ("GITHUB_REF_NAME", "v0_0_2"),
        ("GITHUB_SHA", COMMIT),
    ]);
    assert!(ok, "{said}");
    for (name, value) in [
        ("build", "true"),
        ("channel", "stable"),
        ("version", "0.0.2"),
        ("label", "0_0_2"),
        ("deb", "0.0.2"),
        ("tag", "v0_0_2"),
    ] {
        assert_eq!(answer(&said, name), value, "{name}");
    }
    assert_eq!(answer(&said, "built").len(), "2026-11-20T03:10:00Z".len());
    // What the planner makes of those values: release 0.0.2.
    let identity = mp_update::identity::Identity::from_values(
        Some(&answer(&said, "version")),
        Some(COMMIT),
        Some(&answer(&said, "channel")),
        Some(&answer(&said, "built")),
    )
    .unwrap();
    assert_eq!(identity.version.to_string(), "0.0.2");

    // A run by hand with no channel: built, and no release - a development build.
    let (ok, said) = run(&[
        ("GITHUB_REF_TYPE", "branch"),
        ("GITHUB_EVENT_NAME", "workflow_dispatch"),
        ("WANTED", "none"),
        ("GITHUB_SHA", COMMIT),
    ]);
    assert!(ok, "{said}");
    assert_eq!(answer(&said, "build"), "true");
    assert_eq!(answer(&said, "channel"), "");
    assert_eq!(
        mp_update::identity::Identity::from_values(
            Some(&answer(&said, "version")),
            Some(COMMIT),
            Some(&answer(&said, "channel")),
            None
        ),
        None
    );

    // By hand with the channel beta: the beta channel's, after the last release before the
    // commit, with no tag asked for. Tried only where the repository's release tags are there to
    // answer (a shallow checkout has none).
    let tagged = Command::new("git")
        .args([
            "describe",
            "--tags",
            "--abbrev=0",
            "--match",
            "v[0-9]*",
            COMMIT,
        ])
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .is_ok_and(|output| output.status.success());
    if tagged {
        let (ok, said) = run(&[
            ("GITHUB_REF_TYPE", "branch"),
            ("GITHUB_EVENT_NAME", "workflow_dispatch"),
            ("WANTED", "beta"),
            ("GITHUB_SHA", COMMIT),
        ]);
        assert!(ok, "{said}");
        assert_eq!(answer(&said, "channel"), "beta");
        assert_eq!(answer(&said, "tag"), "beta");
        let built = answer(&said, "built");
        let day = &built[..10];
        let ymd = day.replace('-', "");
        assert_eq!(answer(&said, "label"), format!("beta-{day}-42992d0"));
        assert_eq!(
            answer(&said, "deb"),
            format!("{}+beta.{ymd}.42992d0", answer(&said, "version"))
        );
    }

    // A tag that is no release.
    let (ok, _) = run(&[
        ("GITHUB_REF_TYPE", "tag"),
        ("GITHUB_REF_NAME", "vnext"),
        ("GITHUB_SHA", COMMIT),
    ]);
    assert!(!ok);
}

/// The release notes, which the workflow writes and nobody else: `tools/release/notes.py` on two
/// lock files and the advisories against their crates, answered here from a file as OSV answers
/// the workflow. An advisory against the old version of a crate and not its new one is fixed; one
/// against both is not; a crate that only stayed is not asked about.
#[test]
fn the_release_notes_are_computed_from_two_lock_files_and_their_advisories() {
    let dir = scratch("notes");
    let lock = |crates: &[(&str, &str)]| {
        let mut text = String::from("version = 4\n");
        for (name, version) in crates {
            text.push_str(&format!(
                "\n[[package]]\nname = \"{name}\"\nversion = \"{version}\"\n"
            ));
            // A crate of this workspace has no source and is no dependency to report.
            if *name != "mp-update" {
                text.push_str(
                    "source = \"registry+https://github.com/rust-lang/crates.io-index\"\n",
                );
            }
        }
        text
    };
    std::fs::write(
        dir.join("old.lock"),
        lock(&[
            ("wasmtime", "48.0.6"),
            ("rustls-webpki", "0.103.15"),
            ("chrono", "0.4.45"),
            ("gone", "1.0.0"),
            ("twice", "1.0.0"),
            ("twice", "2.0.0"),
            ("mp-update", "0.0.0"),
        ]),
    )
    .unwrap();
    std::fs::write(
        dir.join("new.lock"),
        lock(&[
            ("wasmtime", "48.0.9"),
            ("rustls-webpki", "0.103.17"),
            ("chrono", "0.4.45"),
            ("tar", "0.4.46"),
            ("twice", "1.0.0"),
            ("twice", "2.0.1"),
            ("mp-update", "0.0.0"),
        ]),
    )
    .unwrap();
    std::fs::write(
        dir.join("advisories.json"),
        r#"{
          "wasmtime 48.0.6": [{"id": "RUSTSEC-2026-0378", "summary": "Panic lowering a stream | into a guest"}],
          "wasmtime 48.0.9": [],
          "rustls-webpki 0.103.15": [
            {"id": "RUSTSEC-2026-0382", "summary": "Certificate verification may accept distrusted intermediates"},
            {"id": "RUSTSEC-2026-9999", "summary": "Not fixed by this release"}],
          "rustls-webpki 0.103.17": [{"id": "RUSTSEC-2026-9999", "summary": "Not fixed by this release"}],
          "gone 1.0.0": [{"id": "RUSTSEC-2026-1111", "summary": "In a crate no longer used"}],
          "chrono 0.4.45": [{"id": "RUSTSEC-2026-0543", "summary": "chrono is unmaintained"}]
        }"#,
    )
    .unwrap();
    let path = |name: &str| dir.join(name).to_string_lossy().into_owned();
    let section = |tag: &str, old: &str, out: &str| {
        let output = tool_named(
            "notes.py",
            &[
                "section",
                "--tag",
                tag,
                "--previous",
                "v0_0_1",
                "--commit",
                COMMIT,
                "--date",
                "2026-11-18",
                "--old-lock",
                &path(old),
                "--new-lock",
                &path("new.lock"),
                "--advisories",
                &path("advisories.json"),
                "--out",
                &path(out),
            ],
        );
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        std::fs::read_to_string(dir.join(out)).unwrap()
    };

    let said = section("v0_0_2", "old.lock", "section.md");
    assert!(
        said.starts_with(
            "## v0_0_2 - 2026-11-18\n\nCommit `42992d086a78`, compared with v0_0_1.\n"
        ),
        "{said}"
    );
    // Fixed: against the old version and not the new, and against a crate that is gone.
    assert!(said.contains(
        "| [RUSTSEC-2026-0378](https://rustsec.org/advisories/RUSTSEC-2026-0378) | wasmtime | 48.0.6 | 48.0.9 | Panic lowering a stream / into a guest |"
    ), "{said}");
    assert!(said.contains("| rustls-webpki | 0.103.15 | 0.103.17 | Certificate verification may accept distrusted intermediates |"), "{said}");
    assert!(
        said.contains("RUSTSEC-2026-1111) | gone | 1.0.0 | removed | In a crate no longer used |"),
        "{said}"
    );
    // Not fixed: still against the new version; and against a crate that did not change.
    assert!(
        !said.contains("RUSTSEC-2026-9999") && !said.contains("RUSTSEC-2026-0543"),
        "{said}"
    );
    // The dependencies' changes, a crate of two versions by both.
    assert!(
        said.contains("3 updated, 1 added, 1 removed, of 5 crates from crates.io."),
        "{said}"
    );
    for row in [
        "| twice | 1.0.0, 2.0.0 | 1.0.0, 2.0.1 |",
        "| tar | - | 0.4.46 |",
        "| gone | 1.0.0 | removed |",
    ] {
        assert!(said.contains(row), "{row} in {said}");
    }
    assert!(
        !said.contains("| chrono |") && !said.contains("mp-update"),
        "{said}"
    );

    // A release with the dependencies it had: nothing fixed, nothing changed, and it says so.
    let same = section("v0_0_3", "new.lock", "next.md");
    assert!(
        same.contains("None: this release closes no advisory against what v0_0_1 was built from."),
        "{same}"
    );
    assert!(
        same.contains("0 updated, 0 added, 0 removed, of 5 crates from crates.io."),
        "{same}"
    );
    assert!(!same.contains("<details>"), "{same}");

    // RELEASE_NOTES.md: made with its header, the newest release first, and a release written
    // twice held once.
    let notes = path("RELEASE_NOTES.md");
    let prepend = |section: &str, tag: &str| {
        let output = tool_named(
            "notes.py",
            &[
                "prepend",
                "--file",
                &notes,
                "--section",
                &path(section),
                "--tag",
                tag,
            ],
        );
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        std::fs::read_to_string(&notes).unwrap()
    };
    let first = prepend("section.md", "v0_0_2");
    assert!(
        first.starts_with("# Release notes\n\nWritten by the release workflow"),
        "{first}"
    );
    assert!(first.contains("Not edited by hand."), "{first}");
    assert_eq!(first.matches("\n## ").count(), 1);
    let second = prepend("next.md", "v0_0_3");
    assert!(
        second.find("## v0_0_3 - ").unwrap() < second.find("## v0_0_2 - ").unwrap(),
        "{second}"
    );
    assert_eq!(
        prepend("next.md", "v0_0_3"),
        second,
        "the same release again changes nothing"
    );
    assert_eq!(second.matches("\n## ").count(), 2);
    // A section named for another release than its own is refused.
    assert!(
        !tool_named(
            "notes.py",
            &[
                "prepend",
                "--file",
                &notes,
                "--section",
                &path("next.md"),
                "--tag",
                "v0_0_9"
            ]
        )
        .status
        .success()
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Write one synthetic GitHub release (its 4 platform archives, `SHA256SUMS.txt`,
/// `RELEASE_NOTES.md`, `update.json`, and release page) into a `check-github.py --fixture` tree.
fn write_fixture_release(
    root: &Path,
    channel: &str,
    tag: &str,
    version: &str,
    commit: &str,
    built: &str,
    write_manifest: bool,
) -> Vec<String> {
    let dl_dir = root.join("files/releases/download").join(tag);
    std::fs::create_dir_all(&dl_dir).unwrap();
    let day = &built[..10];
    let ymd = day.replace('-', "");
    let label = if channel == "beta" {
        format!("beta-{day}-{}", &commit[..7])
    } else {
        tag.trim_start_matches('v').to_owned()
    };
    let deb_ver = if channel == "beta" {
        format!("{version}+beta.{ymd}.{}", &commit[..7])
    } else {
        version.to_owned()
    };
    let files = [
        (
            format!("missionplanner-rust_{label}_linux-x86_64.tar.gz"),
            format!("linux-{tag}-{commit}").into_bytes(),
        ),
        (
            format!("missionplanner-rust_{deb_ver}_amd64.deb"),
            format!("deb-{tag}-{commit}").into_bytes(),
        ),
        (
            format!("missionplanner-rust_{label}_windows-x86_64.zip"),
            format!("win-{tag}-{commit}").into_bytes(),
        ),
        (
            format!("missionplanner-rust_{label}_macos-universal.tar.gz"),
            format!("mac-{tag}-{commit}").into_bytes(),
        ),
    ];
    let mut sums = String::new();
    let mut names = Vec::new();
    for (name, bytes) in &files {
        std::fs::write(dl_dir.join(name), bytes).unwrap();
        sums.push_str(&format!("{}  {name}\n", sha256_hex(bytes)));
        names.push(name.clone());
    }
    std::fs::write(dl_dir.join("SHA256SUMS.txt"), &sums).unwrap();
    names.push("SHA256SUMS.txt".to_owned());
    if write_manifest {
        std::fs::write(dl_dir.join("RELEASE_NOTES.md"), b"notes\n").unwrap();
        names.push("RELEASE_NOTES.md".to_owned());
        let dl_str = dl_dir.to_string_lossy().into_owned();
        let out_str = dl_dir.join("update.json").to_string_lossy().into_owned();
        let out = tool(&[
            "write",
            "--channel",
            channel,
            "--tag",
            tag,
            "--version",
            version,
            "--commit",
            commit,
            "--built",
            built,
            "--repository",
            REPOSITORY,
            "--dir",
            &dl_str,
            "--out",
            &out_str,
        ]);
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        names.push("update.json".to_owned());
        if channel == "stable" {
            let latest_dir = root.join("files/releases/latest/download");
            std::fs::create_dir_all(&latest_dir).unwrap();
            std::fs::copy(dl_dir.join("update.json"), latest_dir.join("update.json")).unwrap();
        }
    }
    let page = root.join("files/releases/tag").join(tag);
    std::fs::create_dir_all(page.parent().unwrap()).unwrap();
    std::fs::write(&page, b"<html>release page</html>").unwrap();
    names
}

fn fixture_release_json(tag: &str, prerelease: bool, assets: &[String]) -> serde_json::Value {
    let list: Vec<serde_json::Value> = assets
        .iter()
        .map(|name| serde_json::json!({ "name": name }))
        .collect();
    serde_json::json!({
        "tag_name": tag,
        "draft": false,
        "prerelease": prerelease,
        "assets": list,
    })
}

fn run_check_github(fixture: &Path, extra: &[&str]) -> (bool, String) {
    let f = fixture.to_string_lossy().into_owned();
    let mut args = vec!["--fixture", f.as_str()];
    args.extend_from_slice(extra);
    let out = tool_named("check-github.py", &args);
    let combined = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    (out.status.success(), combined)
}

/// `tools/release/check-github.py` validates both the `beta` and `stable` streams plus tooling
/// alignment, and fails loudly on every drift class (stray asset, hash mismatch, wrong prerelease
/// flag, stale Latest release, bad tag grammar, missing manifest).
#[test]
fn github_prevalidation_passes_on_valid_beta_and_stable_and_catches_drift() {
    let dir = scratch("check-github");
    let beta_commit = "89e71ed2851dfb9da0be6328c567df5e23f4a34d";
    let stable_assets = write_fixture_release(
        &dir,
        "stable",
        "v0_0_2",
        "0.0.2",
        COMMIT,
        BUILT,
        true,
    );
    let beta_assets = write_fixture_release(
        &dir,
        "beta",
        "beta",
        "0.0.2",
        beta_commit,
        "2026-11-21T03:10:00Z",
        true,
    );
    let stable_json = fixture_release_json("v0_0_2", false, &stable_assets);
    let beta_json = fixture_release_json("beta", true, &beta_assets);
    let write_api = |releases: serde_json::Value,
                     latest: serde_json::Value,
                     tags: serde_json::Value| {
        std::fs::write(dir.join("releases.json"), releases.to_string()).unwrap();
        std::fs::write(dir.join("releases_latest.json"), latest.to_string()).unwrap();
        std::fs::write(dir.join("tags.json"), tags.to_string()).unwrap();
        std::fs::write(dir.join("main_sha.txt"), beta_commit).unwrap();
    };
    let good_tags = serde_json::json!([
        { "name": "v0_0_2", "commit": { "sha": COMMIT } },
        { "name": "beta", "commit": { "sha": beta_commit } },
    ]);
    write_api(
        serde_json::json!([beta_json, stable_json]),
        stable_json.clone(),
        good_tags.clone(),
    );

    // Clean state: both beta and stable pass with --verify-hashes and --require-stable-manifest.
    let (ok, said) = run_check_github(&dir, &["--verify-hashes", "--require-stable-manifest"]);
    assert!(ok, "valid fixture must pass:\n{said}");
    assert!(said.contains("0 failed"), "{said}");

    // Preserved prior beta archives (pre-date and dated) and their checksums in SHA256SUMS.txt
    // are allowed on the rolling beta pre-release.
    let mut with_prior_betas = beta_assets.clone();
    for prior in [
        "missionplanner-rust_beta-1111111_linux-x86_64.tar.gz",
        "missionplanner-rust_0.0.1+beta.1111111_amd64.deb",
        "missionplanner-rust_beta-2026-11-18-2222222_windows-x86_64.zip",
    ] {
        with_prior_betas.push(prior.to_owned());
    }
    let beta_sums_path = dir.join("files/releases/download/beta/SHA256SUMS.txt");
    let orig_beta_sums = std::fs::read_to_string(&beta_sums_path).unwrap();
    std::fs::write(
        &beta_sums_path,
        format!(
            "{orig_beta_sums}{}  missionplanner-rust_beta-1111111_linux-x86_64.tar.gz\n",
            "a".repeat(64)
        ),
    )
    .unwrap();
    write_api(
        serde_json::json!([
            fixture_release_json("beta", true, &with_prior_betas),
            stable_json
        ]),
        stable_json.clone(),
        good_tags.clone(),
    );
    let (ok, said) = run_check_github(&dir, &["--verify-hashes", "--require-stable-manifest"]);
    assert!(
        ok && said.contains("preserved prior beta archive(s)"),
        "preserved prior beta archives must pass:\n{said}"
    );
    std::fs::write(&beta_sums_path, &orig_beta_sums).unwrap();

    // 1. Stray non-beta file left in beta release (like acsimplepids.xml) still fails.
    let mut stray_assets = beta_assets.clone();
    stray_assets.push("acsimplepids.xml".to_owned());
    write_api(
        serde_json::json!([
            fixture_release_json("beta", true, &stray_assets),
            stable_json
        ]),
        stable_json.clone(),
        good_tags.clone(),
    );
    let (ok, said) = run_check_github(&dir, &[]);
    assert!(!ok && said.contains("acsimplepids.xml"), "{said}");

    // 2. beta accidentally NOT marked prerelease.
    write_api(
        serde_json::json!([
            fixture_release_json("beta", false, &beta_assets),
            stable_json
        ]),
        stable_json.clone(),
        good_tags.clone(),
    );
    let (ok, said) = run_check_github(&dir, &[]);
    assert!(
        !ok && said.contains("GitHub 'beta' release exists and is marked prerelease"),
        "{said}"
    );

    // 3. Remote has a higher v* tag than Latest (v0_0_3 exists while Latest is still v0_0_2).
    write_api(
        serde_json::json!([beta_json, stable_json]),
        stable_json.clone(),
        serde_json::json!([
            { "name": "v0_0_2", "commit": { "sha": COMMIT } },
            { "name": "v0_0_3", "commit": { "sha": beta_commit } },
            { "name": "beta", "commit": { "sha": beta_commit } },
        ]),
    );
    let (ok, said) = run_check_github(&dir, &[]);
    assert!(
        !ok && said.contains("GitHub Latest release matches highest remote v* tag"),
        "{said}"
    );

    // 4. Bad v* tag name on remote.
    write_api(
        serde_json::json!([beta_json, stable_json]),
        stable_json.clone(),
        serde_json::json!([
            { "name": "v0_0_2", "commit": { "sha": COMMIT } },
            { "name": "vnext", "commit": { "sha": beta_commit } },
            { "name": "beta", "commit": { "sha": beta_commit } },
        ]),
    );
    let (ok, said) = run_check_github(&dir, &[]);
    assert!(!ok && said.contains("vnext"), "{said}");

    // Restore valid API JSON for file-level tamper checks.
    write_api(
        serde_json::json!([beta_json, stable_json]),
        stable_json.clone(),
        good_tags.clone(),
    );

    // 5. SHA256SUMS.txt disagrees with update.json.
    let beta_sums = dir.join("files/releases/download/beta/SHA256SUMS.txt");
    let orig_sums = std::fs::read_to_string(&beta_sums).unwrap();
    std::fs::write(&beta_sums, orig_sums.replace('0', "1")).unwrap();
    let (ok, said) = run_check_github(&dir, &[]);
    assert!(!ok && said.contains("SHA256SUMS.txt agrees with update.json"), "{said}");
    std::fs::write(&beta_sums, orig_sums).unwrap();

    // 6. Tampered download bytes caught by --verify-hashes.
    let beta_linux = dir.join(format!(
        "files/releases/download/beta/missionplanner-rust_beta-2026-11-21-{}_linux-x86_64.tar.gz",
        &beta_commit[..7]
    ));
    let orig_linux = std::fs::read(&beta_linux).unwrap();
    std::fs::write(&beta_linux, b"corrupted").unwrap();
    let (ok, said) = run_check_github(&dir, &["--verify-hashes"]);
    assert!(!ok && said.contains("public download size & SHA-256 verified"), "{said}");
    std::fs::write(&beta_linux, orig_linux).unwrap();

    // 7. Missing update.json on a post-updater stable release (v0_0_2) fails even without flag.
    let latest_manifest = dir.join("files/releases/latest/download/update.json");
    std::fs::remove_file(&latest_manifest).unwrap();
    let (ok, said) = run_check_github(&dir, &[]);
    assert!(!ok && said.contains("HTTP 404"), "{said}");

    // 8. Pre-updater v0_0_1 without update.json passes with a note by default (still verifying
    // SHA256SUMS.txt + 4 downloads), and fails when --require-stable-manifest is given.
    let pre_assets =
        write_fixture_release(&dir, "stable", "v0_0_1", "0.0.1", COMMIT, BUILT, false);
    let pre_json = fixture_release_json("v0_0_1", false, &pre_assets);
    write_api(
        serde_json::json!([beta_json, pre_json]),
        pre_json,
        serde_json::json!([
            { "name": "v0_0_1", "commit": { "sha": COMMIT } },
            { "name": "beta", "commit": { "sha": beta_commit } },
        ]),
    );
    let (ok, said) = run_check_github(&dir, &["--verify-hashes"]);
    assert!(ok && said.contains("pre-updater release"), "{said}");
    let (ok, said) = run_check_github(&dir, &["--require-stable-manifest"]);
    assert!(!ok && said.contains("HTTP 404"), "{said}");

    let _ = std::fs::remove_dir_all(&dir);
}

/// `tools/release/sandbox-update-test.py`'s archive unpacker strips a single top-level directory,
/// unpacks valid archives cleanly, and refuses path traversal (`..`) and symlinks.
#[test]
fn sandbox_update_test_unpack_refuses_path_traversal_and_symlinks() {
    let dir = scratch("sandbox-unpack");
    let script = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../tools/release/sandbox-update-test.py");
    let probe = r#"
import importlib.util, io, pathlib, sys, tarfile, zipfile
spec = importlib.util.spec_from_file_location("sandbox", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
root = pathlib.Path(sys.argv[2])

# Valid .tar.gz with single top-level folder
good_tar = root / "good.tar.gz"
with tarfile.open(good_tar, "w:gz") as t:
    data = b"hello\n"
    info = tarfile.TarInfo("pkg/LICENSE")
    info.size = len(data)
    t.addfile(info, io.BytesIO(data))
out = root / "out-good"
assert mod.safe_unpack(good_tar, out) == 1
assert (out / "LICENSE").read_bytes() == b"hello\n"

# Traversal in .tar.gz refused
bad_tar = root / "bad.tar.gz"
with tarfile.open(bad_tar, "w:gz") as t:
    info = tarfile.TarInfo("../escape.txt")
    info.size = 1
    t.addfile(info, io.BytesIO(b"x"))
try:
    mod.safe_unpack(bad_tar, root / "out-bad-tar")
    raise AssertionError("traversal tar must fail")
except ValueError:
    pass

# Symlink in .tar.gz refused
link_tar = root / "link.tar.gz"
with tarfile.open(link_tar, "w:gz") as t:
    info = tarfile.TarInfo("pkg/sym")
    info.type = tarfile.SYMTYPE
    info.linkname = "/etc/passwd"
    t.addfile(info)
try:
    mod.safe_unpack(link_tar, root / "out-link-tar")
    raise AssertionError("symlink tar must fail")
except ValueError:
    pass

# Traversal in .zip refused
bad_zip = root / "bad.zip"
with zipfile.ZipFile(bad_zip, "w") as z:
    z.writestr("../escape.txt", b"x")
try:
    mod.safe_unpack(bad_zip, root / "out-bad-zip")
    raise AssertionError("traversal zip must fail")
except ValueError:
    pass

# Identity matching helper
manifest = {"version": "0.0.1", "channel": "beta", "commit": "89e71ed2851dfb9da0be6328c567df5e23f4a34d", "built": "2026-11-18T11:42:11Z"}
assert mod.identity_matches_manifest({"version": "0.0.1", "channel": "beta", "commit": "89e71ed2851d", "built": "2026-11-18T11:42:11Z"}, manifest)
assert not mod.identity_matches_manifest({"version": "0.0.1", "channel": "stable", "commit": "89e71ed2851d", "built": "2026-11-18T11:42:11Z"}, manifest)
assert not mod.identity_matches_manifest({"version": "0.0.1", "channel": "beta", "commit": "000000000000", "built": "2026-11-18T11:42:11Z"}, manifest)
print("ok")
"#;
    let output = Command::new("python3")
        .args(["-c", probe])
        .arg(&script)
        .arg(&dir)
        .output()
        .expect("python3");
    assert!(
        output.status.success(),
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    let _ = std::fs::remove_dir_all(&dir);
}
