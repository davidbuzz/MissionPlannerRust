# How to do a beta or a release (and how the updater works)

Written 2026-11-18, updated 2026-12-28. Covers the release and beta runbook first (who does each
step, where it runs, and the commands), followed by the in-app updater's design, manifest contract,
and Windows/macOS self-replace proofs (merged from the former `updates.md`).

## Two rules first

**1. Nothing releases by itself.** The owner's word, 2026-11-18: "DO NOT DO ANY FORM OF AUTOMATED
RELEASE, EVER. this is DENIED. user must always action it." A release starts when the owner pushes
a version tag (`v0_0_2` for a stable release) or runs the workflow by hand with channel `beta` (for
a beta). There is no schedule, no nightly build, and nothing an assistant or a script may start on
his behalf. What runs *after* his action is automated; the action is always his.

**2. No release exists yet with the updater in it, and that is deliberate.** The owner, the same
day: the absence of a `v0_0_2` tag "is NOT an oversight by the user, its an active and deliberate
choice by the user, as inadequate testing has been performed on the new 'updater' at this stage."
Nothing in this file is a prompt to tag. When to release is his decision, made when he judges
the testing adequate (see "Testing before a release").

The **beta** has run on GitHub in this form: run 44297034900 (2026-11-18, commit `89e71ed`)
built the three planners, published them with `update.json` to the `beta` pre-release, and its
check of the published release passed. A **release** (a tag) has not yet run in this form: the
first may show something to fix; correct this file then.

## Where things happen

| Place | What it is | What happens there |
|---|---|---|
| **The Linux box** | the owner's Ubuntu machine, the repository at `~/MissionPlannerRust` | every command typed by hand: commit, push, tag, the checks before and after |
| **GitHub, CI** | workflow `CI`, on GitHub's runners | starts on every push to `main`: the tests. Makes no release. |
| **GitHub, pages** | workflow `pages` | starts on every push to `main`: builds and publishes the browser planner's website. Makes no release of the desktop planner. |
| **GitHub, release builds** | workflow `release builds` (`.github/workflows/release.yml`), on GitHub's Linux, Windows and macOS runners | starts only on the owner's tag or his Run workflow: builds, packages and publishes |
| **The Windows VM** | `tiny10` on the Linux box, driven by `tools/win10/vm-run.sh` | optional testing of a Windows planner before a release. No part of a release is built or published there. |

## What is by hand and what is automated

| | By hand, by the owner, on the Linux box | Automated, on GitHub, after his action |
|---|---|---|
| A release | pushes `main`; waits for CI; **pushes the tag** | the three builds, their checks, the packaging, the release notes, a separate versioned & dated GitHub Release (`MissionPlannerRust v0_0_X (YYYY-MM-DD)`), `update.json`, the check of what was published, the commit of `RELEASE_NOTES.md` |
| A beta | pushes `main`; **Run workflow with the channel `beta`** (no tag) | the same, built from the head of `main`, published as its own separate dated pre-release (`beta-YYYY-MM-DD-<sha7>`) with the fixed `beta` pointer pre-release updated to its `update.json`; no commit to the repository |
| Tests | the checks before and after, below | CI on each push |

## Prerequisites

On the Linux box:

- the repository with the remote `buzz` (GitHub) and push rights;
- `git`, and `gh` signed in (for the checks; the web pages do as well);
- for the optional tests: the Rust toolchain of `rust-toolchain.toml`, Python 3, and for the
  Windows one the `x86_64-pc-windows-gnu` target with MinGW and the VM running and logged in.

On GitHub: nothing to set up. The workflow uses the repository's own token.

Before either a beta or a release:

1. `main` is pushed.
2. CI is green on that commit.
3. For a beta: at least one release tag (`v...`) exists before the commit.
4. For a release: the owner has decided the updater is tested enough.

## The order

1. Commit and push `main`.
2. CI green.
3. Test (below), as much as the owner wants.
4. A release first: tag, wait, check.
5. Then at least one more commit on `main`, pushed, CI green.
6. Then a beta: run the workflow, wait, check.

Why 4 before 6, with 5 between: a release planner is offered a beta only when the beta is another
commit, built later. A beta built from the release's own commit exists and works, and a release
planner pressing "Check for BETA Updates" is told "No update available."

## Before either: push, and CI green

By hand, on the Linux box:

```
git push buzz main
gh run list --workflow CI --limit 1
```

Automated, on GitHub (workflow `CI`, started by the push): tests on Linux, Windows and macOS, the
Windows cross-compile, the browser build, the simulator tests, fuzzing, generated code, the wire
check, and licences and advisories. About an hour.

If **licences and advisories** is red, a new security advisory has been published against a
dependency. By hand, on the Linux box:

```
cargo update -p <crate>          # to the version the advisory names as fixed
cargo xtask licences             # rewrites THIRD_PARTY_LICENSES
```

then test, commit and push. Where there is no fixed version, the crate is replaced or the
exception is written in `deny.toml` with its reason; that is the owner's decision each time.

## Testing before a release

All optional, all by hand, all on the Linux box unless marked. None of it releases anything.

**The updater's own tests** (Linux box):

```
cargo test -p mp-update
cargo test -p mp-gui --bin planner -- help::tests
tools/gui-headless.sh help help-devbuild
```

**A real planner updating itself** (Linux box). A planner is built told it is a release, served a
release of itself from this machine, and made to update over its own running file:

```
mkdir -p target/claude/tmp
MP_RELEASE_VERSION=0.0.2 MP_RELEASE_CHANNEL=stable MP_RELEASE_COMMIT=$(git rev-parse HEAD) \
  MP_RELEASE_BUILT=$(date -u +%Y-%m-%dT%H:%M:%SZ) cargo build -p mp-gui --bin planner
strip -o target/claude/planner-as-release target/debug/planner
TMPDIR=$PWD/target/claude/tmp python3 tools/release/self-update-test.py target/claude/planner-as-release
cargo build -p mp-gui --bin planner     # the development build back in target/debug
```

**The same on Windows** (built on the Linux box, run in the Windows VM):

```
# Linux box: a Windows planner told it is a release, and the crate's tests, cross-compiled
MP_RELEASE_VERSION=0.0.2 MP_RELEASE_CHANNEL=stable MP_RELEASE_COMMIT=$(git rev-parse HEAD) \
  MP_RELEASE_BUILT=$(date -u +%Y-%m-%dT%H:%M:%SZ) CARGO_PROFILE_DEV_DEBUG=0 \
  cargo build --target x86_64-pc-windows-gnu -p mp-gui --bin planner
CARGO_PROFILE_DEV_DEBUG=0 cargo test -p mp-update --target x86_64-pc-windows-gnu --no-run
```

Then three files go into the folder the VM sees as `S:\updater` - the stripped `planner.exe`
(`x86_64-w64-mingw32-strip`), the test binary as `mp_update-tests.exe`, and
`tools/release/self-update-test.py`. That folder is outside the repository: the owner puts them
there, or says to. Then, from the Linux box, into the VM's console window:

```
tools/win10/vm-run.sh updater tools/win10/updater-test.ps1
```

which copies them to `C:\mp-updater-test` in the VM, runs the tests and the self-update there, and
removes the folder.

**Pre- and post-validation of GitHub's release/beta state and real CI binary sandbox update** (Linux, macOS, Windows; read-only against GitHub, never modifies or publishes anything):

```
# Validate tooling alignment, remote v* tags, Latest/beta releases, update.json, SHA256SUMS.txt,
# and download reachability for both beta and stable streams (add --verify-hashes for full SHA-256):
python3 tools/release/check-github.py

# Fetch real CI-built GitHub binaries into target/updater-sandbox/ and prove unpack, --version,
# tampered-hash refusal, live GitHub self-update, and .old cleanup on next start:
python3 tools/release/sandbox-update-test.py --channel both

# Save Beta #1 before publishing Beta #2, then prove unmodified Beta #1 -> live Beta #2 upgrade:
python3 tools/release/sandbox-update-test.py --channel beta --save-archive target/release-cache/beta1.tar.gz
# (after you run Beta #2:)
python3 tools/release/sandbox-update-test.py --channel beta --from-archive target/release-cache/beta1.tar.gz --strict-upgrade
```

**What these do not test**, and only a real release or beta can: the workflow's own steps on
GitHub, the release builds (these are debug builds), the planner finding a release at GitHub's
address, the restart from the window, and a second release to update to.

## A release, step by step

### By hand, on the Linux box

1. The next number after the last:

   ```
   git tag --list 'v*'
   ```

2. On the pushed head of `main`, CI green on it:

   ```
   git fetch buzz && git status -sb
   gh run list --workflow CI --limit 1
   ```

3. The tag, and its push. **This is the action that releases.**

   ```
   git tag v0_0_2
   git push buzz v0_0_2
   ```

4. Watch, if wanted:

   ```
   gh run watch $(gh run list --workflow "release builds" --limit 1 --json databaseId --jq '.[0].databaseId')
   ```

### Automated, on GitHub, started by that push (about an hour)

| Job, and where | What it runs |
|---|---|
| **What this run builds** - GitHub, Linux | `tools/release/what.sh`: from the tag, release 0.0.2 of the stable channel |
| **Linux** - GitHub, Ubuntu 22.04 | `tools/package.sh deb` (the release build, stripped, and the `.deb`); `dist/planner --version` held to the version, channel and commit; `xvfb-run dist/planner` once, to open and paint; `tar -czf` the archive; `sha256sum` |
| **Windows** - GitHub, Windows | `cargo build --release -p mp-gui --bin planner`; `planner.exe --version` held the same way; `planner.exe` once, to open and paint; `Compress-Archive`; `Get-FileHash` |
| **macOS** - GitHub, macOS | `cargo build --release` for `aarch64-apple-darwin` and for `x86_64-apple-darwin`; `lipo -create` and `strip` into one universal planner; `--version` held the same way; `otool -L` (it links macOS alone); the planner once, to open and paint; `tar -czf`; `shasum -a 256` |
| **GitHub release** - GitHub, Linux, after all three | `tools/release/notes.py section` (the advisories fixed and the dependency changes since the last release tag); `tools/release/manifest.py write` (`update.json`); `gh release create "$TAG"` for its own separate versioned & dated GitHub Release (`MissionPlannerRust v0_0_X (YYYY-MM-DD)`, never accumulating earlier releases), marked Latest; `gh release upload "$TAG" update.json`, last; `tools/release/manifest.py verify` on the published address; `tools/release/notes.py prepend`, then `git commit` and `git push origin main` of `RELEASE_NOTES.md` as `github-actions[bot]` |

### By hand afterwards, on the Linux box

```
gh release view v0_0_2 --json assets --jq '.assets[].name'     # seven files, update.json among them
git pull buzz main                                              # the RELEASE_NOTES.md commit
./target/debug/planner                                          # HELP > Check for Updates
```

Expect "Update Found: a development build to 0.0.2"; a release planner says "0.0.1 to 0.0.2".

## A beta, step by step

### By hand, on the Linux box

1. `main` pushed, and CI green on it. The beta is built from the head of `main` at the moment
   the run starts, so push first.

   ```
   git fetch buzz && git status -sb
   ```

2. Start the run. **This is the action that makes the beta.** No tag is made, moved or pushed.

   ```
   gh workflow run "release builds" -f channel=beta
   ```

   or, on GitHub: Actions > release builds > Run workflow > channel `beta` > Run workflow.

3. Wait about an hour (`gh run list --workflow "release builds" --limit 3` shows it).

Re-running a failed beta run (Re-run failed jobs) uses the workflow file of the commit it first
ran on; after a fix to the workflow, start a new run instead.

### Automated, on GitHub, started by that run

The same five jobs with the same commands, with these differences: `what.sh` answers "a beta"
with the last release's version, the build date and the commit (`tag=beta-YYYY-MM-DD-<sha7>`,
`label=beta-YYYY-MM-DD-<sha7>`, `deb=<ver>+beta.YYYYMMDD.<sha7>`); the `what` job ensures the
fixed `beta` pointer pre-release exists (`gh release create beta --prerelease`, nothing attached),
before anything is built; the builds are told they are the beta channel's; `publish` creates a
**separate dated pre-release** `beta-YYYY-MM-DD-<sha7>` titled `MissionPlannerRust beta YYYY-MM-DD (<sha7>)`
holding only that beta's exact seven files (its four downloads, `SHA256SUMS.txt`,
`RELEASE_NOTES.md`, and `update.json`), and then uploads that same `update.json` to the fixed
`beta` pointer pre-release so **HELP > Check for BETA Updates** (`releases/download/beta/update.json`)
always finds the newest dated beta — **earlier dated beta pre-releases are never deleted** (owner
ruling, 2026-12-28: each beta has its own dated pre-release on the Releases page so users can
download and try any prior beta without updating); the notes are on the release's page only -
**nothing is committed to the repository**. The workflow names no commit (`--target`) to GitHub
and asks the owner for no tag.

### By hand afterwards, on the Linux box

```
gh release list --limit 5
python3 tools/release/check-github.py
./target/debug/planner                                          # HELP > Check for BETA Updates
```

Expect a new separate dated pre-release `beta-YYYY-MM-DD-<sha7>` holding its exact seven files
(four downloads, `SHA256SUMS.txt`, `RELEASE_NOTES.md`, `update.json`), plus the fixed `beta`
pointer pre-release updated with the same `update.json`. Earlier dated betas remain untouched on
the Releases page.

## A build to look at, and no release

By hand: Actions > release builds > Run workflow, with the channel left at `none`. Automated: the
three builds, kept as the run's artifacts. Nothing is published, and each planner calls itself a
development build.

## When it goes wrong

| What happened | What to do, by hand |
|---|---|
| A build job failed for no reason of ours (a runner, a download) | Actions > the run > Re-run failed jobs. Only those rebuild. |
| A build job failed and the code needs a fix, and **nothing was published** | Fix on `main`, push, CI green. Then `git tag -d v0_0_2`, `git push buzz :refs/tags/v0_0_2`, and tag and push again. |
| The release **was published** and is wrong | Never move or reuse its tag: planners may already have it. Fix on `main` and release the next number. |
| The job *GitHub release* failed (the notes could not be computed, an upload failed, the check of the published release failed) | Re-run that job alone. The builds are kept, nothing rebuilds, and a release half made is completed. |
| `RELEASE_NOTES.md` could not be pushed to `main` | Re-run the job. Writing the same release twice changes nothing. |
| *GitHub release* fails with "HTTP 403: Resource not accessible by integration" | The workflow's own token was asked for something it may not do. It happened on 2026-11-18, when the workflow asked for a release at a named commit (`--target`), and again with the tag already pushed; since then it only attaches to the tag that started the run. If it returns, read what the failing `gh` command asked for. Re-running the job does not help: a re-run uses the workflow file of the run's own commit. |
| A planner says the check failed with a 404 | The newest release has no `update.json`: it was made before this workflow, or its release job did not finish. |

## Never

- Start a release or a beta any way but the owner doing it himself.
- Add a schedule, or any trigger that releases without him, to the workflow.
- Move or push a tag `beta`: GitHub keeps it for the pre-release, and nobody moves it.
- Move or reuse a release tag once its release is published.
- Edit `RELEASE_NOTES.md` or `update.json` by hand: the workflow writes both.

## Where it is

| What | Where |
|---|---|
| Build identity compiled in (`--version`) | `crates/mp-update/src/identity.rs` |
| Version parsing (`v0_0_2`, `0_0_2`, `0.0.2`) and ordering | `crates/mp-update/src/release.rs` |
| Manifest parsing & offer rules | `crates/mp-update/src/manifest.rs`, `check.rs` |
| Streaming download + SHA-256 + Cancel | `crates/mp-update/src/download.rs` |
| Safe `.tar.gz`/`.zip` staging unpack | `crates/mp-update/src/unpack.rs` |
| Trial run, rename swap with roll-back, `.old` cleanup, `.deb` path | `crates/mp-update/src/install.rs` |
| HELP buttons, dialogs, progress, daily check, `/update`, restart | `crates/mp-gui/src/help.rs` |
| "Check for updates at start" box (`chk_updateatstart`) | `crates/mp-gui/src/config/planner.rs` |
| Release workflow | `.github/workflows/release.yml` |
| What a workflow run builds | `tools/release/what.sh` |
| `update.json` writer & verifier | `tools/release/manifest.py` |
| Automated release notes (OSV advisories + `Cargo.lock` diff) | `tools/release/notes.py` |
| GitHub tags, manifests & tooling pre/post check (both streams) | `tools/release/check-github.py` |
| Real GitHub binary sandbox self-update test (Linux/macOS/Windows) | `tools/release/sandbox-update-test.py` |
| Local loopback self-update test | `tools/release/self-update-test.py` |
| Windows VM updater & self-replace proof scripts | `tools/win10/updater-test.ps1`, `tools/win10/self-replace-test.ps1` |
| macOS self-replace proof script | `tools/macos/self-replace-test.sh` |

---

## Updater design and technical reference

Why this updater replaces Mission Planner's C# `Utilities/Update.cs` + `Updater/Program.cs` (owner
ruling, 2026-11-18: *"i dont think i want it to work exactly like the old C# app ... write a
technical implementation plan that works on at least linux/macos/windows"*):
- Mission Planner's updater diffs ~1,300 loose `.NET` files with MD5 and hands off to a separate
  `Updater.exe`. MissionPlannerRust ships one binary with its licences and `sitl-wasm`, so
  archive-level updates with SHA-256 and in-process rename swap are simpler, safer, and need no
  second executable.
- `headless-planner` is an internal testing tool only and is not shipped, so no helper binary exists
  in user installs.
- The browser build (`wasm32`) leaves the updater out at compile time and hides both HELP buttons:
  the web page is always whatever GitHub Pages serves.

### Channels and `update.json`

Releases are hosted on **GitHub Releases** (public, anonymous HTTPS, no API rate limit, 2 GiB/file):

- **Stable:** each pushed tag (`v0_0_2`, `v0_0_3`, ...) gets its own separate versioned & dated
  GitHub Release (`MissionPlannerRust v0_0_2 (YYYY-MM-DD)`), marked `Latest`, so planners fetch
  `releases/latest/download/update.json`.
- **Beta:** each manual `channel=beta` run creates its own separate dated GitHub Pre-release
  (`beta-YYYY-MM-DD-<sha7>`, titled `MissionPlannerRust beta YYYY-MM-DD (<sha7>)`) holding only
  its own 7 files, and uploads that same `update.json` to the fixed `beta` pointer pre-release so
  planners fetch `releases/download/beta/update.json`. Earlier dated betas are never deleted.
  GitHub's `Latest` never points at a pre-release, so the two streams cannot be confused.
- **Master:** dropped (the C#'s AppVeyor feed is dead, and beta already tracks `main`).

Each release's `update.json` is written by `publish` from the exact files just uploaded (and
uploaded last, so no manifest ever points to missing assets):

```json
{
  "schema": 1,
  "channel": "stable",
  "version": "0.0.2",
  "tag": "v0_0_2",
  "commit": "42992d086a789143682f2997adc737545e3d8c2e",
  "built": "2026-11-20T03:10:00Z",
  "notes_url": "https://github.com/davidbuzz/MissionPlannerRust/releases/tag/v0_0_2",
  "assets": {
    "linux-x86_64":    { "name": "missionplanner-rust_0_0_2_linux-x86_64.tar.gz",   "size": 58623651, "sha256": "..." },
    "linux-x86_64-deb":{ "name": "missionplanner-rust_0.0.2_amd64.deb",              "size": 44743122, "sha256": "..." },
    "windows-x86_64":  { "name": "missionplanner-rust_0_0_2_windows-x86_64.zip",     "size": 54487793, "sha256": "..." },
    "macos-universal": { "name": "missionplanner-rust_0_0_2_macos-universal.tar.gz", "size": 91778607, "sha256": "..." }
  }
}
```

Each asset also carries its `url` (`releases/download/<tag>/<name>`). Any non-HTTPS manifest or
download URL is refused (except local loopback tests via `UpdateManifest`/`BetaUpdateManifest`).

### Build identity, checking, and install modes

- **Identity:** `release.yml` compiles version, channel, commit, and build timestamp into `planner`
  (`planner --version` prints them). A local `cargo build` without them is a **development build**:
  its HELP buttons still work (offering whatever the channel holds as `"a development build to
  ..."`), while the daily start-up check is skipped for dev builds.
- **Offer rules:**
  - *Check for Updates* (stable): offers when manifest `version` > installed `version` (ordered
    number-by-number, underscores or dots alike).
  - *Check for BETA Updates* (beta): offers when manifest `commit` != installed `commit` and
    manifest `built` > installed `built`.
  - *Start-up check:* once per day (`update_check` setting), unless disabled in CONFIG > Planner
    (*Check for updates at start*, `update_check_at_start`). Also checks beta when `beta_updates`
    is ticked.
  - Failures appear on the status line, never in a modal error box.
  - Settings overrides: `UpdateManifest` and `BetaUpdateManifest` point at alternate manifest URLs
    (for a fork or test).
- **Install behaviour by install type:**
  - **Writable archive install** (Linux `.tar.gz`, Windows `.zip`, macOS `.tar.gz`, or dev build):
    updates in place via the 7-step swap below.
  - **Debian `.deb` install** (`/usr/bin`): downloads the new `.deb` into Downloads, verifies its
    SHA-256, and shows `sudo apt install <path>`.
  - **Unwritable directory:** write test fails cleanly with `"Unable to write to the install
    directory"` and the release page link; no elevation is requested.
  - **Browser (`wasm32`):** disabled at compile time.

### Seven-step in-place swap (no helper binary)

1. **Download** archive to `<install>/.update/` with progress dialog and Cancel.
2. **Verify** exact byte size and SHA-256 against `update.json` (mismatch stops untouched).
3. **Unpack** into `<install>/.update/staged/`, refusing any path traversal or symlink.
4. **Trial run:** execute `staged/planner --version` and require the manifest's version and commit
   (catches glibc/architecture mismatch before touching the install).
5. **Swap:** rename each installed file to `<file>.old` and rename its staged replacement into
   place; any failure rolls everything back.
6. **Restart:** start the new planner and exit. **With a vehicle link open, never restart** — report
   that the update takes effect on the next start.
7. **Next start:** delete the listed `.old` files and `.update/` (recorded in `.update-old.txt`).

### Trust & dependencies

- Integrity: HTTPS to GitHub + SHA-256 from `update.json`. Authenticity rests on the GitHub account.
- **No signing** (owner ruling, 2026-11-18).
- Neither `self_update` nor `self-replace` is used: `install.rs` implements the rename swap and
  rollback directly in ~40 lines; only `tar` 0.4 was added alongside existing `sha2`, `flate2`,
  `ureq`, `zip`, and `serde_json`.

### Owner decisions log

| Date | Decision |
|---|---|
| 2026-11-18 | **No automated releases, ever** — no schedule or branch trigger; owner always triggers by hand. |
| 2026-11-18 | **No `v0_0_2` tag yet** — deliberate until updater testing is judged adequate. |
| 2026-11-18 | Tag format stays `v0_0_2` (underscores); `.deb` uses dots (`0.0.2`). |
| 2026-11-18 | `.deb` installs download + verify the new `.deb` and display `sudo apt install`. |
| 2026-11-18 | No signing, no master channel (Ctrl on beta button does nothing), no restart while connected. |
| 2026-11-18 | Start-up check once daily with a CONFIG > Planner opt-out box (`chk_updateatstart`). |
| 2026-11-18 | Beta builds head of `main` with no tag asked of the owner; release notes 100% automated. |
| 2026-12-28 | **Separate dated/versioned GitHub Release per build** for both beta (`beta-YYYY-MM-DD-<sha7>`) and stable (`v0_0_X (YYYY-MM-DD)`), never accumulating older builds in one release and never running `gh release delete-asset`. |

### Platform self-replace proofs (Windows & macOS)

Tested 2026-11-18 before writing `install.rs` (scripts kept in `tools/win10/self-replace-test.ps1`
and `tools/macos/self-replace-test.sh`):

1. **Always replace by renaming a fresh file into place, never by writing into the installed file.**
   - **Windows** (`tiny10`, NTFS): refuses overwrite and delete of a running `.exe`, **allows rename**
     to `.old`, allows moving the new `.exe` into place and starting it, and deletes `.old` on next
     start.
   - **macOS** (Apple Silicon, macOS 26.3, APFS): writing directly into a running binary appears to
     succeed and then **SIGKILLs (`signal 9`) the binary at next start** due to code-signing/vnode
     caching. Renaming the running file aside and moving a fresh file into place works cleanly with
     no quarantine mark (so no second Privacy & Security prompt). Note: the universal binary's Intel
     half is unsigned by the linker, so check `codesign -v --arch arm64`.
   - **Linux:** refuses overwrite of a running binary (`ETXTBSY`), allows rename + move cleanly.

### What is proven, and what remains

- **Unit & tooling tests:** `cargo test -p mp-update` (23 unit tests + 6 `manifest_tool` tests,
  including offline `check-github.py` drift tests across multiple stable and dated beta releases and
  `sandbox-update-test.py` traversal/symlink refusal); `help.rs` tests; headless `help.gui`,
  `help-devbuild.gui`, `config-planner.gui`.
- **Self-update proofs:**
  - Local loopback `self-update-test.py` (2026-11-18): **16/16** on Linux x86-64, macOS 26.3 Apple
    Silicon, and Windows 10 VM (`tiny10`).
  - Live GitHub CI binary sandbox test `sandbox-update-test.py --channel both` (2026-12-28, against
    live GitHub Beta #1 `89e71ed` Linux archive): **23/23** (unpack, `--version`, tampered-hash
    refusal, live GitHub `/updatebeta` self-replace, next-start `.old` cleanup).
- **Still to prove on real platforms:**
  - Pure unmodified Beta #1 → Beta #2 upgrade on Linux, Windows, and macOS (after publishing Beta #2
    as a dated pre-release).
  - First tagged stable release (`v0_0_2` when owner decides): `--latest`, automated `RELEASE_NOTES.md`
    commit to `main`, and stable `/update`.
  - macOS Finder launch after update, Intel Mac, Windows MSVC CI build under Windows Defender, and
    Linux staged `--version` refusal on glibc < 2.35.
