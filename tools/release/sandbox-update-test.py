#!/usr/bin/env python3
"""Sandbox self-update test using REAL CI-built release binaries fetched from GitHub.

Works on Linux, Windows, and macOS with Python 3 stdlib only. Never modifies GitHub, the user's
config, or any directory outside the sandbox.

    # Verify the live GitHub beta binary can unpack, start, refuse a bad hash, and self-update
    # directly from real GitHub (releases/download/beta/update.json):
    tools/release/sandbox-update-test.py --channel beta

    # Same, while saving a copy of Beta #1's archive before publishing Beta #2:
    tools/release/sandbox-update-test.py --channel beta \\
        --save-archive target/release-cache/beta-saved.tar.gz

    # Pure unmodified Beta #1 -> live GitHub Beta #2 upgrade (ZERO MP_UPDATE_IDENTITY override):
    tools/release/sandbox-update-test.py --channel beta \\
        --from-archive target/release-cache/beta-saved.tar.gz --strict-upgrade

    # Same for the stable release stream (releases/latest/download/update.json):
    tools/release/sandbox-update-test.py --channel stable

What it proves in an isolated sandbox (under target/updater-sandbox/ when inside the repo):
  1. Fetches the channel's live update.json anonymously from GitHub (or --manifest), downloads the
     real CI archive for this OS, and verifies its exact byte size and SHA-256.
  2. Unpacks the archive as a user would (refusing any path traversal), checks all expected bundled
     files (planner, LICENSE, NOTICE, THIRD_PARTY_LICENSES, README.md, BUILD-INFO.txt, sitl-wasm/),
     and verifies `planner --version` runs on this machine and matches update.json.
  3. Proves the real CI binary refuses a tampered download (mismatched SHA-256 via loopback server)
     and leaves the sandbox install untouched.
  4. Runs the real CI binary's `/updatebeta` (or `/update`) against REAL GitHub with a clean empty
     config.xml (using the binary's compiled-in GitHub URL, ureq+rustls, real CDN redirect):
     downloads, verifies SHA-256, unpacks, trial-runs `--version`, swaps itself over the running
     binary, and restarts as the target release.
  5. Runs a second time with its real compiled-in identity (no env override): confirms
     "No update available." against live GitHub and that all .old files were cleaned up.

Exit code is 0 when every check passes, or the number of failed checks (capped at 125).
"""

import argparse
import hashlib
import http.server
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import urllib.error
import urllib.request
import zipfile

WINDOWS = os.name == "nt"
EXE = "planner.exe" if WINDOWS else "planner"
PLATFORM = (
    "windows-x86_64"
    if WINDOWS
    else "macos-universal"
    if sys.platform == "darwin"
    else "linux-x86_64"
)
REPO_URL = "https://github.com/davidbuzz/MissionPlannerRust"
VERSION_RE = re.compile(
    r"^planner (\S+) \((stable|beta), commit ([0-9a-f]+)(?:, built (\S+))?\)$"
)
EXPECTED_BUNDLE = (
    EXE,
    "LICENSE",
    "NOTICE",
    "THIRD_PARTY_LICENSES",
    "README.md",
    "BUILD-INFO.txt",
)


class Checker:
    def __init__(self):
        self.passed = 0
        self.failed = 0

    def section(self, title):
        print(f"\n== {title}", flush=True)

    def check(self, label, ok, detail=""):
        if ok:
            self.passed += 1
            suffix = f" ({detail})" if detail and "\n" not in detail else ""
            print(f"  ok   {label}{suffix}", flush=True)
        else:
            self.failed += 1
            suffix = f": {detail}" if detail else ""
            print(f"  FAIL {label}{suffix}", flush=True)
        return ok

    def note(self, label, detail=""):
        suffix = f": {detail}" if detail else ""
        print(f"  note {label}{suffix}", flush=True)


def sha256_file(path):
    h = hashlib.sha256()
    size = 0
    with open(path, "rb") as f:
        while chunk := f.read(1 << 20):
            h.update(chunk)
            size += len(chunk)
    return h.hexdigest(), size


def fetch_bytes(url, timeout=60):
    req = urllib.request.Request(url, headers={"User-Agent": "missionplanner-rust-sandbox-test"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.status, resp.read()


def download_to(url, dest, timeout=300):
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".part")
    req = urllib.request.Request(url, headers={"User-Agent": "missionplanner-rust-sandbox-test"})
    h = hashlib.sha256()
    size = 0
    with urllib.request.urlopen(req, timeout=timeout) as resp, open(tmp, "wb") as out:
        while chunk := resp.read(1 << 20):
            out.write(chunk)
            h.update(chunk)
            size += len(chunk)
    tmp.replace(dest)
    return h.hexdigest(), size


def safe_unpack(archive_path, install_dir):
    """Unpack a release .tar.gz or .zip stripping its single top-level folder, rejecting traversal."""
    install_dir.mkdir(parents=True, exist_ok=True)
    name = archive_path.name.lower()
    entries = []
    if name.endswith(".zip"):
        with zipfile.ZipFile(archive_path, "r") as z:
            for info in z.infolist():
                norm = info.filename.replace("\\", "/")
                parts = pathlib.PurePosixPath(norm).parts
                if not parts or parts[0] == "/" or ".." in parts:
                    raise ValueError(f"unsafe zip entry: {info.filename!r}")
                entries.append(parts)
            tops = {p[0] for p in entries}
            strip = len(tops) == 1
            for info in z.infolist():
                if info.is_dir():
                    continue
                parts = pathlib.PurePosixPath(info.filename.replace("\\", "/")).parts
                rel = pathlib.Path(*parts[1:]) if strip else pathlib.Path(*parts)
                if not str(rel) or str(rel) == ".":
                    continue
                target = install_dir / rel
                target.parent.mkdir(parents=True, exist_ok=True)
                with z.open(info, "r") as src, open(target, "wb") as dst:
                    shutil.copyfileobj(src, dst)
    else:
        with tarfile.open(archive_path, "r:gz") as tar:
            members = tar.getmembers()
            for m in members:
                if m.issym() or m.islnk():
                    raise ValueError(f"unexpected link in archive: {m.name!r}")
                parts = pathlib.PurePosixPath(m.name).parts
                if not parts or parts[0] == "/" or ".." in parts:
                    raise ValueError(f"unsafe tar entry: {m.name!r}")
                entries.append(parts)
            tops = {p[0] for p in entries}
            strip = len(tops) == 1
            for m in members:
                if not m.isfile():
                    continue
                parts = pathlib.PurePosixPath(m.name).parts
                rel = pathlib.Path(*parts[1:]) if strip else pathlib.Path(*parts)
                if not str(rel) or str(rel) == ".":
                    continue
                target = install_dir / rel
                target.parent.mkdir(parents=True, exist_ok=True)
                src = tar.extractfile(m)
                if src is not None:
                    with src, open(target, "wb") as dst:
                        shutil.copyfileobj(src, dst)
                    if m.mode & 0o111:
                        os.chmod(target, m.mode & 0o777)
    return len(entries)


def parse_planner_version(planner_path):
    env = {k: v for k, v in os.environ.items() if k != "MP_UPDATE_IDENTITY"}
    proc = subprocess.run(
        [str(planner_path), "--version"],
        capture_output=True,
        text=True,
        env=env,
        timeout=120,
    )
    said = proc.stdout.strip()
    m = VERSION_RE.fullmatch(said)
    if proc.returncode != 0 or not m:
        return proc.returncode, said, None
    return 0, said, {
        "version": m.group(1),
        "channel": m.group(2),
        "commit": m.group(3),
        "built": m.group(4) or "",
    }


def identity_matches_manifest(ident, manifest):
    if not ident:
        return False
    return (
        ident["version"] == manifest["version"]
        and ident["channel"] == manifest["channel"]
        and manifest["commit"].startswith(ident["commit"])
        and len(ident["commit"]) >= 7
        and (not ident["built"] or ident["built"] == manifest["built"])
    )


class LoopbackHandler(http.server.BaseHTTPRequestHandler):
    pages = {}

    def do_GET(self):  # noqa: N802
        body = self.pages.get(self.path)
        if body is None:
            self.send_response(404)
            self.end_headers()
            return
        self.send_response(200)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_args):
        pass


def default_dirs():
    """Keep cache and sandbox inside <repo>/target/ when running inside the repository."""
    script = pathlib.Path(__file__).resolve()
    maybe_repo = script.parents[2] if len(script.parents) >= 3 else None
    if maybe_repo and (maybe_repo / "Cargo.toml").is_file() and (maybe_repo / "crates/mp-update").is_dir():
        target = maybe_repo / "target"
        target.mkdir(parents=True, exist_ok=True)
        return target / "release-cache", target / "updater-sandbox"
    tmp = pathlib.Path(tempfile.gettempdir())
    return tmp / "mp-release-cache", tmp / "mp-updater-sandbox"


def run_tampered_hash_test(chk, work, install, planner, archive_path, channel, manifest):
    chk.section("Tampered-download refusal (loopback server against real CI binary)")
    archive_bytes = archive_path.read_bytes()
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), LoopbackHandler)
    base = f"http://127.0.0.1:{server.server_address[1]}"
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        asset_name = manifest["assets"][PLATFORM]["name"]
        bad_manifest = json.dumps({
            "schema": 1,
            "channel": channel,
            "version": manifest["version"],
            "tag": manifest["tag"],
            "commit": manifest["commit"],
            "built": manifest["built"],
            "notes_url": f"{base}/notes",
            "assets": {
                PLATFORM: {
                    "name": asset_name,
                    "url": f"{base}/files/{asset_name}",
                    "size": len(archive_bytes),
                    "sha256": hashlib.sha256(b"tampered-not-the-archive").hexdigest(),
                }
            },
        }).encode("utf-8")
        LoopbackHandler.pages = {
            "/update.json": bad_manifest,
            f"/files/{asset_name}": archive_bytes,
        }
        bad_cfg = work / "config-tampered.xml"
        key = "BetaUpdateManifest" if channel == "beta" else "UpdateManifest"
        bad_cfg.write_text(
            f'<?xml version="1.0" encoding="utf-8"?><Config><{key}>{base}/update.json</{key}></Config>',
            encoding="utf-8",
        )
        before_planner = planner.read_bytes()
        before_license = (install / "LICENSE").read_bytes()
        env = {
            **os.environ,
            "MP_CONFIG_XML": str(bad_cfg),
            "MP_UPDATE_DIR": str(install),
            "MP_UPDATE_IDENTITY": f"0,{channel},{'0' * 40},2020-01-01T00:00:00Z",
        }
        switch = "/updatebeta" if channel == "beta" else "/update"
        proc = subprocess.run([str(planner), switch], capture_output=True, text=True, env=env, timeout=300)
        chk.check("tampered download is refused (exit 1)", proc.returncode == 1, f"exit={proc.returncode}")
        chk.check(
            "stderr reports hash mismatch",
            "does not match hash" in proc.stderr,
            proc.stderr.strip(),
        )
        chk.check(
            "sandbox install is untouched after refusal",
            planner.read_bytes() == before_planner
            and (install / "LICENSE").read_bytes() == before_license
            and not (install / (EXE + ".old")).exists(),
        )
    finally:
        server.shutdown()


def run_channel(chk, args, channel, default_sandbox_root):
    manifest_url = args.manifest or (
        f"{REPO_URL}/releases/download/beta/update.json"
        if channel == "beta"
        else f"{REPO_URL}/releases/latest/download/update.json"
    )
    print(f"\n=== Channel: {channel} ({PLATFORM} on {sys.platform}) ===\nManifest: {manifest_url}", flush=True)

    chk.section(f"[{channel}] Fetch live manifest & real CI archive")
    try:
        status, raw = fetch_bytes(manifest_url)
    except urllib.error.HTTPError as err:
        if err.code == 404 and channel == "stable" and not args.require_stable and not args.manifest:
            chk.note(
                "stable releases/latest/download/update.json returned HTTP 404",
                "Latest release is still a pre-updater tag; pass --require-stable to fail instead",
            )
            return
        chk.check(f"fetch {manifest_url}", False, f"HTTP {err.code}")
        return
    except OSError as err:
        chk.check(f"fetch {manifest_url}", False, str(err))
        return

    chk.check("manifest fetched (HTTP 200)", status == 200, f"HTTP {status}")
    manifest = json.loads(raw.decode("utf-8"))
    chk.check("manifest schema == 1", manifest.get("schema") == 1, str(manifest.get("schema")))
    chk.check("manifest channel matches", manifest.get("channel") == channel, str(manifest.get("channel")))
    asset = manifest.get("assets", {}).get(PLATFORM)
    if not chk.check(f"manifest lists platform {PLATFORM}", isinstance(asset, dict), str(list(manifest.get("assets", {}).keys()))):
        return

    cache_dir = pathlib.Path(args.cache_dir)
    live_archive = cache_dir / asset["name"]
    need_download = True
    if live_archive.is_file():
        have_sha, have_size = sha256_file(live_archive)
        if have_sha == asset["sha256"] and have_size == asset["size"]:
            need_download = False
            chk.check(
                "cached GitHub archive matches live manifest size & SHA-256",
                True,
                f"{live_archive} ({have_size >> 20} MB)",
            )
    if need_download:
        print(f"  downloading {asset['url']} ({asset['size'] >> 20} MB)...", flush=True)
        got_sha, got_size = download_to(asset["url"], live_archive)
        chk.check(
            "downloaded GitHub archive matches live manifest size & SHA-256",
            got_sha == asset["sha256"] and got_size == asset["size"],
            f"size={got_size} (want {asset['size']}), sha={got_sha[:16]}",
        )

    if args.save_archive:
        saved = pathlib.Path(args.save_archive)
        saved.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(live_archive, saved)
        chk.check("saved verified archive copy", saved.is_file() and saved.stat().st_size == asset["size"], str(saved))

    start_archive = pathlib.Path(args.from_archive).resolve() if args.from_archive else live_archive
    if not chk.check("starting archive exists", start_archive.is_file(), str(start_archive)):
        return

    sandbox_parent = pathlib.Path(args.workdir) if args.workdir else default_sandbox_root
    sandbox_parent.mkdir(parents=True, exist_ok=True)
    work = pathlib.Path(tempfile.mkdtemp(prefix=f"run-{channel}-", dir=sandbox_parent))
    try:
        install = work / "install"
        chk.section(f"[{channel}] Unpack archive & verify real CI binary in sandbox")
        count = safe_unpack(start_archive, install)
        chk.check("archive unpacked cleanly with no path traversal", count > 0, f"{count} entries")
        missing = [f for f in EXPECTED_BUNDLE if not (install / f).is_file()]
        has_sitl = (install / "sitl-wasm").is_dir()
        chk.check("archive contains expected bundle files and sitl-wasm/", not missing and has_sitl, f"missing={missing}, sitl-wasm={has_sitl}")

        planner = install / EXE
        rc, said, start_ident = parse_planner_version(planner)
        chk.check("real CI binary runs `--version` cleanly on this OS", rc == 0 and start_ident is not None, said)
        if not args.from_archive:
            chk.check(
                "binary compiled-in identity matches live update.json",
                identity_matches_manifest(start_ident, manifest),
                said,
            )

        if not args.skip_tampered and start_ident is not None:
            run_tampered_hash_test(chk, work, install, planner, live_archive, channel, manifest)

        # Decide whether we need MP_UPDATE_IDENTITY (same-release self-test) or none (real upgrade).
        is_same_target = identity_matches_manifest(start_ident, manifest)
        use_identity_door = is_same_target and not args.strict_upgrade
        if args.strict_upgrade and is_same_target:
            chk.check(
                "--strict-upgrade requires starting archive to differ from target manifest",
                False,
                f"both are {said}",
            )
            return

        chk.section(
            f"[{channel}] Live GitHub self-update in sandbox"
            + (" (real unmodified upgrade)" if not use_identity_door else " (same-release self-update via MP_UPDATE_IDENTITY)")
        )
        # Sentinel LICENSE lets us verify the old file is truly moved to LICENSE.old and replaced.
        sentinel = b"sentinel-license-before-sandbox-update\n"
        (install / "LICENSE").write_bytes(sentinel)

        # Clean empty config.xml -> binary uses its compiled-in real GitHub URL unless --manifest was set.
        cfg = work / "config-live.xml"
        if args.manifest:
            key = "BetaUpdateManifest" if channel == "beta" else "UpdateManifest"
            cfg.write_text(
                f'<?xml version="1.0" encoding="utf-8"?><Config><{key}>{args.manifest}</{key}></Config>',
                encoding="utf-8",
            )
        else:
            cfg.write_text('<?xml version="1.0" encoding="utf-8"?><Config></Config>', encoding="utf-8")

        base_env = {k: v for k, v in os.environ.items() if k != "MP_UPDATE_IDENTITY"}
        base_env["MP_CONFIG_XML"] = str(cfg)
        base_env["MP_UPDATE_DIR"] = str(install)
        run_env = dict(base_env)
        if use_identity_door:
            run_env["MP_UPDATE_IDENTITY"] = f"0,{channel},{'0' * 40},2020-01-01T00:00:00Z"

        switch = "/updatebeta" if channel == "beta" else "/update"
        proc = subprocess.run([str(planner), switch], capture_output=True, text=True, env=run_env, timeout=600)
        chk.check(f"real CI binary `{switch}` against GitHub exits 0", proc.returncode == 0, f"exit={proc.returncode}\n{proc.stdout}{proc.stderr}")
        chk.check("reported Update Found", "Update Found:" in proc.stdout, proc.stdout.strip())
        chk.check("reported Update installed", "Update installed:" in proc.stdout, proc.stdout.strip())
        if proc.stdout.strip():
            for line in proc.stdout.strip().splitlines():
                print(f"    | {line}", flush=True)

        chk.check("running binary moved aside as .old", (install / (EXE + ".old")).is_file())
        chk.check(
            "old LICENSE moved aside as LICENSE.old and replaced by real GPLv3 LICENSE",
            (install / "LICENSE.old").is_file()
            and (install / "LICENSE.old").read_bytes() == sentinel
            and (install / "LICENSE").read_bytes() != sentinel
            and b"GNU GENERAL PUBLIC LICENSE" in (install / "LICENSE").read_bytes(),
        )
        chk.check(".update staging folder cleaned up", not (install / ".update").exists())
        chk.check(".update-old.txt records moved-aside files", (install / ".update-old.txt").is_file())

        rc2, said2, after_ident = parse_planner_version(planner)
        chk.check(
            "newly installed binary starts and matches target update.json",
            rc2 == 0 and identity_matches_manifest(after_ident, manifest),
            said2,
        )

        chk.section(f"[{channel}] Next start with real compiled-in identity (no override)")
        proc2 = subprocess.run([str(planner), switch], capture_output=True, text=True, env=base_env, timeout=180)
        chk.check(
            "reports No update available against live GitHub",
            proc2.returncode == 0 and "No update available." in proc2.stdout,
            f"exit={proc2.returncode}\n{proc2.stdout}{proc2.stderr}",
        )
        remaining_old = sorted(
            str(p.relative_to(install)) for p in install.rglob("*.old") if p.is_file()
        )
        chk.check(
            "all .old backup files and .update-old.txt cleaned up",
            not remaining_old and not (install / ".update-old.txt").exists(),
            f"leftover={remaining_old}",
        )
    finally:
        if args.keep_sandbox:
            print(f"\nSandbox kept at: {work}", flush=True)
        else:
            shutil.rmtree(work, ignore_errors=True)


def main():
    default_cache, default_sandbox_root = default_dirs()
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--channel", choices=["beta", "stable", "both"], default="both")
    parser.add_argument("--manifest", help="Manifest URL (default: live GitHub channel update.json)")
    parser.add_argument("--from-archive", help="Start sandbox from a saved older archive (tests real upgrade)")
    parser.add_argument("--strict-upgrade", action="store_true", help="Never use MP_UPDATE_IDENTITY; require starting binary to be genuinely older than target manifest")
    parser.add_argument("--require-stable", action="store_true", help="Fail if stable releases/latest/download/update.json is 404")
    parser.add_argument("--save-archive", help="Save a copy of the downloaded live GitHub archive to this path")
    parser.add_argument("--cache-dir", default=str(default_cache), help="Cache directory for verified GitHub downloads")
    parser.add_argument("--workdir", help="Parent directory for the sandbox")
    parser.add_argument("--keep-sandbox", action="store_true", help="Leave the sandbox directory on disk after running")
    parser.add_argument("--skip-tampered", action="store_true", help="Skip the loopback tampered-hash refusal test")
    args = parser.parse_args()

    if args.channel == "both" and (args.manifest or args.from_archive or args.save_archive):
        sys.exit("sandbox-update-test: --manifest, --from-archive, and --save-archive require --channel beta or --channel stable")

    chk = Checker()
    channels = ["beta", "stable"] if args.channel == "both" else [args.channel]
    for channel in channels:
        run_channel(chk, args, channel, default_sandbox_root)

    print(f"\nsandbox-update-test: {chk.passed} passed, {chk.failed} failed", flush=True)
    sys.exit(min(chk.failed, 125))


if __name__ == "__main__":
    main()
