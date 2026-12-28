#!/usr/bin/env python3
"""Pre- and post-validation of GitHub's user-visible release/version state and local release tooling.

Read-only: never tags, pushes, creates, edits, or publishes anything on GitHub.

    tools/release/check-github.py [--verify-hashes] [--require-stable-manifest]
                                  [--remote buzz] [--repo davidbuzz/MissionPlannerRust]
    tools/release/check-github.py --fixture <dir>   # offline self-test fixture

What it checks:
  1. Tooling alignment: Cargo.toml, crates/mp-update/src/manifest.rs, tools/release/manifest.py,
     tools/release/what.sh, and .github/workflows/release.yml agree on schema, platform keys,
     repository URL, tag grammar, and that release.yml has no automated release trigger.
  2. Remote tags & GitHub releases: every remote v* tag parses cleanly as a release version, local
     and remote v* tags match, `git describe --tags --abbrev=0 --match 'v[0-9]*'` resolves on HEAD,
     the Latest release is the highest non-prerelease v* tag, and the beta release is a prerelease
     (never Latest).
  3. Channel manifests & release assets (beta and stable): fetches public update.json anonymously
     (the exact path the planner takes), checks every field against mp-update's contract, verifies
     commit reachability and version alignment, checks the release has the exact 7 expected assets
     with no stray files, checks SHA256SUMS.txt agrees with update.json, checks notes_url returns
     HTTP 200, and checks every asset download URL responds with the exact size (and SHA-256 with
     --verify-hashes).
  4. Beta progression info: compares the live beta commit with remote/local main so you can see
     whether a newer beta would be offered as an update.

Exit code is 0 when every check passes, or the number of failed checks (capped at 125).
"""

import argparse
import hashlib
import json
import os
import pathlib
import re
import subprocess
import sys
import urllib.error
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parents[2]
EXPECTED_SCHEMA = 1
EXPECTED_PLATFORMS = (
    ("linux-x86_64", "_linux-x86_64.tar.gz"),
    ("linux-x86_64-deb", "_amd64.deb"),
    ("windows-x86_64", "_windows-x86_64.zip"),
    ("macos-universal", "_macos-universal.tar.gz"),
)
PRE_UPDATER_TAGS = {"v0_0_0", "v0_0_1"}
HEX40 = re.compile(r"^[0-9a-f]{40}$")
HEX64 = re.compile(r"^[0-9a-f]{64}$")
ISO_UTC = re.compile(r"^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}Z$")
VERSION_TAG = re.compile(r"^v(\d+(?:[._]\d+)*)$")
# Historical beta downloads preserved on the rolling `beta` pre-release (both pre-date `beta-<sha7>`
# and dated `beta-YYYY-MM-DD-<sha7>` forms).
PRIOR_BETA_ASSET = re.compile(
    r"^missionplanner-rust_(?:"
    r"beta-(?:\d{4}-\d{2}-\d{2}-)?[0-9a-f]{7}_(?:linux-x86_64\.tar\.gz|windows-x86_64\.zip|macos-universal\.tar\.gz)"
    r"|\d+(?:\.\d+)*\+beta\.(?:\d{8}\.)?[0-9a-f]{7}_amd64\.deb"
    r")$"
)


class Checker:
    def __init__(self):
        self.passed = 0
        self.failed = 0
        self.notes = 0

    def section(self, title):
        print(f"\n== {title}", flush=True)

    def check(self, label, ok, detail=""):
        if ok:
            self.passed += 1
            suffix = f" ({detail})" if detail else ""
            print(f"  ok   {label}{suffix}", flush=True)
        else:
            self.failed += 1
            suffix = f": {detail}" if detail else ""
            print(f"  FAIL {label}{suffix}", flush=True)
        return ok

    def note(self, label, detail=""):
        self.notes += 1
        suffix = f": {detail}" if detail else ""
        print(f"  note {label}{suffix}", flush=True)


def parse_version(text):
    """Parse v0_0_2, 0_0_2, or 0.0.2 into a tuple of ints, matching ReleaseVersion::parse."""
    raw = text.strip()
    if raw.startswith(("v", "V")):
        raw = raw[1:]
    parts = re.split(r"[._]", raw)
    if not parts or any(not p.isdigit() for p in parts):
        return None
    return tuple(int(p) for p in parts)


def format_version(nums):
    return ".".join(str(n) for n in nums)


def repo_from_cargo(root):
    text = (root / "Cargo.toml").read_text(encoding="utf-8")
    m = re.search(r'^repository\s*=\s*"([^"]+)"', text, re.MULTILINE)
    if not m:
        return None, None
    url = m.group(1).rstrip("/")
    m2 = re.fullmatch(r"https://github\.com/([^/]+/[^/]+)", url)
    return url, (m2.group(1) if m2 else None)


def git_run(args, root=ROOT, check=False):
    proc = subprocess.run(
        ["git", *args],
        cwd=root,
        capture_output=True,
        text=True,
        timeout=30,
    )
    if check and proc.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} failed: {proc.stderr.strip()}")
    return proc


def detect_token():
    for key in ("GH_TOKEN", "GITHUB_TOKEN"):
        val = os.environ.get(key, "").strip()
        if val:
            return val
    try:
        proc = subprocess.run(
            ["gh", "auth", "token"],
            capture_output=True,
            text=True,
            timeout=5,
        )
        if proc.returncode == 0 and proc.stdout.strip():
            return proc.stdout.strip()
    except OSError:
        pass
    return None


class Source:
    """Fetches GitHub API JSON and public URLs (live HTTPS, or offline fixture dir)."""

    def __init__(self, repo, fixture_dir=None):
        self.repo = repo
        self.repo_url = f"https://github.com/{repo}"
        self.fixture = pathlib.Path(fixture_dir) if fixture_dir else None
        self.token = None if self.fixture else detect_token()

    def _fixture_path(self, url):
        assert self.fixture is not None
        prefix = self.repo_url + "/"
        if url.startswith(prefix):
            return self.fixture / "files" / url[len(prefix):]
        return None

    def api_json(self, path):
        if self.fixture is not None:
            name = path.strip("/").replace("/", "_") + ".json"
            target = self.fixture / name
            if not target.is_file():
                raise FileNotFoundError(f"fixture missing {target}")
            return json.loads(target.read_text(encoding="utf-8"))
        url = f"https://api.github.com/repos/{self.repo}/{path.lstrip('/')}"
        headers = {
            "Accept": "application/vnd.github+json",
            "User-Agent": "missionplanner-rust-check",
        }
        if self.token:
            headers["Authorization"] = f"Bearer {self.token}"
        req = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(req, timeout=30) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def get_public(self, url):
        """Anonymous public GET (the exact path a user's planner takes). Returns (status, bytes)."""
        if self.fixture is not None:
            path = self._fixture_path(url)
            if path is None or not path.is_file():
                return 404, b""
            return 200, path.read_bytes()
        req = urllib.request.Request(url, headers={"User-Agent": "missionplanner-rust-check"})
        try:
            with urllib.request.urlopen(req, timeout=60) as resp:
                return resp.status, resp.read()
        except urllib.error.HTTPError as err:
            return err.code, b""

    def check_url_status(self, url):
        """Return HTTP status for a public page/URL (HEAD, falling back to Range GET)."""
        if self.fixture is not None:
            path = self._fixture_path(url)
            return 200 if (path is not None and path.is_file()) else 404
        for method, extra in (("HEAD", {}), ("GET", {"Range": "bytes=0-0"})):
            req = urllib.request.Request(
                url,
                method=method,
                headers={"User-Agent": "missionplanner-rust-check", **extra},
            )
            try:
                with urllib.request.urlopen(req, timeout=30) as resp:
                    return resp.status
            except urllib.error.HTTPError as err:
                if err.code in (403, 405) and method == "HEAD":
                    continue
                return err.code
        return 0

    def check_asset(self, url, verify_hash=False):
        """Check asset reachability and size; if verify_hash, also stream full SHA-256.

        Returns (ok, size, sha256_or_none, error_text).
        """
        if self.fixture is not None:
            path = self._fixture_path(url)
            if path is None or not path.is_file():
                return False, None, None, "404 Not Found"
            data = path.read_bytes()
            digest = hashlib.sha256(data).hexdigest() if verify_hash else None
            return True, len(data), digest, ""

        if verify_hash:
            req = urllib.request.Request(url, headers={"User-Agent": "missionplanner-rust-check"})
            try:
                with urllib.request.urlopen(req, timeout=300) as resp:
                    digest = hashlib.sha256()
                    size = 0
                    while chunk := resp.read(1 << 20):
                        digest.update(chunk)
                        size += len(chunk)
                    return True, size, digest.hexdigest(), ""
            except (urllib.error.HTTPError, OSError) as err:
                return False, None, None, str(err)

        # Fast mode: 1-byte Range GET avoids downloading 50-70 MB per asset while still following
        # GitHub's redirect to objects.githubusercontent.com and reading exact total size.
        req = urllib.request.Request(
            url,
            headers={"User-Agent": "missionplanner-rust-check", "Range": "bytes=0-0"},
        )
        try:
            with urllib.request.urlopen(req, timeout=30) as resp:
                content_range = resp.headers.get("Content-Range", "")
                m = re.search(r"/(\d+)$", content_range)
                if m:
                    return True, int(m.group(1)), None, ""
                cl = resp.headers.get("Content-Length")
                if cl and cl.isdigit():
                    return True, int(cl), None, ""
                return True, None, None, ""
        except (urllib.error.HTTPError, OSError) as err:
            return False, None, None, str(err)


def check_tooling_alignment(chk, root):
    chk.section("Tooling & workflow alignment")
    repo_url, repo_slug = repo_from_cargo(root)
    chk.check("Cargo.toml names a GitHub repository", bool(repo_slug), repo_url or "missing")

    manifest_rs = (root / "crates/mp-update/src/manifest.rs").read_text(encoding="utf-8")
    manifest_py = (root / "tools/release/manifest.py").read_text(encoding="utf-8")
    what_sh = (root / "tools/release/what.sh").read_text(encoding="utf-8")
    release_yml = (root / ".github/workflows/release.yml").read_text(encoding="utf-8")

    # Schema agreement
    rs_schema = re.search(r"pub const SCHEMA:\s*u64\s*=\s*(\d+);", manifest_rs)
    py_schema = re.search(r"^SCHEMA\s*=\s*(\d+)", manifest_py, re.MULTILINE)
    chk.check(
        "manifest schema matches between mp-update and manifest.py",
        bool(rs_schema and py_schema and int(rs_schema.group(1)) == int(py_schema.group(1)) == EXPECTED_SCHEMA),
        f"rs={rs_schema.group(1) if rs_schema else None}, py={py_schema.group(1) if py_schema else None}",
    )

    # Platform keys agreement across manifest.rs, manifest.py, and release.yml
    for platform, ending in EXPECTED_PLATFORMS:
        in_py = f'("{platform}", "{ending}")' in manifest_py
        in_rs = f'"{platform}"' in manifest_rs
        in_yml = ending in release_yml
        chk.check(
            f"platform {platform} ({ending}) aligned across mp-update, manifest.py, release.yml",
            in_py and in_rs and in_yml,
            f"rs={in_rs}, py={in_py}, yml={in_yml}",
        )

    # Manifest URL paths agreement
    chk.check(
        "stable manifest path is releases/latest/download/update.json",
        '"releases/latest/download"' in manifest_rs and 'pub const FILE: &str = "update.json";' in manifest_rs,
    )
    chk.check(
        "beta manifest path is releases/download/beta/update.json",
        '"releases/download/beta"' in manifest_rs
        and 'releases/download/$TAG/update.json' in release_yml,
    )

    # Standing rule: NO automated release trigger in release.yml
    on_block_match = re.search(r"^on:\n((?:[ \t].*\n|\n)*)", release_yml, re.MULTILINE)
    on_block = on_block_match.group(1) if on_block_match else ""
    has_schedule = bool(re.search(r"^\s*schedule\s*:", on_block, re.MULTILINE))
    has_branch_push = bool(re.search(r"^\s*branches\s*:", on_block, re.MULTILINE))
    has_tag_push = "tags: ['v[0-9]*']" in on_block or 'tags: ["v[0-9]*"]' in on_block
    has_dispatch_beta = "workflow_dispatch:" in on_block and "options: [none, beta]" in on_block
    chk.check(
        "release.yml has no automated schedule or branch-push release trigger",
        not has_schedule and not has_branch_push,
        f"schedule={has_schedule}, branches={has_branch_push}",
    )
    chk.check(
        "release.yml triggers on v[0-9]* tags and manual workflow_dispatch (none|beta)",
        has_tag_push and has_dispatch_beta,
        f"tag_push={has_tag_push}, dispatch_beta={has_dispatch_beta}",
    )
    chk.check(
        "release.yml never deletes previous beta archives (gh release delete-asset absent)",
        "gh release delete-asset" not in release_yml,
    )

    # what.sh tag grammar & beta rules
    chk.check(
        "what.sh uses git describe --match 'v[0-9]*' and emits dated beta label/deb with tag=beta",
        "--match 'v[0-9]*'" in what_sh
        and 'channel=beta tag=beta label="beta-${day}-${sha:0:7}" deb="$version+beta.${ymd}.${sha:0:7}"' in what_sh,
    )

    return repo_url, repo_slug


def check_tags_and_releases(chk, src, root, remote, fixture_mode):
    chk.section("Git tags & GitHub releases alignment")
    releases = src.api_json("releases")
    if fixture_mode:
        remote_tags_raw = src.api_json("tags")
        remote_tags = {t["name"]: t["commit"]["sha"] for t in remote_tags_raw}
        local_tags = dict(remote_tags)
        main_remote_sha = (src.fixture / "main_sha.txt").read_text(encoding="utf-8").strip() if (src.fixture / "main_sha.txt").is_file() else ""
        head_sha = main_remote_sha
    else:
        # Remote tags via git ls-remote (exact git view, independent of API pagination)
        ls = git_run(["ls-remote", "--tags", remote], root=root)
        remote_tags = {}
        if chk.check(f"git ls-remote --tags {remote} succeeds", ls.returncode == 0, ls.stderr.strip()):
            for line in ls.stdout.splitlines():
                sha, ref = line.split("\t", 1)
                if ref.endswith("^{}"):
                    # Prefer peeled commit SHA for annotated tags
                    remote_tags[ref[len("refs/tags/"):-3]] = sha
                else:
                    name = ref[len("refs/tags/"):]
                    remote_tags.setdefault(name, sha)
        local_proc = git_run(["for-each-ref", "--format=%(refname:short) %(objectname) %(*objectname)", "refs/tags"], root=root)
        local_tags = {}
        for line in local_proc.stdout.splitlines():
            parts = line.split()
            if len(parts) >= 2:
                local_tags[parts[0]] = parts[2] if len(parts) >= 3 and parts[2] else parts[1]
        head_sha = git_run(["rev-parse", "HEAD"], root=root).stdout.strip()
        rm_proc = git_run(["ls-remote", "--heads", remote, "main"], root=root)
        main_remote_sha = rm_proc.stdout.split()[0] if rm_proc.returncode == 0 and rm_proc.stdout.strip() else ""

    # Every v* tag on remote matches release.yml & what.sh tag grammar
    v_tags_remote = {k: v for k, v in remote_tags.items() if k.startswith("v")}
    v_tags_local = {k: v for k, v in local_tags.items() if k.startswith("v")}
    bad_v_tags = [t for t in sorted(v_tags_remote) if not VERSION_TAG.fullmatch(t)]
    chk.check(
        "every remote v* tag matches release grammar v<digits>[._<digits>...]",
        len(v_tags_remote) > 0 and not bad_v_tags,
        f"found={sorted(v_tags_remote)}, bad={bad_v_tags}" if bad_v_tags or not v_tags_remote else ", ".join(sorted(v_tags_remote)),
    )

    if not fixture_mode:
        # Compare local vs remote v* tags
        only_local = sorted(set(v_tags_local) - set(v_tags_remote))
        only_remote = sorted(set(v_tags_remote) - set(v_tags_local))
        mismatched = sorted(
            t for t in (set(v_tags_local) & set(v_tags_remote)) if v_tags_local[t] != v_tags_remote[t]
        )
        chk.check(
            f"local and {remote} v* tags agree",
            not only_local and not only_remote and not mismatched,
            f"only_local={only_local}, only_remote={only_remote}, mismatched={mismatched}",
        )
        # Confirm what.sh's git describe works on HEAD
        desc = git_run(["describe", "--tags", "--abbrev=0", "--match", "v[0-9]*", "HEAD"], root=root)
        chk.check(
            "git describe --match 'v[0-9]*' HEAD resolves for what.sh",
            desc.returncode == 0 and parse_version(desc.stdout.strip()) is not None,
            desc.stdout.strip() or desc.stderr.strip(),
        )

    # Check GitHub releases alignment with v* tags and beta
    published = [r for r in releases if not r.get("draft")]
    full_releases = [r for r in published if not r.get("prerelease")]
    beta_releases = [r for r in published if r.get("tag_name") == "beta"]

    highest_v_tag = max(v_tags_remote, key=lambda t: parse_version(t) or ()) if v_tags_remote else None
    full_by_tag = {r["tag_name"]: r for r in full_releases}
    # GitHub marks the newest non-prerelease release as latest (API returns releases newest-first,
    # and /releases/latest returns the exact Latest release).
    latest_release = None
    try:
        latest_release = src.api_json("releases/latest")
    except Exception as err:
        chk.check("GitHub /releases/latest resolves", False, str(err))

    if latest_release is not None:
        latest_tag = latest_release.get("tag_name", "")
        chk.check(
            "GitHub Latest release is not a prerelease and not beta",
            not latest_release.get("prerelease") and latest_tag != "beta",
            f"tag={latest_tag}, prerelease={latest_release.get('prerelease')}",
        )
        chk.check(
            "GitHub Latest release matches highest remote v* tag",
            latest_tag == highest_v_tag,
            f"latest={latest_tag}, highest_tag={highest_v_tag}",
        )

    missing_releases = sorted(t for t in v_tags_remote if t not in full_by_tag)
    chk.check(
        "every remote v* tag has a published non-prerelease GitHub release",
        not missing_releases,
        f"missing={missing_releases}" if missing_releases else f"{len(v_tags_remote)} release(s)",
    )

    beta_release = beta_releases[0] if beta_releases else None
    chk.check(
        "GitHub 'beta' release exists and is marked prerelease",
        beta_release is not None and bool(beta_release.get("prerelease")),
        f"prerelease={beta_release.get('prerelease')}" if beta_release else "missing",
    )

    return {
        "remote_tags": remote_tags,
        "v_tags_remote": v_tags_remote,
        "latest_release": latest_release,
        "beta_release": beta_release,
        "head_sha": head_sha,
        "main_remote_sha": main_remote_sha,
    }


def parse_sha256sums(text):
    out = {}
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        parts = line.split(None, 1)
        if len(parts) == 2 and HEX64.fullmatch(parts[0].lower()):
            name = parts[1].lstrip("*").strip()
            out[name] = parts[0].lower()
    return out


def validate_channel(chk, src, root, channel, release_obj, state, verify_hashes, require_manifest, fixture_mode):
    chk.section(f"Channel: {channel}")
    if release_obj is None:
        chk.check(f"{channel} GitHub release exists", False, "not found")
        return None

    tag = release_obj["tag_name"]
    if channel == "stable":
        manifest_url = f"{src.repo_url}/releases/latest/download/update.json"
    else:
        manifest_url = f"{src.repo_url}/releases/download/beta/update.json"

    status, raw = src.get_public(manifest_url)
    if status == 404 and channel == "stable" and tag in PRE_UPDATER_TAGS and not require_manifest:
        chk.note(
            f"stable Latest is {tag} (pre-updater release) with no update.json yet",
            f"GET {manifest_url} -> 404 (expected until a release built with the updater is tagged)",
        )
        # Still verify the pre-updater release's SHA256SUMS.txt and platform downloads are intact.
        sums_url = f"{src.repo_url}/releases/download/{tag}/SHA256SUMS.txt"
        sums_status, sums_raw = src.get_public(sums_url)
        sums_map = parse_sha256sums(sums_raw.decode("utf-8", errors="replace")) if sums_status == 200 else {}
        chk.check(
            f"{tag}: SHA256SUMS.txt fetched and lists 4 downloads",
            sums_status == 200 and len(sums_map) == 4,
            f"HTTP {sums_status}, entries={len(sums_map)}",
        )
        gh_names = {a["name"] for a in release_obj.get("assets", [])}
        for name, expected_sha in sorted(sums_map.items()):
            url = f"{src.repo_url}/releases/download/{tag}/{name}"
            chk.check(f"{tag}: asset {name} present in release", name in gh_names)
            ok, got_size, got_sha, err = src.check_asset(url, verify_hash=verify_hashes)
            if verify_hashes:
                chk.check(
                    f"{tag}: {name} SHA-256 matches SHA256SUMS.txt",
                    ok and got_sha == expected_sha,
                    err or f"sha={got_sha}",
                )
            else:
                chk.check(
                    f"{tag}: {name} publicly reachable",
                    ok,
                    err or f"size={got_size} bytes",
                )
        return None

    if not chk.check(f"public {manifest_url} returns HTTP 200", status == 200, f"HTTP {status}"):
        return None

    try:
        manifest = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as err:
        chk.check("update.json is valid JSON", False, str(err))
        return None

    chk.check("manifest schema == 1", manifest.get("schema") == EXPECTED_SCHEMA, str(manifest.get("schema")))
    chk.check("manifest channel matches", manifest.get("channel") == channel, str(manifest.get("channel")))
    chk.check("manifest tag matches release tag", manifest.get("tag") == tag, f"manifest={manifest.get('tag')}, release={tag}")

    commit = manifest.get("commit", "")
    built = manifest.get("built", "")
    version_str = manifest.get("version", "")
    parsed_ver = parse_version(version_str)
    chk.check("manifest commit is 40-char lowercase hex", bool(HEX40.fullmatch(commit)), commit)
    chk.check("manifest built is UTC ISO-8601", bool(ISO_UTC.fullmatch(built)), built)
    chk.check("manifest version parses as ReleaseVersion", parsed_ver is not None, version_str)

    # Version alignment with tags
    if channel == "stable":
        tag_ver = parse_version(tag)
        chk.check(
            "stable manifest version matches tag numbers",
            parsed_ver == tag_ver,
            f"version={version_str}, tag={tag}",
        )
    else:
        if not fixture_mode and HEX40.fullmatch(commit):
            # Verify commit exists locally (or fetchable) and its preceding v* tag matches version
            cat = git_run(["cat-file", "-e", f"{commit}^{{commit}}"], root=root)
            if cat.returncode == 0:
                desc = git_run(["describe", "--tags", "--abbrev=0", "--match", "v[0-9]*", commit], root=root)
                expected_ver = parse_version(desc.stdout.strip()) if desc.returncode == 0 else None
                chk.check(
                    "beta manifest version matches latest v* tag before manifest commit",
                    parsed_ver == expected_ver,
                    f"manifest={version_str}, git describe={desc.stdout.strip()}",
                )
                if state["main_remote_sha"]:
                    anc = git_run(["merge-base", "--is-ancestor", commit, state["main_remote_sha"]], root=root)
                    chk.check(
                        "beta manifest commit is in remote main history",
                        anc.returncode == 0,
                        f"{commit[:12]} vs main {state['main_remote_sha'][:12]}",
                    )
            else:
                chk.note("beta commit not in local git object store", f"{commit[:12]} (run git fetch)")
        beta_git_tag_sha = state["remote_tags"].get("beta")
        if beta_git_tag_sha and beta_git_tag_sha != commit:
            chk.note(
                "refs/tags/beta differs from beta update.json commit (expected under tagless beta workflow)",
                f"git tag beta={beta_git_tag_sha[:12]}, update.json commit={commit[:12]}",
            )

    # notes_url reachable and HTTPS
    notes_url = manifest.get("notes_url", "")
    expected_notes = f"{src.repo_url}/releases/tag/{tag}"
    chk.check("notes_url matches release page", notes_url == expected_notes, notes_url)
    notes_status = src.check_url_status(notes_url)
    chk.check("notes_url is publicly reachable (HTTP 200)", notes_status == 200, f"HTTP {notes_status}")

    # Assets in manifest
    assets = manifest.get("assets", {})
    expected_keys = [p for p, _ in EXPECTED_PLATFORMS]
    chk.check(
        "manifest lists all 4 expected platforms and no others",
        isinstance(assets, dict) and sorted(assets.keys()) == sorted(expected_keys),
        f"got={sorted(assets.keys()) if isinstance(assets, dict) else type(assets).__name__}",
    )

    # GitHub release asset set:
    # - stable: exact 7 files (4 downloads + SHA256SUMS.txt + RELEASE_NOTES.md + update.json)
    # - beta: current beta's 7 files plus any preserved prior beta archives (never deleted; still
    #   catches stray non-beta files like acsimplepids.xml).
    gh_asset_names = sorted(a["name"] for a in release_obj.get("assets", []))
    manifest_download_names = [
        assets[p]["name"] for p, _ in EXPECTED_PLATFORMS if isinstance(assets, dict) and p in assets and isinstance(assets[p], dict) and "name" in assets[p]
    ]
    expected_gh_assets = sorted([*manifest_download_names, "SHA256SUMS.txt", "RELEASE_NOTES.md", "update.json"])
    raw_extra = sorted(set(gh_asset_names) - set(expected_gh_assets))
    missing_assets = sorted(set(expected_gh_assets) - set(gh_asset_names))
    if channel == "beta":
        prior_betas = [name for name in raw_extra if PRIOR_BETA_ASSET.fullmatch(name)]
        stray_assets = [name for name in raw_extra if not PRIOR_BETA_ASSET.fullmatch(name)]
        chk.check(
            "beta release contains all 7 current files and no stray non-beta assets",
            not stray_assets and not missing_assets,
            f"stray={stray_assets}, missing={missing_assets}"
            if stray_assets or missing_assets
            else f"7 current + {len(prior_betas)} preserved prior beta archive(s)",
        )
        if prior_betas:
            chk.note("preserved prior beta archives on GitHub", ", ".join(prior_betas))
    else:
        chk.check(
            "GitHub release contains exact 7 expected files (no stray or leftover assets)",
            not raw_extra and not missing_assets,
            f"extra={raw_extra}, missing={missing_assets}" if raw_extra or missing_assets else ", ".join(gh_asset_names),
        )

    # SHA256SUMS.txt cross-check against update.json (beta may also retain prior beta checksums)
    sums_url = f"{src.repo_url}/releases/download/{tag}/SHA256SUMS.txt"
    sums_status, sums_raw = src.get_public(sums_url)
    sums_map = parse_sha256sums(sums_raw.decode("utf-8", errors="replace")) if sums_status == 200 else {}
    sums_count_ok = (len(sums_map) >= 4) if channel == "beta" else (len(sums_map) == 4)
    chk.check(
        "SHA256SUMS.txt fetched and lists current downloads",
        sums_status == 200 and sums_count_ok,
        f"HTTP {sums_status}, entries={len(sums_map)}",
    )

    day = built[:10] if len(built) >= 10 else ""
    ymd = day.replace("-", "")
    if channel == "beta":
        allowed_labels = (f"beta-{day}-{commit[:7]}", f"beta-{commit[:7]}")
        allowed_deb_prefixes = (
            f"missionplanner-rust_{version_str}+beta.{ymd}.{commit[:7]}_",
            f"missionplanner-rust_{version_str}+beta.{commit[:7]}_",
        )
    else:
        allowed_labels = (tag.lstrip("v"),)
        allowed_deb_prefixes = (f"missionplanner-rust_{version_str}_",)

    for platform, ending in EXPECTED_PLATFORMS:
        entry = assets.get(platform) if isinstance(assets, dict) else None
        if not isinstance(entry, dict):
            continue
        name = entry.get("name", "")
        url = entry.get("url", "")
        size = entry.get("size")
        sha = entry.get("sha256", "")
        expected_url = f"{src.repo_url}/releases/download/{tag}/{name}"
        name_ok = name.endswith(ending) and (
            any(name.startswith(pref) for pref in allowed_deb_prefixes)
            if platform == "linux-x86_64-deb"
            else any(name.startswith(f"missionplanner-rust_{lbl}_") for lbl in allowed_labels)
        )
        chk.check(
            f"{platform}: metadata & naming match {channel} convention",
            name_ok and url == expected_url and isinstance(size, int) and size > 0 and bool(HEX64.fullmatch(sha)),
            f"name={name}, size={size}",
        )
        chk.check(
            f"{platform}: SHA256SUMS.txt agrees with update.json",
            sums_map.get(name) == sha,
            f"sums={sums_map.get(name)}, manifest={sha}",
        )
        ok, got_size, got_sha, err = src.check_asset(url, verify_hash=verify_hashes)
        if verify_hashes:
            chk.check(
                f"{platform}: public download size & SHA-256 verified",
                ok and got_size == size and got_sha == sha,
                err or f"size={got_size} (want {size}), sha={got_sha}",
            )
        else:
            chk.check(
                f"{platform}: public download reachable with matching Content-Length",
                ok and (got_size is None or got_size == size),
                err or f"size={got_size} bytes",
            )

    return manifest


def check_beta_readiness(chk, beta_manifest, state):
    chk.section("Beta progression status")
    if not beta_manifest:
        chk.note("no live beta manifest to compare against main")
        return
    beta_commit = beta_manifest.get("commit", "")
    beta_built = beta_manifest.get("built", "")
    remote_main = state.get("main_remote_sha", "")
    local_head = state.get("head_sha", "")
    chk.note("live beta", f"commit={beta_commit[:12]}, built={beta_built}, version={beta_manifest.get('version')}")
    if remote_main:
        same_remote = remote_main == beta_commit
        chk.note(
            "remote main vs live beta",
            f"remote main={remote_main[:12]} ({'SAME commit as live beta' if same_remote else 'NEW commit ahead of live beta'})",
        )
    if local_head and local_head != remote_main:
        chk.note(
            "local HEAD vs remote main",
            f"local HEAD={local_head[:12]} (unpushed commits exist locally)",
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", help="GitHub OWNER/REPO (default: Cargo.toml repository)")
    parser.add_argument("--remote", help="Git remote name (default: buzz if present, else origin)")
    parser.add_argument("--verify-hashes", action="store_true", help="Download every asset and verify full SHA-256")
    parser.add_argument("--require-stable-manifest", action="store_true", help="Fail if stable Latest has no update.json")
    parser.add_argument("--fixture", help="Offline fixture directory (for unit tests)")
    args = parser.parse_args()

    chk = Checker()
    _, cargo_repo = check_tooling_alignment(chk, ROOT)
    repo = args.repo or cargo_repo
    if not repo:
        sys.exit("check-github.py: could not determine GitHub OWNER/REPO")

    remote = args.remote
    if not remote and not args.fixture:
        remotes = git_run(["remote"], root=ROOT).stdout.split()
        remote = "buzz" if "buzz" in remotes else (remotes[0] if remotes else "origin")

    src = Source(repo, fixture_dir=args.fixture)
    try:
        state = check_tags_and_releases(chk, src, ROOT, remote, bool(args.fixture))
        beta_manifest = validate_channel(
            chk, src, ROOT, "beta", state["beta_release"], state,
            verify_hashes=args.verify_hashes,
            require_manifest=True,
            fixture_mode=bool(args.fixture),
        )
        validate_channel(
            chk, src, ROOT, "stable", state["latest_release"], state,
            verify_hashes=args.verify_hashes,
            require_manifest=args.require_stable_manifest,
            fixture_mode=bool(args.fixture),
        )
        if not args.fixture:
            check_beta_readiness(chk, beta_manifest, state)
    except Exception as err:
        chk.check("GitHub query completed", False, str(err))

    print(f"\ncheck-github: {chk.passed} passed, {chk.failed} failed, {chk.notes} note(s)", flush=True)
    sys.exit(min(chk.failed, 125))


if __name__ == "__main__":
    main()
