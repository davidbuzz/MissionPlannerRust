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
DATE_RE = re.compile(r"\b\d{4}-\d{2}-\d{2}\b")
VERSION_TAG = re.compile(r"^v(\d+(?:[._]\d+)*)$")
DATED_BETA_TAG = re.compile(r"^beta-(\d{4}-\d{2}-\d{2})-([0-9a-f]{7})$")
DATED_BETA_ARCHIVE = re.compile(
    r"^missionplanner-rust_(?:beta-\d{4}-\d{2}-\d{2}-[0-9a-f]{7}_|[^_]+\+beta\.\d{8}\.[0-9a-f]{7}_)"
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
            clean = path.split("?", 1)[0]
            name = clean.strip("/").replace("/", "_") + ".json"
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
        "release.yml never deletes previous beta/release archives (gh release delete-asset absent)",
        "gh release delete-asset" not in release_yml,
    )
    chk.check(
        "release.yml creates separate dated/versioned releases per tag for both beta and stable (never uploading archives to the beta pointer)",
        'gh release create "$TAG" "$@"' in release_yml
        and '--title "MissionPlannerRust beta ${BUILT%%T*} (${GITHUB_SHA:0:7})"' in release_yml
        and '--title "MissionPlannerRust $TAG (${BUILT%%T*})"' in release_yml
        and 'gh release upload beta "$@"' not in release_yml,
    )

    # what.sh tag grammar & beta rules
    chk.check(
        "what.sh uses git describe --match 'v[0-9]*' and emits separate dated beta tag/label/deb",
        "--match 'v[0-9]*'" in what_sh
        and 'channel=beta tag="beta-${day}-${sha:0:7}" label="beta-${day}-${sha:0:7}" deb="$version+beta.${ymd}.${sha:0:7}"' in what_sh,
    )

    return repo_url, repo_slug


def check_release_asset_isolation(release_obj, kind):
    """Verify a single GitHub release holds only its own downloads (no accumulated older releases).

    Returns a list of error strings (empty means clean).
    """
    errors = []
    tag = release_obj.get("tag_name", "")
    title = release_obj.get("name") or ""
    assets = sorted(a["name"] for a in release_obj.get("assets", []))
    endings = [ending for _, ending in EXPECTED_PLATFORMS]

    if kind == "stable":
        is_pre = tag in PRE_UPDATER_TAGS
        expected_meta = ["SHA256SUMS.txt"] if is_pre else ["RELEASE_NOTES.md", "SHA256SUMS.txt", "update.json"]
        ver_nums = parse_version(tag)
        ver_str = format_version(ver_nums) if ver_nums else ""
        label = tag[1:] if tag.startswith("v") else tag
        expected_total = 4 + len(expected_meta)
        if len(assets) != expected_total:
            errors.append(f"{tag}: expected {expected_total} assets, found {len(assets)} ({assets})")
            return errors
        for meta in expected_meta:
            if meta not in assets:
                errors.append(f"{tag}: missing {meta}")
        remaining = [a for a in assets if a not in expected_meta]
        for platform, ending in EXPECTED_PLATFORMS:
            matched = [a for a in remaining if a.endswith(ending)]
            if len(matched) != 1:
                errors.append(f"{tag}: expected 1 {platform} asset (*{ending}), found {matched}")
                continue
            fname = matched[0]
            if platform == "linux-x86_64-deb":
                if not is_pre and not fname.startswith(f"missionplanner-rust_{ver_str}_"):
                    errors.append(f"{tag}: deb {fname} does not match version {ver_str}")
            else:
                if not fname.startswith(f"missionplanner-rust_{label}_"):
                    errors.append(f"{tag}: archive {fname} does not match release label {label}")
        if not is_pre:
            if tag not in title or not DATE_RE.search(title):
                errors.append(f"{tag}: title {title!r} must include version tag {tag} and YYYY-MM-DD date")
        return errors

    if kind == "dated-beta":
        m = DATED_BETA_TAG.fullmatch(tag)
        if not m:
            errors.append(f"{tag}: does not match beta-YYYY-MM-DD-<sha7>")
            return errors
        day, sha7 = m.group(1), m.group(2)
        ymd = day.replace("-", "")
        expected_meta = ["RELEASE_NOTES.md", "SHA256SUMS.txt", "update.json"]
        if len(assets) != 7:
            errors.append(f"{tag}: expected 7 assets, found {len(assets)} ({assets})")
            return errors
        for meta in expected_meta:
            if meta not in assets:
                errors.append(f"{tag}: missing {meta}")
        remaining = [a for a in assets if a not in expected_meta]
        deb_re = re.compile(rf"^missionplanner-rust_\d+(?:\.\d+)*\+beta\.{re.escape(ymd)}\.{re.escape(sha7)}_amd64\.deb$")
        for platform, ending in EXPECTED_PLATFORMS:
            matched = [a for a in remaining if a.endswith(ending)]
            if len(matched) != 1:
                errors.append(f"{tag}: expected 1 {platform} asset (*{ending}), found {matched}")
                continue
            fname = matched[0]
            if platform == "linux-x86_64-deb":
                if not deb_re.fullmatch(fname):
                    errors.append(f"{tag}: deb {fname} does not match beta.{ymd}.{sha7}")
            else:
                if not fname.startswith(f"missionplanner-rust_{tag}_"):
                    errors.append(f"{tag}: archive {fname} does not match {tag}")
        if day not in title or sha7 not in title:
            errors.append(f"{tag}: title {title!r} must include date {day} and commit {sha7}")
        return errors

    # Unused fallback
    _ = endings
    return errors


def check_tags_and_releases(chk, src, root, remote, fixture_mode):
    chk.section("Git tags & GitHub releases alignment")
    releases = src.api_json("releases?per_page=100")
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
        "GitHub 'beta' pointer pre-release exists and is marked prerelease",
        beta_release is not None and bool(beta_release.get("prerelease")),
        f"prerelease={beta_release.get('prerelease')}" if beta_release else "missing",
    )
    if beta_release is not None:
        ptr_assets = [a["name"] for a in beta_release.get("assets", [])]
        bad_ptr_archives = [n for n in ptr_assets if DATED_BETA_ARCHIVE.match(n)]
        chk.check(
            "GitHub 'beta' pointer pre-release holds update.json and never accumulates dated beta archives",
            "update.json" in ptr_assets and not bad_ptr_archives,
            f"dated_archives_in_pointer={bad_ptr_archives}" if bad_ptr_archives else f"{len(ptr_assets)} asset(s)",
        )

    releases_by_tag = {r["tag_name"]: r for r in published}

    # Every published GitHub release must be a recognized stream: stable v*, dated beta-*, or beta pointer.
    unrecognized = []
    for r in published:
        t = r.get("tag_name", "")
        is_pre = bool(r.get("prerelease"))
        if t == "beta" and is_pre:
            continue
        if DATED_BETA_TAG.fullmatch(t) and is_pre:
            continue
        if VERSION_TAG.fullmatch(t) and not is_pre:
            continue
        unrecognized.append(f"{t} (prerelease={is_pre})")
    chk.check(
        "every published GitHub release matches v* (stable), beta-YYYY-MM-DD-<sha7> (beta), or beta pointer",
        not unrecognized,
        f"unexpected={unrecognized}" if unrecognized else f"{len(published)} published release(s)",
    )

    # Anti-accumulation across ALL stable v* releases (not just Latest).
    stable_isolation_errors = []
    for r in sorted(full_releases, key=lambda x: x.get("tag_name", "")):
        if VERSION_TAG.fullmatch(r.get("tag_name", "")):
            stable_isolation_errors.extend(check_release_asset_isolation(r, "stable"))
    chk.check(
        "every stable v* GitHub release is separate, versioned/dated, and holds only its own downloads",
        not stable_isolation_errors,
        "; ".join(stable_isolation_errors) if stable_isolation_errors else f"{len(full_releases)} stable release(s)",
    )

    # Anti-accumulation across ALL dated beta-* pre-releases (not just the newest).
    dated_betas = [r for r in published if r["tag_name"].startswith("beta-")]
    non_pre_dated = [r["tag_name"] for r in dated_betas if not r.get("prerelease")]
    bad_dated_names = [r["tag_name"] for r in dated_betas if not DATED_BETA_TAG.fullmatch(r["tag_name"])]
    beta_isolation_errors = []
    for r in sorted(dated_betas, key=lambda x: x.get("tag_name", "")):
        if r.get("prerelease") and DATED_BETA_TAG.fullmatch(r["tag_name"]):
            beta_isolation_errors.extend(check_release_asset_isolation(r, "dated-beta"))
    chk.check(
        "every dated beta-* GitHub release is well-named, marked prerelease, dated, and holds only its own 7 files",
        not non_pre_dated and not bad_dated_names and not beta_isolation_errors,
        f"non_prerelease={non_pre_dated}, bad_name={bad_dated_names}, isolation={beta_isolation_errors}"
        if non_pre_dated or bad_dated_names or beta_isolation_errors
        else f"{len(dated_betas)} dated beta pre-release(s)",
    )

    return {
        "remote_tags": remote_tags,
        "v_tags_remote": v_tags_remote,
        "releases_by_tag": releases_by_tag,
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

    manifest_tag = manifest.get("tag", "")
    if channel == "stable":
        chk.check("manifest tag matches release tag", manifest_tag == tag, f"manifest={manifest_tag}, release={tag}")
        target_tag = tag
        target_release = release_obj
    else:
        # For beta, `beta` is the fixed pointer holding update.json, whose `tag` names either
        # its own separate dated pre-release (`beta-YYYY-MM-DD-<sha7>`) or the legacy `beta` tag.
        tag_ok = manifest_tag == "beta" or bool(DATED_BETA_TAG.fullmatch(manifest_tag))
        chk.check(
            "beta manifest tag is dated beta-YYYY-MM-DD-<sha7> (or legacy beta)",
            tag_ok,
            manifest_tag,
        )
        target_tag = manifest_tag
        target_release = state["releases_by_tag"].get(target_tag)
        if not chk.check(
            f"target beta pre-release {target_tag!r} exists and is marked prerelease",
            target_release is not None and bool(target_release.get("prerelease")),
            f"prerelease={target_release.get('prerelease')}" if target_release else "missing",
        ):
            return None
        if target_tag != "beta":
            dated_manifest_url = f"{src.repo_url}/releases/download/{target_tag}/update.json"
            ds, draw = src.get_public(dated_manifest_url)
            chk.check(
                f"dated pre-release {target_tag} holds identical update.json",
                ds == 200 and draw == raw,
                f"HTTP {ds}, same_bytes={draw == raw}",
            )

    commit = manifest.get("commit", "")
    built = manifest.get("built", "")
    version_str = manifest.get("version", "")
    parsed_ver = parse_version(version_str)
    chk.check("manifest commit is 40-char lowercase hex", bool(HEX40.fullmatch(commit)), commit)
    chk.check("manifest built is UTC ISO-8601", bool(ISO_UTC.fullmatch(built)), built)
    chk.check("manifest version parses as ReleaseVersion", parsed_ver is not None, version_str)

    # Version alignment with tags
    if channel == "stable":
        tag_ver = parse_version(target_tag)
        chk.check(
            "stable manifest version matches tag numbers",
            parsed_ver == tag_ver,
            f"version={version_str}, tag={target_tag}",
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
        beta_git_tag_sha = state["remote_tags"].get(target_tag)
        if beta_git_tag_sha and beta_git_tag_sha != commit:
            chk.note(
                f"refs/tags/{target_tag} differs from beta update.json commit",
                f"git tag {target_tag}={beta_git_tag_sha[:12]}, update.json commit={commit[:12]}",
            )

    # notes_url reachable and HTTPS
    notes_url = manifest.get("notes_url", "")
    expected_notes = f"{src.repo_url}/releases/tag/{target_tag}"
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

    # Target release asset set: exact 7 files (4 downloads + SHA256SUMS.txt + RELEASE_NOTES.md + update.json)
    gh_asset_names = sorted(a["name"] for a in target_release.get("assets", []))
    manifest_download_names = [
        assets[p]["name"] for p, _ in EXPECTED_PLATFORMS if isinstance(assets, dict) and p in assets and isinstance(assets[p], dict) and "name" in assets[p]
    ]
    expected_gh_assets = sorted([*manifest_download_names, "SHA256SUMS.txt", "RELEASE_NOTES.md", "update.json"])
    raw_extra = sorted(set(gh_asset_names) - set(expected_gh_assets))
    missing_assets = sorted(set(expected_gh_assets) - set(gh_asset_names))
    chk.check(
        f"GitHub release {target_tag} contains exact 7 expected files (no stray or leftover assets)",
        not raw_extra and not missing_assets,
        f"extra={raw_extra}, missing={missing_assets}" if raw_extra or missing_assets else ", ".join(gh_asset_names),
    )

    # SHA256SUMS.txt cross-check against update.json
    sums_url = f"{src.repo_url}/releases/download/{target_tag}/SHA256SUMS.txt"
    sums_status, sums_raw = src.get_public(sums_url)
    sums_map = parse_sha256sums(sums_raw.decode("utf-8", errors="replace")) if sums_status == 200 else {}
    chk.check(
        "SHA256SUMS.txt fetched and lists 4 downloads",
        sums_status == 200 and len(sums_map) == 4,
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
        allowed_labels = (target_tag.lstrip("v"),)
        allowed_deb_prefixes = (f"missionplanner-rust_{version_str}_",)

    for platform, ending in EXPECTED_PLATFORMS:
        entry = assets.get(platform) if isinstance(assets, dict) else None
        if not isinstance(entry, dict):
            continue
        name = entry.get("name", "")
        url = entry.get("url", "")
        size = entry.get("size")
        sha = entry.get("sha256", "")
        expected_url = f"{src.repo_url}/releases/download/{target_tag}/{name}"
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
