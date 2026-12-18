#!/usr/bin/env python3
"""Determine and optionally apply semantic version bumps for automated CI releases.

Rules:
- If HEAD already carries a vX.Y.Z tag: never bump; publish only if missing on PyPI.
- If pyproject.toml version is newer (not tagged in git and not on PyPI):
  the developer already bumped it manually -> DO NOT modify files; only tag & publish.
- If pyproject.toml version matches an existing git tag or PyPI release:
  automatically bump patch (X.Y.Z -> X.Y.(Z+1)), update version metadata files,
  then commit, tag, and publish.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PACKAGE_NAME = "survey-obstacle-planner"
SEMVER_RE = re.compile(r"^v?(\d+)\.(\d+)\.(\d+)$")
IOS_WORKFLOW_PREFIX = ".github/workflows/ios-"
NON_RELEASE_DOC_FILES = frozenset({"README.md", "README.tr.md", "CHANGELOG.md", "CONTRIBUTING.md"})


def is_ios_path(path: str) -> bool:
    normalized = path.replace("\\", "/").removeprefix("./")
    return normalized.startswith("ios/") or normalized.startswith(IOS_WORKFLOW_PREFIX)


def is_ios_only_change(changed_files: list[str] | None) -> bool:
    """Return True when a branch push touches iOS files (and optional root docs) only."""
    if not changed_files:
        return False
    normalized = [p.replace("\\", "/").removeprefix("./") for p in changed_files if p.strip()]
    if not normalized or not any(is_ios_path(p) for p in normalized):
        return False
    return all(is_ios_path(p) or p in NON_RELEASE_DOC_FILES for p in normalized)


def get_pushed_changed_files(cwd: Path = ROOT, event_path: str = "") -> list[str]:
    """Return paths changed in the pushed commit range (falling back to HEAD)."""
    before = ""
    if event_path:
        try:
            payload = json.loads(Path(event_path).read_text(encoding="utf-8"))
            raw_before = str(payload.get("before") or "").strip()
            if raw_before and set(raw_before) != {"0"}:
                before = raw_before
        except (OSError, json.JSONDecodeError, ValueError):
            before = ""
    if before:
        try:
            out = run_git(["diff", "--name-only", f"{before}..HEAD"], cwd=cwd)
            return [line.strip() for line in out.splitlines() if line.strip()]
        except subprocess.CalledProcessError:
            pass
    for git_args in (["diff", "--name-only", "HEAD~1..HEAD"], ["diff-tree", "--root", "--no-commit-id", "--name-only", "-r", "HEAD"]):
        try:
            out = run_git(git_args, cwd=cwd)
            return [line.strip() for line in out.splitlines() if line.strip()]
        except subprocess.CalledProcessError:
            continue
    return []


def parse_semver(raw: str) -> tuple[int, int, int] | None:
    m = SEMVER_RE.match(raw.strip())
    if not m:
        return None
    return (int(m.group(1)), int(m.group(2)), int(m.group(3)))


def format_semver(ver: tuple[int, int, int]) -> str:
    return f"{ver[0]}.{ver[1]}.{ver[2]}"


def read_pyproject_version(root: Path = ROOT) -> str:
    text = (root / "pyproject.toml").read_text(encoding="utf-8")
    m = re.search(r'^version\s*=\s*"([^"]+)"', text, flags=re.MULTILINE)
    if not m:
        raise RuntimeError("Could not find version in pyproject.toml")
    return m.group(1).strip()


def run_git(args: list[str], cwd: Path = ROOT) -> str:
    proc = subprocess.run(
        ["git", *args],
        cwd=cwd,
        check=True,
        capture_output=True,
        text=True,
    )
    return proc.stdout.strip()


def get_git_tags(cwd: Path = ROOT) -> set[str]:
    out = run_git(["tag", "--list", "v*"], cwd=cwd)
    return {line.strip() for line in out.splitlines() if line.strip()}


def get_head_tags(cwd: Path = ROOT) -> list[str]:
    out = run_git(["tag", "--points-at", "HEAD", "v*"], cwd=cwd)
    return [line.strip() for line in out.splitlines() if line.strip()]


def get_head_commit_message(cwd: Path = ROOT) -> str:
    return run_git(["log", "-1", "--pretty=%B"], cwd=cwd)


def get_pypi_versions(package_name: str = PACKAGE_NAME, *, offline: bool = False) -> set[str]:
    if offline:
        return set()
    url = f"https://pypi.org/pypi/{package_name}/json"
    req = urllib.request.Request(url, headers={"Accept": "application/json", "User-Agent": "survey-obstacle-planner-ci"})
    try:
        with urllib.request.urlopen(req, timeout=10) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        return set(data.get("releases", {}).keys())
    except (urllib.error.URLError, TimeoutError, json.JSONDecodeError):
        return set()


def update_version_files(new_version: str, root: Path = ROOT) -> list[str]:
    """Update version literals consistently across repo metadata files."""
    updated: list[str] = []

    replacements: list[tuple[str, str, str]] = [
        ("pyproject.toml", r'(^version\s*=\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        (
            "python/survey_obstacle_planner/__init__.py",
            r'(^__version__\s*=\s*")[^"]+(")',
            rf"\g<1>{new_version}\g<2>",
        ),
        ("package.json", r'(^\s*"version":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("cpp/CMakeLists.txt", r'(^\s*VERSION\s+)[0-9]+\.[0-9]+\.[0-9]+', rf"\g<1>{new_version}"),
        ("rust/Cargo.toml", r'(^version\s*=\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        (
            "csharp/src/SurveyObstaclePlanner/SurveyObstaclePlanner.csproj",
            r'(<Version>)[^<]+(</Version>)',
            rf"\g<1>{new_version}\g<2>",
        ),
        (
            "ros2/survey_obstacle_planner_ros/package.xml",
            r'(<version>)[^<]+(</version>)',
            rf"\g<1>{new_version}\g<2>",
        ),
        (
            "ros2/survey_obstacle_planner_ros/setup.py",
            r'(^\s*version=")[^"]+(")',
            rf"\g<1>{new_version}\g<2>",
        ),
        (
            "ros2/survey_obstacle_planner_ros/survey_obstacle_planner_ros/__init__.py",
            r'(^__version__\s*=\s*")[^"]+(")',
            rf"\g<1>{new_version}\g<2>",
        ),
        ("CITATION.cff", r'(^version:\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("index.html", r'("softwareVersion":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("index.html", r'("version":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("tr/index.html", r'("softwareVersion":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("tr/index.html", r'("version":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("es/index.html", r'("softwareVersion":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("es/index.html", r'("version":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("fr/index.html", r'("softwareVersion":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("fr/index.html", r'("version":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("az/index.html", r'("softwareVersion":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("az/index.html", r'("version":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("de/index.html", r'("softwareVersion":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
        ("de/index.html", r'("version":\s*")[^"]+(")', rf"\g<1>{new_version}\g<2>"),
    ]

    grouped: dict[str, list[tuple[str, str]]] = {}
    for rel, pattern, repl in replacements:
        grouped.setdefault(rel, []).append((pattern, repl))

    for rel, rules in grouped.items():
        path = root / rel
        if not path.exists():
            continue
        original = path.read_text(encoding="utf-8")
        content = original
        for pattern, repl in rules:
            content = re.sub(pattern, repl, content, count=1, flags=re.MULTILINE)
        if content != original:
            path.write_text(content, encoding="utf-8")
            updated.append(rel)

    return updated


def decide_release(
    *,
    event_name: str,
    ref: str,
    ref_name: str,
    current_version: str,
    all_tags: set[str],
    head_tags: list[str],
    pypi_versions: set[str],
    commit_message: str,
    changed_files: list[str] | None = None,
) -> dict[str, str]:
    cur_tuple = parse_semver(current_version)
    if cur_tuple is None:
        raise RuntimeError(f"Unsupported non-SemVer version in pyproject.toml: {current_version!r}")

    # 1. Explicit tag push (v*)
    if event_name == "push" and ref.startswith("refs/tags/"):
        tag_tuple = parse_semver(ref_name)
        tag_ver = format_semver(tag_tuple) if tag_tuple else ref_name.lstrip("v")
        if tag_ver in pypi_versions:
            return {
                "action": "skip",
                "should_publish": "false",
                "release_version": tag_ver,
                "release_tag": ref_name,
                "reason": f"Version {tag_ver} is already published on PyPI.",
            }
        return {
            "action": "publish_existing_tag",
            "should_publish": "true",
            "release_version": tag_ver,
            "release_tag": ref_name,
            "reason": f"Publishing pushed tag {ref_name}.",
        }

    # 2. Loop & opt-out guards for branch pushes
    if event_name == "push":
        first_line = commit_message.splitlines()[0].strip() if commit_message else ""
        if (
            first_line.startswith("chore(release):")
            or first_line in {"Create CNAME", "Update CNAME", "Delete CNAME"}
            or "[skip release]" in commit_message
        ):
            return {
                "action": "skip",
                "should_publish": "false",
                "release_version": current_version,
                "release_tag": f"v{current_version}",
                "reason": "Release commit, GitHub Pages CNAME commit, or [skip release] marker detected; skipping.",
            }
        if is_ios_only_change(changed_files):
            return {
                "action": "skip",
                "should_publish": "false",
                "release_version": current_version,
                "release_tag": f"v{current_version}",
                "reason": "Push only modified iOS app/workflow/docs files; skipping library package release.",
            }

    # 3. If HEAD already carries a SemVer tag, never auto-bump
    semver_head_tags = [(t, parse_semver(t)) for t in head_tags if parse_semver(t) is not None]
    if semver_head_tags:
        semver_head_tags.sort(key=lambda item: item[1])  # type: ignore[arg-type]
        tag_name, tag_tuple = semver_head_tags[-1]
        assert tag_tuple is not None
        tag_ver = format_semver(tag_tuple)
        if tag_ver in pypi_versions:
            return {
                "action": "skip",
                "should_publish": "false",
                "release_version": tag_ver,
                "release_tag": tag_name,
                "reason": f"HEAD already tagged {tag_name} and published on PyPI.",
            }
        return {
            "action": "publish_existing_tag",
            "should_publish": "true",
            "release_version": tag_ver,
            "release_tag": tag_name,
            "reason": f"HEAD already tagged {tag_name}; publishing without bumping.",
        }

    # 4. Determine whether developer manually bumped pyproject.toml
    current_tag = f"v{current_version}"
    already_released = (current_tag in all_tags) or (current_version in pypi_versions)

    if not already_released:
        return {
            "action": "tag_only",
            "should_publish": "true",
            "release_version": current_version,
            "release_tag": current_tag,
            "reason": f"Version {current_version} was bumped manually; tagging {current_tag} without modifying files.",
        }

    # 5. Same version as previous release -> auto-bump patch from highest known SemVer
    known_tuples: list[tuple[int, int, int]] = [cur_tuple]
    for tag in all_tags:
        parsed = parse_semver(tag)
        if parsed is not None:
            known_tuples.append(parsed)
    for ver in pypi_versions:
        parsed = parse_semver(ver)
        if parsed is not None:
            known_tuples.append(parsed)

    highest = max(known_tuples)
    next_tuple = (highest[0], highest[1], highest[2] + 1)
    next_version = format_semver(next_tuple)
    next_tag = f"v{next_version}"

    return {
        "action": "bump_and_tag",
        "should_publish": "true",
        "release_version": next_version,
        "release_tag": next_tag,
        "reason": f"Version {current_version} already exists; auto-bumping patch to {next_version}.",
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Auto-bump patch version if unchanged since previous tag/release.")
    parser.add_argument("--event-name", default=os.environ.get("GITHUB_EVENT_NAME", "push"))
    parser.add_argument("--ref", default=os.environ.get("GITHUB_REF", "refs/heads/main"))
    parser.add_argument("--ref-name", default=os.environ.get("GITHUB_REF_NAME", "main"))
    parser.add_argument("--apply", action="store_true", help="Write bumped version to repo files if action=bump_and_tag")
    parser.add_argument("--offline", action="store_true", help="Skip PyPI API lookup (for local dry runs)")
    parser.add_argument("--github-output", default=os.environ.get("GITHUB_OUTPUT", ""))
    args = parser.parse_args(argv)

    decision = decide_release(
        event_name=args.event_name,
        ref=args.ref,
        ref_name=args.ref_name,
        current_version=read_pyproject_version(),
        all_tags=get_git_tags(),
        head_tags=get_head_tags(),
        pypi_versions=get_pypi_versions(offline=args.offline),
        commit_message=get_head_commit_message(),
        changed_files=get_pushed_changed_files(event_path=os.environ.get("GITHUB_EVENT_PATH", "")),
    )

    updated_files: list[str] = []
    if args.apply and decision["action"] == "bump_and_tag":
        updated_files = update_version_files(decision["release_version"])

    print(
        f"[auto_version] action={decision['action']} "
        f"version={decision['release_version']} "
        f"tag={decision['release_tag']} "
        f"publish={decision['should_publish']} — {decision['reason']}"
    )
    if updated_files:
        print(f"[auto_version] updated files: {', '.join(updated_files)}")

    if args.github_output:
        with Path(args.github_output).open("a", encoding="utf-8") as fh:
            for key in ("action", "should_publish", "release_version", "release_tag"):
                fh.write(f"{key}={decision[key]}\n")

    return 0


if __name__ == "__main__":
    sys.exit(main())
