"""Unit tests for release gating in scripts/auto_version.py."""

from __future__ import annotations

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("auto_version", ROOT / "scripts" / "auto_version.py")
assert SPEC and SPEC.loader
auto_version = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(auto_version)


def test_ios_only_push_skips_library_release() -> None:
    decision = auto_version.decide_release(
        event_name="push",
        ref="refs/heads/main",
        ref_name="main",
        current_version="0.8.0",
        all_tags={"v0.8.0"},
        head_tags=[],
        pypi_versions={"0.8.0"},
        commit_message="feat(ios): tweak map zoom",
        changed_files=[
            "ios/Sources/SurveyPlanner/SurveyMap.swift",
            ".github/workflows/ios-release.yml",
            "README.md",
            "README.tr.md",
        ],
    )
    assert decision["action"] == "skip"
    assert decision["should_publish"] == "false"


def test_ios_plus_core_engine_push_still_releases() -> None:
    decision = auto_version.decide_release(
        event_name="push",
        ref="refs/heads/main",
        ref_name="main",
        current_version="0.8.0",
        all_tags={"v0.8.0"},
        head_tags=[],
        pypi_versions={"0.8.0"},
        commit_message="fix: corridor clipping",
        changed_files=["ios/Sources/SurveyPlanner/Engine.swift", "planner.js"],
    )
    assert decision["action"] == "bump_and_tag"
    assert decision["should_publish"] == "true"
    assert decision["release_version"] == "0.8.1"


def test_explicit_version_tag_is_never_skipped_by_ios_guard() -> None:
    decision = auto_version.decide_release(
        event_name="push",
        ref="refs/tags/v0.8.1",
        ref_name="v0.8.1",
        current_version="0.8.1",
        all_tags={"v0.8.0", "v0.8.1"},
        head_tags=["v0.8.1"],
        pypi_versions={"0.8.0"},
        commit_message="feat(ios): update icon",
        changed_files=["ios/Resources/AppIcon.png"],
    )
    assert decision["action"] == "publish_existing_tag"
    assert decision["should_publish"] == "true"
