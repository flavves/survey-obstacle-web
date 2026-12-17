"""Localization loader backed by synced standard JSON locales (Crowdin/Weblate source)."""

from __future__ import annotations

import json
from importlib import resources
from typing import Any

from .models import CoordType

_FALLBACK_EN: dict[str, Any] = {
    "minVertices": "Draw at least 3 vertices to define the survey polygon.",
    "insetCollapsed": "Boundary inset or corner shrink leaves no valid survey area.",
    "tooManySegments": "Exclusion fences create too many survey segments. Increase the transect spacing.",
    "noSafePath": "No safe path connects the survey transects around the exclusion fences.",
    "noAreaLeft": "The exclusion fences leave no survey area to fly.",
    "noTransitionPath": "No safe path connects the Home/RTL point with the survey area around obstacles.",
    "coordLabels": {
        "surveyEntry": "Survey Entry",
        "surveyExit": "Survey Exit",
        "turnaround": "Turnaround",
        "interiorHoverTrigger": "Hover & Capture Point",
        "interior": "Obstacle Detour / Transit",
        "default": "Waypoint",
    },
    "kml": {
        "defaultName": "Obstacle-Avoiding Survey Route",
        "desc": "Angle: {angle}°, Spacing: {spacing} m, Clearance: {clearance} m, Altitude: {alt} m, Total Distance: {dist} m",
        "flightPath": "Full Flight Path",
        "coverageFolder": "Coverage Transects",
        "transectItem": "Transect #{n}",
        "transitFolder": "Transit & Detour Legs",
        "transitItem": "Transit #{n}",
        "waypointsFolder": "Waypoints",
        "surveyArea": "Survey Area Polygon",
        "effectiveSurveyArea": "Effective Survey Area (Inset)",
        "obstaclesFolder": "Obstacles (Exclusion Fences)",
        "obstacleItem": "Obstacle #{n}",
    },
}


def _load_locale_store() -> tuple[tuple[str, ...], dict[str, dict[str, Any]]]:
    try:
        raw_text = resources.files(__package__).joinpath("locales.json").read_text(encoding="utf-8")
        data = json.loads(raw_text)
        langs = tuple(str(c).lower() for c in data.get("languages") or ("en",))
        packs = {str(k).lower(): v for k, v in (data.get("planner") or {}).items() if isinstance(v, dict)}
        if "en" not in packs:
            packs["en"] = _FALLBACK_EN
        return langs, packs
    except (OSError, ValueError, TypeError):
        return ("en",), {"en": _FALLBACK_EN}


SUPPORTED_LANGUAGES, _PLANNER_PACKS = _load_locale_store()


def normalize_lang(lang: str | None) -> str:
    """Normalize a locale code (e.g. ``'es-MX'`` -> ``'es'``), falling back to ``'en'``."""
    if not lang:
        return "en"
    base = str(lang).strip().lower().replace("_", "-").split("-", 1)[0]
    return base if base in _PLANNER_PACKS else "en"


def get_planner_messages(lang: str | None = "en") -> dict[str, Any]:
    """Return localized planner error strings and CoordType labels."""
    code = normalize_lang(lang)
    src = _PLANNER_PACKS.get(code, _FALLBACK_EN)
    cl_raw = {**_FALLBACK_EN["coordLabels"], **(src.get("coordLabels") or {})}
    return {
        "minVertices": src.get("minVertices", _FALLBACK_EN["minVertices"]),
        "insetCollapsed": src.get("insetCollapsed", _FALLBACK_EN["insetCollapsed"]),
        "tooManySegments": src.get("tooManySegments", _FALLBACK_EN["tooManySegments"]),
        "noSafePath": src.get("noSafePath", _FALLBACK_EN["noSafePath"]),
        "noAreaLeft": src.get("noAreaLeft", _FALLBACK_EN["noAreaLeft"]),
        "noTransitionPath": src.get("noTransitionPath", _FALLBACK_EN["noTransitionPath"]),
        "coordLabels": {
            CoordType.SURVEY_ENTRY: cl_raw["surveyEntry"],
            CoordType.SURVEY_EXIT: cl_raw["surveyExit"],
            CoordType.TURNAROUND: cl_raw["turnaround"],
            CoordType.INTERIOR_HOVER_TRIGGER: cl_raw["interiorHoverTrigger"],
            CoordType.INTERIOR: cl_raw["interior"],
            "default": cl_raw.get("default", "Waypoint"),
        },
    }


def get_kml_labels(lang: str | None = "en") -> dict[str, Any]:
    """Return localized KML document/folder labels and template formatters."""
    code = normalize_lang(lang)
    src = _PLANNER_PACKS.get(code, _FALLBACK_EN)
    kml_raw = {**_FALLBACK_EN["kml"], **(src.get("kml") or {})}
    return {
        "defaultName": kml_raw["defaultName"],
        "desc": lambda angle, spacing, clearance, alt, dist: kml_raw["desc"].format(
            angle=angle, spacing=spacing, clearance=clearance, alt=alt, dist=f"{dist:.1f}"
        ),
        "flightPath": kml_raw["flightPath"],
        "coverageFolder": kml_raw["coverageFolder"],
        "transectItem": lambda n: kml_raw["transectItem"].format(n=n),
        "transitFolder": kml_raw["transitFolder"],
        "transitItem": lambda n: kml_raw["transitItem"].format(n=n),
        "waypointsFolder": kml_raw["waypointsFolder"],
        "surveyArea": kml_raw["surveyArea"],
        "effectiveSurveyArea": kml_raw["effectiveSurveyArea"],
        "obstaclesFolder": kml_raw["obstaclesFolder"],
        "obstacleItem": lambda n: kml_raw["obstacleItem"].format(n=n),
    }


def get_effective_survey_area_names() -> set[str]:
    """Lowercased effective-survey-area placemark names across all supported locales."""
    names: set[str] = {"effective survey", "etkin tarama"}
    for pack in _PLANNER_PACKS.values():
        eff = (pack.get("kml") or {}).get("effectiveSurveyArea")
        if eff:
            names.add(str(eff).strip().lower())
    return names


def get_survey_area_names() -> set[str]:
    """Lowercased survey-area placemark names across all supported locales."""
    names: set[str] = {"survey", "tarama"}
    for pack in _PLANNER_PACKS.values():
        sa = (pack.get("kml") or {}).get("surveyArea")
        if sa:
            names.add(str(sa).strip().lower())
    return names
