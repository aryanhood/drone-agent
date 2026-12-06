"""Fail-fast configuration loader for SkyCrew.

No silent fallbacks: any missing required credential or invalid safety threshold
raises SkyCrewConfigError immediately.
"""

from __future__ import annotations

import os
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

from dotenv import load_dotenv


class SkyCrewConfigError(RuntimeError):
    """Raised when required SkyCrew credentials or safety limits are missing/invalid."""


@dataclass(frozen=True, slots=True)
class SkyCrewConfig:
    """Validated runtime configuration for SkyCrew agents and simulators."""

    gemini_api_key: str
    gemini_model: str
    pinecone_api_key: str
    pinecone_index: str
    langsmith_api_key: str
    langsmith_project: str
    mavsdk_address: str
    max_altitude_m: float = 120.0
    min_battery_pct: float = 30.0
    high_risk_altitude_m: float = 80.0
    high_risk_battery_pct: float = 45.0
    max_wind_mps: float = 12.0


def _parse_float(
    raw: str | None,
    name: str,
    default: float,
    errors: list[str],
) -> float:
    if raw is None or raw.strip() == "":
        return default
    try:
        return float(raw.strip())
    except ValueError:
        errors.append(f"- {name}: invalid numeric value '{raw}'")
        return default


def load_config(
    env: Mapping[str, str] | None = None,
    *,
    load_dotenv_file: bool = True,
    require_llm: bool = True,
    require_pinecone: bool = True,
    require_langsmith: bool = True,
    require_mavsdk: bool = True,
) -> SkyCrewConfig:
    """Load and strictly validate SkyCrew configuration.

    Args:
        env: Optional explicit mapping (primarily for isolated unit tests).
            When None, reads os.environ (optionally loading `.env` first).
        load_dotenv_file: Load `.env` from current directory/repo root when env is None.
        require_llm: Require GEMINI_API_KEY.
        require_pinecone: Require PINECONE_API_KEY and PINECONE_INDEX.
        require_langsmith: Require LANGSMITH_API_KEY.
        require_mavsdk: Require MAVSDK_ADDRESS.
    """
    if env is None:
        if load_dotenv_file:
            dotenv_path = Path.cwd() / ".env"
            if dotenv_path.exists():
                load_dotenv(dotenv_path=dotenv_path, override=False)
        source: Mapping[str, str] = os.environ
    else:
        source = env

    missing: list[str] = []

    def _get_str(key: str, default: str = "") -> str:
        val = source.get(key)
        return val.strip() if val is not None and val.strip() else default

    gemini_api_key = _get_str("GEMINI_API_KEY")
    if require_llm and not gemini_api_key:
        missing.append("- GEMINI_API_KEY: required for Planner LLM and Perception VLM (no mock fallback)")

    gemini_model = _get_str("GEMINI_MODEL", "gemini-2.5-flash")

    pinecone_api_key = _get_str("PINECONE_API_KEY")
    if require_pinecone and not pinecone_api_key:
        missing.append("- PINECONE_API_KEY: required for Pinecone SOP RAG and persistent memory (no local fallback)")

    pinecone_index = _get_str("PINECONE_INDEX", "skycrew-sops")
    if require_pinecone and not pinecone_index:
        missing.append("- PINECONE_INDEX: required Pinecone index name")

    langsmith_api_key = _get_str("LANGSMITH_API_KEY")
    if require_langsmith and not langsmith_api_key:
        missing.append("- LANGSMITH_API_KEY: required for LangSmith agent tracing (no silent disable)")

    langsmith_project = _get_str("LANGSMITH_PROJECT", "skycrew")

    mavsdk_address = _get_str("MAVSDK_ADDRESS")
    if require_mavsdk and not mavsdk_address:
        missing.append("- MAVSDK_ADDRESS: required for PX4 SITL connection, e.g. udp://:14540 (no simulated twin fallback)")

    range_errors: list[str] = []
    max_altitude_m = _parse_float(source.get("SKYCREW_MAX_ALTITUDE_M"), "SKYCREW_MAX_ALTITUDE_M", 120.0, range_errors)
    min_battery_pct = _parse_float(source.get("SKYCREW_MIN_BATTERY_PCT"), "SKYCREW_MIN_BATTERY_PCT", 30.0, range_errors)
    high_risk_altitude_m = _parse_float(
        source.get("SKYCREW_HIGH_RISK_ALTITUDE_M"), "SKYCREW_HIGH_RISK_ALTITUDE_M", 80.0, range_errors
    )
    high_risk_battery_pct = _parse_float(
        source.get("SKYCREW_HIGH_RISK_BATTERY_PCT"), "SKYCREW_HIGH_RISK_BATTERY_PCT", 45.0, range_errors
    )
    max_wind_mps = _parse_float(source.get("SKYCREW_MAX_WIND_MPS"), "SKYCREW_MAX_WIND_MPS", 12.0, range_errors)

    if max_altitude_m <= 0:
        range_errors.append("- SKYCREW_MAX_ALTITUDE_M must be > 0")
    if not (0 < min_battery_pct <= 100):
        range_errors.append("- SKYCREW_MIN_BATTERY_PCT must be in (0, 100]")
    if high_risk_altitude_m <= 0 or high_risk_altitude_m > max_altitude_m:
        range_errors.append("- SKYCREW_HIGH_RISK_ALTITUDE_M must be in (0, SKYCREW_MAX_ALTITUDE_M]")
    if high_risk_battery_pct < min_battery_pct or high_risk_battery_pct > 100:
        range_errors.append("- SKYCREW_HIGH_RISK_BATTERY_PCT must be in [SKYCREW_MIN_BATTERY_PCT, 100]")
    if max_wind_mps <= 0:
        range_errors.append("- SKYCREW_MAX_WIND_MPS must be > 0")

    all_errors = missing + range_errors
    if all_errors:
        joined = "\n".join(all_errors)
        raise SkyCrewConfigError(
            "SkyCrew cannot start — missing or invalid configuration (no silent fallbacks):\n"
            f"{joined}"
        )

    return SkyCrewConfig(
        gemini_api_key=gemini_api_key,
        gemini_model=gemini_model,
        pinecone_api_key=pinecone_api_key,
        pinecone_index=pinecone_index,
        langsmith_api_key=langsmith_api_key,
        langsmith_project=langsmith_project,
        mavsdk_address=mavsdk_address,
        max_altitude_m=max_altitude_m,
        min_battery_pct=min_battery_pct,
        high_risk_altitude_m=high_risk_altitude_m,
        high_risk_battery_pct=high_risk_battery_pct,
        max_wind_mps=max_wind_mps,
    )
