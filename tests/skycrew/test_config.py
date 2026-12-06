"""Unit tests for fail-fast SkyCrew configuration loading."""

from __future__ import annotations

import pytest

from skycrew.config import SkyCrewConfigError, load_config


def _valid_env() -> dict[str, str]:
    return {
        "GEMINI_API_KEY": "test-gemini-key",
        "GEMINI_MODEL": "gemini-2.5-flash",
        "PINECONE_API_KEY": "test-pinecone-key",
        "PINECONE_INDEX": "skycrew-sops",
        "LANGSMITH_API_KEY": "test-langsmith-key",
        "LANGSMITH_PROJECT": "skycrew",
        "MAVSDK_ADDRESS": "udp://:14540",
    }


def test_missing_all_required_keys_fails_fast() -> None:
    with pytest.raises(SkyCrewConfigError) as exc_info:
        load_config(env={}, load_dotenv_file=False)

    msg = str(exc_info.value)
    assert "GEMINI_API_KEY" in msg
    assert "PINECONE_API_KEY" in msg
    assert "LANGSMITH_API_KEY" in msg
    assert "MAVSDK_ADDRESS" in msg


@pytest.mark.parametrize(
    "missing_key",
    ["GEMINI_API_KEY", "PINECONE_API_KEY", "LANGSMITH_API_KEY", "MAVSDK_ADDRESS"],
)
def test_missing_single_required_key_fails_fast(missing_key: str) -> None:
    env = _valid_env()
    del env[missing_key]

    with pytest.raises(SkyCrewConfigError) as exc_info:
        load_config(env=env, load_dotenv_file=False)

    assert missing_key in str(exc_info.value)


def test_valid_env_loads_successfully() -> None:
    cfg = load_config(env=_valid_env(), load_dotenv_file=False)
    assert cfg.gemini_api_key == "test-gemini-key"
    assert cfg.pinecone_index == "skycrew-sops"
    assert cfg.langsmith_project == "skycrew"
    assert cfg.mavsdk_address == "udp://:14540"
    assert cfg.max_altitude_m == 120.0
    assert cfg.min_battery_pct == 30.0


def test_invalid_numeric_safety_threshold_fails_fast() -> None:
    env = _valid_env()
    env["SKYCREW_MAX_ALTITUDE_M"] = "not-a-number"

    with pytest.raises(SkyCrewConfigError, match="SKYCREW_MAX_ALTITUDE_M"):
        load_config(env=env, load_dotenv_file=False)


def test_inconsistent_safety_range_fails_fast() -> None:
    env = _valid_env()
    env["SKYCREW_HIGH_RISK_ALTITUDE_M"] = "150"
    env["SKYCREW_MAX_ALTITUDE_M"] = "120"

    with pytest.raises(SkyCrewConfigError, match="SKYCREW_HIGH_RISK_ALTITUDE_M"):
        load_config(env=env, load_dotenv_file=False)
