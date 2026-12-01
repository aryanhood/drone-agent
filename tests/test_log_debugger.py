"""Tests for the grounded AI Log & Mission Debugger agent."""

from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from drone_ops.api.app import create_app
from drone_ops.config import Settings


def test_log_debugger_cites_exact_missions_and_causes(tmp_path: Path) -> None:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    app = create_app(settings=settings)

    with TestClient(app) as client:
        abort_m = client.post("/api/v1/scenarios/rotterdam_wind_abort/run").json()
        hold_m = client.post("/api/v1/scenarios/metallic_glare_hold/run").json()
        steam1 = client.post("/api/v1/scenarios/steam_vent_false_positive/run").json()
        client.post(
            "/api/v1/memory/feedback",
            json={
                "mission_id": steam1["mission_id"],
                "operator_note": "Known steam vent at Cracker Unit B",
            },
        )
        steam2 = client.post("/api/v1/scenarios/steam_vent_false_positive/run").json()

        q_abort = client.post(
            "/api/v1/debug/ask",
            json={"question": "Why did a mission abort preflight?"},
        ).json()
        assert abort_m["mission_id"] in q_abort["cited_missions"]
        assert "HIGH_WIND_ABORT" in q_abort["answer"]

        q_hold = client.post(
            "/api/v1/debug/ask",
            json={"question": "Why was there a perception hold?"},
        ).json()
        assert hold_m["mission_id"] in q_hold["cited_missions"]
        assert "glare=" in q_hold["answer"]

        q_sup = client.post(
            "/api/v1/debug/ask",
            json={"question": "Which alerts were suppressed by spatial memory?"},
        ).json()
        assert steam2["mission_id"] in q_sup["cited_missions"]
        assert "SUPPRESSED" in q_sup["answer"]
