"""End-to-end FastAPI, FlytBase UI theme, Flinks webhook, and HMAC delivery tests."""

from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from drone_ops.api.app import create_app
from drone_ops.config import Settings


def _make_client(tmp_path: Path) -> TestClient:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    app = create_app(settings=settings)
    return TestClient(app)


def test_dashboard_serves_flytbase_theme(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        resp = client.get("/")
        assert resp.status_code == 200
        assert "#1A1A1A" in resp.text
        assert "#D95B28" in resp.text


def test_malformed_flink_webhook_returns_422(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        resp = client.post("/api/v1/flinks/alarm", json={"source": "broken"})
        assert resp.status_code == 422


def test_full_api_mission_feedback_and_vms_delivery(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        # 1. Run Steam Vent Run 1 via inbound Flink API
        r1 = client.post(
            "/api/v1/flinks/alarm",
            json={
                "source": "scada-thermal",
                "zone_id": "sector_b_refinery",
                "lat": 18.5194,
                "lon": 73.8584,
                "rule": "Detect smoke or steam leak near Sector B pipes",
                "severity": "high",
                "scenario": "steam_vent_false_positive",
            },
        )
        assert r1.status_code == 200
        m1 = r1.json()
        assert m1["final_verdict"] == "VERIFIED_INCIDENT"
        assert len(m1["audit_sha256"]) == 64
        assert len(m1["traces"]) >= 5

        # 2. Check outbound Mock VMS Flink delivery recorded
        vms = client.get("/api/v1/mock-vms/events").json()
        assert len(vms) == 1
        assert vms[0]["mission_id"] == m1["mission_id"]
        assert len(vms[0]["signature_sha256"]) == 64

        # 3. Pin false positive feedback
        fb = client.post(
            "/api/v1/memory/feedback",
            json={
                "mission_id": m1["mission_id"],
                "operator_note": "Scheduled steam release valve at Sector B",
            },
        )
        assert fb.status_code == 200

        # 4. Re-run scenario -> suppressed automatically
        r2 = client.post("/api/v1/scenarios/steam_vent_false_positive/run")
        assert r2.status_code == 200
        m2 = r2.json()
        assert m2["final_verdict"] == "SUPPRESSED_FALSE_POSITIVE"
        assert m2["memory_match"]["memory_id"] == fb.json()["memory_id"]

        # 5. Trace endpoint returns full steps
        tr = client.get(f"/api/v1/missions/{m2['mission_id']}/trace")
        assert tr.status_code == 200
        assert tr.json()["final_verdict"] == "SUPPRESSED_FALSE_POSITIVE"
