"""End-to-end FastAPI tests: Multi-Site, Supervised HITL, E-STOP, Upload, WS, Exporters, Debugger & MCP."""

from __future__ import annotations

import io
from pathlib import Path

from fastapi.testclient import TestClient
from PIL import Image

from drone_ops.api.app import create_app
from drone_ops.config import Settings
from drone_ops.integrations.mcp_server import create_mcp_server
from drone_ops.simulator.assets import ensure_sample_frames


def _make_client(tmp_path: Path) -> TestClient:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    app = create_app(settings=settings)
    return TestClient(app)


def test_health_multi_site_crud_nfz_and_global_scenarios(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        dash = client.get("/")
        assert dash.status_code == 200

        sites = client.get("/api/v1/sites").json()
        assert len(sites) >= 3
        assert {s["site_id"] for s in sites} >= {"rotterdam_refinery", "mojave_solar", "singapore_port"}

        # Activate Mojave & run thermal inverter hotspot scenario
        assert client.post("/api/v1/sites/mojave_solar/activate").status_code == 200
        moj = client.post("/api/v1/scenarios/inverter_thermal_hotspot/run?site_id=mojave_solar").json()
        assert moj["final_verdict"] == "VERIFIED_INCIDENT"
        assert moj["flight_plan"]["detour_applied"] is True

        # Activate Singapore & run Berth 4 night thermal intrusion
        assert client.post("/api/v1/sites/singapore_port/activate").status_code == 200
        sg = client.post("/api/v1/scenarios/berth_night_intrusion/run?site_id=singapore_port").json()
        assert sg["final_verdict"] == "VERIFIED_INCIDENT"
        assert sg["flight_plan"]["detour_applied"] is True

        # Add & remove NFZ on custom site + GeoJSON export
        base_site = client.get("/api/v1/sites").json()[0]
        custom = {**base_site, "site_id": "test_hub", "name": "Test Hub"}
        assert client.post("/api/v1/sites", json=custom).status_code == 200
        nfz_resp = client.post(
            "/api/v1/sites/test_hub/nfz",
            json={
                "nfz_id": "temp_crane",
                "name": "Temp Crane",
                "polygon": [
                    {"lat": 51.8835, "lon": 4.3550},
                    {"lat": 51.8840, "lon": 4.3550},
                    {"lat": 51.8840, "lon": 4.3555},
                    {"lat": 51.8835, "lon": 4.3555},
                ],
                "buffer_m": 15.0,
            },
        )
        assert nfz_resp.status_code == 200
        assert any(n["nfz_id"] == "temp_crane" for n in nfz_resp.json()["no_fly_zones"])
        assert client.delete("/api/v1/sites/test_hub/nfz/temp_crane").status_code == 200
        assert client.get("/api/v1/sites/test_hub/export.geojson").status_code == 200


def test_supervised_hitl_and_manual_standby_modes(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        cfg = client.get("/api/v1/fleet/status").json()["config"]
        cfg["autonomy_mode"] = "SUPERVISED"
        assert client.put("/api/v1/fleet/config", json=cfg).status_code == 200

        pending = client.post("/api/v1/scenarios/tank_farm_intrusion/run").json()
        assert pending["final_verdict"] == "AWAITING_APPROVAL"
        assert pending["approval_status"] == "PENDING"
        assert pending["vision"] is None

        approved = client.post(f"/api/v1/missions/{pending['mission_id']}/approve").json()
        assert approved["final_verdict"] == "VERIFIED_INCIDENT"
        assert approved["approval_status"] == "APPROVED"

        pending2 = client.post("/api/v1/scenarios/tank_farm_intrusion/run").json()
        rejected = client.post(f"/api/v1/missions/{pending2['mission_id']}/reject").json()
        assert rejected["final_verdict"] == "REJECTED_BY_OPERATOR"

        cfg["autonomy_mode"] = "MANUAL_STANDBY"
        assert client.put("/api/v1/fleet/config", json=cfg).status_code == 200
        standby = client.post("/api/v1/scenarios/tank_farm_intrusion/run").json()
        assert standby["final_verdict"] == "ABORTED_PREFLIGHT"
        assert standby["dispatch"]["reason_code"] == "MANUAL_STANDBY_MODE"


def test_estop_blocks_launches_until_cleared(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        assert client.post("/api/v1/fleet/estop", json={"reason": "Runway conflict"}).status_code == 200
        blocked = client.post("/api/v1/scenarios/tank_farm_intrusion/run").json()
        assert blocked["final_verdict"] == "ESTOP_ABORTED"
        assert blocked["dispatch"]["reason_code"] == "ESTOP_ACTIVE"

        assert client.post("/api/v1/fleet/estop/clear").status_code == 200
        ok = client.post("/api/v1/scenarios/tank_farm_intrusion/run").json()
        assert ok["final_verdict"] == "VERIFIED_INCIDENT"


def test_multipart_upload_and_websocket_broadcast(tmp_path: Path) -> None:
    frames = ensure_sample_frames(tmp_path / "assets" / "frames")
    with Image.open(frames["north_gate_intruder.png"]) as im:
        buf = io.BytesIO()
        im.save(buf, format="PNG")

    with _make_client(tmp_path) as client, client.websocket_connect("/ws/live") as ws:
        up = client.post(
            "/api/v1/missions/inspect-upload",
            files={"file": ("field.png", buf.getvalue(), "image/png")},
            data={"rule": "Detect intruder", "zone_id": "tank_farm_west"},
        )
        assert up.status_code == 200
        assert up.json()["mission"]["final_verdict"] == "VERIFIED_INCIDENT"
        msg = ws.receive_json()
        assert msg["event"] == "mission_completed"


def test_debugger_audit_and_exporters_via_api(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        assert client.post("/api/v1/flinks/alarm", json={"bad": "payload"}).status_code == 422

        m1 = client.post("/api/v1/scenarios/tank_farm_intrusion/run").json()
        m2 = client.post("/api/v1/scenarios/metallic_glare_hold/run").json()
        assert m2["final_verdict"] == "ALL_CLEAR"

        qgc = client.get(f"/api/v1/missions/{m1['mission_id']}/export/qgc")
        assert qgc.status_code == 200
        assert qgc.json()["fileType"] == "Plan"

        wpl = client.get(f"/api/v1/missions/{m1['mission_id']}/export/waypoints")
        assert wpl.status_code == 200
        assert "QGC WPL 110" in wpl.text

        audit = client.get("/api/v1/audit/verify").json()
        assert audit["valid"] is True
        assert audit["checked_missions"] == 2

        dbg = client.post(
            "/api/v1/debug/ask",
            json={"question": "Which mission used an NFZ detour?"},
        ).json()
        assert m1["mission_id"] in dbg["cited_missions"]
        assert "detour" in dbg["answer"].lower()

        dbg_rec = client.post(
            "/api/v1/debug/ask",
            json={"question": "Which mission recovered autonomously from glare?"},
        ).json()
        assert m2["mission_id"] in dbg_rec["cited_missions"]
        assert "autonomous recovery" in dbg_rec["answer"].lower()


def test_reset_and_site_deletion_guards(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        assert client.post("/api/v1/scenarios/tank_farm_intrusion/run").status_code == 200
        assert len(client.get("/api/v1/missions").json()) == 1
        assert client.post("/api/v1/reset").status_code == 200
        assert len(client.get("/api/v1/missions").json()) == 0
        # Cannot delete non-existent site
        assert client.delete("/api/v1/sites/does_not_exist").status_code == 404


def test_flight_plan_dry_run_and_vms_webhook_signature(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        dry = client.post(
            "/api/v1/flight/plan",
            json={"lat": 51.8848, "lon": 4.3568, "site_id": "rotterdam_refinery"},
        ).json()
        assert dry["inside_perimeter"] is True
        assert dry["flight_plan"]["detour_applied"] is True
        assert dry["energy_budget"]["safe"] is True

        m = client.post("/api/v1/scenarios/tank_farm_intrusion/run").json()
        vms = client.get("/api/v1/mock-vms/events").json()
        assert len(vms) == 1
        assert vms[0]["mission_id"] == m["mission_id"]
        assert len(vms[0]["signature_sha256"]) == 64


def test_custom_site_creation_and_activation(tmp_path: Path) -> None:
    with _make_client(tmp_path) as client:
        base_site = client.get("/api/v1/sites").json()[0]
        new_site = {
            **base_site,
            "site_id": "antwerp_hub",
            "name": "Antwerp Chemical Hub",
            "no_fly_zones": [],
        }
        assert client.post("/api/v1/sites", json=new_site).status_code == 200
        assert client.post("/api/v1/sites/antwerp_hub/activate").status_code == 200
        status = client.get("/api/v1/fleet/status").json()
        assert status["active_site"]["site_id"] == "antwerp_hub"


def test_mcp_server_instantiates_cleanly(tmp_path: Path) -> None:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    server = create_mcp_server(settings)
    assert server is not None
