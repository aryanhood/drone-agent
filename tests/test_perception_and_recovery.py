"""Tests for Perception Awareness Gate, Closed-Loop Autonomous Recovery, VLM/CV, and EXIF Uploads."""

from __future__ import annotations

import io
from fractions import Fraction
from pathlib import Path

from PIL import Image

from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.models import AlarmWebhook
from drone_ops.simulator.assets import ensure_sample_frames
from drone_ops.storage import OpsStore


def _make_orchestrator(tmp_path: Path) -> MissionOrchestrator:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    store = OpsStore(settings.db_path)
    return MissionOrchestrator(store=store, settings=settings)


def test_tank_farm_detects_verified_incident_with_nfz_detour(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    site = orch.get_active_site("rotterdam_refinery")
    sc = next(s for s in site.scenarios if s.scenario_id == "tank_farm_intrusion")
    record = orch.execute_alarm(AlarmWebhook(**sc.alarm))
    assert record.final_verdict == "VERIFIED_INCIDENT"
    assert record.flight_plan is not None and record.flight_plan.detour_applied is True
    assert record.vision is not None and record.vision.detected is True
    assert record.vision.bbox is not None and len(record.vision.bbox) == 4
    assert record.vision.quality.passed is True


def test_closed_loop_autonomous_glare_and_gsd_recovery(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    site = orch.get_active_site("rotterdam_refinery")
    sc = next(s for s in site.scenarios if s.scenario_id == "metallic_glare_hold")
    record = orch.execute_alarm(AlarmWebhook(**sc.alarm))

    assert record.initial_vision is not None
    assert record.initial_vision.quality.passed is False
    assert record.initial_vision.quality.glare_ratio > 0.28
    assert len(record.recovery_attempts) == 1
    assert record.recovery_attempts[0].succeeded is True
    assert record.recovery_attempts[0].new_camera_mode == "thermal"
    assert record.recovery_attempts[0].new_altitude_m <= 35.0
    assert record.final_verdict == "ALL_CLEAR"


def test_perception_hold_when_auto_recovery_disabled(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    site = orch.get_active_site("rotterdam_refinery")
    sc = next(s for s in site.scenarios if s.scenario_id == "metallic_glare_hold")
    alarm = AlarmWebhook(**{**sc.alarm, "allow_auto_recovery": False})
    record = orch.execute_alarm(alarm)

    assert record.final_verdict == "PERCEPTION_HOLD"
    assert len(record.recovery_attempts) == 0
    assert record.vision is not None and record.vision.quality.passed is False


def test_real_photo_upload_extracts_exif_gps_and_runs_pipeline(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    frames = ensure_sample_frames(orch.settings.frames_dir)
    with Image.open(frames["north_gate_intruder.png"]) as src_img:
        img = src_img.convert("RGB")

    exif = img.getexif()
    gps_ifd = {
        1: "N",
        2: (Fraction(51, 1), Fraction(53, 1), Fraction(528, 100)),  # 51.8848 deg N
        3: "E",
        4: (Fraction(4, 1), Fraction(21, 1), Fraction(2448, 100)),  # 4.3568 deg E
        6: Fraction(34, 1),
    }
    exif[0x8825] = gps_ifd
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=95, exif=exif.tobytes())

    res = orch.inspect_uploaded_frame(
        image_bytes=buf.getvalue(),
        filename="field_capture.jpg",
        rule="Detect unauthorized vehicle",
        zone_id="tank_farm_west",
    )
    assert res["exif_gps"]["lat"] is not None
    assert abs(res["exif_gps"]["lat"] - 51.8848) < 0.001
    assert abs(res["exif_gps"]["lon"] - 4.3568) < 0.001
    assert res["exif_gps"]["alt_m"] == 34.0
    assert res["mission"]["final_verdict"] == "VERIFIED_INCIDENT"
