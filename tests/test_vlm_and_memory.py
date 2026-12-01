"""Tests for aerial VLM/CV perception awareness and Geo-Tagged Spatial RAG suppression."""

from __future__ import annotations

from pathlib import Path

from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.models import AlarmWebhook
from drone_ops.simulator.dock_sim import SCENARIOS
from drone_ops.storage import OpsStore


def _make_orchestrator(tmp_path: Path) -> MissionOrchestrator:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    store = OpsStore(settings.db_path)
    return MissionOrchestrator(store=store, settings=settings)


def test_tank_farm_detects_verified_incident_with_bbox(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    record = orch.execute_alarm(AlarmWebhook(**SCENARIOS["tank_farm_intrusion"]["alarm"]))
    assert record.final_verdict == "VERIFIED_INCIDENT"
    assert record.vision is not None
    assert record.vision.detected is True
    assert record.vision.bbox is not None and len(record.vision.bbox) == 4
    assert record.vision.quality.passed is True


def test_metallic_glare_triggers_perception_hold(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    record = orch.execute_alarm(AlarmWebhook(**SCENARIOS["metallic_glare_hold"]["alarm"]))
    assert record.final_verdict == "PERCEPTION_HOLD"
    assert record.vision is not None
    assert record.vision.quality.passed is False
    assert record.vision.quality.glare_ratio > 0.28


def test_clear_perimeter_returns_all_clear(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    record = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Check South Jetty perimeter",
        )
    )
    assert record.final_verdict == "ALL_CLEAR"
    assert record.vision is not None
    assert record.vision.detected is False


def test_spatial_rag_suppresses_repeat_false_positive(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(**SCENARIOS["steam_vent_false_positive"]["alarm"])

    # Run 1: alerts because no prior memory exists
    first = orch.execute_alarm(alarm)
    assert first.final_verdict == "VERIFIED_INCIDENT"
    assert first.memory_match is None

    # Operator pins correction to GPS
    entry = orch.memory.remember_false_positive(
        mission=first,
        operator_note="Known scheduled steam pressure relief vent at Cracker Unit B",
    )
    assert entry.zone_id == "cracker_unit_b"

    # Run 2: same spot is automatically suppressed by Spatial RAG
    second = orch.execute_alarm(AlarmWebhook(**SCENARIOS["steam_vent_false_positive"]["alarm"]))
    assert second.final_verdict == "SUPPRESSED_FALSE_POSITIVE"
    assert second.memory_match is not None
    assert second.memory_match.memory_id == entry.memory_id
    assert second.memory_match.distance_m < 10.0
    assert second.memory_match.similarity >= 0.55
