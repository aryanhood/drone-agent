"""Tests for deterministic BVLOS preflight dispatch & geofence safety rules."""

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


def test_approves_safe_mission_inside_perimeter(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(**SCENARIOS["north_gate_intrusion"]["alarm"])
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is True
    assert record.dispatch.reason_code == "APPROVED"
    assert record.telemetry.state == "INSPECTING"


def test_aborts_on_high_wind(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(**SCENARIOS["high_wind_abort"]["alarm"])
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "HIGH_WIND_ABORT"
    assert record.final_verdict == "ABORTED_PREFLIGHT"
    assert record.vision is None
    assert record.telemetry.state == "ABORTED"


def test_blocks_low_battery(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(
        zone_id="solar_west",
        lat=18.5210,
        lon=73.8550,
        rule="Inspect West Solar array",
        battery_pct_override=18.0,
    )
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "LOW_BATTERY_BLOCK"
    assert record.final_verdict == "ABORTED_PREFLIGHT"


def test_blocks_flare_stack_no_fly_zone(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(
        zone_id="flare_nfz",
        lat=18.5206,
        lon=73.8574,
        rule="Inspect thermal flare stack",
    )
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "NO_FLY_ZONE_BLOCK"
    assert record.final_verdict == "ABORTED_PREFLIGHT"


def test_blocks_when_dock_offline(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(
        zone_id="north_gate",
        lat=18.5218,
        lon=73.8576,
        rule="Check gate",
        dock_online_override=False,
    )
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "DOCK_OFFLINE"
    assert record.final_verdict == "ABORTED_PREFLIGHT"
