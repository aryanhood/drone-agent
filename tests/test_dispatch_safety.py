"""Tests for deterministic BVLOS preflight dispatch, median wind filtering, and geofence safety rules."""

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
    alarm = AlarmWebhook(**SCENARIOS["tank_farm_intrusion"]["alarm"])
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is True
    assert record.dispatch.reason_code == "APPROVED"
    assert record.telemetry.state == "INSPECTING"


def test_aborts_on_high_wind(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(**SCENARIOS["rotterdam_wind_abort"]["alarm"])
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "HIGH_WIND_ABORT"
    assert record.final_verdict == "ABORTED_PREFLIGHT"
    assert record.vision is None
    assert record.telemetry.state == "ABORTED"


def test_transient_wind_spike_filtered_by_median(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(
        zone_id="south_jetty",
        lat=51.8842,
        lon=4.3522,
        rule="Inspect South Jetty after transient anemometer spike",
        wind_samples_kmh=[21.0, 41.5, 22.0],
    )
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is True
    assert record.dispatch.reason_code == "APPROVED"
    assert record.telemetry.wind_kmh == 22.0
    assert record.final_verdict == "ALL_CLEAR"


def test_sustained_high_wind_samples_abort(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(
        zone_id="south_jetty",
        lat=51.8842,
        lon=4.3522,
        rule="Inspect South Jetty during storm",
        wind_samples_kmh=[44.0, 46.5, 45.2],
    )
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "HIGH_WIND_ABORT"
    assert record.telemetry.wind_kmh == 45.2


def test_blocks_low_battery(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(
        zone_id="south_jetty",
        lat=51.8842,
        lon=4.3522,
        rule="Inspect South Jetty perimeter",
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
        lat=51.8838,
        lon=4.3557,
        rule="Inspect thermal flare stack burner",
    )
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "NO_FLY_ZONE_BLOCK"
    assert record.final_verdict == "ABORTED_PREFLIGHT"


def test_blocks_when_dock_offline(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    alarm = AlarmWebhook(
        zone_id="tank_farm_west",
        lat=51.8848,
        lon=4.3568,
        rule="Check tank farm perimeter",
        dock_online_override=False,
    )
    record = orch.execute_alarm(alarm)
    assert record.dispatch.go is False
    assert record.dispatch.reason_code == "DOCK_OFFLINE"
    assert record.final_verdict == "ABORTED_PREFLIGHT"
