"""Unit tests for SkyCrew Executor Agent (all doubles live strictly in tests/)."""

from __future__ import annotations

from pathlib import Path

import pytest

from skycrew.agents.executor import execute_mission
from skycrew.models import GeoPoint, MissionPlan, SafetyDecision, TelemetryState, Waypoint


class _FakeFlightClient:
    """In-memory FlightClient test double used ONLY inside unit tests."""

    def __init__(self, *, scenario: str = "normal") -> None:
        self.address = "udpout://test-px4:14580"
        self.scenario = scenario
        self.armed_called = False
        self.takeoff_called = False
        self.mission_started = False
        self.rth_called = False
        self._poll = 0
        self._landed = "ON_GROUND"
        self._armed = False

    def connect(self, timeout_s: float = 30.0) -> None:
        return None

    def get_home(self) -> GeoPoint:
        return GeoPoint(lat=47.3977, lon=8.5456)

    def read_telemetry(self) -> TelemetryState:
        self._poll += 1
        battery = 85.0
        link_ok = True
        alt_m = 15.0 if self._armed else 0.0

        if self.rth_called and self._poll >= 4:
            self._landed = "ON_GROUND"
            self._armed = False
            alt_m = 0.0
        elif self.scenario == "low_battery" and self.mission_started and self._poll >= 4:
            battery = 18.0
        elif self.scenario == "link_lost" and self.mission_started and self._poll >= 4:
            link_ok = False

        return TelemetryState(
            position=GeoPoint(lat=47.3978, lon=8.5457),
            alt_m=alt_m,
            battery_pct=battery,
            wind_mps=3.0,
            gps_fix=True,
            link_ok=link_ok,
            armed=self._armed,
        )

    def arm(self) -> None:
        self.armed_called = True
        self._armed = True

    def takeoff(self, alt_m: float, timeout_s: float = 45.0) -> None:
        self.takeoff_called = True
        self._landed = "IN_AIR"

    def upload_and_start_mission(self, waypoints: list[Waypoint]) -> None:
        self.mission_started = True

    def mission_progress(self) -> tuple[int, int]:
        if self.scenario == "raise_midflight" and self._poll >= 4:
            raise RuntimeError("Simulated MAVSDK link error")
        return (min(self._poll, 2), 2)

    def is_mission_finished(self) -> bool:
        return self.scenario == "normal" and self._poll >= 5

    def return_to_launch(self) -> None:
        self.rth_called = True

    def landed_state(self) -> str:
        return self._landed

    def flight_mode(self) -> str:
        return "RETURN_TO_LAUNCH" if self.rth_called else "MISSION"

    def close(self) -> None:
        return None


def _plan() -> MissionPlan:
    return MissionPlan(
        mission_id="msn-test-exec",
        instruction="Inspect yard",
        waypoints=[
            Waypoint(lat=47.3980, lon=8.5456, alt_m=15.0),
            Waypoint(lat=47.3980, lon=8.5460, alt_m=15.0),
        ],
    )


def _approved_low_risk() -> SafetyDecision:
    return SafetyDecision(
        approved_to_fly=True,
        requires_human_approval=False,
        risk_level="LOW",
        total_distance_m=120.0,
    )


def test_blocked_safety_never_arms(tmp_path: Path) -> None:
    client = _FakeFlightClient()
    blocked = SafetyDecision(
        approved_to_fly=False,
        requires_human_approval=False,
        risk_level="BLOCKED",
        total_distance_m=100.0,
        blocking_reasons=["No-Fly Zone hit"],
    )
    log = execute_mission(client, _plan(), blocked, log_dir=tmp_path)
    assert log.status == "ABORTED_SAFETY"
    assert client.armed_called is False
    assert (tmp_path / "msn-test-exec.json").exists()


def test_high_risk_without_approval_never_arms(tmp_path: Path) -> None:
    high_risk = SafetyDecision(
        approved_to_fly=True,
        requires_human_approval=True,
        risk_level="HIGH",
        total_distance_m=200.0,
        high_risk_reasons=["High altitude"],
    )
    for approval in (False, None):
        client = _FakeFlightClient()
        log = execute_mission(client, _plan(), high_risk, human_approved=approval, log_dir=tmp_path)
        assert log.status == "REJECTED_HITL"
        assert client.armed_called is False


def test_high_risk_with_human_approval_executes_and_disarms(tmp_path: Path) -> None:
    client = _FakeFlightClient(scenario="normal")
    high_risk = SafetyDecision(
        approved_to_fly=True,
        requires_human_approval=True,
        risk_level="HIGH",
        total_distance_m=200.0,
        high_risk_reasons=["High altitude"],
    )
    log = execute_mission(
        client,
        _plan(),
        high_risk,
        human_approved=True,
        poll_interval_s=0.0,
        log_dir=tmp_path,
    )
    assert log.status == "COMPLETED"
    landed = [e for e in log.events if e.stage == "LANDED"]
    assert len(landed) == 1
    assert landed[0].data["armed"] is False


def test_complete_mission_arms_flies_and_rths(tmp_path: Path) -> None:
    client = _FakeFlightClient(scenario="normal")
    log = execute_mission(
        client,
        _plan(),
        _approved_low_risk(),
        poll_interval_s=0.0,
        log_dir=tmp_path,
    )
    stages = [e.stage for e in log.events]
    assert log.status == "COMPLETED"
    assert "ARMED" in stages
    assert "TAKEOFF_COMPLETE" in stages
    assert "MISSION_STARTED" in stages
    assert "WAYPOINTS_COMPLETE" in stages
    assert "RTH_COMMANDED" in stages
    assert "LANDED" in stages
    assert client.rth_called is True


def test_low_battery_midflight_triggers_auto_rth(tmp_path: Path) -> None:
    client = _FakeFlightClient(scenario="low_battery")
    log = execute_mission(
        client,
        _plan(),
        _approved_low_risk(),
        min_battery_rth_pct=25.0,
        poll_interval_s=0.0,
        log_dir=tmp_path,
    )
    assert log.status == "AUTO_RTH_TRIGGERED"
    assert log.rth_reason is not None and "Battery" in log.rth_reason
    assert client.rth_called is True


def test_link_loss_midflight_triggers_auto_rth(tmp_path: Path) -> None:
    client = _FakeFlightClient(scenario="link_lost")
    log = execute_mission(
        client,
        _plan(),
        _approved_low_risk(),
        poll_interval_s=0.0,
        log_dir=tmp_path,
    )
    assert log.status == "AUTO_RTH_TRIGGERED"
    assert log.rth_reason == "Telemetry link lost mid-flight"
    assert client.rth_called is True


def test_midflight_exception_attempts_rth_and_reraises(tmp_path: Path) -> None:
    client = _FakeFlightClient(scenario="raise_midflight")
    with pytest.raises(RuntimeError, match="Simulated MAVSDK link error"):
        execute_mission(
            client,
            _plan(),
            _approved_low_risk(),
            poll_interval_s=0.0,
            log_dir=tmp_path,
        )
    assert client.rth_called is True
    assert (tmp_path / "msn-test-exec.json").exists()


def test_operator_abort_midflight_triggers_auto_rth(tmp_path: Path) -> None:
    client = _FakeFlightClient(scenario="normal")
    calls = 0

    def _abort_on_second_poll() -> bool:
        nonlocal calls
        calls += 1
        return calls >= 2

    log = execute_mission(
        client,
        _plan(),
        _approved_low_risk(),
        abort_signal=_abort_on_second_poll,
        poll_interval_s=0.0,
        log_dir=tmp_path,
    )
    assert log.status == "AUTO_RTH_TRIGGERED"
    assert log.rth_reason == "Operator aborted/rejected mission mid-flight"
    assert client.rth_called is True
    stages = [e.stage for e in log.events]
    assert "AUTO_RTH_TRIGGERED" in stages
    assert "LANDED" in stages
