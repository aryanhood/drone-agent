"""Tests for deterministic BVLOS dispatch safety, wind/gust filtering, GNSS/link, and energy budgets."""

from __future__ import annotations

from pathlib import Path

from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.flight.physics import (
    compute_gsd_cm_px,
    filter_wind_samples,
    optimal_altitude_for_gsd,
)
from drone_ops.models import AirframeProfile, AlarmWebhook
from drone_ops.storage import OpsStore


def _make_orchestrator(tmp_path: Path) -> MissionOrchestrator:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    store = OpsStore(settings.db_path)
    return MissionOrchestrator(store=store, settings=settings)


def test_wind_median_filter_ignores_single_eddy_spike(tmp_path: Path) -> None:
    median, spread, applied = filter_wind_samples([21.0, 41.5, 22.0])
    assert median == 22.0
    assert spread == 20.5
    assert applied is True

    orch = _make_orchestrator(tmp_path)
    record = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Inspect South Jetty after transient eddy spike",
            wind_samples_kmh=[21.0, 41.5, 22.0],
        )
    )
    assert record.dispatch.go is True
    assert record.telemetry.wind_kmh == 22.0
    assert record.final_verdict == "ALL_CLEAR"


def test_sustained_high_wind_and_gust_shear_abort(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    sustained = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Inspect South Jetty during storm",
            wind_samples_kmh=[44.0, 46.5, 45.2],
        )
    )
    assert sustained.dispatch.go is False
    assert sustained.dispatch.reason_code == "HIGH_WIND_ABORT"
    assert sustained.final_verdict == "ABORTED_PREFLIGHT"

    gust_shear = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Inspect South Jetty in violent shear",
            wind_samples_kmh=[10.0, 38.0, 12.0],
        )
    )
    assert gust_shear.dispatch.go is False
    assert gust_shear.dispatch.reason_code == "EXCESSIVE_GUST_SHEAR"


def test_blocks_low_battery_dock_offline_gnss_and_c2_link(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)

    low_bat = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Check south jetty",
            battery_pct_override=18.0,
        )
    )
    assert low_bat.dispatch.reason_code == "LOW_BATTERY_BLOCK"

    dock_off = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Check south jetty",
            dock_online_override=False,
        )
    )
    assert dock_off.dispatch.reason_code == "DOCK_OFFLINE"

    gnss_bad = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Check south jetty",
            gps_sats_override=4,
        )
    )
    assert gnss_bad.dispatch.reason_code == "GNSS_DEGRADED"

    link_bad = orch.execute_alarm(
        AlarmWebhook(
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Check south jetty",
            link_quality_override=20.0,
        )
    )
    assert link_bad.dispatch.reason_code == "C2_LINK_DEGRADED"


def test_blocks_insufficient_energy_reserve_against_headwind(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    # 25.5% passes min_launch_battery_pct (25%), but with 33 km/h wind + flight drain lands < 20% reserve!
    res = orch.execute_alarm(
        AlarmWebhook(
            zone_id="tank_farm_west",
            lat=51.8848,
            lon=4.3568,
            rule="Inspect tank farm",
            battery_pct_override=25.5,
            wind_kmh_override=33.0,
        )
    )
    assert res.dispatch.go is False
    assert res.dispatch.reason_code == "INSUFFICIENT_ENERGY_RESERVE"
    assert res.energy_budget is not None
    assert res.energy_budget.safe is False


def test_optical_gsd_physics_calculation() -> None:
    airframe = AirframeProfile()
    assert compute_gsd_cm_px(32.0, airframe) == 1.79
    assert compute_gsd_cm_px(85.0, airframe) > 4.5
    opt = optimal_altitude_for_gsd(3.5, airframe, min_alt_m=15.0, max_alt_m=35.0)
    assert 15.0 <= opt <= 35.0


def test_blocks_flare_stack_nfz_and_outside_perimeter(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    in_nfz = orch.execute_alarm(
        AlarmWebhook(
            zone_id="flare_nfz",
            lat=51.8838,
            lon=4.3557,
            rule="Inspect live flare stack",
        )
    )
    assert in_nfz.dispatch.go is False
    assert in_nfz.dispatch.reason_code == "NO_FLY_ZONE_BLOCK"

    outside = orch.execute_alarm(
        AlarmWebhook(
            zone_id="offsite",
            lat=51.8950,
            lon=4.3700,
            rule="Inspect outside site perimeter",
        )
    )
    assert outside.dispatch.go is False
    assert outside.dispatch.reason_code == "OUTSIDE_SITE_PERIMETER"
