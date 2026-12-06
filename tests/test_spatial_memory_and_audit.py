"""Tests for Spatial-Temporal RAG Memory (site scoping, TTL, critical guard) & Chained SHA-256 Ledger."""

from __future__ import annotations

from datetime import UTC, datetime, timedelta
from pathlib import Path

from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.models import AlarmWebhook
from drone_ops.storage import OpsStore


def _make_orchestrator(tmp_path: Path) -> MissionOrchestrator:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    store = OpsStore(settings.db_path)
    return MissionOrchestrator(store=store, settings=settings)


def test_spatial_rag_suppresses_repeat_and_tracks_hits(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    site = orch.get_active_site("rotterdam_refinery")
    alarm = AlarmWebhook(**next(s for s in site.scenarios if s.scenario_id == "steam_vent_false_positive").alarm)

    first = orch.execute_alarm(alarm)
    assert first.final_verdict == "VERIFIED_INCIDENT"

    entry = orch.memory.remember_false_positive(
        mission=first,
        operator_note="Known scheduled steam pressure relief vent at Cracker Unit B",
    )
    second = orch.execute_alarm(alarm)
    assert second.final_verdict == "SUPPRESSED_FALSE_POSITIVE"
    assert second.memory_match is not None
    assert second.memory_match.memory_id == entry.memory_id

    memories = [e for e, _ in orch.store.list_memories(site_id="rotterdam_refinery")]
    assert memories[0].hit_count == 1


def test_critical_guard_and_ttl_expiration(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    site = orch.get_active_site("rotterdam_refinery")
    alarm = AlarmWebhook(**next(s for s in site.scenarios if s.scenario_id == "steam_vent_false_positive").alarm)
    first = orch.execute_alarm(alarm)

    # Pin memory without allow_suppress_critical -> critical severity must NOT be suppressed
    entry = orch.memory.remember_false_positive(
        mission=first,
        operator_note="Scheduled relief vent",
        allow_suppress_critical=False,
    )
    crit_run = orch.execute_alarm(alarm.model_copy(update={"severity": "critical"}))
    assert crit_run.final_verdict == "VERIFIED_INCIDENT"

    # Replace with expired TTL -> high severity must NOT be suppressed
    expired_entry = entry.model_copy(
        update={"expires_at": (datetime.now(UTC) - timedelta(hours=1)).isoformat()}
    )
    orch.store.add_memory(expired_entry, {"t:steam": 1.0})
    after_expiry = orch.execute_alarm(alarm)
    assert after_expiry.final_verdict == "VERIFIED_INCIDENT"


def test_chained_audit_hash_ledger_detects_tampering(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    m1 = orch.execute_alarm(
        AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Check south jetty")
    )
    m2 = orch.execute_alarm(
        AlarmWebhook(zone_id="tank_farm_west", lat=51.8848, lon=4.3568, rule="Check tank farm")
    )
    assert m1.prev_audit_sha256 == "GENESIS"
    assert m2.prev_audit_sha256 == m1.audit_sha256

    ok = orch.verify_audit_chain()
    assert ok.valid is True
    assert ok.checked_missions == 2

    # Simulate database tampering on mission 1 verdict inside SQLite
    tampered = m1.model_copy(update={"final_verdict": "VERIFIED_INCIDENT"})
    orch.store.save_mission(tampered)
    broken = orch.verify_audit_chain()
    assert broken.valid is False
    assert broken.broken_at_mission_id == m1.mission_id


def test_spatial_memory_is_site_isolated(tmp_path: Path) -> None:
    orch = _make_orchestrator(tmp_path)
    site_r = orch.get_active_site("rotterdam_refinery")
    alarm_r = AlarmWebhook(**next(s for s in site_r.scenarios if s.scenario_id == "steam_vent_false_positive").alarm)
    first = orch.execute_alarm(alarm_r)
    orch.memory.remember_false_positive(mission=first, operator_note="Rotterdam steam vent")

    # Singapore reefer exhaust uses the same visual plume frame, must NOT be suppressed by Rotterdam memory
    site_s = orch.get_active_site("singapore_port")
    alarm_s = AlarmWebhook(**next(s for s in site_s.scenarios if s.scenario_id == "crane_exhaust_false_positive").alarm)
    sg_run = orch.execute_alarm(alarm_s)
    assert sg_run.final_verdict == "VERIFIED_INCIDENT"
