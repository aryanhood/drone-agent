"""Agent 3 — Chained SHA-256 Audit Ledger, Flink Emitter & Grounded AI Log Debugger."""

from __future__ import annotations

import hashlib
import json
import time
from typing import Any

from drone_ops.agents.graph import MissionState
from drone_ops.config import Settings
from drone_ops.integrations.flinks import FlinkDispatcher
from drone_ops.models import AuditVerification, DebugAnswer, LedgerEntry, MissionRecord, utc_now_iso
from drone_ops.observability import append_trace_jsonl
from drone_ops.storage import OpsStore


def compute_mission_hash(
    prev_hash: str,
    mission_id: str,
    site_id: str,
    alarm: dict[str, Any],
    flight_plan: dict[str, Any] | None,
    energy_budget: dict[str, Any] | None,
    dispatch: dict[str, Any] | None,
    telemetry: dict[str, Any] | None,
    recovery_attempts: list[dict[str, Any]],
    vision: dict[str, Any] | None,
    memory_match: dict[str, Any] | None,
    final_verdict: str,
) -> str:
    """Compute chained tamper-evident SHA-256 digest linking each mission to `prev_hash`."""
    canonical_obj = {
        "prev_audit_sha256": prev_hash,
        "mission_id": mission_id,
        "site_id": site_id,
        "alarm": alarm,
        "flight_plan": flight_plan,
        "energy_budget": energy_budget,
        "dispatch": dispatch,
        "telemetry": telemetry,
        "recovery_attempts": recovery_attempts,
        "vision": vision,
        "memory_match": memory_match,
        "final_verdict": final_verdict,
    }
    encoded = json.dumps(canonical_obj, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def compute_audit_sha256(state: MissionState) -> str:
    """Compute chained SHA-256 digest from mutable MissionState."""
    return compute_mission_hash(
        prev_hash=state.prev_audit_sha256,
        mission_id=state.mission_id,
        site_id=state.site.site_id,
        alarm=state.alarm.model_dump(),
        flight_plan=state.flight_plan.model_dump() if state.flight_plan else None,
        energy_budget=state.energy_budget.model_dump() if state.energy_budget else None,
        dispatch=state.dispatch.model_dump() if state.dispatch else None,
        telemetry=state.telemetry.model_dump() if state.telemetry else None,
        recovery_attempts=[r.model_dump() for r in state.recovery_attempts],
        vision=state.vision.model_dump() if state.vision else None,
        memory_match=state.memory_match.model_dump() if state.memory_match else None,
        final_verdict=state.final_verdict,
    )


def compute_ledger_hash(
    prev_hash: str,
    entry_type: str,
    mission_id: str | None,
    site_id: str | None,
    actor: str,
    payload: dict[str, Any],
    created_at: str,
) -> str:
    """Compute SHA-256 hash for an immutable append-only ledger entry."""
    canonical_obj = {
        "prev_hash": prev_hash,
        "entry_type": entry_type,
        "mission_id": mission_id,
        "site_id": site_id,
        "actor": actor,
        "payload": payload,
        "created_at": created_at,
    }
    encoded = json.dumps(canonical_obj, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def append_ledger_block(
    store: OpsStore,
    entry_type: str,
    payload: dict[str, Any],
    mission_id: str | None = None,
    site_id: str | None = None,
    actor: str = "system",
) -> LedgerEntry:
    """Append a tamper-evident block to the immutable `audit_ledger` table."""
    prev_hash = store.get_latest_ledger_hash()
    created_at = utc_now_iso()
    entry_hash = compute_ledger_hash(
        prev_hash=prev_hash,
        entry_type=entry_type,
        mission_id=mission_id,
        site_id=site_id,
        actor=actor,
        payload=payload,
        created_at=created_at,
    )
    entry = LedgerEntry(
        entry_type=entry_type,  # type: ignore[arg-type]
        mission_id=mission_id,
        site_id=site_id,
        actor=actor,
        prev_hash=prev_hash,
        entry_hash=entry_hash,
        payload=payload,
        created_at=created_at,
    )
    return store.append_ledger_entry(entry)


def verify_mission_chain(store: OpsStore) -> AuditVerification:
    """Walk both the finalized mission chain and append-only audit ledger from GENESIS."""
    rows = store.list_mission_payloads_chronological()
    ledger = store.list_ledger_chronological()

    expected_ledger_prev = "GENESIS"
    for entry in ledger:
        if entry.prev_hash != expected_ledger_prev:
            return AuditVerification(
                valid=False,
                checked_missions=len(rows),
                head_hash="GENESIS",
                broken_at_mission_id=entry.mission_id,
                details=(
                    f"Append-only ledger link break at {entry.entry_id}: "
                    f"expected prev={expected_ledger_prev[:12]}..., found {entry.prev_hash[:12]}..."
                ),
                checked_ledger_entries=entry.seq,
                ledger_head_hash=expected_ledger_prev,
            )
        recomputed_l = compute_ledger_hash(
            prev_hash=entry.prev_hash,
            entry_type=entry.entry_type,
            mission_id=entry.mission_id,
            site_id=entry.site_id,
            actor=entry.actor,
            payload=entry.payload,
            created_at=entry.created_at,
        )
        if recomputed_l != entry.entry_hash:
            return AuditVerification(
                valid=False,
                checked_missions=len(rows),
                head_hash="GENESIS",
                broken_at_mission_id=entry.mission_id,
                details=f"Ledger block digest mismatch at {entry.entry_id} ({entry.entry_type}).",
                checked_ledger_entries=entry.seq,
                ledger_head_hash=expected_ledger_prev,
            )
        expected_ledger_prev = entry.entry_hash

    if not rows:
        return AuditVerification(
            valid=True,
            checked_missions=0,
            head_hash="GENESIS",
            details="Ledger empty at GENESIS; zero tampering detected.",
            checked_ledger_entries=len(ledger),
            ledger_head_hash=expected_ledger_prev,
        )

    expected_prev = "GENESIS"
    for idx, row in enumerate(rows, start=1):
        payload = row["payload"]
        mid = row["mission_id"]
        if (
            payload.get("mission_id") != mid
            or payload.get("site_id") != row["site_id"]
            or payload.get("final_verdict") != row["final_verdict"]
            or payload.get("prev_audit_sha256") != row["prev_audit_sha256"]
            or payload.get("audit_sha256") != row["audit_sha256"]
        ):
            return AuditVerification(
                valid=False,
                checked_missions=idx,
                head_hash=expected_prev,
                broken_at_mission_id=mid,
                details=f"SQL column / payload_json mismatch at {mid}: record was modified outside pipeline.",
                checked_ledger_entries=len(ledger),
                ledger_head_hash=expected_ledger_prev,
            )

        is_pending = row["prev_audit_sha256"] == "PENDING" or row["final_verdict"] == "AWAITING_APPROVAL"
        if not is_pending and row["prev_audit_sha256"] != expected_prev:
            return AuditVerification(
                valid=False,
                checked_missions=idx,
                head_hash=expected_prev,
                broken_at_mission_id=mid,
                details=(
                    f"Chain link break at {mid}: expected prev_audit_sha256={expected_prev[:12]}..., "
                    f"found {row['prev_audit_sha256'][:12]}..."
                ),
                checked_ledger_entries=len(ledger),
                ledger_head_hash=expected_ledger_prev,
            )

        recomputed = compute_mission_hash(
            prev_hash=row["prev_audit_sha256"],
            mission_id=mid,
            site_id=row["site_id"],
            alarm=payload["alarm"],
            flight_plan=payload.get("flight_plan"),
            energy_budget=payload.get("energy_budget"),
            dispatch=payload.get("dispatch"),
            telemetry=payload.get("telemetry"),
            recovery_attempts=payload.get("recovery_attempts", []),
            vision=payload.get("vision"),
            memory_match=payload.get("memory_match"),
            final_verdict=payload["final_verdict"],
        )
        if recomputed != row["audit_sha256"]:
            return AuditVerification(
                valid=False,
                checked_missions=idx,
                head_hash=expected_prev,
                broken_at_mission_id=mid,
                details=f"Payload digest mismatch at {mid}: record was modified outside pipeline.",
                checked_ledger_entries=len(ledger),
                ledger_head_hash=expected_ledger_prev,
            )
        if not is_pending:
            expected_prev = row["audit_sha256"]

    return AuditVerification(
        valid=True,
        checked_missions=len(rows),
        head_hash=expected_prev,
        details=(
            f"Verified {len(rows)} mission record(s) and {len(ledger)} ledger block(s) "
            f"from GENESIS to {expected_prev[:16]}..."
        ),
        checked_ledger_entries=len(ledger),
        ledger_head_hash=expected_ledger_prev,
    )


def build_incident_agent(store: OpsStore, flinks: FlinkDispatcher):
    """Create the Incident Reporter + Persistence node."""

    def run_incident_agent(state: MissionState) -> MissionState:
        assert state.dispatch is not None and state.telemetry is not None
        rec = state.recorder

        if state.final_verdict == "AWAITING_APPROVAL":
            state.prev_audit_sha256 = "PENDING"
        else:
            state.prev_audit_sha256 = store.get_latest_audit_hash()

        with rec.span("incident_agent", "compute_chained_audit_sha256") as span:
            audit_hash = compute_audit_sha256(state)
            state.audit_sha256 = audit_hash
            span["outputs"] = {
                "prev_audit_sha256": state.prev_audit_sha256[:16]
                + ("..." if state.prev_audit_sha256 not in ("GENESIS", "PENDING") else ""),
                "audit_sha256": audit_hash,
            }

        if state.final_verdict != "AWAITING_APPROVAL":
            event_type = f"drone.mission.{state.final_verdict.lower()}"
            flink_payload = {
                "mission_id": state.mission_id,
                "site_id": state.site.site_id,
                "alarm_id": state.alarm.alarm_id,
                "zone_id": state.alarm.zone_id,
                "severity": state.alarm.severity,
                "final_verdict": state.final_verdict,
                "summary": state.summary,
                "prev_audit_sha256": state.prev_audit_sha256,
                "audit_sha256": audit_hash,
                "coordinates": {"lat": state.alarm.lat, "lon": state.alarm.lon},
                "dispatch_reason": state.dispatch.reason_code,
                "detour_applied": state.flight_plan.detour_applied if state.flight_plan else False,
                "recovery_attempts": len(state.recovery_attempts),
                "memory_suppressed_by": state.memory_match.memory_id if state.memory_match else None,
                "timestamp": state.created_at,
            }

            with rec.span(
                "incident_agent",
                "emit_outbound_flink_webhook",
                {"event_type": event_type, "target": state.settings.flink_webhook_url},
            ) as span:
                delivery = flinks.send_event(
                    mission_id=state.mission_id,
                    event_type=event_type,
                    payload=flink_payload,
                )
                state.flink_delivery = delivery
                span["outputs"] = {
                    "delivery_id": delivery.delivery_id,
                    "status_code": delivery.status_code,
                    "success": delivery.success,
                    "signature_sha256": delivery.signature_sha256[:16] + "...",
                }
                if not delivery.success:
                    span["status"] = "error"

        record = MissionRecord(
            mission_id=state.mission_id,
            site_id=state.site.site_id,
            created_at=state.created_at,
            adapter_used=state.adapter_name,
            autonomy_mode=state.autonomy_mode,
            approval_status=state.approval_status,  # type: ignore[arg-type]
            alarm=state.alarm,
            telemetry=state.telemetry,
            telemetry_history=state.telemetry_history,
            flight_plan=state.flight_plan,
            energy_budget=state.energy_budget,
            dispatch=state.dispatch,
            initial_vision=state.initial_vision,
            recovery_attempts=state.recovery_attempts,
            vision=state.vision,
            memory_match=state.memory_match,
            final_verdict=state.final_verdict,
            summary=state.summary,
            prev_audit_sha256=state.prev_audit_sha256,
            audit_sha256=state.audit_sha256,
            total_latency_ms=rec.total_ms(),
            traces=rec.steps,
            flink_delivery=state.flink_delivery,
        )
        store.save_mission(record)
        if state.final_verdict == "AWAITING_APPROVAL":
            append_ledger_block(
                store=store,
                entry_type="MISSION_QUEUED",
                mission_id=record.mission_id,
                site_id=record.site_id,
                actor="system",
                payload={
                    "zone_id": record.alarm.zone_id,
                    "alarm_id": record.alarm.alarm_id,
                    "mission_audit_sha256": record.audit_sha256,
                },
            )
        else:
            if state.approval_status == "APPROVED":
                append_ledger_block(
                    store=store,
                    entry_type="MISSION_APPROVED",
                    mission_id=record.mission_id,
                    site_id=record.site_id,
                    actor="operator",
                    payload={"zone_id": record.alarm.zone_id},
                )
            elif record.final_verdict == "REJECTED_BY_OPERATOR":
                append_ledger_block(
                    store=store,
                    entry_type="MISSION_REJECTED",
                    mission_id=record.mission_id,
                    site_id=record.site_id,
                    actor="operator",
                    payload={"zone_id": record.alarm.zone_id},
                )
            append_ledger_block(
                store=store,
                entry_type="MISSION_COMPLETED",
                mission_id=record.mission_id,
                site_id=record.site_id,
                actor="system",
                payload={
                    "final_verdict": record.final_verdict,
                    "mission_audit_sha256": record.audit_sha256,
                    "prev_audit_sha256": record.prev_audit_sha256,
                },
            )
        append_trace_jsonl(state.settings.traces_path, record)
        state.record = record
        return state

    return run_incident_agent


def _format_mission_context(missions: list[MissionRecord]) -> str:
    blocks: list[str] = []
    for m in missions:
        slowest = max(m.traces, key=lambda s: s.latency_ms) if m.traces else None
        q = m.vision.quality if m.vision else None
        parts = [
            f"- {m.mission_id} | site={m.site_id} | zone={m.alarm.zone_id} | verdict={m.final_verdict} | "
            f"dispatch={m.dispatch.reason_code} | wind={m.telemetry.wind_kmh}km/h | "
            f"battery={m.telemetry.battery_pct}% | alt={m.telemetry.altitude_m}m | total_ms={m.total_latency_ms}",
            f"  summary: {m.summary}",
        ]
        if m.flight_plan:
            parts.append(
                f"  route: direct={m.flight_plan.direct_distance_m}m, routed={m.flight_plan.routed_distance_m}m, "
                f"detour={m.flight_plan.detour_applied}, avoided={m.flight_plan.avoided_nfz_ids}, "
                f"min_nfz_clearance={m.flight_plan.min_nfz_clearance_m}m"
            )
        if m.energy_budget:
            parts.append(
                f"  energy: drain={m.energy_budget.total_drain_pct}%, "
                f"landing_reserve={m.energy_budget.projected_landing_battery_pct}%, safe={m.energy_budget.safe}"
            )
        if m.recovery_attempts:
            parts.append(
                f"  recovery: {len(m.recovery_attempts)} attempt(s), last={m.recovery_attempts[-1].action_taken}, "
                f"succeeded={m.recovery_attempts[-1].succeeded}"
            )
        if q:
            parts.append(
                f"  perception_quality: glare={q.glare_ratio}, visibility={q.visibility_score}, "
                f"gsd={q.gsd_cm_px}cm/px, alt={q.altitude_m}m, passed={q.passed}"
            )
        if m.memory_match:
            parts.append(
                f"  spatial_memory: {m.memory_match.memory_id} ({m.memory_match.distance_m}m, "
                f"sim={m.memory_match.similarity}) note='{m.memory_match.operator_note}'"
            )
        if slowest:
            parts.append(f"  slowest_step: {slowest.agent}.{slowest.action} ({slowest.latency_ms}ms)")
        blocks.append("\n".join(parts))
    return "\n".join(blocks)


def _deterministic_log_diagnosis(
    question: str,
    missions: list[MissionRecord],
) -> tuple[str, list[str], list[dict[str, Any]]]:
    """Answer diagnostic log questions deterministically with exact metric & ID citations."""
    q = question.lower()
    if not missions:
        return (
            "No missions have been executed yet. Trigger a scenario or dispatch a map coordinate first.",
            [],
            [],
        )

    aborts = [m for m in missions if m.final_verdict in ("ABORTED_PREFLIGHT", "ESTOP_ABORTED")]
    holds = [m for m in missions if m.final_verdict == "PERCEPTION_HOLD"]
    recovered = [m for m in missions if m.recovery_attempts]
    detours = [m for m in missions if m.flight_plan and m.flight_plan.detour_applied]
    suppressed = [m for m in missions if m.final_verdict == "SUPPRESSED_FALSE_POSITIVE"]
    incidents = [m for m in missions if m.final_verdict == "VERIFIED_INCIDENT"]
    failed_flinks = [m for m in missions if m.flink_delivery and not m.flink_delivery.success]

    cited: list[str] = []
    evidence: list[dict[str, Any]] = []
    lines: list[str] = []

    if any(k in q for k in ("detour", "nfz", "route", "path", "corridor", "avoid")):
        targets = detours or missions[:3]
        for m in targets:
            cited.append(m.mission_id)
            fp = m.flight_plan
            evidence.append(fp.model_dump() if fp else {"mission_id": m.mission_id})
            if fp and fp.detour_applied:
                lines.append(
                    f"{m.mission_id} ({m.alarm.zone_id}) executed an A* NFZ detour around {fp.avoided_nfz_ids}: "
                    f"direct={fp.direct_distance_m}m -> routed={fp.routed_distance_m}m "
                    f"(min NFZ clearance {fp.min_nfz_clearance_m}m)."
                )
            else:
                lines.append(f"{m.mission_id} ({m.alarm.zone_id}): {fp.reason if fp else m.summary}")
        return "\n".join(lines), cited, evidence

    if any(k in q for k in ("recover", "reposition", "thermal", "descend")):
        targets = recovered or holds or missions[:3]
        for m in targets:
            cited.append(m.mission_id)
            if m.recovery_attempts:
                att = m.recovery_attempts[-1]
                evidence.append(att.model_dump())
                lines.append(
                    f"{m.mission_id} ({m.alarm.zone_id}) triggered autonomous recovery: "
                    f"{att.action_taken} -> succeeded={att.succeeded} "
                    f"(new visibility={att.new_quality.visibility_score}, GSD={att.new_quality.gsd_cm_px}cm/px, "
                    f"verdict={m.final_verdict})."
                )
            else:
                lines.append(f"{m.mission_id} -> {m.final_verdict}: {m.summary}")
        return "\n".join(lines), cited, evidence

    if any(k in q for k in ("abort", "fail", "block", "wind", "battery", "energy", "estop")):
        targets = aborts or missions[:3]
        for m in targets:
            cited.append(m.mission_id)
            failed_checks = [c for c in m.dispatch.checks if not c.get("passed")]
            evidence.append(
                {
                    "mission_id": m.mission_id,
                    "reason_code": m.dispatch.reason_code,
                    "wind_kmh": m.telemetry.wind_kmh,
                    "battery_pct": m.telemetry.battery_pct,
                    "failed_checks": failed_checks,
                }
            )
            lines.append(
                f"{m.mission_id} ({m.alarm.zone_id}) -> {m.final_verdict} [{m.dispatch.reason_code}]: "
                f"{m.summary} (wind={m.telemetry.wind_kmh} km/h, battery={m.telemetry.battery_pct}%)."
            )
        if not aborts:
            lines.insert(0, "No preflight aborts found; showing recent missions:")
        return "\n".join(lines), cited, evidence

    if any(k in q for k in ("glare", "hold", "visibility", "blur", "perception", "altitude", "gsd")):
        targets = holds or recovered or missions[:3]
        for m in targets:
            cited.append(m.mission_id)
            qual = m.initial_vision.quality if m.initial_vision else (m.vision.quality if m.vision else None)
            evidence.append({"mission_id": m.mission_id, "verdict": m.final_verdict, "quality": qual.model_dump() if qual else None})
            if qual:
                lines.append(
                    f"{m.mission_id} ({m.alarm.zone_id}) -> {m.final_verdict}: "
                    f"glare={qual.glare_ratio:.2f}, visibility={qual.visibility_score:.2f}, "
                    f"gsd={qual.gsd_cm_px:.2f}cm/px, altitude={qual.altitude_m}m. {qual.hold_reason or m.summary}"
                )
            else:
                lines.append(f"{m.mission_id} -> {m.final_verdict}: {m.summary}")
        return "\n".join(lines), cited, evidence

    if any(k in q for k in ("suppress", "false positive", "memory", "rag", "steam")):
        targets = suppressed or missions[:3]
        for m in targets:
            cited.append(m.mission_id)
            evidence.append(
                {
                    "mission_id": m.mission_id,
                    "verdict": m.final_verdict,
                    "memory_match": m.memory_match.model_dump() if m.memory_match else None,
                }
            )
            if m.memory_match:
                lines.append(
                    f"{m.mission_id} ({m.alarm.zone_id}) was SUPPRESSED by Spatial Memory "
                    f"{m.memory_match.memory_id} ({m.memory_match.distance_m}m away, "
                    f"similarity {m.memory_match.similarity:.2f}): \"{m.memory_match.operator_note}\""
                )
            else:
                lines.append(f"{m.mission_id} ({m.alarm.zone_id}) -> {m.final_verdict}: {m.summary}")
        if not suppressed:
            lines.insert(0, "No missions have been suppressed by Spatial Memory yet.")
        return "\n".join(lines), cited, evidence

    if any(k in q for k in ("slow", "latency", "ms", "time", "bottleneck", "trace")):
        ranked = sorted(missions, key=lambda m: m.total_latency_ms, reverse=True)[:3]
        for m in ranked:
            cited.append(m.mission_id)
            slowest = max(m.traces, key=lambda s: s.latency_ms) if m.traces else None
            evidence.append(
                {
                    "mission_id": m.mission_id,
                    "total_latency_ms": m.total_latency_ms,
                    "slowest_step": slowest.model_dump() if slowest else None,
                }
            )
            step_desc = (
                f"{slowest.agent}.{slowest.action} ({slowest.latency_ms} ms)" if slowest else "n/a"
            )
            lines.append(
                f"{m.mission_id} ({m.final_verdict}) took {m.total_latency_ms} ms total; slowest step: {step_desc}."
            )
        return "\n".join(lines), cited, evidence

    if any(k in q for k in ("webhook", "flink", "vms")):
        for m in missions[:5]:
            cited.append(m.mission_id)
            if m.flink_delivery:
                evidence.append(m.flink_delivery.model_dump())
                lines.append(
                    f"{m.mission_id}: Flink {m.flink_delivery.delivery_id} -> {m.flink_delivery.target_url} "
                    f"HTTP {m.flink_delivery.status_code} (success={m.flink_delivery.success}, "
                    f"sig={m.flink_delivery.signature_sha256[:12]}...)"
                )
        if failed_flinks:
            lines.insert(0, f"Detected {len(failed_flinks)} failed Flink delivery(ies):")
        return "\n".join(lines), cited, evidence

    lines.append(
        f"Summary across {len(missions)} mission(s): {len(incidents)} verified incident(s), "
        f"{len(suppressed)} suppressed false positive(s), {len(recovered)} autonomous recovery(ies), "
        f"{len(detours)} NFZ A* detour(s), {len(holds)} perception hold(s), {len(aborts)} abort(s)."
    )
    for m in missions[:4]:
        cited.append(m.mission_id)
        evidence.append({"mission_id": m.mission_id, "verdict": m.final_verdict, "zone": m.alarm.zone_id})
        lines.append(f"- {m.mission_id} [{m.alarm.zone_id}] -> {m.final_verdict}: {m.summary}")
    return "\n".join(lines), cited, evidence


def ask_log_debugger(
    question: str,
    store: OpsStore,
    settings: Settings,
    mission_id: str | None = None,
) -> DebugAnswer:
    """Answer natural-language debugging questions grounded in mission, route, and trace logs."""
    t0 = time.perf_counter()
    if mission_id:
        single = store.get_mission(mission_id)
        missions = [single] if single else []
    else:
        missions = store.list_missions(limit=25)

    answer_text, cited, evidence = _deterministic_log_diagnosis(question, missions)
    provider = "deterministic-log-analyzer"

    if settings.gemini_api_key and missions and settings.vlm_provider in ("auto", "gemini"):
        try:
            from google import genai

            client = genai.Client(api_key=settings.gemini_api_key)
            context = _format_mission_context(missions[:12])
            prompt = (
                "You are DroneOps X2's Mission & Robotics Log Debugger. "
                "Answer the engineer's question strictly from the telemetry & trace logs below. "
                "Cite exact mission_id values, metrics (wind km/h, battery %, glare, GSD cm/px, NFZ clearance m, ms), "
                "and root causes concisely.\n\n"
                f"LOGS:\n{context}\n\nQUESTION: {question}"
            )
            interaction = client.interactions.create(
                model=settings.gemini_model,
                input=prompt,
                store=False,
            )
            if interaction.output_text and interaction.output_text.strip():
                answer_text = interaction.output_text.strip()
                provider = f"gemini:{settings.gemini_model}"
        except Exception:
            pass

    return DebugAnswer(
        answer=answer_text,
        cited_missions=cited,
        evidence=evidence,
        provider=provider,
        latency_ms=round((time.perf_counter() - t0) * 1000.0, 2),
    )
