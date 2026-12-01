"""Agent 3 — Incident Reporter, SHA-256 Audit Ledger, Flink Emitter & AI Log Debugger."""

from __future__ import annotations

import hashlib
import json
import time
from typing import Any

from drone_ops.agents.graph import MissionState
from drone_ops.config import Settings
from drone_ops.integrations.flinks import FlinkDispatcher
from drone_ops.models import DebugAnswer, MissionRecord
from drone_ops.observability import append_trace_jsonl
from drone_ops.storage import OpsStore


def compute_audit_sha256(state: MissionState) -> str:
    """Compute tamper-evident SHA-256 digest over alarm, dispatch, vision, memory, and verdict."""
    canonical_obj = {
        "mission_id": state.mission_id,
        "alarm": state.alarm.model_dump(),
        "dispatch": state.dispatch.model_dump() if state.dispatch else None,
        "telemetry": state.telemetry.model_dump() if state.telemetry else None,
        "vision": state.vision.model_dump() if state.vision else None,
        "memory_match": state.memory_match.model_dump() if state.memory_match else None,
        "final_verdict": state.final_verdict,
    }
    encoded = json.dumps(canonical_obj, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def build_incident_agent(store: OpsStore, flinks: FlinkDispatcher):
    """Create the Incident Reporter + Persistence node."""

    def run_incident_agent(state: MissionState) -> MissionState:
        assert state.dispatch is not None and state.telemetry is not None
        rec = state.recorder

        with rec.span("incident_agent", "compute_audit_sha256") as span:
            audit_hash = compute_audit_sha256(state)
            state.audit_sha256 = audit_hash
            span["outputs"] = {"audit_sha256": audit_hash}

        event_type = f"drone.mission.{state.final_verdict.lower()}"
        flink_payload = {
            "mission_id": state.mission_id,
            "alarm_id": state.alarm.alarm_id,
            "zone_id": state.alarm.zone_id,
            "severity": state.alarm.severity,
            "final_verdict": state.final_verdict,
            "summary": state.summary,
            "audit_sha256": audit_hash,
            "coordinates": {"lat": state.alarm.lat, "lon": state.alarm.lon},
            "dispatch_reason": state.dispatch.reason_code,
            "memory_suppressed_by": (
                state.memory_match.memory_id if state.memory_match else None
            ),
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
            created_at=state.created_at,
            alarm=state.alarm,
            telemetry=state.telemetry,
            telemetry_history=state.telemetry_history,
            dispatch=state.dispatch,
            vision=state.vision,
            memory_match=state.memory_match,
            final_verdict=state.final_verdict,
            summary=state.summary,
            audit_sha256=state.audit_sha256,
            total_latency_ms=rec.total_ms(),
            traces=rec.steps,
            flink_delivery=state.flink_delivery,
        )
        store.save_mission(record)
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
            f"- {m.mission_id} | zone={m.alarm.zone_id} | verdict={m.final_verdict} | "
            f"dispatch={m.dispatch.reason_code} | wind={m.telemetry.wind_kmh}km/h | "
            f"battery={m.telemetry.battery_pct}% | alt={m.telemetry.altitude_m}m | "
            f"total_ms={m.total_latency_ms}",
            f"  summary: {m.summary}",
        ]
        if q:
            parts.append(
                f"  perception_quality: glare={q.glare_ratio}, visibility={q.visibility_score}, "
                f"alt={q.altitude_m}m, passed={q.passed}"
            )
        if m.memory_match:
            parts.append(
                f"  spatial_memory: {m.memory_match.memory_id} ({m.memory_match.distance_m}m, "
                f"sim={m.memory_match.similarity}) note='{m.memory_match.operator_note}'"
            )
        if slowest:
            parts.append(
                f"  slowest_step: {slowest.agent}.{slowest.action} ({slowest.latency_ms}ms)"
            )
        if m.flink_delivery:
            parts.append(
                f"  flink_delivery: {m.flink_delivery.delivery_id} HTTP {m.flink_delivery.status_code} "
                f"success={m.flink_delivery.success}"
            )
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
            "No missions have been executed yet. Trigger a scenario or send an alarm webhook first.",
            [],
            [],
        )

    aborts = [m for m in missions if m.final_verdict == "ABORTED_PREFLIGHT"]
    holds = [m for m in missions if m.final_verdict == "PERCEPTION_HOLD"]
    suppressed = [m for m in missions if m.final_verdict == "SUPPRESSED_FALSE_POSITIVE"]
    incidents = [m for m in missions if m.final_verdict == "VERIFIED_INCIDENT"]
    failed_flinks = [
        m for m in missions if m.flink_delivery and not m.flink_delivery.success
    ]

    cited: list[str] = []
    evidence: list[dict[str, Any]] = []
    lines: list[str] = []

    if any(k in q for k in ("abort", "fail", "block", "wind", "battery", "nfz", "no-fly")):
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

    if any(k in q for k in ("glare", "hold", "visibility", "blur", "perception", "altitude")):
        targets = holds or missions[:3]
        for m in targets:
            cited.append(m.mission_id)
            qual = m.vision.quality if m.vision else None
            evidence.append(
                {
                    "mission_id": m.mission_id,
                    "verdict": m.final_verdict,
                    "quality": qual.model_dump() if qual else None,
                }
            )
            if qual:
                lines.append(
                    f"{m.mission_id} ({m.alarm.zone_id}) -> {m.final_verdict}: "
                    f"glare={qual.glare_ratio:.2f}, visibility={qual.visibility_score:.2f}, "
                    f"altitude={qual.altitude_m}m. {qual.hold_reason or m.summary}"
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
                f"{slowest.agent}.{slowest.action} ({slowest.latency_ms} ms)"
                if slowest
                else "n/a"
            )
            lines.append(
                f"{m.mission_id} ({m.final_verdict}) took {m.total_latency_ms} ms total; "
                f"slowest step: {step_desc}."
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

    # General overview citing exact counts and latest missions
    lines.append(
        f"Summary across {len(missions)} mission(s): {len(incidents)} verified incident(s), "
        f"{len(suppressed)} suppressed false positive(s), {len(holds)} perception hold(s), "
        f"{len(aborts)} preflight abort(s), {len(failed_flinks)} failed webhook(s)."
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
    """Answer natural-language debugging questions grounded in mission & trace logs."""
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
                "You are FlytBase On-Prem X2's Mission & Log Debugger. "
                "Answer the engineer's question strictly from the mission logs below. "
                "Cite exact mission_id values, metrics (wind km/h, battery %, glare, altitude, ms), "
                "and root causes concisely.\n\n"
                f"LOGS:\n{context}\n\nQUESTION: {question}"
            )
            resp = client.models.generate_content(model=settings.gemini_model, contents=prompt)
            if resp.text and resp.text.strip():
                answer_text = resp.text.strip()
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
