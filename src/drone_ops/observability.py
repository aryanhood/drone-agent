"""Structured multi-agent observability & JSONL trace writer."""

from __future__ import annotations

import json
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Literal

from drone_ops.models import MissionRecord, TraceStep, utc_now_iso


class TraceRecorder:
    """Captures per-node latency, inputs, outputs, and status for a single mission."""

    def __init__(self) -> None:
        self._t0 = time.perf_counter()
        self.steps: list[TraceStep] = []

    def add_step(
        self,
        agent: str,
        action: str,
        status: Literal["ok", "blocked", "suppressed", "hold", "error"],
        latency_ms: float,
        inputs: dict[str, Any] | None = None,
        outputs: dict[str, Any] | None = None,
    ) -> TraceStep:
        step = TraceStep(
            step_index=len(self.steps) + 1,
            agent=agent,
            action=action,
            status=status,
            latency_ms=round(latency_ms, 2),
            inputs=inputs or {},
            outputs=outputs or {},
            timestamp=utc_now_iso(),
        )
        self.steps.append(step)
        return step

    @contextmanager
    def span(
        self,
        agent: str,
        action: str,
        inputs: dict[str, Any] | None = None,
    ) -> Iterator[dict[str, Any]]:
        """Measure wall-clock time for a tool or agent step and append to trace."""
        meta: dict[str, Any] = {"status": "ok", "outputs": {}}
        start = time.perf_counter()
        try:
            yield meta
        except Exception as exc:
            meta["status"] = "error"
            meta["outputs"] = {"error": str(exc)}
            raise
        finally:
            elapsed_ms = (time.perf_counter() - start) * 1000.0
            self.add_step(
                agent=agent,
                action=action,
                status=meta["status"],
                latency_ms=elapsed_ms,
                inputs=inputs,
                outputs=meta["outputs"],
            )

    def total_ms(self) -> float:
        return round((time.perf_counter() - self._t0) * 1000.0, 2)


def append_trace_jsonl(traces_path: Path, mission: MissionRecord) -> None:
    """Persist a structured trace envelope compatible with LangSmith/OTel log ingestion."""
    traces_path.parent.mkdir(parents=True, exist_ok=True)
    record = {
        "mission_id": mission.mission_id,
        "timestamp": mission.created_at,
        "zone_id": mission.alarm.zone_id,
        "final_verdict": mission.final_verdict,
        "total_latency_ms": mission.total_latency_ms,
        "audit_sha256": mission.audit_sha256,
        "steps": [step.model_dump() for step in mission.traces],
    }
    with traces_path.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(record) + "\n")
