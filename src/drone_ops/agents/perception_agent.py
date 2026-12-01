"""Agent 2 — Aerial VLM Inspection, Perception Awareness Gate & Spatial RAG Memory."""

from __future__ import annotations

from drone_ops.agents.graph import MissionState
from drone_ops.memory.spatial_rag import SpatialRAGMemory
from drone_ops.simulator.assets import ensure_sample_frames
from drone_ops.simulator.dock_sim import resolve_scenario_defaults
from drone_ops.vlm.inspector import evaluate_perception_quality, inspect_aerial_frame


def build_perception_agent(memory: SpatialRAGMemory):
    """Create the Perception + Spatial Memory agent node bound to the shared RAG store."""

    def run_perception_agent(state: MissionState) -> MissionState:
        assert state.telemetry is not None
        alarm = state.alarm
        settings = state.settings
        rec = state.recorder

        defaults = resolve_scenario_defaults(alarm)
        frame_name = str(defaults["frame_name"])
        frames = ensure_sample_frames(settings.frames_dir)
        frame_path = frames.get(frame_name) or frames["clear_perimeter.png"]

        with rec.span(
            "perception_agent",
            "capture_aerial_frame",
            {"frame_name": frame_path.name, "altitude_m": state.telemetry.altitude_m},
        ) as span:
            span["outputs"] = {"frame_path": frame_path.name, "lat": alarm.lat, "lon": alarm.lon}

        with rec.span(
            "perception_agent",
            "perception_awareness_gate",
            {"altitude_m": state.telemetry.altitude_m, "max_alt_m": settings.max_inspection_alt_m},
        ) as span:
            quality = evaluate_perception_quality(frame_path, state.telemetry, settings)
            span["outputs"] = quality.model_dump()
            if not quality.passed:
                span["status"] = "hold"

        if not quality.passed:
            # Record placeholder VisionResult so UI & debugger can inspect quality metrics
            from drone_ops.models import VisionResult

            state.vision = VisionResult(
                provider="perception-awareness-gate",
                detected=False,
                label="unreliable_visibility",
                confidence=0.0,
                summary=quality.hold_reason or "Perception hold triggered.",
                bbox=None,
                quality=quality,
                frame_name=frame_path.name,
            )
            state.final_verdict = "PERCEPTION_HOLD"
            state.summary = quality.hold_reason or "Perception Awareness Hold triggered."
            return state

        with rec.span(
            "perception_agent",
            "vlm_inspect_frame",
            {"rule": alarm.rule, "frame": frame_path.name},
        ) as span:
            vision, vlm_meta = inspect_aerial_frame(frame_path, alarm.rule, quality, settings)
            state.vision = vision
            span["outputs"] = {
                "provider": vision.provider,
                "detected": vision.detected,
                "label": vision.label,
                "confidence": vision.confidence,
                "bbox": vision.bbox,
                "fallback_reason": vlm_meta.get("fallback_reason"),
            }

        if not vision.detected:
            state.final_verdict = "ALL_CLEAR"
            state.summary = vision.summary
            return state

        with rec.span(
            "perception_agent",
            "query_spatial_rag_memory",
            {"lat": alarm.lat, "lon": alarm.lon, "zone_id": alarm.zone_id, "label": vision.label},
        ) as span:
            match = memory.query(
                lat=alarm.lat,
                lon=alarm.lon,
                zone_id=alarm.zone_id,
                label=vision.label,
                description=vision.summary,
            )
            state.memory_match = match
            if match is not None:
                span["status"] = "suppressed"
                span["outputs"] = match.model_dump()
                state.final_verdict = "SUPPRESSED_FALSE_POSITIVE"
                state.summary = (
                    f"Suppressed recurring false positive ({vision.label}) via Spatial Memory "
                    f"[{match.memory_id}] at {match.distance_m:.1f}m (similarity {match.similarity:.2f}): "
                    f"\"{match.operator_note}\""
                )
            else:
                span["outputs"] = {"matched": False}
                state.final_verdict = "VERIFIED_INCIDENT"
                state.summary = (
                    f"Verified {vision.label} (conf {vision.confidence:.2f}) in {alarm.zone_id}: "
                    f"{vision.summary}"
                )

        return state

    return run_perception_agent
