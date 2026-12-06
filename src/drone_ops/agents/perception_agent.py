"""Agent 2 — Flight Execution, Closed-Loop Perception Recovery, VLM Inspection & Spatial Memory."""

from __future__ import annotations

import contextlib
from typing import Any

from drone_ops.adapters.base import AdapterError, DroneAdapter
from drone_ops.adapters.camera import CameraManager
from drone_ops.agents.graph import MissionState
from drone_ops.memory.spatial_rag import SpatialRAGMemory
from drone_ops.models import RecoveryAttempt, VisionResult
from drone_ops.perception.quality_gate import evaluate_perception_quality
from drone_ops.perception.vlm_engine import inspect_aerial_frame


def build_perception_agent(
    memory: SpatialRAGMemory,
    adapter_provider: Any,
    camera_manager: CameraManager,
):
    """Create Agent 2 node handling live flight, closed-loop glare/GSD recovery, VLM, and RAG."""

    def run_perception_agent(state: MissionState) -> MissionState:
        assert state.preflight is not None and state.flight_plan is not None
        alarm = state.alarm
        site = state.site
        settings = state.settings
        rec = state.recorder
        adapter: DroneAdapter = adapter_provider()

        def _on_tick(snap) -> None:
            state.emit("telemetry_tick", {"telemetry": snap.model_dump()})

        with rec.span(
            "perception_agent",
            "execute_autonomous_flight",
            {"adapter": adapter.name, "waypoints": len(state.flight_plan.waypoints)},
        ) as span:
            try:
                current_tel, flight_hist = adapter.execute_flight(
                    site=site,
                    alarm=alarm,
                    plan=state.flight_plan,
                    preflight=state.preflight,
                    on_tick=_on_tick,
                )
            except AdapterError as exc:
                span["status"] = "blocked"
                span["outputs"] = {"error": str(exc)}
                state.final_verdict = (
                    "ESTOP_ABORTED" if "E-STOP" in str(exc) else "ABORTED_PREFLIGHT"
                )
                state.summary = f"Flight interrupted: {exc}"
                return state

            state.telemetry = current_tel
            state.telemetry_history = flight_hist
            span["outputs"] = {
                "arrived_lat": current_tel.lat,
                "arrived_lon": current_tel.lon,
                "altitude_m": current_tel.altitude_m,
                "battery_pct": current_tel.battery_pct,
            }

        with rec.span(
            "perception_agent",
            "capture_aerial_frame",
            {"camera_mode": current_tel.camera_mode, "altitude_m": current_tel.altitude_m},
        ) as span:
            try:
                frame_path = camera_manager.capture_frame(
                    site=site,
                    alarm=alarm,
                    camera_mode=current_tel.camera_mode,
                    is_recovery=False,
                    live_hardware=adapter.is_live_hardware,
                )
            except AdapterError as exc:
                span["status"] = "hold"
                span["outputs"] = {"error": str(exc)}
                state.final_verdict = "PERCEPTION_HOLD"
                state.summary = f"Camera capture blocked: {exc}"
                with contextlib.suppress(AdapterError):
                    rth_hist = adapter.return_to_home(current_tel, state.flight_plan, site, on_tick=_on_tick)
                    state.telemetry_history.extend(rth_hist)
                return state
            frame_source = camera_manager.last_frame_source
            span["outputs"] = {
                "frame_path": frame_path.name,
                "frame_source": frame_source,
                "lat": alarm.lat,
                "lon": alarm.lon,
            }

        with rec.span(
            "perception_agent",
            "perception_awareness_gate",
            {"altitude_m": current_tel.altitude_m, "max_alt_m": site.safety.max_inspection_alt_m},
        ) as span:
            quality = evaluate_perception_quality(
                frame_path=frame_path,
                telemetry=current_tel,
                site=site,
                has_thermal_override=alarm.has_thermal_override,
            )
            span["outputs"] = quality.model_dump()
            if not quality.passed:
                span["status"] = "hold"

        # Closed-Loop Autonomous Recovery if frame fails glare/GSD/altitude gate
        if not quality.passed:
            state.initial_vision = VisionResult(
                provider="perception-awareness-gate",
                detected=False,
                label="unreliable_visibility",
                confidence=0.0,
                summary=quality.hold_reason or "Perception hold triggered.",
                bbox=None,
                camera_mode=current_tel.camera_mode,
                quality=quality,
                frame_name=frame_path.name,
            )

            can_recover = (
                alarm.allow_auto_recovery
                and quality.recoverable
                and (current_tel.battery_pct - 2.5 >= site.safety.reserve_landing_battery_pct)
            )
            if can_recover:
                for attempt_idx in range(1, 3):
                    target_alt = quality.recommended_alt_m or min(35.0, site.safety.max_inspection_alt_m)
                    target_sensor = quality.recommended_sensor or (
                        "thermal" if site.airframe.has_thermal and alarm.has_thermal_override is not False else current_tel.camera_mode
                    )
                    target_pitch = quality.recommended_gimbal_pitch_deg or -70.0
                    action_desc = (
                        f"Descend {current_tel.altitude_m:.0f}m -> {target_alt:.0f}m, "
                        f"pitch gimbal {target_pitch:.0f}deg, sensor={target_sensor.upper()}"
                    )
                    with rec.span(
                        "perception_agent",
                        "autonomous_reposition_recovery",
                        {"attempt": attempt_idx, "action": action_desc},
                    ) as rspan:
                        try:
                            current_tel = adapter.execute_reposition(
                                current=current_tel,
                                target_alt_m=target_alt,
                                target_gimbal_pitch_deg=target_pitch,
                                target_camera_mode=target_sensor,
                                airframe=site.airframe,
                                on_tick=_on_tick,
                            )
                        except AdapterError as exc:
                            rspan["status"] = "blocked"
                            rspan["outputs"] = {"error": str(exc)}
                            break

                        state.telemetry = current_tel
                        state.telemetry_history.append(current_tel)
                        try:
                            frame_path = camera_manager.capture_frame(
                                site=site,
                                alarm=alarm,
                                camera_mode=current_tel.camera_mode,
                                is_recovery=True,
                                live_hardware=adapter.is_live_hardware,
                            )
                            frame_source = camera_manager.last_frame_source
                        except AdapterError as exc:
                            rspan["status"] = "hold"
                            rspan["outputs"] = {"error": str(exc)}
                            break
                        new_quality = evaluate_perception_quality(
                            frame_path=frame_path,
                            telemetry=current_tel,
                            site=site,
                            has_thermal_override=alarm.has_thermal_override,
                        )
                        attempt_rec = RecoveryAttempt(
                            attempt=attempt_idx,
                            trigger_reason=quality.hold_reason or "Visibility failed",
                            action_taken=action_desc,
                            new_altitude_m=current_tel.altitude_m,
                            new_camera_mode=current_tel.camera_mode,
                            new_gimbal_pitch_deg=current_tel.gimbal_pitch_deg,
                            battery_after_pct=current_tel.battery_pct,
                            new_quality=new_quality,
                            succeeded=new_quality.passed,
                        )
                        state.recovery_attempts.append(attempt_rec)
                        state.emit("recovery_step", {"attempt": attempt_rec.model_dump()})
                        quality = new_quality
                        rspan["status"] = "recovered" if quality.passed else "hold"
                        rspan["outputs"] = {
                            "succeeded": quality.passed,
                            "new_frame": frame_path.name,
                            "new_quality": quality.model_dump(),
                        }
                        if quality.passed:
                            break

        if not quality.passed:
            state.vision = VisionResult(
                provider="perception-awareness-gate",
                detected=False,
                label="unreliable_visibility",
                confidence=0.0,
                summary=quality.hold_reason or "Perception hold triggered.",
                bbox=None,
                camera_mode=current_tel.camera_mode,
                quality=quality,
                frame_name=frame_path.name,
                frame_source=frame_source,
            )
            state.final_verdict = "PERCEPTION_HOLD"
            state.summary = quality.hold_reason or "Perception Awareness Hold triggered."
            rth_hist = adapter.return_to_home(current_tel, state.flight_plan, site, on_tick=_on_tick)
            state.telemetry_history.extend(rth_hist)
            return state

        with rec.span(
            "perception_agent",
            "vlm_inspect_frame",
            {"rule": alarm.rule, "frame": frame_path.name, "mode": current_tel.camera_mode},
        ) as span:
            vision, vlm_meta = inspect_aerial_frame(
                frame_path=frame_path,
                rule=alarm.rule,
                quality=quality,
                settings=settings,
                camera_mode=current_tel.camera_mode,
            )
            vision = vision.model_copy(update={"frame_source": frame_source})
            state.vision = vision
            span["outputs"] = {
                "provider": vision.provider,
                "detected": vision.detected,
                "label": vision.label,
                "confidence": vision.confidence,
                "bbox": vision.bbox,
                "camera_mode": vision.camera_mode,
                "fallback_reason": vlm_meta.get("fallback_reason"),
            }

        if not vision.detected:
            state.final_verdict = "ALL_CLEAR"
            prefix = (
                f"Recovered via {state.recovery_attempts[-1].action_taken}. "
                if state.recovery_attempts
                else ""
            )
            state.summary = prefix + vision.summary
            rth_hist = adapter.return_to_home(current_tel, state.flight_plan, site, on_tick=_on_tick)
            state.telemetry_history.extend(rth_hist)
            return state

        with rec.span(
            "perception_agent",
            "query_spatial_rag_memory",
            {
                "site_id": site.site_id,
                "lat": alarm.lat,
                "lon": alarm.lon,
                "zone_id": alarm.zone_id,
                "label": vision.label,
                "severity": alarm.severity,
            },
        ) as span:
            match = memory.query(
                site_id=site.site_id,
                lat=alarm.lat,
                lon=alarm.lon,
                zone_id=alarm.zone_id,
                label=vision.label,
                description=vision.summary,
                severity=alarm.severity,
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

        rth_hist = adapter.return_to_home(current_tel, state.flight_plan, site, on_tick=_on_tick)
        state.telemetry_history.extend(rth_hist)
        return state

    return run_perception_agent
