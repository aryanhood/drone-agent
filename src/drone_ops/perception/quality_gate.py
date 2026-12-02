"""Physics-grounded Perception Awareness Gate: Optical GSD, Laplacian Sharpness, Glare & Darkness."""

from __future__ import annotations

from pathlib import Path
from typing import Literal

import numpy as np
from PIL import Image

from drone_ops.flight.physics import compute_gsd_cm_px, optimal_altitude_for_gsd
from drone_ops.models import PerceptionQuality, SiteProfile, TelemetrySnapshot


def _laplacian_variance(luma: np.ndarray) -> float:
    """Compute discrete 2D Laplacian variance (measure of optical focus / motion blur)."""
    center = luma[1:-1, 1:-1]
    lap = (
        luma[:-2, 1:-1]
        + luma[2:, 1:-1]
        + luma[1:-1, :-2]
        + luma[1:-1, 2:]
        - 4.0 * center
    )
    return float(np.var(lap))


def evaluate_perception_quality(
    frame_path: Path,
    telemetry: TelemetrySnapshot,
    site: SiteProfile,
    has_thermal_override: bool | None = None,
) -> PerceptionQuality:
    """Evaluate frame usability, optical GSD, glare, darkness, and recovery recommendations."""
    with Image.open(frame_path) as img:
        rgb = np.asarray(img.convert("RGB"), dtype=np.float32)

    luma = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    brightness = float(np.mean(luma) / 255.0)
    glare_ratio = float(np.mean(luma > 235.0))
    dark_ratio = float(np.mean(luma < 20.0))

    gx = np.abs(np.diff(luma, axis=1))
    gy = np.abs(np.diff(luma, axis=0))
    grad_mean = float((np.mean(gx) + np.mean(gy)) / 2.0)
    sharpness = float(min(grad_mean / 14.0, 1.0))
    lap_var = _laplacian_variance(luma)

    is_thermal = telemetry.camera_mode == "thermal"
    effective_glare_penalty = glare_ratio * (0.4 if is_thermal else 1.6)
    dark_penalty = 0.0 if is_thermal else max(0.0, (0.10 - brightness) * 2.5)
    visibility = max(
        0.0,
        min(1.0, (1.0 - effective_glare_penalty) * (0.4 + 0.6 * sharpness) - dark_penalty),
    )

    gsd_cm_px = compute_gsd_cm_px(telemetry.altitude_m, site.airframe)
    safety = site.safety
    has_thermal = (
        has_thermal_override if has_thermal_override is not None else site.airframe.has_thermal
    )

    reasons: list[str] = []
    recoverable = False
    rec_alt = telemetry.altitude_m
    rec_sensor: Literal["eo", "thermal"] = telemetry.camera_mode
    rec_pitch = telemetry.gimbal_pitch_deg
    actions: list[str] = []

    if telemetry.altitude_m > safety.max_inspection_alt_m:
        reasons.append(
            f"altitude {telemetry.altitude_m:.1f}m exceeds {safety.max_inspection_alt_m:.0f}m cap"
        )
        recoverable = True
        rec_alt = optimal_altitude_for_gsd(
            safety.max_gsd_cm_px,
            site.airframe,
            min_alt_m=safety.min_safe_alt_m,
            max_alt_m=min(35.0, safety.max_inspection_alt_m),
        )
        actions.append(f"descend to {rec_alt:.0f}m")

    if gsd_cm_px > safety.max_gsd_cm_px:
        reasons.append(
            f"optical GSD {gsd_cm_px:.2f} cm/px exceeds {safety.max_gsd_cm_px:.2f} cm/px limit"
        )
        recoverable = True
        rec_alt = optimal_altitude_for_gsd(
            safety.max_gsd_cm_px,
            site.airframe,
            min_alt_m=safety.min_safe_alt_m,
            max_alt_m=min(35.0, safety.max_inspection_alt_m),
        )
        if f"descend to {rec_alt:.0f}m" not in actions:
            actions.append(f"descend to {rec_alt:.0f}m")

    if glare_ratio > safety.max_glare_ratio and not is_thermal:
        reasons.append(
            f"sun glare ratio {glare_ratio:.2f} exceeds {safety.max_glare_ratio:.2f} limit"
        )
        if has_thermal:
            recoverable = True
            rec_sensor = "thermal"
            rec_pitch = -70.0
            actions.append("pitch gimbal -70deg and switch to Thermal IR")

    if dark_ratio > 0.85 and not is_thermal:
        reasons.append(f"extreme darkness ({dark_ratio:.2f} dark pixels)")
        if has_thermal:
            recoverable = True
            rec_sensor = "thermal"
            actions.append("switch payload to Thermal IR")

    if visibility < safety.min_visibility_score:
        reasons.append(
            f"visibility score {visibility:.2f} below {safety.min_visibility_score:.2f} minimum"
        )
        if has_thermal and not is_thermal and glare_ratio > 0.15:
            recoverable = True
            rec_sensor = "thermal"
            rec_pitch = -70.0

    passed = len(reasons) == 0
    rec_action = "; ".join(actions) if actions else None
    hold_reason = None
    if not passed:
        hold_reason = (
            "Perception Awareness Hold: "
            + "; ".join(reasons)
            + (f". Recovery: {rec_action}." if rec_action else ". Manual re-tasking required.")
        )

    return PerceptionQuality(
        brightness=round(brightness, 3),
        glare_ratio=round(glare_ratio, 3),
        dark_ratio=round(dark_ratio, 3),
        sharpness=round(sharpness, 3),
        laplacian_var=round(lap_var, 2),
        visibility_score=round(visibility, 3),
        altitude_m=round(telemetry.altitude_m, 1),
        gsd_cm_px=gsd_cm_px,
        passed=passed,
        recoverable=recoverable,
        hold_reason=hold_reason,
        recommended_action=rec_action,
        recommended_alt_m=rec_alt if recoverable else None,
        recommended_sensor=rec_sensor if recoverable else None,
        recommended_gimbal_pitch_deg=rec_pitch if recoverable else None,
    )
