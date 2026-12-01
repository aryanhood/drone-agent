"""Aerial VLM inspection + Perception Awareness quality gate (Gemini, Ollama, or Offline CV)."""

from __future__ import annotations

import base64
import json
from pathlib import Path
from typing import Any

import httpx
import numpy as np
from PIL import Image
from pydantic import BaseModel

from drone_ops.config import Settings
from drone_ops.models import PerceptionQuality, TelemetrySnapshot, VisionResult


class _VlmStructuredOutput(BaseModel):
    detected: bool
    label: str
    confidence: float
    summary: str
    bbox: list[int] | None = None


def evaluate_perception_quality(
    frame_path: Path,
    telemetry: TelemetrySnapshot,
    settings: Settings,
) -> PerceptionQuality:
    """Compute real pixel quality metrics before trusting any AI detection."""
    with Image.open(frame_path) as img:
        rgb = np.asarray(img.convert("RGB"), dtype=np.float32)

    # ITU-R BT.601 luminance
    luma = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    brightness = float(np.mean(luma) / 255.0)
    glare_ratio = float(np.mean(luma > 235.0))

    # Edge sharpness via mean spatial gradient magnitude
    gx = np.abs(np.diff(luma, axis=1))
    gy = np.abs(np.diff(luma, axis=0))
    grad_mean = float((np.mean(gx) + np.mean(gy)) / 2.0)
    sharpness = float(min(grad_mean / 14.0, 1.0))

    # Visibility score penalizes heavy glare, darkness, and blur
    dark_penalty = max(0.0, (0.10 - brightness) * 2.5)
    visibility = max(
        0.0,
        min(1.0, (1.0 - glare_ratio * 1.6) * (0.4 + 0.6 * sharpness) - dark_penalty),
    )

    reasons: list[str] = []
    if telemetry.altitude_m > settings.max_inspection_alt_m:
        reasons.append(
            f"altitude {telemetry.altitude_m:.1f}m exceeds {settings.max_inspection_alt_m:.0f}m cap"
        )
    if glare_ratio > settings.max_glare_ratio:
        reasons.append(
            f"sun glare ratio {glare_ratio:.2f} exceeds {settings.max_glare_ratio:.2f} limit"
        )
    if visibility < settings.min_visibility_score:
        reasons.append(
            f"visibility score {visibility:.2f} below {settings.min_visibility_score:.2f} minimum"
        )

    passed = len(reasons) == 0
    hold_reason = None
    if not passed:
        hold_reason = (
            "Perception Awareness Hold: "
            + "; ".join(reasons)
            + ". Action: descend below 55m, adjust gimbal angle, or switch to thermal."
        )

    return PerceptionQuality(
        brightness=round(brightness, 3),
        glare_ratio=round(glare_ratio, 3),
        sharpness=round(sharpness, 3),
        visibility_score=round(visibility, 3),
        altitude_m=round(telemetry.altitude_m, 1),
        passed=passed,
        hold_reason=hold_reason,
    )


def _bounding_box_from_mask(mask: np.ndarray, pad: int = 12) -> list[int] | None:
    ys, xs = np.where(mask)
    if len(xs) < 25:
        return None
    h, w = mask.shape
    x1 = max(0, int(xs.min()) - pad)
    y1 = max(0, int(ys.min()) - pad)
    x2 = min(w - 1, int(xs.max()) + pad)
    y2 = min(h - 1, int(ys.max()) + pad)
    return [x1, y1, max(1, x2 - x1), max(1, y2 - y1)]


def _analyze_offline_cv(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
) -> VisionResult:
    """Air-gapped deterministic visual analyzer using real pixel signal detection."""
    with Image.open(frame_path) as img:
        rgb = np.asarray(img.convert("RGB"), dtype=np.float32)

    r, g, b = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]

    # 1. Warm thermal / unauthorized vehicle & person signatures (strong R > B warm channel)
    warm_mask = (r > 185.0) & ((r - b) > 75.0) & (g < 210.0)
    warm_count = int(np.sum(warm_mask))

    # 2. Bright venting steam / smoke plume signatures (bright neutral/warm cluster in mid-frame)
    # Exclude HUD border margins (32px)
    h, w = r.shape
    interior = np.zeros((h, w), dtype=bool)
    interior[40 : h - 40, 40 : w - 40] = True
    plume_mask = interior & (r > 205.0) & (g > 200.0) & (b > 190.0) & (np.abs(r - b) < 40.0)
    plume_count = int(np.sum(plume_mask))

    if warm_count >= 600:
        bbox = _bounding_box_from_mask(warm_mask)
        conf = round(min(0.96, 0.78 + warm_count / 25_000.0), 2)
        return VisionResult(
            provider="offline-cv",
            detected=True,
            label="unauthorized_vehicle_and_person",
            confidence=conf,
            summary=(
                f"Detected high-contrast warm vehicle/person signature matching rule '{rule}' "
                f"({warm_count} thermal pixels localized inside perimeter)."
            ),
            bbox=bbox,
            quality=quality,
            frame_name=frame_path.name,
        )

    if plume_count >= 1200:
        bbox = _bounding_box_from_mask(plume_mask)
        conf = round(min(0.93, 0.72 + plume_count / 45_000.0), 2)
        return VisionResult(
            provider="offline-cv",
            detected=True,
            label="steam_or_smoke_plume",
            confidence=conf,
            summary=(
                f"Detected concentrated white/thermal plume anomaly near piping matching rule "
                f"'{rule}' ({plume_count} plume pixels localized)."
            ),
            bbox=bbox,
            quality=quality,
            frame_name=frame_path.name,
        )

    return VisionResult(
        provider="offline-cv",
        detected=False,
        label="clear",
        confidence=0.92,
        summary=f"No anomaly matching '{rule}' detected in frame (visibility {quality.visibility_score:.2f}).",
        bbox=None,
        quality=quality,
        frame_name=frame_path.name,
    )


def _analyze_with_gemini(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
    settings: Settings,
) -> VisionResult:
    """Inspect frame using the current Google Gen AI SDK (`google-genai`)."""
    from google import genai
    from google.genai import types

    client = genai.Client(api_key=settings.gemini_api_key)
    img_bytes = frame_path.read_bytes()
    prompt = (
        "You are an industrial drone inspection Vision-Language agent. "
        f"Evaluate this aerial frame against the operator rule: '{rule}'. "
        "Frame dimensions are 960x540 pixels. If you detect an anomaly matching the rule, "
        "set detected=true, give a short snake_case object label, confidence (0..1), a concise summary, "
        "and approximate pixel bbox [x, y, width, height]. Otherwise set detected=false and label='clear'."
    )
    response = client.models.generate_content(
        model=settings.gemini_model,
        contents=[
            types.Part.from_bytes(data=img_bytes, mime_type="image/png"),
            prompt,
        ],
        config=types.GenerateContentConfig(
            response_mime_type="application/json",
            response_json_schema=_VlmStructuredOutput.model_json_schema(),
            temperature=0.1,
        ),
    )
    parsed = _VlmStructuredOutput.model_validate_json(response.text)
    return VisionResult(
        provider=f"gemini:{settings.gemini_model}",
        detected=parsed.detected,
        label=parsed.label,
        confidence=round(max(0.0, min(1.0, parsed.confidence)), 2),
        summary=parsed.summary,
        bbox=parsed.bbox,
        quality=quality,
        frame_name=frame_path.name,
    )


def _analyze_with_ollama(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
    settings: Settings,
) -> VisionResult:
    """Inspect frame using a local Ollama multimodal model for air-gapped GPU servers."""
    img_b64 = base64.b64encode(frame_path.read_bytes()).decode("ascii")
    prompt = (
        "You are an aerial drone inspection AI. Respond ONLY with JSON containing keys: "
        'detected (bool), label (snake_case string), confidence (float 0..1), summary (string). '
        f"Check image against rule: {rule}"
    )
    with httpx.Client(timeout=20.0) as client:
        resp = client.post(
            f"{settings.ollama_url}/api/generate",
            json={
                "model": settings.ollama_model,
                "prompt": prompt,
                "images": [img_b64],
                "format": "json",
                "stream": False,
            },
        )
        resp.raise_for_status()
        raw = json.loads(resp.json()["response"])
    return VisionResult(
        provider=f"ollama:{settings.ollama_model}",
        detected=bool(raw.get("detected", False)),
        label=str(raw.get("label", "unknown")),
        confidence=round(float(raw.get("confidence", 0.75)), 2),
        summary=str(raw.get("summary", "Ollama VLM inspection complete.")),
        bbox=None,
        quality=quality,
        frame_name=frame_path.name,
    )


def inspect_aerial_frame(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
    settings: Settings,
) -> tuple[VisionResult, dict[str, Any]]:
    """Run configured VLM provider with safe fallback to deterministic Offline CV."""
    provider = settings.vlm_provider.lower().strip()
    meta: dict[str, Any] = {"requested_provider": provider, "fallback_reason": None}

    if provider in ("auto", "gemini") and settings.gemini_api_key:
        try:
            result = _analyze_with_gemini(frame_path, rule, quality, settings)
            return result, meta
        except Exception as exc:
            meta["fallback_reason"] = f"gemini_unavailable: {exc}"

    if provider == "ollama":
        try:
            result = _analyze_with_ollama(frame_path, rule, quality, settings)
            return result, meta
        except Exception as exc:
            meta["fallback_reason"] = f"ollama_unavailable: {exc}"

    result = _analyze_offline_cv(frame_path, rule, quality)
    return result, meta
