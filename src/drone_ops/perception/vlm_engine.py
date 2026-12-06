"""Multimodal Aerial VLM Inspector: Gemini 4 Interactions API, Ollama, OpenAI-Compat, & Offline CV."""

from __future__ import annotations

import base64
import json
from pathlib import Path
from typing import Any, Literal

import httpx
import numpy as np
from PIL import Image
from pydantic import BaseModel

from drone_ops.config import Settings
from drone_ops.models import PerceptionQuality, VisionResult


class _VlmStructuredOutput(BaseModel):
    detected: bool
    label: str
    confidence: float
    summary: str
    bbox: list[int] | None = None


def _guess_mime(frame_path: Path) -> str:
    suf = frame_path.suffix.lower()
    if suf in (".jpg", ".jpeg"):
        return "image/jpeg"
    if suf == ".webp":
        return "image/webp"
    return "image/png"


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
    camera_mode: Literal["eo", "thermal"] = "eo",
) -> VisionResult:
    """Air-gapped deterministic visual analyzer working on EO, Thermal IR, and uploaded photos."""
    with Image.open(frame_path) as img:
        resized = img.convert("RGB")
        orig_w, orig_h = resized.size
        if orig_w != 960 or orig_h != 540:
            resized = resized.resize((960, 540), Image.Resampling.BILINEAR)
        rgb = np.asarray(resized, dtype=np.float32)

    r, g, b = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]

    # 1. Warm thermal / unauthorized vehicle, hotspot, or vessel signature (strong R > B channel)
    warm_mask = (r > 180.0) & ((r - b) > 70.0) & (g < 218.0)
    warm_count = int(np.sum(warm_mask))

    # 2. Bright concentrated steam / smoke plume signatures (excluding outer HUD margins)
    h, w = r.shape
    interior = np.zeros((h, w), dtype=bool)
    interior[40 : h - 40, 40 : w - 40] = True
    plume_mask = interior & (r > 205.0) & (g > 200.0) & (b > 190.0) & (np.abs(r - b) < 40.0)
    plume_count = int(np.sum(plume_mask))

    if warm_count >= 500:
        bbox = _bounding_box_from_mask(warm_mask)
        conf = round(min(0.97, 0.78 + warm_count / 25_000.0), 2)
        rule_l = rule.lower()
        if any(k in rule_l for k in ("inverter", "solar", "hotspot", "thermal runaway")):
            label = "thermal_inverter_hotspot"
        elif any(k in rule_l for k in ("vessel", "berth", "craft", "maritime")):
            label = "unauthorized_vessel_thermal"
        else:
            label = "unauthorized_vehicle_and_person"
        detections = [
            {"label": label, "confidence": conf, "bbox": bbox, "pixel_area": warm_count}
        ]
        return VisionResult(
            provider="offline-cv",
            detected=True,
            label=label,
            confidence=conf,
            summary=(
                f"Detected high-contrast warm {label.replace('_', ' ')} signature matching rule '{rule}' "
                f"({warm_count} localized pixels at GSD {quality.gsd_cm_px:.2f} cm/px)."
            ),
            bbox=bbox,
            detections=detections,
            camera_mode=camera_mode,
            quality=quality,
            frame_name=frame_path.name,
        )

    if plume_count >= 1200:
        bbox = _bounding_box_from_mask(plume_mask)
        conf = round(min(0.94, 0.72 + plume_count / 45_000.0), 2)
        detections = [
            {
                "label": "steam_or_smoke_plume",
                "confidence": conf,
                "bbox": bbox,
                "pixel_area": plume_count,
            }
        ]
        return VisionResult(
            provider="offline-cv",
            detected=True,
            label="steam_or_smoke_plume",
            confidence=conf,
            summary=(
                f"Detected concentrated white/thermal plume anomaly matching rule "
                f"'{rule}' ({plume_count} plume pixels localized)."
            ),
            bbox=bbox,
            detections=detections,
            camera_mode=camera_mode,
            quality=quality,
            frame_name=frame_path.name,
        )

    return VisionResult(
        provider="offline-cv",
        detected=False,
        label="clear",
        confidence=0.93,
        summary=(
            f"No anomaly matching '{rule}' detected in {camera_mode.upper()} frame "
            f"(visibility {quality.visibility_score:.2f}, GSD {quality.gsd_cm_px:.2f} cm/px)."
        ),
        bbox=None,
        detections=[],
        camera_mode=camera_mode,
        quality=quality,
        frame_name=frame_path.name,
    )


def _analyze_with_gemini(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
    settings: Settings,
    camera_mode: Literal["eo", "thermal"],
) -> VisionResult:
    """Inspect aerial frame using the Gemini Interactions API (`google-genai` >= 3.x)."""
    from google import genai

    client = genai.Client(api_key=settings.gemini_api_key)
    img_b64 = base64.b64encode(frame_path.read_bytes()).decode("ascii")
    mime_type = _guess_mime(frame_path)
    prompt = (
        "You are an autonomous industrial drone inspection Vision-Language agent. "
        f"Camera mode: {camera_mode.upper()}, altitude: {quality.altitude_m}m, GSD: {quality.gsd_cm_px} cm/px. "
        f"Evaluate this aerial frame against the operator rule: '{rule}'. "
        "Frame coordinate space is 960x540 pixels. If an anomaly matches the rule, set detected=true, "
        "provide a short snake_case object label, confidence (0..1), a concise operational summary, "
        "and pixel bbox [x, y, width, height]. Otherwise set detected=false and label='clear'."
    )

    interaction = client.interactions.create(
        model=settings.gemini_model,
        input=[
            {"type": "text", "text": prompt},
            {"type": "image", "data": img_b64, "mime_type": mime_type},
        ],
        response_format={
            "type": "text",
            "mime_type": "application/json",
            "schema": _VlmStructuredOutput.model_json_schema(),
        },
        store=False,
    )
    parsed = _VlmStructuredOutput.model_validate_json(interaction.output_text)
    conf = round(max(0.0, min(1.0, parsed.confidence)), 2)
    detections = (
        [{"label": parsed.label, "confidence": conf, "bbox": parsed.bbox}]
        if parsed.detected
        else []
    )
    return VisionResult(
        provider=f"gemini:{settings.gemini_model}",
        detected=parsed.detected,
        label=parsed.label,
        confidence=conf,
        summary=parsed.summary,
        bbox=parsed.bbox,
        detections=detections,
        camera_mode=camera_mode,
        quality=quality,
        frame_name=frame_path.name,
    )


def _analyze_with_ollama(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
    settings: Settings,
    camera_mode: Literal["eo", "thermal"],
) -> VisionResult:
    """Inspect frame using local Ollama multimodal model for air-gapped GPU boxes."""
    img_b64 = base64.b64encode(frame_path.read_bytes()).decode("ascii")
    prompt = (
        "You are an aerial drone inspection AI. Respond ONLY with JSON containing keys: "
        'detected (bool), label (snake_case string), confidence (float 0..1), summary (string). '
        f"Check {camera_mode.upper()} image against rule: {rule}"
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
    detected = bool(raw.get("detected", False))
    label = str(raw.get("label", "unknown"))
    conf = round(float(raw.get("confidence", 0.75)), 2)
    return VisionResult(
        provider=f"ollama:{settings.ollama_model}",
        detected=detected,
        label=label,
        confidence=conf,
        summary=str(raw.get("summary", "Ollama VLM inspection complete.")),
        bbox=None,
        detections=[{"label": label, "confidence": conf}] if detected else [],
        camera_mode=camera_mode,
        quality=quality,
        frame_name=frame_path.name,
    )


def _analyze_with_openai_compat(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
    settings: Settings,
    camera_mode: Literal["eo", "thermal"],
) -> VisionResult:
    """Inspect frame via on-prem OpenAI-compatible VLM server (vLLM / TensorRT-LLM / LM Studio)."""
    img_b64 = base64.b64encode(frame_path.read_bytes()).decode("ascii")
    mime_type = _guess_mime(frame_path)
    headers = {"Content-Type": "application/json"}
    if settings.vlm_api_key:
        headers["Authorization"] = f"Bearer {settings.vlm_api_key}"

    payload = {
        "model": settings.vlm_model,
        "temperature": 0.1,
        "response_format": {"type": "json_object"},
        "messages": [
            {
                "role": "user",
                "content": [
                    {
                        "type": "text",
                        "text": (
                            "Respond ONLY with JSON {detected, label, confidence, summary, bbox}. "
                            f"Evaluate aerial {camera_mode.upper()} frame against rule: {rule}"
                        ),
                    },
                    {"type": "image_url", "image_url": {"url": f"data:{mime_type};base64,{img_b64}"}},
                ],
            }
        ],
    }
    with httpx.Client(timeout=20.0) as client:
        resp = client.post(f"{settings.vlm_base_url}/v1/chat/completions", json=payload, headers=headers)
        resp.raise_for_status()
        content = resp.json()["choices"][0]["message"]["content"]
        raw = json.loads(content)

    detected = bool(raw.get("detected", False))
    label = str(raw.get("label", "unknown"))
    conf = round(float(raw.get("confidence", 0.78)), 2)
    bbox = raw.get("bbox") if isinstance(raw.get("bbox"), list) else None
    return VisionResult(
        provider=f"openai-compat:{settings.vlm_model}",
        detected=detected,
        label=label,
        confidence=conf,
        summary=str(raw.get("summary", "On-prem VLM inspection complete.")),
        bbox=bbox,
        detections=[{"label": label, "confidence": conf, "bbox": bbox}] if detected else [],
        camera_mode=camera_mode,
        quality=quality,
        frame_name=frame_path.name,
    )


def inspect_aerial_frame(
    frame_path: Path,
    rule: str,
    quality: PerceptionQuality,
    settings: Settings,
    camera_mode: Literal["eo", "thermal"] = "eo",
) -> tuple[VisionResult, dict[str, Any]]:
    """Run configured VLM provider with safe fallback to deterministic Offline CV."""
    provider = settings.vlm_provider.lower().strip()
    meta: dict[str, Any] = {"requested_provider": provider, "fallback_reason": None}

    if provider in ("auto", "gemini") and settings.gemini_api_key:
        try:
            return _analyze_with_gemini(frame_path, rule, quality, settings, camera_mode), meta
        except Exception as exc:
            meta["fallback_reason"] = f"gemini_unavailable: {exc}"

    if provider == "ollama":
        try:
            return _analyze_with_ollama(frame_path, rule, quality, settings, camera_mode), meta
        except Exception as exc:
            meta["fallback_reason"] = f"ollama_unavailable: {exc}"

    if (provider == "openai_compat" or (provider == "auto" and settings.vlm_base_url)) and settings.vlm_base_url:
        try:
            return _analyze_with_openai_compat(frame_path, rule, quality, settings, camera_mode), meta
        except Exception as exc:
            meta["fallback_reason"] = f"openai_compat_unavailable: {exc}"

    return _analyze_offline_cv(frame_path, rule, quality, camera_mode), meta
