"""Outbound Flink webhook dispatcher with HMAC-SHA256 signing and local VMS receiver support."""

from __future__ import annotations

import hashlib
import hmac
import json
import time
from typing import Any

import httpx

from drone_ops.config import Settings
from drone_ops.models import FlinkDelivery, utc_now_iso
from drone_ops.storage import OpsStore


def canonical_json_bytes(payload: dict[str, Any]) -> bytes:
    """Serialize payload into deterministic canonical UTF-8 JSON bytes."""
    return json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")


def sign_payload(payload: dict[str, Any], secret: str) -> str:
    """Compute canonical HMAC-SHA256 signature for enterprise Flink webhook verification."""
    return hmac.new(secret.encode("utf-8"), canonical_json_bytes(payload), hashlib.sha256).hexdigest()


def verify_payload_signature(raw_body: bytes, signature_header: str, secret: str) -> bool:
    """Verify an incoming `X-Flink-Signature` (`sha256=<hex>`) against exact raw HTTP body bytes."""
    sig = signature_header.strip()
    if sig.lower().startswith("sha256="):
        sig = sig[7:].strip()
    expected = hmac.new(secret.encode("utf-8"), raw_body, hashlib.sha256).hexdigest()
    return hmac.compare_digest(sig, expected)


class FlinkDispatcher:
    """Delivers incident & telemetry events to local mock VMS or external HTTPS webhooks."""

    def __init__(self, store: OpsStore, settings: Settings) -> None:
        self.store = store
        self.settings = settings

    def send_event(
        self,
        mission_id: str,
        event_type: str,
        payload: dict[str, Any],
        target_url: str | None = None,
    ) -> FlinkDelivery:
        url = (target_url or self.settings.flink_webhook_url).strip()
        raw_bytes = canonical_json_bytes(payload)
        signature = hmac.new(
            self.settings.flink_webhook_secret.encode("utf-8"), raw_bytes, hashlib.sha256
        ).hexdigest()
        t0 = time.perf_counter()

        # Local mock VMS writes directly to SQLite to avoid loopback HTTP deadlocks
        if url.startswith("local://"):
            delivery = FlinkDelivery(
                mission_id=mission_id,
                target_url=url,
                event_type=event_type,
                status_code=200,
                success=True,
                latency_ms=round((time.perf_counter() - t0) * 1000.0, 2),
                signature_sha256=signature,
                payload=payload,
                timestamp=utc_now_iso(),
            )
            self.store.save_vms_event(delivery)
            return delivery

        # External HTTP(S) Flink target with 2 retries
        last_error: str | None = None
        status_code = 0
        headers = {
            "Content-Type": "application/json",
            "X-Flink-Event": event_type,
            "X-Flink-Signature": f"sha256={signature}",
        }
        for attempt in range(3):
            try:
                with httpx.Client(timeout=5.0) as client:
                    resp = client.post(url, content=raw_bytes, headers=headers)
                status_code = resp.status_code
                if 200 <= resp.status_code < 300:
                    return FlinkDelivery(
                        mission_id=mission_id,
                        target_url=url,
                        event_type=event_type,
                        status_code=status_code,
                        success=True,
                        latency_ms=round((time.perf_counter() - t0) * 1000.0, 2),
                        signature_sha256=signature,
                        payload=payload,
                        timestamp=utc_now_iso(),
                    )
                last_error = f"HTTP {resp.status_code}: {resp.text[:200]}"
            except Exception as exc:
                last_error = f"attempt {attempt + 1}: {exc}"
            time.sleep(0.15 * (attempt + 1))

        return FlinkDelivery(
            mission_id=mission_id,
            target_url=url,
            event_type=event_type,
            status_code=status_code,
            success=False,
            latency_ms=round((time.perf_counter() - t0) * 1000.0, 2),
            signature_sha256=signature,
            payload=payload,
            error=last_error,
            timestamp=utc_now_iso(),
        )
