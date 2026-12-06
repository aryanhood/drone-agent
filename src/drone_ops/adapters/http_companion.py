"""HTTP/JSON Companion Bridge Adapter for DJI Cloud API, ROS 2 Bridge, and FlytBase Edge Agents."""

from __future__ import annotations

import hashlib
import hmac
import json
from typing import Any, Literal

import httpx

from drone_ops.adapters.base import AdapterError, DroneAdapter, TickCallback
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    SiteProfile,
    TelemetrySnapshot,
)


class HttpCompanionAdapter(DroneAdapter):
    """REST/HMAC bridge communicating with an onboard Jetson / Raspberry Pi / DJI Dock gateway."""

    name = "http_companion"
    is_live_hardware = True

    def __init__(self, base_url: str = "", secret: str = "") -> None:
        self.base_url = base_url.rstrip("/")
        self.secret = secret
        self._estop_active = False

    def _signed_request(self, body: dict[str, Any]) -> tuple[bytes, dict[str, str]]:
        raw = json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if self.secret:
            sig = hmac.new(self.secret.encode("utf-8"), raw, hashlib.sha256).hexdigest()
            headers["X-DroneOps-Signature"] = f"sha256={sig}"
        return raw, headers

    def get_status(self) -> dict[str, Any]:
        if not self.base_url:
            return {
                "adapter": self.name,
                "live_hardware": True,
                "configured": False,
                "connected": False,
                "estop_active": self._estop_active,
                "detail": "COMPANION_URL not configured",
            }
        try:
            with httpx.Client(timeout=2.5) as client:
                r = client.get(f"{self.base_url}/health")
            return {
                "adapter": self.name,
                "live_hardware": True,
                "configured": True,
                "connected": r.status_code == 200,
                "url": self.base_url,
                "estop_active": self._estop_active,
            }
        except Exception as exc:
            return {
                "adapter": self.name,
                "live_hardware": True,
                "configured": True,
                "connected": False,
                "url": self.base_url,
                "estop_active": self._estop_active,
                "error": str(exc),
            }

    def read_preflight_telemetry(self, site: SiteProfile, alarm: AlarmWebhook) -> TelemetrySnapshot:
        if not self.base_url:
            return TelemetrySnapshot(
                dock_id=site.dock_id,
                drone_id=site.drone_id,
                state="PREFLIGHT",
                telemetry_source="COMPANION_LIVE",
                dock_online=False,
                battery_pct=0.0,
                wind_kmh=0.0,
                altitude_m=0.0,
                lat=site.dock_home.lat,
                lon=site.dock_home.lon,
                heading_deg=0.0,
                gps_sats=0,
                gps_fix_type=0,
                hdop=9.9,
                vdop=9.9,
                link_quality_pct=0.0,
                estop_active=self._estop_active,
            )
        try:
            with httpx.Client(timeout=4.0) as client:
                resp = client.get(f"{self.base_url}/telemetry")
                resp.raise_for_status()
            payload = dict(resp.json())
            payload.setdefault("telemetry_source", "COMPANION_LIVE")
            return TelemetrySnapshot.model_validate(payload)
        except Exception:
            return TelemetrySnapshot(
                dock_id=site.dock_id,
                drone_id=site.drone_id,
                state="PREFLIGHT",
                telemetry_source="COMPANION_LIVE",
                dock_online=False,
                battery_pct=0.0,
                wind_kmh=0.0,
                altitude_m=0.0,
                lat=site.dock_home.lat,
                lon=site.dock_home.lon,
                heading_deg=0.0,
                gps_sats=0,
                gps_fix_type=0,
                hdop=9.9,
                vdop=9.9,
                link_quality_pct=0.0,
                estop_active=self._estop_active,
            )

    def execute_flight(
        self,
        site: SiteProfile,
        alarm: AlarmWebhook,
        plan: FlightPlan,
        preflight: TelemetrySnapshot,
        on_tick: TickCallback | None = None,
    ) -> tuple[TelemetrySnapshot, list[TelemetrySnapshot]]:
        if not self.base_url:
            raise AdapterError("Companion URL not configured")
        payload = {"site_id": site.site_id, "alarm_id": alarm.alarm_id, "flight_plan": plan.model_dump()}
        raw, headers = self._signed_request(payload)
        with httpx.Client(timeout=10.0) as client:
            resp = client.post(f"{self.base_url}/mission", content=raw, headers=headers)
            resp.raise_for_status()
        snap_data = dict(resp.json())
        snap_data.setdefault("telemetry_source", "COMPANION_LIVE")
        snap = TelemetrySnapshot.model_validate(snap_data)
        if on_tick:
            on_tick(snap)
        return snap, [preflight, snap]

    def execute_reposition(
        self,
        current: TelemetrySnapshot,
        target_alt_m: float,
        target_gimbal_pitch_deg: float,
        target_camera_mode: Literal["eo", "thermal"],
        airframe: AirframeProfile,
        on_tick: TickCallback | None = None,
    ) -> TelemetrySnapshot:
        if not self.base_url:
            raise AdapterError("Companion URL not configured")
        payload = {
            "alt_m": target_alt_m,
            "gimbal_pitch_deg": target_gimbal_pitch_deg,
            "camera_mode": target_camera_mode,
        }
        raw, headers = self._signed_request(payload)
        with httpx.Client(timeout=6.0) as client:
            resp = client.post(f"{self.base_url}/reposition", content=raw, headers=headers)
            resp.raise_for_status()
        snap_data = dict(resp.json())
        snap_data.setdefault("telemetry_source", "COMPANION_LIVE")
        snap = TelemetrySnapshot.model_validate(snap_data)
        if on_tick:
            on_tick(snap)
        return snap

    def return_to_home(
        self,
        current: TelemetrySnapshot,
        plan: FlightPlan,
        site: SiteProfile,
        on_tick: TickCallback | None = None,
    ) -> list[TelemetrySnapshot]:
        del current, plan, site
        if not self.base_url:
            raise AdapterError("Companion URL not configured; cannot verify physical RTH")
        raw, headers = self._signed_request({})
        try:
            with httpx.Client(timeout=10.0) as client:
                resp = client.post(f"{self.base_url}/rth", content=raw, headers=headers)
                resp.raise_for_status()
        except Exception as exc:
            raise AdapterError(f"Companion RTH command failed: {exc}") from exc
        snap_data = dict(resp.json())
        snap_data.setdefault("telemetry_source", "COMPANION_LIVE")
        snap = TelemetrySnapshot.model_validate(snap_data)
        if on_tick:
            on_tick(snap)
        return [snap]

    def emergency_stop(self) -> dict[str, Any]:
        self._estop_active = True
        if self.base_url:
            try:
                raw, headers = self._signed_request({})
                with httpx.Client(timeout=3.0) as client:
                    client.post(f"{self.base_url}/estop", content=raw, headers=headers)
            except Exception as exc:
                return {"adapter": self.name, "estop_active": True, "remote_error": str(exc)}
        return {"adapter": self.name, "estop_active": True}

    def clear_emergency_stop(self) -> None:
        self._estop_active = False
