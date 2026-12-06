"""Camera ingestion manager: fail-closed live HTTP/RTSP capture, simulator frames & EXIF GPS."""

from __future__ import annotations

import io
import shutil
import subprocess
from pathlib import Path
from typing import Any, Literal

import httpx
from PIL import ExifTags, Image

from drone_ops.adapters.base import AdapterError
from drone_ops.config import Settings
from drone_ops.models import AlarmWebhook, SiteProfile
from drone_ops.simulator.assets import ensure_sample_frames
from drone_ops.sites.presets import resolve_scenario_defaults


def _rational_to_float(val: Any) -> float:
    try:
        if hasattr(val, "numerator") and hasattr(val, "denominator"):
            return float(val.numerator) / float(val.denominator or 1)
        if isinstance(val, tuple) and len(val) == 2:
            return float(val[0]) / float(val[1] or 1)
        return float(val)
    except Exception:
        return 0.0


def _dms_to_deg(dms: Any, ref: str) -> float | None:
    if not dms or len(dms) < 3:
        return None
    deg = _rational_to_float(dms[0])
    minutes = _rational_to_float(dms[1])
    sec = _rational_to_float(dms[2])
    decimal = deg + minutes / 60.0 + sec / 3600.0
    if ref in ("S", "W"):
        decimal = -decimal
    return round(decimal, 7)


def extract_exif_gps(image_bytes: bytes) -> tuple[float | None, float | None, float | None]:
    """Extract (lat, lon, altitude_m) from drone JPEG/TIFF EXIF GPSInfo tags if present."""
    try:
        with Image.open(io.BytesIO(image_bytes)) as img:
            exif = img.getexif()
            if not exif:
                return None, None, None
            gps_ifd = exif.get_ifd(0x8825)
            if not gps_ifd:
                return None, None, None
            gps_tags = {ExifTags.GPSTAGS.get(k, k): v for k, v in gps_ifd.items()}
            lat = _dms_to_deg(gps_tags.get("GPSLatitude"), str(gps_tags.get("GPSLatitudeRef", "N")))
            lon = _dms_to_deg(gps_tags.get("GPSLongitude"), str(gps_tags.get("GPSLongitudeRef", "E")))
            alt_raw = gps_tags.get("GPSAltitude")
            alt_m = round(_rational_to_float(alt_raw), 2) if alt_raw is not None else None
            return lat, lon, alt_m
    except Exception:
        return None, None, None


class CameraManager:
    """Resolves aerial frames from HTTP snapshots, RTSP streams, or simulator scenario frames."""

    def __init__(self, settings: Settings) -> None:
        self.settings = settings
        self.last_frame_source: Literal["simulator", "live_http", "live_rtsp"] = "simulator"

    def _capture_http(self, url: str, out_path: Path) -> Path:
        try:
            with httpx.Client(timeout=4.0) as client:
                resp = client.get(url)
                resp.raise_for_status()
            with Image.open(io.BytesIO(resp.content)) as img:
                img.verify()
        except Exception as exc:
            raise AdapterError(f"Live HTTP camera snapshot failed ({url}): {exc}") from exc
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_bytes(resp.content)
        self.last_frame_source = "live_http"
        return out_path

    def _capture_rtsp(self, url: str, out_path: Path) -> Path:
        ffmpeg = shutil.which("ffmpeg")
        if not ffmpeg:
            raise AdapterError("ffmpeg is required to capture frames from rtsp:// live camera streams")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        try:
            proc = subprocess.run(
                [ffmpeg, "-y", "-rtsp_transport", "tcp", "-i", url, "-frames:v", "1", str(out_path)],
                capture_output=True,
                timeout=6.0,
                check=False,
            )
        except Exception as exc:
            raise AdapterError(f"Live RTSP camera capture failed ({url}): {exc}") from exc
        if proc.returncode != 0 or not out_path.exists() or out_path.stat().st_size == 0:
            raise AdapterError(f"Live RTSP stream returned no frame ({url})")
        self.last_frame_source = "live_rtsp"
        return out_path

    def capture_frame(
        self,
        site: SiteProfile,
        alarm: AlarmWebhook,
        camera_mode: Literal["eo", "thermal"] = "eo",
        snapshot_url: str | None = None,
        is_recovery: bool = False,
        live_hardware: bool = False,
    ) -> Path:
        url = (snapshot_url or self.settings.camera_snapshot_url or self.settings.live_video_url or "").strip()
        suffix = "rec" if is_recovery else "init"
        out_path = self.settings.uploads_dir / f"live_{alarm.alarm_id}_{camera_mode}_{suffix}.jpg"

        if url.startswith(("http://", "https://")):
            return self._capture_http(url, out_path)
        if url.startswith(("rtsp://", "rtsps://")):
            return self._capture_rtsp(url, out_path)

        if live_hardware:
            raise AdapterError(
                "Live hardware adapter active without CAMERA_SNAPSHOT_URL or LIVE_VIDEO_URL; "
                "refusing to substitute synthetic simulator frames."
            )

        frames = ensure_sample_frames(self.settings.frames_dir)
        defaults = resolve_scenario_defaults(site, alarm)
        self.last_frame_source = "simulator"
        if is_recovery and defaults.get("recovery_frame_name"):
            rec_name = str(defaults["recovery_frame_name"])
            if rec_name in frames:
                return frames[rec_name]

        frame_name = str(defaults.get("frame_name", "clear_perimeter.png"))
        if camera_mode == "thermal" and frame_name == "low_vis_glare.png":
            return frames["low_vis_glare_thermal.png"]
        return frames.get(frame_name) or frames["clear_perimeter.png"]
