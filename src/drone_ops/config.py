"""Runtime configuration for DroneOps X2 — Autonomous Drone Incident Platform."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from dotenv import load_dotenv


def _default_base_dir() -> Path:
    return Path(__file__).resolve().parents[2]


@dataclass(slots=True)
class Settings:
    """Application settings loaded from environment variables and .env."""

    base_dir: Path
    data_dir: Path
    frames_dir: Path

    # Vision-Language / CV Perception Provider
    vlm_provider: str = "auto"  # auto | gemini | ollama | openai_compat | offline
    gemini_api_key: str = ""
    gemini_model: str = "gemini-4-hydrogen"
    ollama_url: str = "http://localhost:11434"
    ollama_model: str = "llava"
    vlm_base_url: str = ""
    vlm_api_key: str = ""
    vlm_model: str = "qwen2.5-vl"

    # Hardware Abstraction Layer & Autonomy
    drone_adapter: str = "digital_twin"  # digital_twin | mavlink | ros2_bridge | http_companion
    mavlink_uri: str = "udp:0.0.0.0:14540"
    mavlink_signing_secret: str = ""
    ros2_bridge_url: str = "ws://127.0.0.1:9090"
    companion_url: str = ""
    companion_secret: str = ""
    camera_snapshot_url: str = ""
    live_video_url: str = ""
    autonomy_mode: str = "AUTONOMOUS"  # AUTONOMOUS | SUPERVISED | MANUAL_STANDBY
    playback_tick_ms: int = 0

    # Enterprise Security & RBAC (disabled by default for local / air-gapped dev)
    auth_enabled: bool = False
    api_tokens: str = ""

    # Flinks / VMS Webhook Integration
    flink_webhook_url: str = "local://mock-vms"
    flink_webhook_secret: str = "onprem-x2-demo-secret"

    # Server Bindings
    host: str = "127.0.0.1"
    port: int = 8080

    # Deterministic BVLOS / SORA safety thresholds
    max_wind_kmh: float = 35.0
    max_gust_spread_kmh: float = 22.0
    min_battery_pct: float = 25.0
    reserve_battery_pct: float = 20.0
    max_inspection_alt_m: float = 60.0
    max_gsd_cm_px: float = 3.5
    min_gps_sats: int = 8
    max_hdop: float = 2.2
    min_link_quality_pct: float = 40.0
    min_visibility_score: float = 0.45
    max_glare_ratio: float = 0.28

    # Geo-tagged spatial-temporal RAG memory thresholds
    memory_radius_m: float = 120.0
    memory_similarity_threshold: float = 0.55

    @property
    def db_path(self) -> Path:
        return self.data_dir / "ops.db"

    @property
    def traces_path(self) -> Path:
        return self.data_dir / "traces.jsonl"

    @property
    def uploads_dir(self) -> Path:
        return self.data_dir / "uploads"

    @property
    def active_vlm_label(self) -> str:
        provider = self.vlm_provider.lower().strip()
        if provider == "gemini" or (provider == "auto" and self.gemini_api_key):
            try:
                import google.genai  # noqa: F401

                return f"gemini ({self.gemini_model})"
            except ImportError:
                return "offline-cv (google-genai not installed)"
        if provider == "ollama":
            return f"ollama ({self.ollama_model})"
        if provider == "openai_compat" or (provider == "auto" and self.vlm_base_url):
            return f"openai-compat ({self.vlm_model})"
        return "offline-cv (air-gapped)"

    @classmethod
    def from_env(
        cls,
        base_dir: Path | None = None,
        data_dir: Path | None = None,
    ) -> Settings:
        root = (base_dir or _default_base_dir()).resolve()
        env_file = root / ".env"
        if env_file.exists():
            load_dotenv(env_file, override=False)

        raw_data_dir = data_dir or Path(os.getenv("DATA_DIR", "data"))
        resolved_data = raw_data_dir if raw_data_dir.is_absolute() else (root / raw_data_dir)
        resolved_data.mkdir(parents=True, exist_ok=True)
        (resolved_data / "uploads").mkdir(parents=True, exist_ok=True)

        frames_dir = root / "assets" / "frames"
        frames_dir.mkdir(parents=True, exist_ok=True)

        return cls(
            base_dir=root,
            data_dir=resolved_data,
            frames_dir=frames_dir,
            vlm_provider=os.getenv("VLM_PROVIDER", "auto").strip().lower(),
            gemini_api_key=os.getenv("GEMINI_API_KEY", "").strip(),
            gemini_model=os.getenv("GEMINI_MODEL", "gemini-4-hydrogen").strip(),
            ollama_url=os.getenv("OLLAMA_URL", "http://localhost:11434").strip().rstrip("/"),
            ollama_model=os.getenv("OLLAMA_MODEL", "llava").strip(),
            vlm_base_url=os.getenv("VLM_BASE_URL", "").strip().rstrip("/"),
            vlm_api_key=os.getenv("VLM_API_KEY", "").strip(),
            vlm_model=os.getenv("VLM_MODEL", "qwen2.5-vl").strip(),
            drone_adapter=os.getenv("DRONE_ADAPTER", "digital_twin").strip().lower(),
            mavlink_uri=os.getenv("MAVLINK_URI", "udp:0.0.0.0:14540").strip(),
            mavlink_signing_secret=os.getenv("MAVLINK_SIGNING_SECRET", "").strip(),
            ros2_bridge_url=os.getenv("ROS2_BRIDGE_URL", "ws://127.0.0.1:9090").strip(),
            companion_url=os.getenv("COMPANION_URL", "").strip().rstrip("/"),
            companion_secret=os.getenv("COMPANION_SECRET", "").strip(),
            camera_snapshot_url=os.getenv("CAMERA_SNAPSHOT_URL", "").strip(),
            live_video_url=os.getenv("LIVE_VIDEO_URL", "").strip(),
            autonomy_mode=os.getenv("AUTONOMY_MODE", "AUTONOMOUS").strip().upper(),
            playback_tick_ms=int(os.getenv("PLAYBACK_TICK_MS", "0")),
            auth_enabled=os.getenv("AUTH_ENABLED", "false").strip().lower() in ("1", "true", "yes"),
            api_tokens=os.getenv("API_TOKENS", "").strip(),
            flink_webhook_url=os.getenv("FLINK_WEBHOOK_URL", "local://mock-vms").strip(),
            flink_webhook_secret=os.getenv(
                "FLINK_WEBHOOK_SECRET", "onprem-x2-demo-secret"
            ).strip(),
            host=os.getenv("HOST", "127.0.0.1").strip(),
            port=int(os.getenv("PORT", "8080")),
        )
