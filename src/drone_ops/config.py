"""Runtime configuration for Drone Incident Agent (On-Prem X2)."""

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
    vlm_provider: str = "auto"
    gemini_api_key: str = ""
    gemini_model: str = "gemini-3.8-flash"
    ollama_url: str = "http://localhost:11434"
    ollama_model: str = "llava"
    flink_webhook_url: str = "local://mock-vms"
    flink_webhook_secret: str = "onprem-x2-demo-secret"
    host: str = "127.0.0.1"
    port: int = 8080

    # Deterministic BVLOS / SORA safety thresholds
    max_wind_kmh: float = 35.0
    min_battery_pct: float = 25.0
    max_inspection_alt_m: float = 60.0
    min_visibility_score: float = 0.45
    max_glare_ratio: float = 0.28

    # Geo-tagged spatial RAG memory thresholds
    memory_radius_m: float = 120.0
    memory_similarity_threshold: float = 0.55

    @property
    def db_path(self) -> Path:
        return self.data_dir / "ops.db"

    @property
    def traces_path(self) -> Path:
        return self.data_dir / "traces.jsonl"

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

        frames_dir = root / "assets" / "frames"
        frames_dir.mkdir(parents=True, exist_ok=True)

        return cls(
            base_dir=root,
            data_dir=resolved_data,
            frames_dir=frames_dir,
            vlm_provider=os.getenv("VLM_PROVIDER", "auto").strip().lower(),
            gemini_api_key=os.getenv("GEMINI_API_KEY", "").strip(),
            gemini_model=os.getenv("GEMINI_MODEL", "gemini-3.8-flash").strip(),
            ollama_url=os.getenv("OLLAMA_URL", "http://localhost:11434").strip().rstrip("/"),
            ollama_model=os.getenv("OLLAMA_MODEL", "llava").strip(),
            flink_webhook_url=os.getenv("FLINK_WEBHOOK_URL", "local://mock-vms").strip(),
            flink_webhook_secret=os.getenv(
                "FLINK_WEBHOOK_SECRET", "onprem-x2-demo-secret"
            ).strip(),
            host=os.getenv("HOST", "127.0.0.1").strip(),
            port=int(os.getenv("PORT", "8080")),
        )
