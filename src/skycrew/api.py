"""Thin FastAPI service for SkyCrew SOP RAG, Mission Planning + Safety, and Health/Metrics.

Authentication:
- `GET /health` is public (for ALB / ECS / App Runner health checks).
- Every other endpoint requires `X-API-Key` matching `SKYCREW_API_KEY` (fail-fast if unset).
"""

from __future__ import annotations

import hmac
import math
import uuid
from typing import Any

from fastapi import Depends, FastAPI, Header, HTTPException, status
from pydantic import BaseModel, Field

from skycrew import __version__
from skycrew.agents.perception import get_process_rss_mb
from skycrew.agents.planner import PlannerAgent
from skycrew.agents.safety import evaluate_safety
from skycrew.config import (
    LlmConfig,
    RagConfig,
    TracingConfig,
    load_api_config,
    load_config,
    load_safety_limits,
)
from skycrew.models import AirspaceConfig, GeofencePolygon, GeoPoint, TelemetryState
from skycrew.rag.pinecone_store import PineconeStore
from skycrew.rag.qa import RagAnswer, SopRagAssistant
from skycrew.telemetry_cost import GLOBAL_COST_TRACKER


class SopQueryRequest(BaseModel):
    query: str = Field(..., min_length=2, max_length=1000)
    top_k: int = Field(default=5, ge=1, le=10)


class PlanCheckRequest(BaseModel):
    instruction: str = Field(..., min_length=3, max_length=1000)
    mission_id: str | None = None
    home_lat: float = Field(default=47.3977, ge=-90.0, le=90.0)
    home_lon: float = Field(default=8.5456, ge=-180.0, le=180.0)
    battery_pct: float = Field(default=85.0, ge=0.0, le=100.0)
    wind_mps: float = Field(default=4.0, ge=0.0, le=50.0)


def _offset_point(origin: GeoPoint, north_m: float, east_m: float) -> GeoPoint:
    lat = origin.lat + (north_m / 6_371_000.0) * (180.0 / math.pi)
    lon = origin.lon + (east_m / (6_371_000.0 * math.cos(math.radians(origin.lat)))) * (
        180.0 / math.pi
    )
    return GeoPoint(lat=round(lat, 7), lon=round(lon, 7))


def create_app(
    *,
    api_key: str | None = None,
    rag_assistant: Any | None = None,
    planner_agent: Any | None = None,
) -> FastAPI:
    """FastAPI application factory (fails fast if SKYCREW_API_KEY is missing)."""
    resolved_key = api_key if api_key is not None else load_api_config().api_key

    def _get_rag() -> SopRagAssistant:
        nonlocal rag_assistant
        if rag_assistant is None:
            cfg = load_config(required=("llm", "pinecone", "langsmith"))
            llm_cfg = LlmConfig(gemini_api_key=cfg.gemini_api_key, gemini_model=cfg.gemini_model)
            rag_cfg = RagConfig(pinecone_api_key=cfg.pinecone_api_key, pinecone_index=cfg.pinecone_index)
            tracing_cfg = TracingConfig(
                langsmith_api_key=cfg.langsmith_api_key,
                langsmith_project=cfg.langsmith_project,
                langsmith_endpoint=cfg.langsmith_endpoint,
            )
            store = PineconeStore(rag_cfg=rag_cfg, llm_cfg=llm_cfg)
            rag_assistant = SopRagAssistant(
                store=store,
                llm_cfg=llm_cfg,
                tracing_cfg=tracing_cfg,
                verify_tracing=True,
            )
        return rag_assistant

    def _get_planner() -> PlannerAgent:
        nonlocal planner_agent
        if planner_agent is None:
            cfg = load_config(required=("llm", "pinecone"))
            llm_cfg = LlmConfig(gemini_api_key=cfg.gemini_api_key, gemini_model=cfg.gemini_model)
            rag_cfg = RagConfig(pinecone_api_key=cfg.pinecone_api_key, pinecone_index=cfg.pinecone_index)
            store = PineconeStore(rag_cfg=rag_cfg, llm_cfg=llm_cfg)
            planner_agent = PlannerAgent(store=store, llm_cfg=llm_cfg)
        return planner_agent

    def require_api_key(
        x_api_key: str | None = Header(default=None, alias="X-API-Key"),
    ) -> None:
        if not x_api_key or not hmac.compare_digest(x_api_key, resolved_key):
            raise HTTPException(
                status_code=status.HTTP_401_UNAUTHORIZED,
                detail="Invalid or missing X-API-Key header.",
            )

    app = FastAPI(title="SkyCrew Mission Copilot API", version=__version__)

    @app.get("/health")
    def health() -> dict[str, Any]:
        return {
            "status": "ok",
            "version": __version__,
            "rss_mb": get_process_rss_mb(),
        }

    @app.post("/sops/query", response_model=RagAnswer, dependencies=[Depends(require_api_key)])
    def query_sops(req: SopQueryRequest) -> RagAnswer:
        return _get_rag().ask(req.query, top_k=req.top_k)

    @app.post("/missions/plan-and-check", dependencies=[Depends(require_api_key)])
    def plan_and_check(req: PlanCheckRequest) -> dict[str, Any]:
        limits = load_safety_limits()
        home = GeoPoint(lat=req.home_lat, lon=req.home_lon)
        boundary = GeofencePolygon(
            name="Operations Yard",
            vertices=[
                _offset_point(home, -250.0, -250.0),
                _offset_point(home, -250.0, 250.0),
                _offset_point(home, 250.0, 250.0),
                _offset_point(home, 250.0, -250.0),
            ],
        )
        airspace = AirspaceConfig(
            site_name="API Site",
            home=home,
            boundary=boundary,
            no_fly_zones=[],
            max_alt_m=limits.max_altitude_m,
            high_risk_alt_m=limits.high_risk_altitude_m,
            min_battery_pct=limits.min_battery_pct,
            high_risk_battery_pct=limits.high_risk_battery_pct,
            max_wind_mps=limits.max_wind_mps,
        )
        telemetry = TelemetryState(
            position=home,
            alt_m=0.0,
            battery_pct=req.battery_pct,
            wind_mps=req.wind_mps,
            gps_fix=True,
            link_ok=True,
        )
        mission_id = req.mission_id or f"api-{uuid.uuid4().hex[:8]}"
        plan, tool_events = _get_planner().plan_mission(
            mission_id=mission_id,
            instruction=req.instruction,
            home=home,
        )
        safety = evaluate_safety(plan, telemetry, airspace)
        return {
            "mission_id": mission_id,
            "planner_tools": tool_events,
            "plan": plan.model_dump(),
            "safety": safety.model_dump(),
        }

    @app.get("/metrics", dependencies=[Depends(require_api_key)])
    def metrics() -> dict[str, Any]:
        return {
            "rss_mb": get_process_rss_mb(),
            **GLOBAL_COST_TRACKER.snapshot(),
        }

    return app
