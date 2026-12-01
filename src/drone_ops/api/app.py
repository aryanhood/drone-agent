"""FastAPI application exposing Flinks webhooks, live WebSockets, Spatial RAG, and Log Debugger."""

from __future__ import annotations

from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles

from drone_ops import __version__
from drone_ops.agents.incident_agent import ask_log_debugger
from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.models import (
    AlarmWebhook,
    DebugAnswer,
    DebugQueryRequest,
    FeedbackRequest,
    MemoryEntry,
    MissionRecord,
)
from drone_ops.simulator.assets import ensure_sample_frames
from drone_ops.simulator.dock_sim import SCENARIOS, site_map_metadata
from drone_ops.storage import OpsStore


class _ConnectionManager:
    def __init__(self) -> None:
        self.clients: list[WebSocket] = []

    async def connect(self, ws: WebSocket) -> None:
        await ws.accept()
        self.clients.append(ws)

    def disconnect(self, ws: WebSocket) -> None:
        if ws in self.clients:
            self.clients.remove(ws)

    async def broadcast(self, message: dict[str, Any]) -> None:
        stale: list[WebSocket] = []
        for ws in self.clients:
            try:
                await ws.send_json(message)
            except Exception:
                stale.append(ws)
        for ws in stale:
            self.disconnect(ws)


def create_app(settings: Settings | None = None) -> FastAPI:
    """Application factory so tests and production share identical wiring."""
    cfg = settings or Settings.from_env()
    ui_file = Path(__file__).resolve().parents[1] / "ui" / "index.html"

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        ensure_sample_frames(cfg.frames_dir)
        store = OpsStore(cfg.db_path)
        orchestrator = MissionOrchestrator(store=store, settings=cfg)
        app.state.settings = cfg
        app.state.store = store
        app.state.orchestrator = orchestrator
        app.state.ws_manager = _ConnectionManager()
        yield

    app = FastAPI(
        title="Drone Incident Agent (On-Prem X2)",
        description=(
            "FlytBase-aligned alarm-to-verified-incident multi-agent pipeline, "
            "geo-tagged spatial RAG memory, Flinks webhook integration, and AI log debugger."
        ),
        version=__version__,
        lifespan=lifespan,
    )

    ensure_sample_frames(cfg.frames_dir)
    app.mount("/frames", StaticFiles(directory=str(cfg.frames_dir)), name="frames")

    def _ctx(request: Request) -> tuple[Settings, OpsStore, MissionOrchestrator, _ConnectionManager]:
        return (
            request.app.state.settings,
            request.app.state.store,
            request.app.state.orchestrator,
            request.app.state.ws_manager,
        )

    @app.get("/", response_class=HTMLResponse, include_in_schema=False)
    def serve_dashboard() -> HTMLResponse:
        if not ui_file.exists():
            return HTMLResponse("<h1>UI not found</h1>", status_code=404)
        return HTMLResponse(ui_file.read_text(encoding="utf-8"))

    @app.get("/api/v1/health")
    def health(request: Request) -> dict[str, Any]:
        s, store, _, _ = _ctx(request)
        return {
            "status": "ok",
            "version": __version__,
            "deployment_model": "on-prem-x2",
            "vlm_provider": s.active_vlm_label,
            "flink_target": s.flink_webhook_url,
            "stats": store.get_stats(),
        }

    @app.get("/api/v1/scenarios")
    def scenarios() -> dict[str, Any]:
        return site_map_metadata()

    @app.post("/api/v1/flinks/alarm", response_model=MissionRecord)
    async def receive_alarm(alarm: AlarmWebhook, request: Request) -> MissionRecord:
        _, _, orch, ws = _ctx(request)
        record = orch.execute_alarm(alarm)
        await ws.broadcast({"event": "mission_completed", "mission": record.model_dump()})
        return record

    @app.post("/api/v1/scenarios/{scenario_id}/run", response_model=MissionRecord)
    async def run_scenario(scenario_id: str, request: Request) -> MissionRecord:
        if scenario_id not in SCENARIOS:
            raise HTTPException(status_code=404, detail=f"Unknown scenario '{scenario_id}'")
        alarm = AlarmWebhook(**SCENARIOS[scenario_id]["alarm"])
        _, _, orch, ws = _ctx(request)
        record = orch.execute_alarm(alarm)
        await ws.broadcast({"event": "mission_completed", "mission": record.model_dump()})
        return record

    @app.get("/api/v1/missions", response_model=list[MissionRecord])
    def list_missions(request: Request, limit: int = 30) -> list[MissionRecord]:
        _, store, _, _ = _ctx(request)
        return store.list_missions(limit=limit)

    @app.get("/api/v1/missions/{mission_id}", response_model=MissionRecord)
    def get_mission(mission_id: str, request: Request) -> MissionRecord:
        _, store, _, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        return mission

    @app.get("/api/v1/missions/{mission_id}/trace")
    def get_mission_trace(mission_id: str, request: Request) -> dict[str, Any]:
        _, store, _, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        return {
            "mission_id": mission.mission_id,
            "final_verdict": mission.final_verdict,
            "total_latency_ms": mission.total_latency_ms,
            "audit_sha256": mission.audit_sha256,
            "traces": [t.model_dump() for t in mission.traces],
        }

    @app.get("/api/v1/memory", response_model=list[MemoryEntry])
    def list_memory(request: Request) -> list[MemoryEntry]:
        _, store, _, _ = _ctx(request)
        return [entry for entry, _ in store.list_memories()]

    @app.post("/api/v1/memory/feedback", response_model=MemoryEntry)
    async def submit_feedback(feedback: FeedbackRequest, request: Request) -> MemoryEntry:
        _, store, orch, ws = _ctx(request)
        mission = store.get_mission(feedback.mission_id)
        if not mission:
            raise HTTPException(
                status_code=404, detail=f"Mission '{feedback.mission_id}' not found"
            )
        entry = orch.memory.remember_false_positive(
            mission=mission,
            operator_note=feedback.operator_note,
            object_label=feedback.object_label,
        )
        await ws.broadcast({"event": "memory_added", "memory": entry.model_dump()})
        return entry

    @app.delete("/api/v1/memory/{memory_id}")
    async def delete_memory(memory_id: str, request: Request) -> dict[str, Any]:
        _, store, _, ws = _ctx(request)
        deleted = store.delete_memory(memory_id)
        if not deleted:
            raise HTTPException(status_code=404, detail=f"Memory '{memory_id}' not found")
        await ws.broadcast({"event": "memory_deleted", "memory_id": memory_id})
        return {"deleted": True, "memory_id": memory_id}

    @app.post("/api/v1/debug/ask", response_model=DebugAnswer)
    def debug_ask(body: DebugQueryRequest, request: Request) -> DebugAnswer:
        s, store, _, _ = _ctx(request)
        return ask_log_debugger(
            question=body.question,
            store=store,
            settings=s,
            mission_id=body.mission_id,
        )

    @app.get("/api/v1/mock-vms/events")
    def list_mock_vms(request: Request, limit: int = 30) -> list[dict[str, Any]]:
        _, store, _, _ = _ctx(request)
        return store.list_vms_events(limit=limit)

    @app.post("/api/v1/mock-vms/events")
    def ingest_mock_vms(payload: dict[str, Any], request: Request) -> dict[str, Any]:
        """External HTTP webhook endpoint if FLINK_WEBHOOK_URL points to another host."""
        return {"received": True, "keys": sorted(payload.keys())}

    @app.post("/api/v1/reset")
    async def reset_demo(request: Request) -> dict[str, Any]:
        s, store, _, ws = _ctx(request)
        store.clear_all()
        if s.traces_path.exists():
            s.traces_path.unlink()
        await ws.broadcast({"event": "reset"})
        return {"reset": True}

    @app.websocket("/ws/missions")
    async def ws_missions(websocket: WebSocket) -> None:
        manager: _ConnectionManager = websocket.app.state.ws_manager
        await manager.connect(websocket)
        try:
            while True:
                await websocket.receive_text()
        except WebSocketDisconnect:
            manager.disconnect(websocket)

    return app


app = create_app()
