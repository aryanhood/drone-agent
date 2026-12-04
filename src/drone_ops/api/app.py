"""FastAPI application exposing Multi-Site Ops, Flight Planning, HAL, WebSockets, Spatial RAG & Audit."""

from __future__ import annotations

import asyncio
import json
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Annotated, Any, Literal

import anyio
from fastapi import (
    FastAPI,
    File,
    Form,
    HTTPException,
    Request,
    UploadFile,
    WebSocket,
    WebSocketDisconnect,
)
from fastapi.responses import HTMLResponse, PlainTextResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from drone_ops import __version__
from drone_ops.agents.incident_agent import append_ledger_block, ask_log_debugger
from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.core.auth import MetricsRegistry, RbacGuard
from drone_ops.flight.dynamic_envelope import evaluate_dynamic_envelope
from drone_ops.flight.exporters import (
    export_geojson,
    export_mavlink_waypoints,
    export_qgc_plan,
    export_ros2_nav_path,
)
from drone_ops.models import (
    AlarmWebhook,
    AuditEvent,
    AuditVerification,
    DebugAnswer,
    DebugQueryRequest,
    DynamicEnvelopeRequest,
    FeedbackRequest,
    FleetConfig,
    FleetStatus,
    LedgerEntry,
    MemoryEntry,
    MissionRecord,
    NoFlyZone,
    PerceptionEnvelope,
    SiteProfile,
)
from drone_ops.simulator.assets import ensure_sample_frames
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
        for ws in list(self.clients):
            try:
                await ws.send_json(message)
            except Exception:
                stale.append(ws)
        for ws in stale:
            self.disconnect(ws)


class FlightPlanRequest(BaseModel):
    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    alt_m: float = Field(default=34.0, ge=5.0, le=200.0)
    site_id: str | None = None
    wind_kmh: float = Field(default=15.0, ge=0.0, le=150.0)
    battery_pct: float = Field(default=82.0, ge=0.0, le=100.0)


class EstopRequest(BaseModel):
    reason: str = "Operator Emergency Stop"


class RejectRequest(BaseModel):
    reason: str = "Rejected by remote operator"


def create_app(settings: Settings | None = None) -> FastAPI:
    """Application factory so tests and production share identical wiring."""
    cfg = settings or Settings.from_env()
    ui_dir = Path(__file__).resolve().parents[1] / "ui"
    dist_dir = ui_dir / "dist"
    legacy_ui = ui_dir / "index.html"

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        ensure_sample_frames(cfg.frames_dir)
        cfg.uploads_dir.mkdir(parents=True, exist_ok=True)
        store = OpsStore(cfg.db_path)
        orchestrator = MissionOrchestrator(store=store, settings=cfg)
        app.state.settings = cfg
        app.state.store = store
        app.state.orchestrator = orchestrator
        app.state.ws_manager = _ConnectionManager()
        app.state.rbac = RbacGuard(enabled=cfg.auth_enabled, raw_tokens=cfg.api_tokens)
        yield
        from drone_ops.adapters.mavlink_adapter import MavlinkAdapter
        from drone_ops.adapters.ros2_adapter import Ros2BridgeAdapter

        adapter = orchestrator.get_adapter()
        if isinstance(adapter, (MavlinkAdapter, Ros2BridgeAdapter)):
            adapter.close()

    app = FastAPI(
        title="DroneOps X2 — Autonomous Drone Incident & Robotics Platform",
        description=(
            "First-principles autonomous drone incident response: 3D NFZ A* path planning, "
            "physics-based energy & optical GSD gating, closed-loop glare recovery, MAVLink v2 HAL, "
            "multi-site management, spatial-temporal RAG memory, and chained SHA-256 audit ledger."
        ),
        version=__version__,
        lifespan=lifespan,
    )

    ensure_sample_frames(cfg.frames_dir)
    cfg.uploads_dir.mkdir(parents=True, exist_ok=True)
    app.mount("/frames", StaticFiles(directory=str(cfg.frames_dir)), name="frames")
    app.mount("/uploads", StaticFiles(directory=str(cfg.uploads_dir)), name="uploads")
    if (dist_dir / "assets").exists():
        app.mount("/assets", StaticFiles(directory=str(dist_dir / "assets")), name="ui_assets")

    def _ctx(request: Request) -> tuple[Settings, OpsStore, MissionOrchestrator, _ConnectionManager]:
        return (
            request.app.state.settings,
            request.app.state.store,
            request.app.state.orchestrator,
            request.app.state.ws_manager,
        )

    def _require(request: Request, role: Literal["viewer", "operator", "admin"] = "viewer") -> str:
        rbac: RbacGuard = request.app.state.rbac
        actor, _ = rbac.authenticate(request, min_role=role)
        return actor

    def _threadsafe_emitter(ws: _ConnectionManager, loop: asyncio.AbstractEventLoop):
        def _emit(payload: dict[str, Any]) -> None:
            if not ws.clients:
                return
            loop.call_soon_threadsafe(lambda: asyncio.create_task(ws.broadcast(payload)))

        return _emit

    @app.get("/", response_class=HTMLResponse, include_in_schema=False)
    def serve_dashboard() -> HTMLResponse:
        dist_index = dist_dir / "index.html"
        if dist_index.exists():
            return HTMLResponse(dist_index.read_text(encoding="utf-8"))
        if legacy_ui.exists():
            return HTMLResponse(legacy_ui.read_text(encoding="utf-8"))
        return HTMLResponse("<h1>DroneOps X2 UI not built</h1>", status_code=404)

    @app.get("/api/v1/health")
    def health(request: Request) -> dict[str, Any]:
        s, store, orch, _ = _ctx(request)
        return {
            "status": "ok",
            "version": __version__,
            "deployment_model": "on-prem-x2",
            "auth_enabled": s.auth_enabled,
            "vlm_provider": s.active_vlm_label,
            "flink_target": s.flink_webhook_url,
            "active_site_id": orch.get_active_site().site_id,
            "adapter": orch.get_adapter().get_status(),
            "fsm": orch.fsm.snapshot(),
            "stats": store.get_stats(),
        }

    @app.get("/metrics", response_class=PlainTextResponse)
    def prometheus_metrics(request: Request) -> PlainTextResponse:
        _, store, orch, _ = _ctx(request)
        text = MetricsRegistry.render_prometheus(
            stats=store.get_stats(),
            fsm_snapshot=orch.fsm.snapshot(),
            ledger_count=len(store.list_ledger_chronological()),
            event_bus_stats=orch.event_bus.topic_stats(),
        )
        return PlainTextResponse(content=text, media_type="text/plain; version=0.0.4; charset=utf-8")

    @app.get("/api/v1/system/fsm")
    def system_fsm(request: Request) -> dict[str, Any]:
        _require(request, "viewer")
        _, _, orch, _ = _ctx(request)
        return {
            "fsm": orch.fsm.snapshot(),
            "event_bus": orch.event_bus.topic_stats(),
        }

    # ── Sites & Geofence Management ──────────────────────────────────────────

    @app.get("/api/v1/sites", response_model=list[SiteProfile])
    def list_sites(request: Request) -> list[SiteProfile]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        return store.list_sites()

    @app.post("/api/v1/sites", response_model=SiteProfile)
    async def create_or_update_site(site: SiteProfile, request: Request) -> SiteProfile:
        _require(request, "admin")
        _, store, orch, ws = _ctx(request)
        store.save_site(site)
        await ws.broadcast({"event": "site_changed", "site": site.model_dump()})
        return site

    @app.post("/api/v1/sites/{site_id}/activate", response_model=SiteProfile)
    async def activate_site(site_id: str, request: Request) -> SiteProfile:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        try:
            site = orch.activate_site(site_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        await ws.broadcast({"event": "site_changed", "site": site.model_dump()})
        return site

    @app.delete("/api/v1/sites/{site_id}")
    def delete_site(site_id: str, request: Request) -> dict[str, Any]:
        _require(request, "admin")
        _, store, orch, _ = _ctx(request)
        if len(store.list_sites()) <= 1:
            raise HTTPException(status_code=400, detail="Cannot delete the last remaining site")
        if orch.get_active_site().site_id == site_id:
            others = [s for s in store.list_sites() if s.site_id != site_id]
            if others:
                orch.activate_site(others[0].site_id)
        if not store.delete_site(site_id):
            raise HTTPException(status_code=404, detail=f"Site '{site_id}' not found")
        return {"deleted": True, "site_id": site_id}

    @app.post("/api/v1/sites/{site_id}/nfz", response_model=SiteProfile)
    async def add_nfz(site_id: str, nfz: NoFlyZone, request: Request) -> SiteProfile:
        _require(request, "admin")
        _, store, _, ws = _ctx(request)
        site = store.get_site(site_id)
        if not site:
            raise HTTPException(status_code=404, detail=f"Site '{site_id}' not found")
        updated_nfzs = [n for n in site.no_fly_zones if n.nfz_id != nfz.nfz_id] + [nfz]
        updated = site.model_copy(update={"no_fly_zones": updated_nfzs})
        store.save_site(updated)
        await ws.broadcast({"event": "site_changed", "site": updated.model_dump()})
        return updated

    @app.delete("/api/v1/sites/{site_id}/nfz/{nfz_id}", response_model=SiteProfile)
    async def remove_nfz(site_id: str, nfz_id: str, request: Request) -> SiteProfile:
        _require(request, "admin")
        _, store, _, ws = _ctx(request)
        site = store.get_site(site_id)
        if not site:
            raise HTTPException(status_code=404, detail=f"Site '{site_id}' not found")
        updated = site.model_copy(
            update={"no_fly_zones": [n for n in site.no_fly_zones if n.nfz_id != nfz_id]}
        )
        store.save_site(updated)
        await ws.broadcast({"event": "site_changed", "site": updated.model_dump()})
        return updated

    @app.get("/api/v1/sites/{site_id}/export.geojson")
    def export_site_geojson(site_id: str, request: Request) -> dict[str, Any]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        site = store.get_site(site_id)
        if not site:
            raise HTTPException(status_code=404, detail=f"Site '{site_id}' not found")
        return export_geojson(site)

    @app.get("/api/v1/scenarios")
    def scenarios(request: Request, site_id: str | None = None) -> dict[str, Any]:
        _require(request, "viewer")
        _, _, orch, _ = _ctx(request)
        site = orch.get_active_site(site_id)
        return {
            "site_id": site.site_id,
            "site_name": site.name,
            "dock": {"dock_id": site.dock_id, "drone_id": site.drone_id, "lat": site.dock_home.lat, "lon": site.dock_home.lon},
            "site_perimeter": [p.model_dump() for p in site.perimeter],
            "no_fly_zones": [n.model_dump() for n in site.no_fly_zones],
            "scenarios": [s.model_dump() for s in site.scenarios],
        }

    # ── Flight Planning & Mission Execution ──────────────────────────────────

    @app.post("/api/v1/flight/plan")
    def plan_flight(body: FlightPlanRequest, request: Request) -> dict[str, Any]:
        _require(request, "viewer")
        _, _, orch, _ = _ctx(request)
        return orch.plan_flight_dry_run(
            lat=body.lat,
            lon=body.lon,
            alt_m=body.alt_m,
            site_id=body.site_id,
            wind_kmh=body.wind_kmh,
            battery_pct=body.battery_pct,
        )

    @app.post("/api/v1/envelope/evaluate", response_model=PerceptionEnvelope)
    def evaluate_envelope(body: DynamicEnvelopeRequest, request: Request) -> PerceptionEnvelope:
        _require(request, "viewer")
        _, _, orch, _ = _ctx(request)
        site = orch.get_active_site(body.site_id)
        return evaluate_dynamic_envelope(
            site=site,
            drone_lat=body.drone_lat,
            drone_lon=body.drone_lon,
            drone_alt_m=body.drone_alt_m,
            drone_heading_deg=body.drone_heading_deg,
            drone_vx_mps=body.drone_vx_mps,
            drone_vy_mps=body.drone_vy_mps,
            drone_vz_mps=body.drone_vz_mps,
            battery_pct=body.battery_pct,
            obstacles=body.obstacles,
            half_width_m=body.half_width_m,
            half_height_m=body.half_height_m,
        )

    @app.post("/api/v1/flinks/alarm", response_model=MissionRecord)
    async def receive_alarm(alarm: AlarmWebhook, request: Request) -> MissionRecord:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        idem_hdr = request.headers.get("Idempotency-Key", "").strip()
        if idem_hdr and not alarm.idempotency_key:
            alarm = alarm.model_copy(update={"idempotency_key": idem_hdr})
        loop = asyncio.get_running_loop()
        emitter = _threadsafe_emitter(ws, loop)
        record = await anyio.to_thread.run_sync(lambda: orch.execute_alarm(alarm, on_event=emitter))
        event_name = (
            "approval_required"
            if record.final_verdict == "AWAITING_APPROVAL"
            else "mission_completed"
        )
        await ws.broadcast({"event": event_name, "mission": record.model_dump()})
        return record

    @app.post("/api/v1/scenarios/{scenario_id}/run", response_model=MissionRecord)
    async def run_scenario(
        scenario_id: str,
        request: Request,
        site_id: str | None = None,
    ) -> MissionRecord:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        site = orch.get_active_site(site_id)
        matched = next((s for s in site.scenarios if s.scenario_id == scenario_id), None)
        if not matched:
            # Search across all sites for convenience
            for other in orch.store.list_sites():
                matched = next((s for s in other.scenarios if s.scenario_id == scenario_id), None)
                if matched:
                    break
        if not matched:
            raise HTTPException(status_code=404, detail=f"Unknown scenario '{scenario_id}'")
        alarm = AlarmWebhook(**matched.alarm)
        loop = asyncio.get_running_loop()
        emitter = _threadsafe_emitter(ws, loop)
        record = await anyio.to_thread.run_sync(lambda: orch.execute_alarm(alarm, on_event=emitter))
        event_name = (
            "approval_required"
            if record.final_verdict == "AWAITING_APPROVAL"
            else "mission_completed"
        )
        await ws.broadcast({"event": event_name, "mission": record.model_dump()})
        return record

    @app.post("/api/v1/missions/{mission_id}/approve", response_model=MissionRecord)
    async def approve_mission(mission_id: str, request: Request) -> MissionRecord:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        loop = asyncio.get_running_loop()
        emitter = _threadsafe_emitter(ws, loop)
        try:
            record = await anyio.to_thread.run_sync(
                lambda: orch.approve_mission(mission_id, on_event=emitter)
            )
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        await ws.broadcast({"event": "mission_completed", "mission": record.model_dump()})
        return record

    @app.post("/api/v1/missions/{mission_id}/reject", response_model=MissionRecord)
    async def reject_mission(
        mission_id: str,
        request: Request,
        body: RejectRequest | None = None,
    ) -> MissionRecord:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        try:
            record = orch.reject_mission(mission_id, reason=(body.reason if body else "Rejected"))
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        await ws.broadcast({"event": "mission_completed", "mission": record.model_dump()})
        return record

    @app.post("/api/v1/missions/inspect-upload")
    async def inspect_upload(
        request: Request,
        file: Annotated[UploadFile, File(...)],
        rule: Annotated[str, Form()] = "Detect thermal anomaly, smoke plume, or perimeter intrusion",
        zone_id: Annotated[str, Form()] = "uploaded_inspection",
        lat: Annotated[float | None, Form()] = None,
        lon: Annotated[float | None, Form()] = None,
        alt_m: Annotated[float | None, Form()] = None,
        severity: Annotated[Literal["low", "medium", "high", "critical"], Form()] = "high",
        camera_mode: Annotated[Literal["eo", "thermal"], Form()] = "eo",
        site_id: Annotated[str | None, Form()] = None,
    ) -> dict[str, Any]:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        data = await file.read()
        if not data:
            raise HTTPException(status_code=400, detail="Uploaded image file is empty")
        result = await anyio.to_thread.run_sync(
            lambda: orch.inspect_uploaded_frame(
                image_bytes=data,
                filename=file.filename or "upload.jpg",
                rule=rule,
                zone_id=zone_id,
                lat=lat,
                lon=lon,
                alt_m=alt_m,
                severity=severity,
                camera_mode=camera_mode,
                site_id=site_id,
            )
        )
        await ws.broadcast({"event": "mission_completed", "mission": result["mission"]})
        return result

    @app.get("/api/v1/missions", response_model=list[MissionRecord])
    def list_missions(
        request: Request,
        limit: int = 30,
        site_id: str | None = None,
    ) -> list[MissionRecord]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        return store.list_missions(limit=limit, site_id=site_id)

    @app.get("/api/v1/missions/{mission_id}", response_model=MissionRecord)
    def get_mission(mission_id: str, request: Request) -> MissionRecord:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        return mission

    @app.get("/api/v1/missions/{mission_id}/trace")
    def get_mission_trace(mission_id: str, request: Request) -> dict[str, Any]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        return {
            "mission_id": mission.mission_id,
            "final_verdict": mission.final_verdict,
            "total_latency_ms": mission.total_latency_ms,
            "prev_audit_sha256": mission.prev_audit_sha256,
            "audit_sha256": mission.audit_sha256,
            "traces": [t.model_dump() for t in mission.traces],
        }

    @app.get("/api/v1/missions/{mission_id}/export/qgc")
    def export_mission_qgc(mission_id: str, request: Request) -> Response:
        _require(request, "viewer")
        _, store, orch, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        site = orch.get_active_site(mission.site_id)
        plan_json = json.dumps(export_qgc_plan(mission, site), indent=2)
        return Response(
            content=plan_json,
            media_type="application/json",
            headers={"Content-Disposition": f'attachment; filename="{mission_id}.plan"'},
        )

    @app.get("/api/v1/missions/{mission_id}/export/waypoints", response_class=PlainTextResponse)
    def export_mission_wpl(mission_id: str, request: Request) -> PlainTextResponse:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        return PlainTextResponse(
            content=export_mavlink_waypoints(mission),
            headers={"Content-Disposition": f'attachment; filename="{mission_id}.waypoints"'},
        )

    @app.get("/api/v1/missions/{mission_id}/export/geojson")
    def export_mission_geojson(mission_id: str, request: Request) -> dict[str, Any]:
        _require(request, "viewer")
        _, store, orch, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        site = orch.get_active_site(mission.site_id)
        return export_geojson(site, mission)

    @app.get("/api/v1/missions/{mission_id}/export/ros2")
    def export_mission_ros2(mission_id: str, request: Request) -> Response:
        _require(request, "viewer")
        _, store, orch, _ = _ctx(request)
        mission = store.get_mission(mission_id)
        if not mission:
            raise HTTPException(status_code=404, detail=f"Mission '{mission_id}' not found")
        site = orch.get_active_site(mission.site_id)
        ros2_json = json.dumps(export_ros2_nav_path(mission, site), indent=2)
        return Response(
            content=ros2_json,
            media_type="application/json",
            headers={"Content-Disposition": f'attachment; filename="{mission_id}_ros2_path.json"'},
        )

    # ── Spatial Memory, Fleet Hardware & E-STOP ──────────────────────────────

    @app.get("/api/v1/memory", response_model=list[MemoryEntry])
    def list_memory(request: Request, site_id: str | None = None) -> list[MemoryEntry]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        return [entry for entry, _ in store.list_memories(site_id=site_id)]

    @app.post("/api/v1/memory/feedback", response_model=MemoryEntry)
    async def submit_feedback(feedback: FeedbackRequest, request: Request) -> MemoryEntry:
        actor = _require(request, "operator")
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
            ttl_hours=feedback.ttl_hours,
            allow_suppress_critical=feedback.allow_suppress_critical,
        )
        append_ledger_block(
            store=store,
            entry_type="MEMORY_PINNED",
            mission_id=mission.mission_id,
            site_id=mission.site_id,
            actor=actor,
            payload={
                "memory_id": entry.memory_id,
                "zone_id": entry.zone_id,
                "lat": entry.lat,
                "lon": entry.lon,
            },
        )
        await ws.broadcast({"event": "memory_added", "memory": entry.model_dump()})
        return entry

    @app.delete("/api/v1/memory/{memory_id}")
    async def delete_memory(memory_id: str, request: Request) -> dict[str, Any]:
        _require(request, "operator")
        _, store, _, ws = _ctx(request)
        deleted = store.delete_memory(memory_id)
        if not deleted:
            raise HTTPException(status_code=404, detail=f"Memory '{memory_id}' not found")
        await ws.broadcast({"event": "memory_deleted", "memory_id": memory_id})
        return {"deleted": True, "memory_id": memory_id}

    @app.get("/api/v1/fleet/status", response_model=FleetStatus)
    def fleet_status(request: Request) -> FleetStatus:
        _require(request, "viewer")
        _, _, orch, _ = _ctx(request)
        return orch.get_fleet_status()

    @app.put("/api/v1/fleet/config", response_model=FleetConfig)
    async def update_fleet_config(config: FleetConfig, request: Request) -> FleetConfig:
        _require(request, "admin")
        _, _, orch, ws = _ctx(request)
        updated = orch.update_fleet_config(config)
        await ws.broadcast({"event": "fleet_updated", "config": updated.model_dump()})
        return updated

    @app.post("/api/v1/fleet/estop")
    async def trigger_estop(
        request: Request,
        body: EstopRequest | None = None,
    ) -> dict[str, Any]:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        res = orch.trigger_estop(reason=(body.reason if body else "Operator Emergency Stop"))
        await ws.broadcast({"event": "estop_changed", **res})
        return res

    @app.post("/api/v1/fleet/estop/clear")
    async def clear_estop(request: Request) -> dict[str, Any]:
        _require(request, "operator")
        _, _, orch, ws = _ctx(request)
        res = orch.clear_estop()
        await ws.broadcast({"event": "estop_changed", **res})
        return res

    # ── Audit Verification, Ledger, Debugger & Flinks VMS ────────────────────

    @app.get("/api/v1/audit/verify", response_model=AuditVerification)
    def verify_audit(request: Request) -> AuditVerification:
        _require(request, "viewer")
        _, _, orch, _ = _ctx(request)
        return orch.verify_audit_chain()

    @app.get("/api/v1/audit/ledger", response_model=list[LedgerEntry])
    def list_audit_ledger(request: Request, limit: int = 100) -> list[LedgerEntry]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        return store.list_ledger_entries(limit=limit)

    @app.get("/api/v1/audit/events", response_model=list[AuditEvent])
    def list_audit_events(request: Request, limit: int = 100) -> list[AuditEvent]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        return store.list_audit_events(limit=limit)

    @app.post("/api/v1/debug/ask", response_model=DebugAnswer)
    def debug_ask(body: DebugQueryRequest, request: Request) -> DebugAnswer:
        _require(request, "viewer")
        s, store, _, _ = _ctx(request)
        return ask_log_debugger(
            question=body.question,
            store=store,
            settings=s,
            mission_id=body.mission_id,
        )

    @app.get("/api/v1/mock-vms/events")
    def list_mock_vms(request: Request, limit: int = 30) -> list[dict[str, Any]]:
        _require(request, "viewer")
        _, store, _, _ = _ctx(request)
        return store.list_vms_events(limit=limit)

    @app.post("/api/v1/mock-vms/events")
    def ingest_mock_vms(payload: dict[str, Any], request: Request) -> dict[str, Any]:
        """External HTTP webhook endpoint if FLINK_WEBHOOK_URL points to another host."""
        return {"received": True, "keys": sorted(payload.keys())}

    @app.post("/api/v1/reset")
    async def reset_demo(request: Request) -> dict[str, Any]:
        _require(request, "admin")
        s, store, _, ws = _ctx(request)
        store.clear_all(keep_sites=True)
        if s.traces_path.exists():
            s.traces_path.unlink()
        await ws.broadcast({"event": "reset"})
        return {"reset": True}

    async def _ws_handler(websocket: WebSocket) -> None:
        manager: _ConnectionManager = websocket.app.state.ws_manager
        await manager.connect(websocket)
        try:
            while True:
                await websocket.receive_text()
        except WebSocketDisconnect:
            manager.disconnect(websocket)

    @app.websocket("/ws/live")
    async def ws_live(websocket: WebSocket) -> None:
        await _ws_handler(websocket)

    @app.websocket("/ws/missions")
    async def ws_missions(websocket: WebSocket) -> None:
        await _ws_handler(websocket)

    return app


app = create_app()
