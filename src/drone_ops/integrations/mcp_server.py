"""Bounded MCP 2.x stdio server exposing fleet status, sites, route planner, traces & audit."""

from __future__ import annotations

from typing import Any

from drone_ops.agents.incident_agent import ask_log_debugger, verify_mission_chain
from drone_ops.config import Settings
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.models import GeoPoint
from drone_ops.sites.presets import build_default_sites
from drone_ops.storage import OpsStore


def create_mcp_server(settings: Settings) -> Any:
    """Create a read-only MCPServer instance for AI coding & SOC assistants."""
    from mcp.server.mcpserver import MCPServer

    store = OpsStore(settings.db_path)
    if not store.list_sites():
        for site in build_default_sites():
            store.save_site(site)

    server = MCPServer(
        name="drone-incident-agent",
        instructions=(
            "Read-only On-Prem X2 mission logs, deterministic safety dispatch & A* NFZ route planner, "
            "agent observability traces, geo-tagged spatial memory, cryptographic audit verifier, and AI log debugger."
        ),
    )

    @server.tool()
    def fleet_status() -> dict[str, Any]:
        """Return active fleet configuration, active site, and mission summary statistics."""
        cfg = store.get_fleet_config()
        return {
            "fleet_config": cfg.model_dump() if cfg else None,
            "stats": store.get_stats(),
            "vlm_provider": settings.active_vlm_label,
        }

    @server.tool()
    def list_sites() -> list[dict[str, Any]]:
        """List all configured industrial sites, dock coordinates, and No-Fly Zones."""
        return [
            {
                "site_id": s.site_id,
                "name": s.name,
                "region": s.region,
                "industry": s.industry,
                "dock_home": s.dock_home.model_dump(),
                "nfz_count": len(s.no_fly_zones),
                "scenarios": [sc.scenario_id for sc in s.scenarios],
            }
            for s in store.list_sites()
        ]

    @server.tool()
    def plan_route(site_id: str, lat: float, lon: float, alt_m: float = 34.0) -> dict[str, Any]:
        """Compute a collision-free A* corridor route around site No-Fly Zones."""
        site = store.get_site(site_id)
        if not site:
            return {"error": f"Site '{site_id}' not found"}
        plan = plan_collision_free_route(
            origin=site.dock_home,
            target=GeoPoint(lat=lat, lon=lon),
            inspection_alt_m=alt_m,
            perimeter=site.perimeter,
            nfzs=site.no_fly_zones,
            cruise_speed_mps=site.airframe.cruise_speed_mps,
        )
        return plan.model_dump()

    @server.tool()
    def list_missions(limit: int = 20, site_id: str | None = None) -> list[dict[str, Any]]:
        """List recent autonomous drone inspection missions and their final verdicts."""
        missions = store.list_missions(limit=limit, site_id=site_id)
        return [
            {
                "mission_id": m.mission_id,
                "site_id": m.site_id,
                "created_at": m.created_at,
                "zone_id": m.alarm.zone_id,
                "final_verdict": m.final_verdict,
                "detour_applied": m.flight_plan.detour_applied if m.flight_plan else False,
                "recoveries": len(m.recovery_attempts),
                "total_latency_ms": m.total_latency_ms,
                "summary": m.summary,
            }
            for m in missions
        ]

    @server.tool()
    def get_mission_trace(mission_id: str) -> dict[str, Any]:
        """Return full multi-agent trace steps, flight plan, telemetry, and audit digest."""
        mission = store.get_mission(mission_id)
        if not mission:
            return {"error": f"Mission '{mission_id}' not found"}
        return mission.model_dump()

    @server.tool()
    def verify_audit_chain() -> dict[str, Any]:
        """Verify the entire mission SHA-256 hash chain from GENESIS."""
        return verify_mission_chain(store).model_dump()

    @server.tool()
    def debug_logs(question: str, mission_id: str | None = None) -> dict[str, Any]:
        """Ask a plain-English diagnostic question across persisted mission & trace logs."""
        ans = ask_log_debugger(question=question, store=store, settings=settings, mission_id=mission_id)
        return ans.model_dump()

    @server.tool()
    def list_spatial_memory(site_id: str | None = None) -> list[dict[str, Any]]:
        """List all operator-pinned GPS false-positive suppression memories."""
        return [entry.model_dump() for entry, _ in store.list_memories(site_id=site_id)]

    return server
