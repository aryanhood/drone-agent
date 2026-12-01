"""Bounded MCP 2.x stdio server exposing mission logs, traces, spatial memory, and debugger."""

from __future__ import annotations

from typing import Any

from drone_ops.agents.incident_agent import ask_log_debugger
from drone_ops.config import Settings
from drone_ops.storage import OpsStore


def create_mcp_server(settings: Settings) -> Any:
    """Create a read-only MCPServer instance for AI coding & SOC assistants."""
    from mcp.server.mcpserver import MCPServer

    store = OpsStore(settings.db_path)
    server = MCPServer(
        name="drone-incident-agent",
        instructions=(
            "Read-only On-Prem X2 mission logs, deterministic safety dispatch decisions, "
            "agent observability traces, geo-tagged spatial memory, and AI log debugger."
        ),
    )

    @server.tool()
    def list_missions(limit: int = 20) -> list[dict[str, Any]]:
        """List recent autonomous drone inspection missions and their final verdicts."""
        missions = store.list_missions(limit=limit)
        return [
            {
                "mission_id": m.mission_id,
                "created_at": m.created_at,
                "zone_id": m.alarm.zone_id,
                "final_verdict": m.final_verdict,
                "total_latency_ms": m.total_latency_ms,
                "summary": m.summary,
            }
            for m in missions
        ]

    @server.tool()
    def get_mission_trace(mission_id: str) -> dict[str, Any]:
        """Return full multi-agent trace steps, telemetry, and audit digest for a mission."""
        mission = store.get_mission(mission_id)
        if not mission:
            return {"error": f"Mission '{mission_id}' not found"}
        return {
            "mission_id": mission.mission_id,
            "final_verdict": mission.final_verdict,
            "audit_sha256": mission.audit_sha256,
            "dispatch": mission.dispatch.model_dump(),
            "vision": mission.vision.model_dump() if mission.vision else None,
            "memory_match": mission.memory_match.model_dump() if mission.memory_match else None,
            "traces": [t.model_dump() for t in mission.traces],
        }

    @server.tool()
    def debug_logs(question: str, mission_id: str | None = None) -> dict[str, Any]:
        """Ask a plain-English diagnostic question across persisted mission & trace logs."""
        ans = ask_log_debugger(question=question, store=store, settings=settings, mission_id=mission_id)
        return ans.model_dump()

    @server.tool()
    def list_spatial_memory() -> list[dict[str, Any]]:
        """List all operator-pinned GPS false-positive suppression memories."""
        return [entry.model_dump() for entry, _ in store.list_memories()]

    return server
