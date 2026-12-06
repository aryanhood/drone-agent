"""CLI entrypoint for DroneOps X2 (`drone-ops`)."""

from __future__ import annotations

import argparse
import json
import sys

import uvicorn

from drone_ops.agents.incident_agent import ask_log_debugger
from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.flight.exporters import (
    export_geojson,
    export_mavlink_waypoints,
    export_qgc_plan,
    export_ros2_nav_path,
)
from drone_ops.models import AlarmWebhook
from drone_ops.simulator.assets import ensure_sample_frames
from drone_ops.storage import OpsStore


def _cmd_serve(args: argparse.Namespace) -> int:
    settings = Settings.from_env()
    host = args.host or settings.host
    port = args.port or settings.port
    print(f"Starting DroneOps X2 at http://{host}:{port}")
    print(f"VLM Provider: {settings.active_vlm_label} | Adapter: {settings.drone_adapter}")
    uvicorn.run("drone_ops.api.app:app", host=host, port=port, reload=args.reload)
    return 0


def _cmd_generate_frames(_: argparse.Namespace) -> int:
    settings = Settings.from_env()
    paths = ensure_sample_frames(settings.frames_dir, force=True)
    for name, path in paths.items():
        print(f"Generated {name} -> {path}")
    return 0


def _cmd_demo(_: argparse.Namespace) -> int:
    settings = Settings.from_env()
    ensure_sample_frames(settings.frames_dir)
    store = OpsStore(settings.db_path)
    store.clear_all(keep_sites=False)
    orch = MissionOrchestrator(store=store, settings=settings)
    site = orch.get_active_site("rotterdam_refinery")
    scenarios = {s.scenario_id: s for s in site.scenarios}

    print("=== DroneOps X2: Autonomous Robotics & Incident Demo ===\n")

    # 1. Crude Tank Farm West Breach -> A* NFZ Detour + Verified Incident
    m1 = orch.execute_alarm(AlarmWebhook(**scenarios["tank_farm_intrusion"].alarm))
    fp1 = m1.flight_plan
    print(
        f"[1] {m1.mission_id} | Tank Farm Breach -> {m1.final_verdict} "
        f"(detour={fp1.detour_applied if fp1 else False}, {fp1.direct_distance_m if fp1 else 0}m -> "
        f"{fp1.routed_distance_m if fp1 else 0}m, clearance={fp1.min_nfz_clearance_m if fp1 else 0}m)"
    )
    print(f"    {m1.summary}")
    print(f"    Audit SHA-256: {m1.audit_sha256[:24]}...\n")

    # 2. Cracker Unit B Steam Vent (Run 1) -> Alerts first time
    m2 = orch.execute_alarm(AlarmWebhook(**scenarios["steam_vent_false_positive"].alarm))
    print(f"[2] {m2.mission_id} | Cracker Steam Vent Run #1 -> {m2.final_verdict}")
    mem = orch.memory.remember_false_positive(
        mission=m2,
        operator_note="Known scheduled steam pressure relief vent at Cracker Unit B",
    )
    print(f"    -> Pinned False Positive to GPS ({mem.lat}, {mem.lon}) as {mem.memory_id}\n")

    # 3. Cracker Unit B Steam Vent (Run 2) -> Suppressed automatically
    m3 = orch.execute_alarm(AlarmWebhook(**scenarios["steam_vent_false_positive"].alarm))
    print(f"[3] {m3.mission_id} | Cracker Steam Vent Run #2 -> {m3.final_verdict}")
    print(f"    {m3.summary}\n")

    # 4. Transient Wind Spike Filtered vs Sustained Coastal Gust Abort
    m_spike = orch.execute_alarm(
        AlarmWebhook(
            site_id="rotterdam_refinery",
            source="anemometer-dock-01",
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Inspect South Jetty after 1-sample 41.5 km/h eddy spike",
            wind_samples_kmh=[21.0, 41.5, 22.0],
        )
    )
    print(
        f"[4] {m_spike.mission_id} | Wind Eddy Spike [21.0, 41.5, 22.0] -> "
        f"{m_spike.dispatch.reason_code} (median {m_spike.telemetry.wind_kmh} km/h -> {m_spike.final_verdict})"
    )

    m4 = orch.execute_alarm(AlarmWebhook(**scenarios["rotterdam_wind_abort"].alarm))
    print(f"[5] {m4.mission_id} | Sustained Coastal Gust -> {m4.final_verdict} [{m4.dispatch.reason_code}]\n")

    # 6. Tank 14 Metallic Glare -> Closed-Loop Autonomous Recovery
    m5 = orch.execute_alarm(AlarmWebhook(**scenarios["metallic_glare_hold"].alarm))
    print(
        f"[6] {m5.mission_id} | Tank 14 Glare -> {m5.final_verdict} "
        f"(recoveries={len(m5.recovery_attempts)}, final_mode={m5.telemetry.camera_mode}, alt={m5.telemetry.altitude_m}m)"
    )
    print(f"    {m5.summary}\n")

    # 7. Verify Chained SHA-256 Ledger & Log Debugger
    audit = orch.verify_audit_chain()
    print(f"[7] Audit Hash-Chain: valid={audit.valid} | {audit.details}\n")

    diag = ask_log_debugger(
        question="Which mission used an NFZ detour and which recovered autonomously from glare?",
        store=store,
        settings=settings,
    )
    print(f"[8] Log Debugger ({diag.provider}, {diag.latency_ms} ms):")
    print(diag.answer)
    return 0


def _cmd_verify_audit(_: argparse.Namespace) -> int:
    settings = Settings.from_env()
    store = OpsStore(settings.db_path)
    orch = MissionOrchestrator(store=store, settings=settings)
    res = orch.verify_audit_chain()
    print(json.dumps(res.model_dump(), indent=2))
    return 0 if res.valid else 1


def _cmd_export_plan(args: argparse.Namespace) -> int:
    settings = Settings.from_env()
    store = OpsStore(settings.db_path)
    orch = MissionOrchestrator(store=store, settings=settings)
    mission = store.get_mission(args.mission_id)
    if not mission:
        print(f"Mission '{args.mission_id}' not found", file=sys.stderr)
        return 1
    site = orch.get_active_site(mission.site_id)
    if args.format == "qgc":
        print(json.dumps(export_qgc_plan(mission, site), indent=2))
    elif args.format == "waypoints":
        print(export_mavlink_waypoints(mission), end="")
    elif args.format == "ros2":
        print(json.dumps(export_ros2_nav_path(mission, site), indent=2))
    else:
        print(json.dumps(export_geojson(site, mission), indent=2))
    return 0


def _cmd_mcp(_: argparse.Namespace) -> int:
    from drone_ops.integrations.mcp_server import create_mcp_server

    settings = Settings.from_env()
    server = create_mcp_server(settings)
    server.run()
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="drone-ops",
        description="DroneOps X2 — Autonomous Drone Incident & Robotics CLI",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_serve = sub.add_parser("serve", help="Start FastAPI server and live dashboard")
    p_serve.add_argument("--host", default=None)
    p_serve.add_argument("--port", type=int, default=None)
    p_serve.add_argument("--reload", action="store_true")
    p_serve.set_defaults(func=_cmd_serve)

    p_demo = sub.add_parser("demo", help="Run end-to-end autonomous robotics & safety walkthrough")
    p_demo.set_defaults(func=_cmd_demo)

    p_frames = sub.add_parser("generate-frames", help="Regenerate sample EO/Thermal PNGs")
    p_frames.set_defaults(func=_cmd_generate_frames)

    p_audit = sub.add_parser("verify-audit", help="Verify chained SHA-256 mission audit ledger")
    p_audit.set_defaults(func=_cmd_verify_audit)

    p_exp = sub.add_parser("export-plan", help="Export mission route to QGC/MAVLink/GeoJSON/ROS2")
    p_exp.add_argument("mission_id")
    p_exp.add_argument("--format", choices=["qgc", "waypoints", "geojson", "ros2"], default="qgc")
    p_exp.set_defaults(func=_cmd_export_plan)

    p_mcp = sub.add_parser("mcp", help="Run read-only MCP 2.x stdio server")
    p_mcp.set_defaults(func=_cmd_mcp)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
