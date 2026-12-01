"""CLI entrypoint for Drone Incident Agent (`drone-ops`)."""

from __future__ import annotations

import argparse
import sys

import uvicorn

from drone_ops.agents.incident_agent import ask_log_debugger
from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.models import AlarmWebhook
from drone_ops.simulator.assets import ensure_sample_frames
from drone_ops.simulator.dock_sim import SCENARIOS
from drone_ops.storage import OpsStore


def _cmd_serve(args: argparse.Namespace) -> int:
    settings = Settings.from_env()
    host = args.host or settings.host
    port = args.port or settings.port
    print(f"Starting Drone Incident Agent (On-Prem X2) at http://{host}:{port}")
    print(f"VLM Provider: {settings.active_vlm_label} | Flink Target: {settings.flink_webhook_url}")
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
    store.clear_all()
    orch = MissionOrchestrator(store=store, settings=settings)

    print("=== FlytBase On-Prem X2: Shell Pernis Refinery 'Rounds by Exception' Demo ===\n")

    # 1. Crude Tank Farm West Breach -> Verified Incident
    m1 = orch.execute_alarm(AlarmWebhook(**SCENARIOS["tank_farm_intrusion"]["alarm"]))
    print(f"[1] {m1.mission_id} | Tank Farm Breach -> {m1.final_verdict} ({m1.total_latency_ms} ms)")
    print(f"    {m1.summary}")
    print(f"    SHA-256: {m1.audit_sha256[:24]}... | Flink HTTP {m1.flink_delivery.status_code}\n")

    # 2. Cracker Unit B Steam Vent (Run 1) -> Alerts first time
    m2 = orch.execute_alarm(AlarmWebhook(**SCENARIOS["steam_vent_false_positive"]["alarm"]))
    print(f"[2] {m2.mission_id} | Cracker Steam Vent Run #1 -> {m2.final_verdict}")
    print(f"    {m2.summary}")

    # Pin operator correction to GPS Spatial RAG memory
    mem = orch.memory.remember_false_positive(
        mission=m2,
        operator_note="Known scheduled steam pressure relief vent at Cracker Unit B",
    )
    print(f"    -> Operator pinned False Positive to GPS ({mem.lat}, {mem.lon}) as {mem.memory_id}\n")

    # 3. Cracker Unit B Steam Vent (Run 2) -> Suppressed automatically
    m3 = orch.execute_alarm(AlarmWebhook(**SCENARIOS["steam_vent_false_positive"]["alarm"]))
    print(f"[3] {m3.mission_id} | Cracker Steam Vent Run #2 -> {m3.final_verdict}")
    print(f"    {m3.summary}\n")

    # 4. Transient Coastal Spike Filtered vs. Sustained Rotterdam Gust Abort
    m_spike = orch.execute_alarm(
        AlarmWebhook(
            source="anemometer-dock-01",
            zone_id="south_jetty",
            lat=51.8842,
            lon=4.3522,
            rule="Inspect South Jetty after 1-sample 41.5 km/h eddy spike",
            wind_samples_kmh=[21.0, 41.5, 22.0],
        )
    )
    print(
        f"[4] {m_spike.mission_id} | Transient Wind Spike [21.0, 41.5, 22.0] -> "
        f"{m_spike.dispatch.reason_code} (median {m_spike.telemetry.wind_kmh} km/h -> {m_spike.final_verdict})"
    )

    m4 = orch.execute_alarm(AlarmWebhook(**SCENARIOS["rotterdam_wind_abort"]["alarm"]))
    print(f"[5] {m4.mission_id} | Sustained Coastal Gust -> {m4.final_verdict} [{m4.dispatch.reason_code}]")
    print(f"    {m4.summary}\n")

    # 6. Metallic Tank-Roof Glare Hold -> Refuses blind clearance
    m5 = orch.execute_alarm(AlarmWebhook(**SCENARIOS["metallic_glare_hold"]["alarm"]))
    print(f"[6] {m5.mission_id} | Tank-Roof Glare Hold -> {m5.final_verdict}")
    print(f"    {m5.summary}\n")

    # 7. Log Debugger Query
    diag = ask_log_debugger(
        question="Why did a mission abort and which alert was suppressed by memory?",
        store=store,
        settings=settings,
    )
    print(f"[7] Log Debugger ({diag.provider}, {diag.latency_ms} ms):")
    print(diag.answer)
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
        description="On-Prem X2 Alarm-to-Verified-Incident Drone Ops CLI",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_serve = sub.add_parser("serve", help="Start FastAPI server and live dashboard")
    p_serve.add_argument("--host", default=None)
    p_serve.add_argument("--port", type=int, default=None)
    p_serve.add_argument("--reload", action="store_true")
    p_serve.set_defaults(func=_cmd_serve)

    p_demo = sub.add_parser("demo", help="Run end-to-end 5-scenario terminal walkthrough")
    p_demo.set_defaults(func=_cmd_demo)

    p_frames = sub.add_parser("generate-frames", help="Regenerate sample aerial PNGs")
    p_frames.set_defaults(func=_cmd_generate_frames)

    p_mcp = sub.add_parser("mcp", help="Run read-only MCP 2.x stdio server")
    p_mcp.set_defaults(func=_cmd_mcp)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
