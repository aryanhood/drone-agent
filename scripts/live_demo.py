"""Interactive HTTPS demo runner for SkyCrew on AWS."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import httpx
from dotenv import dotenv_values

DEFAULT_PROMPT = "Fly a 1-waypoint inspection 30m north at 85m altitude and return home."


def _poll(client: httpx.Client, url: str, headers: dict[str, str], targets: set[str], delay: float) -> dict:
    for _ in range(120):
        time.sleep(delay)
        data = client.get(url, headers=headers, timeout=15.0).raise_for_status().json()
        if data["status"] in targets:
            return data
    raise SystemExit(f"Timed out waiting for status in {targets}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Run an interactive SkyCrew mission over HTTPS.")
    ap.add_argument("url", help="Base HTTPS URL (e.g. https://xxxx.execute-api.ap-south-1.amazonaws.com)")
    ap.add_argument("prompt", nargs="?", default=DEFAULT_PROMPT, help="Plain-English mission instruction")
    args = ap.parse_args()

    api_key = (dotenv_values(Path(".env")).get("SKYCREW_API_KEY") or "").strip()
    if not api_key:
        raise SystemExit("ERROR: SKYCREW_API_KEY is missing in .env")
    base, headers = args.url.rstrip("/"), {"X-API-Key": api_key}

    with httpx.Client() as client:
        start = client.post(f"{base}/missions", headers=headers, json={"instruction": args.prompt}, timeout=20.0)
        start.raise_for_status()
        mid = start.json()["mission_id"]
        print(f"Mission started: {mid}")
        res = _poll(client, f"{base}/missions/{mid}", headers, {"AWAITING_APPROVAL", "COMPLETED", "BLOCKED_BY_SAFETY", "FAILED"}, 2.0)

        plan, safety = res.get("plan") or {}, res.get("safety") or {}
        print(f"Waypoints ({len(plan.get('waypoints', []))}): {plan.get('waypoints')}")
        print(f"SOP Citations: {plan.get('sop_citations')}")
        print(f"Safety Verdict: risk={safety.get('risk_level')} approved={safety.get('approved_to_fly')} reasons={safety.get('high_risk_reasons') or safety.get('blocking_reasons')}")

        if res["status"] == "AWAITING_APPROVAL":
            ans = input("Approve flight? [y/N]: ").strip().lower()
            client.post(f"{base}/missions/{mid}/decision", headers=headers, json={"approved": ans in ("y", "yes")}, timeout=15.0).raise_for_status()
            res = _poll(client, f"{base}/missions/{mid}", headers, {"COMPLETED", "REJECTED_HITL", "AUTO_RTH_TRIGGERED", "FAILED"}, 3.0)

        print(f"Final Status: {res['status']} | LangSmith Trace ID: {res.get('langsmith_run_id')}")
        if res.get("flight_log"):
            fl = res["flight_log"]
            print(f"Flight Log: status={fl.get('status')} max_alt={fl.get('max_alt_m')}m battery={fl.get('start_battery_pct')}%->{fl.get('end_battery_pct')}%")
            for ev in fl.get("events", []):
                print(f"  - {ev['stage']}: {ev['detail']} {ev.get('data')}")
        if res.get("error"):
            print(f"Error: {res['error']}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
