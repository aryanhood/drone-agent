"""Bounded load test for SkyCrew FastAPI service (/health and /sops/query).

Measures real p50, p95, p99 latency, RPS, error rate, and server RSS RAM.
Caps /sops/query to 30 requests by default to respect Gemini free-tier limits.
"""

from __future__ import annotations

import argparse
import json
import os
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import httpx

_SAMPLE_QUERIES = [
    "What is the maximum AGL altitude ceiling for SkyCrew?",
    "What sustained wind speed aborts drone dispatch?",
    "How many seconds of lost C2 link trigger automatic Return-to-Launch?",
    "Which five conditions trigger HIGH_RISK human-in-the-loop approval?",
    "What is the minimum horizontal standoff around refinery flare stacks?",
]


def _percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return round(sorted_vals[0], 2)
    idx = (pct / 100.0) * (len(sorted_vals) - 1)
    lo = int(idx)
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return round(sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac, 2)


def _run_batch(
    *,
    name: str,
    total_requests: int,
    concurrency: int,
    delay_s: float,
    fn,
) -> dict[str, Any]:
    latencies: list[float] = []
    ok = 0
    errors: list[str] = []
    t_wall0 = time.perf_counter()

    with ThreadPoolExecutor(max_workers=concurrency) as pool:
        futures = []
        for idx in range(total_requests):
            futures.append(pool.submit(fn, idx))
            if delay_s > 0:
                time.sleep(delay_s)
        for fut in as_completed(futures):
            status_code, lat_ms, err = fut.result()
            latencies.append(lat_ms)
            if 200 <= status_code < 300 and err is None:
                ok += 1
            else:
                errors.append(f"HTTP {status_code}: {err}")

    wall_s = max(time.perf_counter() - t_wall0, 1e-6)
    lat_sorted = sorted(latencies)
    return {
        "endpoint": name,
        "requests": total_requests,
        "concurrency": concurrency,
        "ok": ok,
        "errors": len(errors),
        "error_rate_pct": round((len(errors) / total_requests) * 100.0, 2) if total_requests else 0.0,
        "wall_seconds": round(wall_s, 2),
        "rps": round(total_requests / wall_s, 2),
        "p50_ms": _percentile(lat_sorted, 50.0),
        "p95_ms": _percentile(lat_sorted, 95.0),
        "p99_ms": _percentile(lat_sorted, 99.0),
        "sample_errors": errors[:3],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Run bounded SkyCrew API load test.")
    parser.add_argument("--base-url", default="http://127.0.0.1:8000")
    parser.add_argument("--api-key", default=None)
    parser.add_argument("--health-requests", type=int, default=100)
    parser.add_argument("--health-concurrency", type=int, default=10)
    parser.add_argument("--sop-requests", type=int, default=30)
    parser.add_argument("--sop-concurrency", type=int, default=2)
    parser.add_argument("--sop-delay-s", type=float, default=1.5)
    parser.add_argument("--output", type=Path, default=Path("data/load_test_results.json"))
    args = parser.parse_args()

    api_key = (args.api_key or os.getenv("SKYCREW_API_KEY", "")).strip()
    if not api_key:
        raise SystemExit("ERROR: pass --api-key or set SKYCREW_API_KEY (never sent empty).")

    base = args.base_url.rstrip("/")

    def _hit_health(_: int) -> tuple[int, float, str | None]:
        t0 = time.perf_counter()
        try:
            r = httpx.get(f"{base}/health", timeout=15.0)
            return r.status_code, (time.perf_counter() - t0) * 1000.0, None if r.is_success else r.text
        except Exception as exc:
            return 0, (time.perf_counter() - t0) * 1000.0, str(exc)

    def _hit_sop(idx: int) -> tuple[int, float, str | None]:
        q = _SAMPLE_QUERIES[idx % len(_SAMPLE_QUERIES)]
        t0 = time.perf_counter()
        try:
            r = httpx.post(
                f"{base}/sops/query",
                headers={"X-API-Key": api_key},
                json={"query": q, "top_k": 5},
                timeout=60.0,
            )
            return r.status_code, (time.perf_counter() - t0) * 1000.0, None if r.is_success else r.text
        except Exception as exc:
            return 0, (time.perf_counter() - t0) * 1000.0, str(exc)

    health_stats = _run_batch(
        name="GET /health",
        total_requests=args.health_requests,
        concurrency=args.health_concurrency,
        delay_s=0.0,
        fn=_hit_health,
    )
    sop_stats = _run_batch(
        name="POST /sops/query",
        total_requests=args.sop_requests,
        concurrency=args.sop_concurrency,
        delay_s=args.sop_delay_s,
        fn=_hit_sop,
    )

    server_health = httpx.get(f"{base}/health", timeout=10.0).json()
    server_metrics = httpx.get(
        f"{base}/metrics", headers={"X-API-Key": api_key}, timeout=10.0
    ).json()

    report = {
        "base_url": base,
        "health_load": health_stats,
        "sop_query_load": sop_stats,
        "server_health": server_health,
        "server_metrics": server_metrics,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if health_stats["errors"] == 0 and sop_stats["errors"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
