"""Lightweight LLM token & approximate cost logger (never logs API keys)."""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass, field
from threading import Lock
from typing import Any

_LOGGER = logging.getLogger("skycrew.llm_usage")

# Approximate public Gemini Flash-Lite pricing (USD per 1M tokens).
# Free-tier API keys are billed $0.00 by Google; this tracks estimated paid-tier equivalent.
_DEFAULT_INPUT_PER_M_USD = 0.10
_DEFAULT_OUTPUT_PER_M_USD = 0.40


def estimate_cost_usd(input_tokens: int | None, output_tokens: int | None) -> float:
    in_tok = max(0, int(input_tokens or 0))
    out_tok = max(0, int(output_tokens or 0))
    cost = (in_tok / 1_000_000.0) * _DEFAULT_INPUT_PER_M_USD + (
        out_tok / 1_000_000.0
    ) * _DEFAULT_OUTPUT_PER_M_USD
    return round(cost, 8)


@dataclass
class TokenCostTracker:
    """Thread-safe in-memory accumulator of LLM/VLM token usage."""

    requests: int = 0
    input_tokens: int = 0
    output_tokens: int = 0
    estimated_usd: float = 0.0
    _lock: Lock = field(default_factory=Lock, repr=False)

    def record(
        self,
        *,
        component: str,
        model: str,
        input_tokens: int | None,
        output_tokens: int | None,
        latency_ms: float,
    ) -> dict[str, Any]:
        in_tok = int(input_tokens or 0)
        out_tok = int(output_tokens or 0)
        cost = estimate_cost_usd(in_tok, out_tok)
        with self._lock:
            self.requests += 1
            self.input_tokens += in_tok
            self.output_tokens += out_tok
            self.estimated_usd = round(self.estimated_usd + cost, 8)
        payload = {
            "event": "llm_usage",
            "component": component,
            "model": model,
            "input_tokens": in_tok,
            "output_tokens": out_tok,
            "latency_ms": round(latency_ms, 2),
            "estimated_usd": cost,
        }
        _LOGGER.info(json.dumps(payload))
        return payload

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "llm_requests": self.requests,
                "total_input_tokens": self.input_tokens,
                "total_output_tokens": self.output_tokens,
                "estimated_usd": round(self.estimated_usd, 6),
                "pricing_note": "Estimated at $0.10/1M in, $0.40/1M out (free-tier accounts billed $0.00).",
            }


GLOBAL_COST_TRACKER = TokenCostTracker()


def log_llm_usage(
    *,
    component: str,
    model: str,
    input_tokens: int | None,
    output_tokens: int | None,
    latency_ms: float,
) -> dict[str, Any]:
    """Record and log structured token/cost telemetry to the global tracker."""
    return GLOBAL_COST_TRACKER.record(
        component=component,
        model=model,
        input_tokens=input_tokens,
        output_tokens=output_tokens,
        latency_ms=latency_ms,
    )
