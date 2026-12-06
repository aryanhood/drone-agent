"""Core robotics & platform primitives: Deterministic FSM, Pub/Sub EventBus, RBAC & Metrics."""

from drone_ops.core.auth import MetricsRegistry, RbacGuard, parse_api_tokens
from drone_ops.core.event_bus import EventBus, EventEnvelope
from drone_ops.core.fsm import (
    ALLOWED_TRANSITIONS,
    AircraftFSM,
    FlightBusyError,
    IllegalStateTransitionError,
)

__all__ = [
    "ALLOWED_TRANSITIONS",
    "AircraftFSM",
    "EventBus",
    "EventEnvelope",
    "FlightBusyError",
    "IllegalStateTransitionError",
    "MetricsRegistry",
    "RbacGuard",
    "parse_api_tokens",
]
