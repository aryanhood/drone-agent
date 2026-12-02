"""Optional enterprise RBAC bearer/API-key guard and Prometheus metrics exporter."""

from __future__ import annotations

import hmac
from typing import Literal

from fastapi import HTTPException, Request

Role = Literal["viewer", "operator", "admin"]
ROLE_RANK: dict[str, int] = {"viewer": 1, "operator": 2, "admin": 3}


def parse_api_tokens(raw: str) -> dict[str, Role]:
    """Parse `token1:admin,token2:operator,token3:viewer` into a verified lookup table."""
    mapping: dict[str, Role] = {}
    for item in (raw or "").split(","):
        part = item.strip()
        if not part:
            continue
        if ":" in part:
            token, role = part.split(":", 1)
            tok = token.strip()
            r = role.strip().lower()
            if tok and r in ROLE_RANK:
                mapping[tok] = r  # type: ignore[assignment]
        else:
            mapping[part] = "admin"
    return mapping


class RbacGuard:
    """Enforces role-based authorization when `AUTH_ENABLED=true` (zero-friction when false)."""

    def __init__(self, enabled: bool = False, raw_tokens: str = "") -> None:
        self.enabled = enabled
        self.tokens = parse_api_tokens(raw_tokens)

    def authenticate(self, request: Request, min_role: Role = "viewer") -> tuple[str, Role]:
        if not self.enabled:
            return "local-operator", "admin"

        auth_hdr = request.headers.get("Authorization", "").strip()
        api_key = request.headers.get("X-API-Key", "").strip()
        token = ""
        if auth_hdr.lower().startswith("bearer "):
            token = auth_hdr[7:].strip()
        elif api_key:
            token = api_key

        if not token:
            raise HTTPException(status_code=401, detail="Missing Bearer token or X-API-Key")

        matched_role: Role | None = None
        for known_tok, role in self.tokens.items():
            if hmac.compare_digest(token, known_tok):
                matched_role = role
                break

        if matched_role is None:
            raise HTTPException(status_code=401, detail="Invalid API token")

        if ROLE_RANK[matched_role] < ROLE_RANK[min_role]:
            raise HTTPException(
                status_code=403,
                detail=f"Role '{matched_role}' lacks required permission '{min_role}'",
            )
        return f"token:{matched_role}", matched_role


class MetricsRegistry:
    """Renders live Prometheus text exposition metrics from persisted store & FSM state."""

    @staticmethod
    def render_prometheus(
        stats: dict[str, int],
        fsm_snapshot: dict[str, object],
        ledger_count: int,
        event_bus_stats: dict[str, object],
    ) -> str:
        verdicts = {
            "VERIFIED_INCIDENT": stats.get("verified_incidents", 0),
            "SUPPRESSED_FALSE_POSITIVE": stats.get("suppressed_false_positives", 0),
            "PERCEPTION_HOLD": stats.get("perception_holds", 0),
            "ABORTED_PREFLIGHT": stats.get("aborted_preflight", 0),
            "AWAITING_APPROVAL": stats.get("awaiting_approval", 0),
            "REJECTED_BY_OPERATOR": stats.get("rejected_by_operator", 0),
            "ESTOP_ABORTED": stats.get("estop_aborted", 0),
            "ALL_CLEAR": stats.get("all_clear", 0),
        }
        lines = [
            "# HELP droneops_missions_total Total autonomous drone missions partitioned by final verdict.",
            "# TYPE droneops_missions_total counter",
        ]
        for verdict, count in verdicts.items():
            lines.append(f'droneops_missions_total{{verdict="{verdict}"}} {int(count)}')

        lines.extend(
            [
                "# HELP droneops_nfz_detours_total Total missions requiring A* No-Fly Zone collision-free detour.",
                "# TYPE droneops_nfz_detours_total counter",
                f"droneops_nfz_detours_total {int(stats.get('nfz_detours', 0))}",
                "# HELP droneops_auto_recoveries_total Total closed-loop autonomous perception recoveries.",
                "# TYPE droneops_auto_recoveries_total counter",
                f"droneops_auto_recoveries_total {int(stats.get('auto_recoveries', 0))}",
                "# HELP droneops_spatial_memories_total Active geo-tagged spatial-temporal false-positive pins.",
                "# TYPE droneops_spatial_memories_total gauge",
                f"droneops_spatial_memories_total {int(stats.get('spatial_memories', 0))}",
                "# HELP droneops_vms_deliveries_total Total outbound signed Flinks/VMS webhook deliveries.",
                "# TYPE droneops_vms_deliveries_total counter",
                f"droneops_vms_deliveries_total {int(stats.get('vms_deliveries', 0))}",
                "# HELP droneops_audit_ledger_entries_total Immutable append-only audit ledger blocks.",
                "# TYPE droneops_audit_ledger_entries_total counter",
                f"droneops_audit_ledger_entries_total {int(ledger_count)}",
                "# HELP droneops_estop_active Whether hardware/software Emergency Stop is currently latched (1=active, 0=clear).",
                "# TYPE droneops_estop_active gauge",
                f"droneops_estop_active {1 if fsm_snapshot.get('estop_active') else 0}",
                "# HELP droneops_fsm_transitions_total Total deterministic aircraft FSM transitions.",
                "# TYPE droneops_fsm_transitions_total counter",
                f"droneops_fsm_transitions_total {int(fsm_snapshot.get('transition_count', 0))}",
                "# HELP droneops_eventbus_messages_total Total internal ROS-style pub/sub EventBus messages.",
                "# TYPE droneops_eventbus_messages_total counter",
                f"droneops_eventbus_messages_total {int(event_bus_stats.get('total_published', 0))}",
            ]
        )
        return "\n".join(lines) + "\n"
