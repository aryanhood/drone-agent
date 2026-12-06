"""Unit tests for the 4-agent LangGraph StateGraph (Planner -> Safety -> HITL -> Executor -> Perception)."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

from langchain_core.messages import AIMessage
from langgraph.types import Command
from PIL import Image

from skycrew.agents.perception import PerceptionAgent
from skycrew.agents.planner import PlannerAgent
from skycrew.graph import build_mission_graph
from skycrew.models import AirspaceConfig, GeofencePolygon, GeoPoint, TelemetryState, Waypoint


class _FakeRagStore:
    def __init__(self) -> None:
        self.memories: list[tuple[str, str]] = []

    def search_sops(self, query: str, top_k: int = 4):
        return [
            SimpleNamespace(
                source_id="SOP-001",
                title="Max AGL Ceiling",
                text="Standard cap is 120m; 80m-120m triggers HIGH_RISK.",
            )
        ]

    def search_mission_memory(self, query: str, top_k: int = 3):
        return []

    def save_mission_memory(self, mission_id: str, summary: str, metadata=None) -> str:
        self.memories.append((mission_id, summary))
        return mission_id


class _FakeToolCallingLlm:
    def __init__(self, alt_m: float, north_m: float = 35.0) -> None:
        self.alt_m = alt_m
        self.north_m = north_m
        self.turn = 0

    def invoke(self, messages):
        self.turn += 1
        if self.turn == 1:
            return AIMessage(
                content="",
                tool_calls=[
                    {"id": "c1", "name": "search_sops", "args": {"query": "altitude ceiling"}},
                    {"id": "c2", "name": "recall_mission_memory", "args": {"query": "north yard"}},
                ],
            )
        if self.turn == 2:
            wps = f'[{{"north_m": {self.north_m}, "east_m": 0, "alt_m": {self.alt_m}, "speed_mps": 6, "action": "INSPECT"}}]'
            return AIMessage(
                content="",
                tool_calls=[
                    {
                        "id": "c3",
                        "name": "propose_mission_plan",
                        "args": {
                            "waypoints_json": wps,
                            "sop_citations": ["SOP-001"],
                            "rationale": "Checked SOP-001.",
                        },
                    }
                ],
            )
        return AIMessage(content="Done.")


class _FakeGraphFlightClient:
    def __init__(self) -> None:
        self.address = "udpout://test:14580"
        self.armed_called = False
        self._poll = 0
        self._armed = False
        self._landed = "ON_GROUND"

    def connect(self, timeout_s: float = 30.0) -> None:
        return None

    def get_home(self) -> GeoPoint:
        return GeoPoint(lat=47.3977, lon=8.5456)

    def read_telemetry(self) -> TelemetryState:
        self._poll += 1
        if self._poll >= 4:
            self._armed = False
            self._landed = "ON_GROUND"
        return TelemetryState(
            position=GeoPoint(lat=47.3978, lon=8.5456),
            alt_m=0.0 if not self._armed else 20.0,
            battery_pct=88.0,
            wind_mps=3.0,
            gps_fix=True,
            link_ok=True,
            armed=self._armed,
        )

    def arm(self) -> None:
        self.armed_called = True
        self._armed = True

    def takeoff(self, alt_m: float, timeout_s: float = 45.0) -> None:
        self._landed = "IN_AIR"

    def upload_and_start_mission(self, waypoints: list[Waypoint]) -> None:
        return None

    def mission_progress(self) -> tuple[int, int]:
        return (1, 1)

    def is_mission_finished(self) -> bool:
        return True

    def return_to_launch(self) -> None:
        self._armed = False
        self._landed = "ON_GROUND"

    def landed_state(self) -> str:
        return self._landed

    def flight_mode(self) -> str:
        return "HOLD"

    def close(self) -> None:
        return None


class _FakeVisionCaller:
    def __init__(self) -> None:
        self.calls = 0

    def inspect_bytes(self, image_bytes: bytes, mime_type: str = "image/jpeg"):
        self.calls += 1
        return (
            '{"people_count": 2, "vehicle_count": 4, "two_wheeler_count": 0, '
            '"total_objects": 6, "lighting": "bright", '
            '"scene_summary": "Normal yard traffic.", '
            '"anomaly_detected": false, "recommended_action": "CONTINUE"}',
            100,
            40,
        )


def _airspace() -> AirspaceConfig:
    return AirspaceConfig(
        site_name="Test Yard",
        home=GeoPoint(lat=47.3977, lon=8.5456),
        boundary=GeofencePolygon(
            name="Yard",
            vertices=[
                GeoPoint(lat=47.3950, lon=8.5420),
                GeoPoint(lat=47.3950, lon=8.5495),
                GeoPoint(lat=47.4005, lon=8.5495),
                GeoPoint(lat=47.4005, lon=8.5420),
            ],
        ),
        no_fly_zones=[],
    )


def _preflight() -> TelemetryState:
    return TelemetryState(
        position=GeoPoint(lat=47.3977, lon=8.5456),
        alt_m=0.0,
        battery_pct=90.0,
        wind_mps=3.0,
        gps_fix=True,
        link_ok=True,
    )


def _sample_img(tmp_path: Path) -> str:
    p = tmp_path / "img.jpg"
    Image.new("RGB", (64, 64), color=(100, 100, 100)).save(p, format="JPEG")
    return str(p)


def test_graph_low_risk_runs_all_4_agents_and_saves_memory(tmp_path: Path) -> None:
    store = _FakeRagStore()
    planner = PlannerAgent(store=store, llm_with_tools=_FakeToolCallingLlm(alt_m=35.0))  # type: ignore[arg-type]
    client = _FakeGraphFlightClient()
    vision = _FakeVisionCaller()
    perception = PerceptionAgent(vision_caller=vision, store=store)  # type: ignore[arg-type]

    graph = build_mission_graph(
        planner_agent=planner,
        flight_client=client,
        perception_agent=perception,
        poll_interval_s=0.0,
        log_dir=tmp_path / "logs",
    )
    out = graph.invoke(
        {
            "mission_id": "g-low",
            "instruction": "Inspect yard at 35m",
            "image_path": _sample_img(tmp_path),
            "airspace": _airspace(),
            "preflight": _preflight(),
        },
        config={"configurable": {"thread_id": "g-low"}},
    )
    assert out["status"] == "COMPLETED"
    assert client.armed_called is True
    assert vision.calls == 1
    assert len(store.memories) == 1
    assert store.memories[0][0] == "g-low"


def test_graph_blocked_stops_at_safety(tmp_path: Path) -> None:
    store = _FakeRagStore()
    planner = PlannerAgent(store=store, llm_with_tools=_FakeToolCallingLlm(alt_m=150.0))  # type: ignore[arg-type]
    client = _FakeGraphFlightClient()
    vision = _FakeVisionCaller()
    perception = PerceptionAgent(vision_caller=vision, store=store)  # type: ignore[arg-type]

    graph = build_mission_graph(
        planner_agent=planner,
        flight_client=client,
        perception_agent=perception,
        poll_interval_s=0.0,
        log_dir=tmp_path / "logs",
    )
    out = graph.invoke(
        {
            "mission_id": "g-blk",
            "instruction": "Fly at 150m",
            "image_path": _sample_img(tmp_path),
            "airspace": _airspace(),
            "preflight": _preflight(),
        },
        config={"configurable": {"thread_id": "g-blk"}},
    )
    assert out["status"] == "BLOCKED_BY_SAFETY"
    assert client.armed_called is False
    assert vision.calls == 0
    assert store.memories == []


def test_graph_high_risk_hitl_reject_and_approve(tmp_path: Path) -> None:
    for decision, expected_status, expect_armed, expect_mem in (
        (False, "REJECTED_HITL", False, 0),
        (True, "COMPLETED", True, 1),
    ):
        store = _FakeRagStore()
        planner = PlannerAgent(store=store, llm_with_tools=_FakeToolCallingLlm(alt_m=90.0))  # type: ignore[arg-type]
        client = _FakeGraphFlightClient()
        vision = _FakeVisionCaller()
        perception = PerceptionAgent(vision_caller=vision, store=store)  # type: ignore[arg-type]

        graph = build_mission_graph(
            planner_agent=planner,
            flight_client=client,
            perception_agent=perception,
            poll_interval_s=0.0,
            log_dir=tmp_path / "logs",
        )
        tid = f"g-hr-{decision}"
        cfg = {"configurable": {"thread_id": tid}}
        paused = graph.invoke(
            {
                "mission_id": tid,
                "instruction": "Inspect yard at 90m",
                "image_path": _sample_img(tmp_path),
                "airspace": _airspace(),
                "preflight": _preflight(),
            },
            config=cfg,
        )
        assert "__interrupt__" in paused
        resumed = graph.invoke(Command(resume=decision), config=cfg)
        assert resumed["status"] == expected_status
        assert client.armed_called is expect_armed
        assert len(store.memories) == expect_mem
