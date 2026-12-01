"""Orchestrator wiring Dispatch -> Perception+RAG -> Incident into an executable StateGraph."""

from __future__ import annotations

from drone_ops.agents.dispatch_agent import run_dispatch_agent
from drone_ops.agents.graph import MissionState, StateGraph
from drone_ops.agents.incident_agent import build_incident_agent
from drone_ops.agents.perception_agent import build_perception_agent
from drone_ops.config import Settings
from drone_ops.integrations.flinks import FlinkDispatcher
from drone_ops.memory.spatial_rag import SpatialRAGMemory
from drone_ops.models import AlarmWebhook, MissionRecord
from drone_ops.observability import TraceRecorder
from drone_ops.storage import OpsStore


class MissionOrchestrator:
    """Runs inbound alarms through the 3-agent FlytBase On-Prem X2 graph."""

    def __init__(self, store: OpsStore, settings: Settings) -> None:
        self.store = store
        self.settings = settings
        self.memory = SpatialRAGMemory(store=store, settings=settings)
        self.flinks = FlinkDispatcher(store=store, settings=settings)

        graph = StateGraph()
        graph.set_entry_point("dispatch_agent")
        graph.add_node("dispatch_agent", run_dispatch_agent)
        graph.add_node("perception_agent", build_perception_agent(self.memory))
        graph.add_node("incident_agent", build_incident_agent(self.store, self.flinks))
        graph.add_conditional_edges(
            "dispatch_agent",
            lambda s: "perception_agent" if (s.dispatch and s.dispatch.go) else "incident_agent",
        )
        graph.add_edge("perception_agent", "incident_agent")
        self.graph = graph

    def execute_alarm(self, alarm: AlarmWebhook) -> MissionRecord:
        state = MissionState(
            alarm=alarm,
            settings=self.settings,
            recorder=TraceRecorder(),
        )
        final_state = self.graph.run(state)
        assert final_state.record is not None
        return final_state.record
