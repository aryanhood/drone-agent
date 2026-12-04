"""Orchestrator wiring Sites, HAL Adapters, Closed-Loop Agents, Supervised HITL, E-STOP & Audit."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
from typing import Any, Literal

from drone_ops.adapters.base import DroneAdapter
from drone_ops.adapters.camera import CameraManager, extract_exif_gps
from drone_ops.adapters.digital_twin import DigitalTwinAdapter
from drone_ops.adapters.http_companion import HttpCompanionAdapter
from drone_ops.adapters.mavlink_adapter import MavlinkAdapter
from drone_ops.adapters.ros2_adapter import Ros2BridgeAdapter
from drone_ops.agents.dispatch_agent import build_dispatch_agent
from drone_ops.agents.graph import MissionState, StateGraph
from drone_ops.agents.incident_agent import (
    append_ledger_block,
    build_incident_agent,
    compute_audit_sha256,
    verify_mission_chain,
)
from drone_ops.agents.perception_agent import build_perception_agent
from drone_ops.config import Settings
from drone_ops.core.event_bus import EventBus
from drone_ops.core.fsm import AircraftFSM
from drone_ops.flight.airspace import point_in_polygon
from drone_ops.flight.physics import compute_energy_budget
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.integrations.flinks import FlinkDispatcher
from drone_ops.memory.spatial_rag import SpatialRAGMemory
from drone_ops.models import (
    AlarmWebhook,
    AuditEvent,
    AuditVerification,
    DispatchDecision,
    FleetConfig,
    FleetStatus,
    GeoPoint,
    MissionRecord,
    SiteProfile,
)
from drone_ops.observability import TraceRecorder
from drone_ops.perception.quality_gate import evaluate_perception_quality
from drone_ops.perception.vlm_engine import inspect_aerial_frame
from drone_ops.sites.presets import build_default_sites
from drone_ops.storage import OpsStore


class MissionOrchestrator:
    """Production orchestrator managing multi-site ops, hardware adapters, E-STOP, and agent graph."""

    def __init__(self, store: OpsStore, settings: Settings) -> None:
        self.store = store
        self.settings = settings
        self.memory = SpatialRAGMemory(store=store, settings=settings)
        self.flinks = FlinkDispatcher(store=store, settings=settings)
        self.camera = CameraManager(settings=settings)
        self.event_bus = EventBus()

        self._seed_sites()
        self._fleet_config = self._load_or_init_fleet_config()
        self.fsm = AircraftFSM(
            initial_state="DOCKED",
            estop_active=self._fleet_config.estop_active,
        )
        self._adapter: DroneAdapter = self._build_adapter(self._fleet_config)

        graph = StateGraph()
        graph.set_entry_point("dispatch_agent")
        graph.add_node("dispatch_agent", build_dispatch_agent(self.get_adapter))
        graph.add_node(
            "perception_agent",
            build_perception_agent(self.memory, self.get_adapter, self.camera),
        )
        graph.add_node("incident_agent", build_incident_agent(self.store, self.flinks))
        graph.add_conditional_edges(
            "dispatch_agent",
            lambda s: (
                "perception_agent"
                if (s.dispatch and s.dispatch.go and s.final_verdict != "AWAITING_APPROVAL")
                else "incident_agent"
            ),
        )
        graph.add_edge("perception_agent", "incident_agent")
        self.graph = graph

    def _seed_sites(self) -> None:
        existing = {s.site_id: s for s in self.store.list_sites()}
        if not existing:
            for site in build_default_sites():
                self.store.save_site(site)
            return

        for default_site in build_default_sites():
            cur = existing.get(default_site.site_id)
            if cur is None:
                continue
            cur_ids = {sc.scenario_id for sc in cur.scenarios}
            missing = [sc for sc in default_site.scenarios if sc.scenario_id not in cur_ids]
            updates: dict[str, Any] = {}
            if missing:
                updates["scenarios"] = cur.scenarios + missing
            if cur.airframe.model_name == "DJI Matrice 3TD (EO+IR)":
                updates["airframe"] = default_site.airframe
            if updates:
                self.store.save_site(cur.model_copy(update=updates))

    def _load_or_init_fleet_config(self) -> FleetConfig:
        saved = self.store.get_fleet_config()
        if saved:
            return saved
        cfg = FleetConfig(
            active_site_id="rotterdam_refinery",
            drone_adapter=self.settings.drone_adapter if self.settings.drone_adapter in ("digital_twin", "mavlink", "ros2_bridge", "http_companion") else "digital_twin",  # type: ignore[arg-type]
            autonomy_mode=self.settings.autonomy_mode if self.settings.autonomy_mode in ("AUTONOMOUS", "SUPERVISED", "MANUAL_STANDBY") else "AUTONOMOUS",  # type: ignore[arg-type]
            mavlink_uri=self.settings.mavlink_uri,
            mavlink_signing_secret=self.settings.mavlink_signing_secret,
            ros2_bridge_url=self.settings.ros2_bridge_url,
            companion_url=self.settings.companion_url,
            camera_snapshot_url=self.settings.camera_snapshot_url,
            live_video_url=self.settings.live_video_url,
            estop_active=False,
        )
        self.store.save_fleet_config(cfg)
        return cfg

    def _build_adapter(self, cfg: FleetConfig) -> DroneAdapter:
        if cfg.drone_adapter == "mavlink":
            return MavlinkAdapter(
                uri=cfg.mavlink_uri,
                signing_secret=cfg.mavlink_signing_secret,
                start_listener=True,
            )
        if cfg.drone_adapter == "ros2_bridge":
            return Ros2BridgeAdapter(bridge_url=cfg.ros2_bridge_url, start_client=True)
        if cfg.drone_adapter == "http_companion":
            return HttpCompanionAdapter(
                base_url=cfg.companion_url,
                secret=self.settings.companion_secret,
            )
        return DigitalTwinAdapter(playback_tick_ms=self.settings.playback_tick_ms)

    def get_adapter(self) -> DroneAdapter:
        return self._adapter

    def get_fleet_config(self) -> FleetConfig:
        return self._fleet_config

    def get_active_site(self, site_id: str | None = None) -> SiteProfile:
        target_id = site_id or self._fleet_config.active_site_id
        site = self.store.get_site(target_id)
        if site:
            return site
        sites = self.store.list_sites()
        if not sites:
            self._seed_sites()
            sites = self.store.list_sites()
        return sites[0]

    def update_fleet_config(self, new_cfg: FleetConfig) -> FleetConfig:
        old = self._fleet_config
        adapter_changed = (
            old.drone_adapter != new_cfg.drone_adapter
            or old.mavlink_uri != new_cfg.mavlink_uri
            or old.mavlink_signing_secret != new_cfg.mavlink_signing_secret
            or old.ros2_bridge_url != new_cfg.ros2_bridge_url
            or old.companion_url != new_cfg.companion_url
        )
        if adapter_changed:
            if isinstance(self._adapter, (MavlinkAdapter, Ros2BridgeAdapter)):
                self._adapter.close()
            self._adapter = self._build_adapter(new_cfg)
        self.settings.camera_snapshot_url = new_cfg.camera_snapshot_url
        self.settings.live_video_url = new_cfg.live_video_url
        self._fleet_config = new_cfg
        self.store.save_fleet_config(new_cfg)
        self.store.log_audit_event(
            AuditEvent(event_type="fleet_config_updated", details=new_cfg.model_dump())
        )
        self.event_bus.publish("fleet.updated", {"config": new_cfg.model_dump()})
        return new_cfg

    def activate_site(self, site_id: str) -> SiteProfile:
        site = self.store.get_site(site_id)
        if not site:
            raise KeyError(f"Unknown site '{site_id}'")
        self._fleet_config = self._fleet_config.model_copy(update={"active_site_id": site_id})
        self.store.save_fleet_config(self._fleet_config)
        self.event_bus.publish("site.changed", {"site": site.model_dump()})
        return site

    def get_fleet_status(self) -> FleetStatus:
        return FleetStatus(
            config=self._fleet_config,
            adapter_status=self._adapter.get_status(),
            active_site=self.get_active_site(),
            vlm_provider=self.settings.active_vlm_label,
            stats=self.store.get_stats(),
        )

    def trigger_estop(self, reason: str = "Operator Emergency Stop") -> dict[str, Any]:
        adapter_resp = self._adapter.emergency_stop()
        self.fsm.engage_estop(reason=reason)
        self._fleet_config = self._fleet_config.model_copy(
            update={"estop_active": True, "estop_reason": reason}
        )
        self.store.save_fleet_config(self._fleet_config)
        self.store.log_audit_event(
            AuditEvent(event_type="estop_triggered", details={"reason": reason, **adapter_resp})
        )
        append_ledger_block(
            store=self.store,
            entry_type="ESTOP_TRIGGERED",
            actor="operator",
            payload={"reason": reason, **adapter_resp},
        )
        self.event_bus.publish("safety.estop", {"estop_active": True, "reason": reason})
        return {"estop_active": True, "reason": reason, "adapter": adapter_resp}

    def clear_estop(self) -> dict[str, Any]:
        self._adapter.clear_emergency_stop()
        self.fsm.clear_estop()
        self._fleet_config = self._fleet_config.model_copy(
            update={"estop_active": False, "estop_reason": None}
        )
        self.store.save_fleet_config(self._fleet_config)
        self.store.log_audit_event(AuditEvent(event_type="estop_cleared", details={}))
        append_ledger_block(
            store=self.store,
            entry_type="ESTOP_CLEARED",
            actor="operator",
            payload={"cleared": True},
        )
        self.event_bus.publish("safety.estop", {"estop_active": False})
        return {"estop_active": False}

    def plan_flight_dry_run(
        self,
        lat: float,
        lon: float,
        alt_m: float = 34.0,
        site_id: str | None = None,
        wind_kmh: float = 15.0,
        battery_pct: float = 82.0,
    ) -> dict[str, Any]:
        site = self.get_active_site(site_id)
        plan = plan_collision_free_route(
            origin=site.dock_home,
            target=GeoPoint(lat=lat, lon=lon),
            inspection_alt_m=alt_m,
            perimeter=site.perimeter,
            nfzs=site.no_fly_zones,
            cruise_speed_mps=site.airframe.cruise_speed_mps,
            max_overflight_alt_m=site.safety.max_inspection_alt_m,
        )
        energy = compute_energy_budget(
            flight_plan=plan,
            start_battery_pct=battery_pct,
            wind_kmh=wind_kmh,
            inspection_alt_m=alt_m,
            hover_seconds=25.0,
            airframe=site.airframe,
            reserve_required_pct=site.safety.reserve_landing_battery_pct,
        )
        return {
            "site_id": site.site_id,
            "inside_perimeter": point_in_polygon(lat, lon, site.perimeter),
            "flight_plan": plan.model_dump(),
            "energy_budget": energy.model_dump(),
        }

    def _dispatch_emit(
        self,
        on_event: Callable[[dict[str, Any]], None] | None,
        mission_id: str,
    ) -> Callable[[dict[str, Any]], None]:
        def _emit(payload: dict[str, Any]) -> None:
            evt_type = payload.get("event", "")
            if evt_type == "telemetry_tick" and "telemetry" in payload:
                self.event_bus.publish("telemetry.frame", payload)
            elif evt_type == "recovery_step":
                self.event_bus.publish("perception.recovery", payload)
            else:
                self.event_bus.publish("mission.state", {"mission_id": mission_id, **payload})
            if on_event is not None:
                on_event(payload)

        return _emit

    def execute_alarm(
        self,
        alarm: AlarmWebhook,
        on_event: Callable[[dict[str, Any]], None] | None = None,
    ) -> MissionRecord:
        if alarm.idempotency_key:
            existing_dup = self.store.get_mission_by_idempotency_key(alarm.idempotency_key)
            if existing_dup is not None:
                return existing_dup

        site = self.get_active_site(alarm.site_id)
        mode = self._fleet_config.autonomy_mode
        approval = "PENDING" if mode == "SUPERVISED" else "AUTO"
        state = MissionState(
            alarm=alarm,
            site=site,
            settings=self.settings,
            recorder=TraceRecorder(),
            adapter_name=self._adapter.name,
            autonomy_mode=mode,
            approval_status=approval,
            estop_active=self._fleet_config.estop_active,
            prev_audit_sha256="PENDING" if approval == "PENDING" else self.store.get_latest_audit_hash(),
            on_event=self._dispatch_emit(on_event, "pending"),
        )
        state.on_event = self._dispatch_emit(on_event, state.mission_id)

        self.fsm.acquire_mission_slot(state.mission_id)
        try:
            if not self.fsm.estop_active:
                self.fsm.transition("PREFLIGHT", mission_id=state.mission_id, reason="Inbound alarm preflight")
            state.emit("mission_started", {"site_id": site.site_id, "zone_id": alarm.zone_id})
            final_state = self.graph.run(state)
            assert final_state.record is not None
            self.event_bus.publish(
                "audit.entry",
                {
                    "mission_id": final_state.record.mission_id,
                    "final_verdict": final_state.record.final_verdict,
                    "audit_sha256": final_state.record.audit_sha256,
                },
            )
            return final_state.record
        finally:
            self.fsm.reset_to_docked(reason="Alarm execution complete")
            self.fsm.release_mission_slot(state.mission_id)

    def approve_mission(
        self,
        mission_id: str,
        on_event: Callable[[dict[str, Any]], None] | None = None,
    ) -> MissionRecord:
        existing = self.store.get_mission(mission_id)
        if not existing:
            raise KeyError(f"Mission '{mission_id}' not found")
        if existing.final_verdict != "AWAITING_APPROVAL":
            raise ValueError(f"Mission '{mission_id}' is not awaiting approval")

        site = self.get_active_site(existing.site_id)
        state = MissionState(
            mission_id=existing.mission_id,
            created_at=existing.created_at,
            alarm=existing.alarm,
            site=site,
            settings=self.settings,
            recorder=TraceRecorder(),
            adapter_name=self._adapter.name,
            autonomy_mode="SUPERVISED",
            approval_status="APPROVED",
            estop_active=self._fleet_config.estop_active,
            prev_audit_sha256=self.store.get_latest_audit_hash(),
            on_event=self._dispatch_emit(on_event, existing.mission_id),
        )
        state.recorder.add_step(
            agent="operator_hitl",
            action="approve_launch",
            status="ok",
            latency_ms=0.1,
            inputs={"mission_id": mission_id},
            outputs={"approval_status": "APPROVED"},
        )
        self.fsm.acquire_mission_slot(mission_id)
        try:
            if not self.fsm.estop_active:
                self.fsm.transition("PREFLIGHT", mission_id=mission_id, reason="Operator approved launch")
            final_state = self.graph.run(state)
            assert final_state.record is not None
            self.store.log_audit_event(
                AuditEvent(event_type="mission_approved", details={"mission_id": mission_id})
            )
            self.event_bus.publish(
                "audit.entry",
                {
                    "mission_id": final_state.record.mission_id,
                    "final_verdict": final_state.record.final_verdict,
                    "audit_sha256": final_state.record.audit_sha256,
                },
            )
            return final_state.record
        finally:
            self.fsm.reset_to_docked(reason="Approved mission complete")
            self.fsm.release_mission_slot(mission_id)

    def reject_mission(self, mission_id: str, reason: str = "Rejected by operator") -> MissionRecord:
        existing = self.store.get_mission(mission_id)
        if not existing:
            raise KeyError(f"Mission '{mission_id}' not found")
        if existing.final_verdict != "AWAITING_APPROVAL":
            raise ValueError(f"Mission '{mission_id}' is not awaiting approval")

        site = self.get_active_site(existing.site_id)
        state = MissionState(
            mission_id=existing.mission_id,
            created_at=existing.created_at,
            alarm=existing.alarm,
            site=site,
            settings=self.settings,
            recorder=TraceRecorder(),
            adapter_name=self._adapter.name,
            autonomy_mode="SUPERVISED",
            approval_status="REJECTED",
            estop_active=self._fleet_config.estop_active,
            prev_audit_sha256=self.store.get_latest_audit_hash(),
        )
        self.fsm.acquire_mission_slot(mission_id)
        try:
            if not self.fsm.estop_active:
                self.fsm.transition("PREFLIGHT", mission_id=mission_id, reason="Operator rejected launch")
            final_state = self.graph.run(state)
            assert final_state.record is not None
            self.store.log_audit_event(
                AuditEvent(event_type="mission_rejected", details={"mission_id": mission_id, "reason": reason})
            )
            return final_state.record
        finally:
            self.fsm.reset_to_docked(reason="Rejected mission closed")
            self.fsm.release_mission_slot(mission_id)

    def inspect_uploaded_frame(
        self,
        image_bytes: bytes,
        filename: str,
        rule: str,
        zone_id: str = "uploaded_inspection",
        lat: float | None = None,
        lon: float | None = None,
        alt_m: float | None = None,
        severity: Literal["low", "medium", "high", "critical"] = "high",
        camera_mode: Literal["eo", "thermal"] = "eo",
        site_id: str | None = None,
    ) -> dict[str, Any]:
        """Inspect a real uploaded drone photo with EXIF GPS extraction through the full AI & Memory pipeline."""
        site = self.get_active_site(site_id)
        exif_lat, exif_lon, exif_alt = extract_exif_gps(image_bytes)
        final_lat = lat if lat is not None else (exif_lat if exif_lat is not None else site.dock_home.lat)
        final_lon = lon if lon is not None else (exif_lon if exif_lon is not None else site.dock_home.lon)
        final_alt = alt_m if alt_m is not None else (exif_alt if exif_alt is not None else 35.0)

        safe_name = Path(filename).name or "upload.jpg"
        saved_path = self.settings.uploads_dir / safe_name
        saved_path.parent.mkdir(parents=True, exist_ok=True)
        saved_path.write_bytes(image_bytes)

        alarm = AlarmWebhook(
            site_id=site.site_id,
            source="operator-upload",
            zone_id=zone_id,
            lat=final_lat,
            lon=final_lon,
            rule=rule,
            severity=severity,
            camera_mode=camera_mode,
            altitude_m_override=final_alt,
        )
        rec = TraceRecorder()
        preflight = self._adapter.read_preflight_telemetry(site, alarm).model_copy(
            update={
                "state": "INSPECTING",
                "lat": final_lat,
                "lon": final_lon,
                "altitude_m": final_alt,
                "camera_mode": camera_mode,
            }
        )
        with rec.span("perception_agent", "extract_exif_and_ingest", {"filename": safe_name}) as span:
            span["outputs"] = {
                "exif_gps_found": exif_lat is not None and exif_lon is not None,
                "lat": final_lat,
                "lon": final_lon,
                "alt_m": final_alt,
            }

        with rec.span("perception_agent", "perception_awareness_gate") as span:
            quality = evaluate_perception_quality(saved_path, preflight, site)
            span["outputs"] = quality.model_dump()
            if not quality.passed:
                span["status"] = "hold"

        state = MissionState(
            alarm=alarm,
            site=site,
            settings=self.settings,
            recorder=rec,
            adapter_name="uploaded-image",
            autonomy_mode=self._fleet_config.autonomy_mode,
            approval_status="AUTO",
            prev_audit_sha256=self.store.get_latest_audit_hash(),
            preflight=preflight,
            telemetry=preflight,
            telemetry_history=[preflight],
            dispatch=DispatchDecision(
                go=True,
                reason_code="UPLOAD_INSPECTION",
                summary=f"Manual aerial image inspection ({safe_name}) at ({final_lat:.5f}, {final_lon:.5f}).",
                checks=[],
            ),
        )

        if not quality.passed:
            from drone_ops.models import VisionResult

            state.vision = VisionResult(
                provider="perception-awareness-gate",
                detected=False,
                label="unreliable_visibility",
                confidence=0.0,
                summary=quality.hold_reason or "Perception hold triggered.",
                bbox=None,
                camera_mode=camera_mode,
                quality=quality,
                frame_name=f"/uploads/{safe_name}",
                frame_source="operator_upload",
            )
            state.final_verdict = "PERCEPTION_HOLD"
            state.summary = quality.hold_reason or "Perception hold triggered."
        else:
            with rec.span("perception_agent", "vlm_inspect_frame", {"frame": safe_name}) as span:
                vision, _ = inspect_aerial_frame(saved_path, rule, quality, self.settings, camera_mode)
                vision = vision.model_copy(
                    update={"frame_name": f"/uploads/{safe_name}", "frame_source": "operator_upload"}
                )
                state.vision = vision
                span["outputs"] = {"provider": vision.provider, "detected": vision.detected, "label": vision.label}

            if not vision.detected:
                state.final_verdict = "ALL_CLEAR"
                state.summary = vision.summary
            else:
                match = self.memory.query(
                    site_id=site.site_id,
                    lat=final_lat,
                    lon=final_lon,
                    zone_id=zone_id,
                    label=vision.label,
                    description=vision.summary,
                    severity=severity,
                )
                state.memory_match = match
                if match:
                    state.final_verdict = "SUPPRESSED_FALSE_POSITIVE"
                    state.summary = f"Suppressed via Spatial Memory [{match.memory_id}]: \"{match.operator_note}\""
                else:
                    state.final_verdict = "VERIFIED_INCIDENT"
                    state.summary = f"Verified {vision.label} (conf {vision.confidence:.2f}): {vision.summary}"

        state.audit_sha256 = compute_audit_sha256(state)
        incident_node = build_incident_agent(self.store, self.flinks)
        final_state = incident_node(state)
        assert final_state.record is not None
        return {
            "exif_gps": {"lat": exif_lat, "lon": exif_lon, "alt_m": exif_alt},
            "mission": final_state.record.model_dump(),
        }

    def verify_audit_chain(self) -> AuditVerification:
        return verify_mission_chain(self.store)
