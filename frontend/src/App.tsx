import { useCallback, useEffect, useState } from "react";
import {
  ChevronRight,
  Clock,
  Cpu,
  Map as MapIcon,
  MapPin,
  Moon,
  OctagonAlert,
  RotateCcw,
  ShieldCheck,
  Sun,
  Sunset,
  X,
} from "lucide-react";
import { api } from "./api";
import { AuditView } from "./components/AuditView";
import {
  GuidedCard,
  type GuidedFlowState,
  type PendingCheckTarget,
} from "./components/GuidedCard";
import { HardwareView } from "./components/HardwareView";
import { SiteConfigView } from "./components/SiteConfigView";
import { SpatialAirspaceView } from "./components/SpatialAirspaceView";
import { humanScenario, humanVerdict } from "./humanize";
import type {
  AuditVerification,
  FleetConfig,
  FleetStatus,
  FlightPlan,
  LedgerEntry,
  MemoryEntry,
  MissionRecord,
  NoFlyZone,
  ScenarioDef,
  SiteProfile,
  SystemFsmStatus,
  TelemetrySnapshot,
} from "./types";

type ThemeMode = "light" | "dusk" | "dark";
type ModalSection = null | "history" | "sites" | "hardware" | "audit";

const THEME_CYCLE: ThemeMode[] = ["light", "dusk", "dark"];

function medianWind(samples: unknown, fallback: number): number {
  if (!Array.isArray(samples) || samples.length === 0) return fallback;
  const nums = samples.map(Number).filter((n) => !Number.isNaN(n)).sort((a, b) => a - b);
  if (nums.length === 0) return fallback;
  const mid = Math.floor(nums.length / 2);
  return nums.length % 2 === 1 ? nums[mid] : (nums[mid - 1] + nums[mid]) / 2;
}

export default function App() {
  const [theme, setTheme] = useState<ThemeMode>(() => {
    const saved = localStorage.getItem("droneops_theme");
    return saved === "dark" || saved === "dusk" ? saved : "light";
  });
  const [menuOpen, setMenuOpen] = useState(false);
  const [modalSection, setModalSection] = useState<ModalSection>(null);

  const [fleetStatus, setFleetStatus] = useState<FleetStatus | null>(null);
  const [sites, setSites] = useState<SiteProfile[]>([]);
  const [missions, setMissions] = useState<MissionRecord[]>([]);
  const [memories, setMemories] = useState<MemoryEntry[]>([]);
  const [vmsEvents, setVmsEvents] = useState<Array<Record<string, any>>>([]);
  const [ledgerEntries, setLedgerEntries] = useState<LedgerEntry[]>([]);
  const [systemFsm, setSystemFsm] = useState<SystemFsmStatus | null>(null);
  const [auditVerification, setAuditVerification] = useState<AuditVerification | null>(null);

  const [flowState, setFlowState] = useState<GuidedFlowState>("ready");
  const [pendingTarget, setPendingTarget] = useState<PendingCheckTarget | null>(null);
  const [activeMission, setActiveMission] = useState<MissionRecord | null>(null);
  const [liveTelemetry, setLiveTelemetry] = useState<TelemetrySnapshot | null>(null);
  const [previewPlan, setPreviewPlan] = useState<{
    lat: number;
    lon: number;
    flight_plan: FlightPlan;
    inside_perimeter: boolean;
  } | null>(null);

  const [busy, setBusy] = useState(false);
  const [toast, setToast] = useState<string | null>(null);
  const [errorMsg, setErrorMsg] = useState<string | null>(null);

  useEffect(() => {
    document.documentElement.dataset.theme = theme;
    localStorage.setItem("droneops_theme", theme);
  }, [theme]);

  const showToast = (msg: string) => {
    setToast(msg);
    setTimeout(() => {
      setToast((cur) => (cur === msg ? null : cur));
    }, 2600);
  };

  const refreshAll = useCallback(async () => {
    const [status, allSites, missionList, vms, ledger, fsm] = await Promise.all([
      api.getFleetStatus(),
      api.listSites(),
      api.listMissions(60),
      api.listVmsEvents(),
      api.listAuditLedger(80),
      api.getSystemFsm(),
    ]);
    const memList = await api.listMemory(status.active_site.site_id);
    setFleetStatus(status);
    setSites(allSites);
    setMissions(missionList);
    setMemories(memList);
    setVmsEvents(vms);
    setLedgerEntries(ledger);
    setSystemFsm(fsm);
  }, []);

  useEffect(() => {
    refreshAll().catch((err) => setErrorMsg(String(err)));
    api.verifyAudit().then(setAuditVerification).catch(() => {});
  }, [refreshAll]);

  useEffect(() => {
    const proto = window.location.protocol === "https:" ? "wss" : "ws";
    const wsUrl = `${proto}://${window.location.host}/ws/live`;
    let ws: WebSocket | null = null;
    let closed = false;

    const connect = () => {
      if (closed) return;
      ws = new WebSocket(wsUrl);
      ws.onmessage = (ev) => {
        try {
          const msg = JSON.parse(ev.data);
          if (msg.event === "telemetry_tick" && msg.telemetry) {
            setLiveTelemetry(msg.telemetry);
          } else if (
            msg.event === "mission_completed" ||
            msg.event === "approval_required"
          ) {
            setLiveTelemetry(null);
            if (msg.mission) {
              setActiveMission(msg.mission);
              setFlowState(msg.event === "approval_required" ? "flying" : "review");
            }
            refreshAll().catch(() => {});
          } else if (
            msg.event === "estop_changed" ||
            msg.event === "site_changed" ||
            msg.event === "fleet_updated" ||
            msg.event === "memory_added" ||
            msg.event === "memory_deleted" ||
            msg.event === "reset"
          ) {
            refreshAll().catch(() => {});
          }
        } catch {
          // ignore malformed frame
        }
      };
      ws.onclose = () => {
        if (!closed) setTimeout(connect, 2500);
      };
    };

    connect();
    return () => {
      closed = true;
      ws?.close();
    };
  }, [refreshAll]);

  const handleError = (err: unknown) => {
    setErrorMsg(err instanceof Error ? err.message : String(err));
  };

  if (!fleetStatus) {
    return (
      <div className="gmap-loading">
        <div className="panel" style={{ padding: 28, fontSize: 15 }}>
          {errorMsg ? `Unable to connect: ${errorMsg}` : "Opening site map..."}
        </div>
      </div>
    );
  }

  const activeSite = fleetStatus.active_site;
  const siteMissions = missions.filter((m) => m.site_id === activeSite.site_id);

  const resetToReady = () => {
    setPendingTarget(null);
    setPreviewPlan(null);
    setActiveMission(null);
    setLiveTelemetry(null);
    setFlowState("ready");
  };

  const handlePickScenario = async (sc: ScenarioDef) => {
    const alarm = sc.alarm as Record<string, any>;
    const d = sc.defaults as Record<string, any>;
    const lat = Number(alarm.lat ?? activeSite.dock_home.lat);
    const lon = Number(alarm.lon ?? activeSite.dock_home.lon);
    const windKmh = medianWind(d.wind_samples_kmh, Number(d.wind_kmh ?? 15));
    const batteryPct = Number(d.battery_pct ?? 84);
    const altM = Number(d.altitude_m ?? 34);
    const dockOnline = d.dock_online !== false;
    const copy = humanScenario(sc);

    try {
      const res = await api.planFlight({
        lat,
        lon,
        alt_m: altM,
        site_id: activeSite.site_id,
        wind_kmh: windKmh,
        battery_pct: batteryPct,
      });
      setActiveMission(null);
      setPreviewPlan({
        lat,
        lon,
        flight_plan: res.flight_plan,
        inside_perimeter: res.inside_perimeter,
      });
      setPendingTarget({
        kind: "scenario",
        title: copy.title,
        subtitle: copy.subtitle,
        scenario: sc,
        lat,
        lon,
        windKmh,
        batteryPct,
        dockOnline,
        insidePerimeter: res.inside_perimeter,
        flightPlan: res.flight_plan,
        energyBudget: res.energy_budget,
      });
      setFlowState("check");
    } catch (err) {
      handleError(err);
    }
  };

  const handleMapClick = async (lat: number, lon: number) => {
    try {
      const res = await api.planFlight({ lat, lon, site_id: activeSite.site_id });
      setActiveMission(null);
      setPreviewPlan({
        lat,
        lon,
        flight_plan: res.flight_plan,
        inside_perimeter: res.inside_perimeter,
      });
      setPendingTarget({
        kind: "map",
        title: "Selected map spot",
        subtitle: `Spot inside ${activeSite.name}`,
        lat,
        lon,
        windKmh: 15,
        batteryPct: 84,
        dockOnline: Boolean(fleetStatus.adapter_status.connected ?? true),
        insidePerimeter: res.inside_perimeter,
        flightPlan: res.flight_plan,
        energyBudget: res.energy_budget,
      });
      setFlowState("check");
    } catch (err) {
      handleError(err);
    }
  };

  const handleConfirmSend = async () => {
    if (!pendingTarget) return;
    setBusy(true);
    setFlowState("flying");
    try {
      const m =
        pendingTarget.kind === "scenario" && pendingTarget.scenario
          ? await api.runScenario(pendingTarget.scenario.scenario_id, activeSite.site_id)
          : await api.sendAlarm({
              site_id: activeSite.site_id,
              source: "operator-map-click",
              zone_id: "selected_spot",
              lat: pendingTarget.lat,
              lon: pendingTarget.lon,
              rule: "Check operator-selected spot for anything unusual",
              severity: "high",
            });
      setPreviewPlan(null);
      setPendingTarget(null);
      setActiveMission(m);
      setFlowState(m.final_verdict === "AWAITING_APPROVAL" ? "flying" : "review");
      await refreshAll();
    } catch (err) {
      handleError(err);
      setFlowState("check");
    } finally {
      setBusy(false);
    }
  };

  const themeLabel =
    theme === "light" ? "Daylight" : theme === "dusk" ? "Dusk" : "Night";

  return (
    <div className="gmap-shell">
      {/* Full-Screen Interactive Map Canvas */}
      <SpatialAirspaceView
        site={activeSite}
        activeMission={activeMission}
        liveTelemetry={liveTelemetry}
        memories={memories}
        previewPlan={previewPlan}
        fullScreen
        onMapClickCoordinate={handleMapClick}
        onDispatchCoordinate={handleMapClick}
      />

      {/* Top-Left Google Maps Floating Guide Card */}
      <GuidedCard
        sites={sites}
        activeSite={activeSite}
        fleetConfig={fleetStatus.config}
        adapterStatus={fleetStatus.adapter_status}
        flowState={flowState}
        pendingTarget={pendingTarget}
        activeMission={activeMission}
        liveTelemetry={liveTelemetry}
        busy={busy}
        onOpenMenu={() => setMenuOpen(true)}
        onSelectSite={async (siteId) => {
          try {
            const s = await api.activateSite(siteId);
            resetToReady();
            await refreshAll();
            showToast(`Switched to ${s.name}`);
          } catch (err) {
            handleError(err);
          }
        }}
        onPickScenario={handlePickScenario}
        onBackToReady={resetToReady}
        onConfirmSend={handleConfirmSend}
        onApproveLaunch={async (id) => {
          setBusy(true);
          try {
            const m = await api.approveMission(id);
            setActiveMission(m);
            setFlowState("review");
            await refreshAll();
          } catch (err) {
            handleError(err);
          } finally {
            setBusy(false);
          }
        }}
        onRejectLaunch={async (id) => {
          setBusy(true);
          try {
            const m = await api.rejectMission(id);
            setActiveMission(m);
            setFlowState("review");
            await refreshAll();
          } catch (err) {
            handleError(err);
          } finally {
            setBusy(false);
          }
        }}
        onPinNormal={async (missionId, note) => {
          await api.pinMemory({ mission_id: missionId, operator_note: note, ttl_hours: null });
          await refreshAll();
          showToast("Marked as normal — future false alarms silenced");
        }}
        onUploadPhoto={async (fd) => {
          const res = await api.uploadFrame(fd);
          setActiveMission(res.mission);
          setFlowState("review");
          await refreshAll();
          showToast("Photo checked");
        }}
      />

      {/* Minimal Top-Right Floating Safety & Display Controls */}
      <div className="gmap-top-right">
        <button
          type="button"
          className="gmap-float-btn"
          onClick={() =>
            setTheme((cur) => THEME_CYCLE[(THEME_CYCLE.indexOf(cur) + 1) % THEME_CYCLE.length])
          }
          aria-label={`Theme: ${themeLabel}`}
          title="Switch Daylight / Dusk / Night view"
        >
          {theme === "light" ? (
            <Sun size={15} />
          ) : theme === "dusk" ? (
            <Sunset size={15} />
          ) : (
            <Moon size={15} />
          )}
          {themeLabel}
        </button>

        {fleetStatus.config.estop_active ? (
          <button
            type="button"
            className="btn btn-success"
            onClick={async () => {
              await api.clearEstop();
              await refreshAll();
              showToast("Drone ready again");
            }}
          >
            Resume Drone
          </button>
        ) : (
          <button
            type="button"
            className="btn btn-estop"
            onClick={async () => {
              await api.triggerEstop("Operator Emergency Stop");
              await refreshAll();
              showToast("Emergency Stop engaged");
            }}
          >
            <OctagonAlert size={15} /> Stop Drone
          </button>
        )}
      </div>

      {/* Floating Error Notice if backend call fails */}
      {errorMsg && (
        <div className="gmap-error-toast">
          <span>{errorMsg}</span>
          <button type="button" className="btn btn-sm" onClick={() => setErrorMsg(null)}>
            Dismiss
          </button>
        </div>
      )}

      {/* Slide-Over Menu Drawer (☰) */}
      {menuOpen && (
        <div className="gdrawer-backdrop" onClick={() => setMenuOpen(false)}>
          <nav
            className="gdrawer"
            aria-label="Application Menu"
            onClick={(e) => e.stopPropagation()}
          >
            <div className="gdrawer-head">
              <div className="brand">
                <div className="brand-mark">X2</div>
                <div className="brand-title">DroneOps</div>
              </div>
              <button
                type="button"
                className="gcard-menu-btn"
                onClick={() => setMenuOpen(false)}
                aria-label="Close menu"
              >
                <X size={18} />
              </button>
            </div>

            <div className="gdrawer-items">
              <button
                type="button"
                className="gdrawer-item"
                onClick={() => {
                  setModalSection(null);
                  setMenuOpen(false);
                }}
              >
                <MapIcon size={17} /> <span>Map &amp; Alerts</span>
              </button>
              <button
                type="button"
                className="gdrawer-item"
                onClick={() => {
                  setModalSection("history");
                  setMenuOpen(false);
                }}
              >
                <Clock size={17} /> <span>Past Flights ({siteMissions.length})</span>
              </button>
              <button
                type="button"
                className="gdrawer-item"
                onClick={() => {
                  setModalSection("sites");
                  setMenuOpen(false);
                }}
              >
                <MapPin size={17} /> <span>Sites &amp; Off-Limits Areas</span>
              </button>
              <button
                type="button"
                className="gdrawer-item"
                onClick={() => {
                  setModalSection("hardware");
                  setMenuOpen(false);
                }}
              >
                <Cpu size={17} /> <span>Connect Real Drone</span>
              </button>
              <button
                type="button"
                className="gdrawer-item"
                onClick={() => {
                  setModalSection("audit");
                  setMenuOpen(false);
                }}
              >
                <ShieldCheck size={17} /> <span>Safety Records</span>
              </button>
            </div>

            <div className="gdrawer-footer">
              <label className="gdrawer-toggle">
                <input
                  type="checkbox"
                  checked={fleetStatus.config.autonomy_mode === "SUPERVISED"}
                  onChange={async (e) => {
                    const nextMode = e.target.checked ? "SUPERVISED" : "AUTONOMOUS";
                    await api.updateFleetConfig({ ...fleetStatus.config, autonomy_mode: nextMode });
                    await refreshAll();
                    showToast(
                      nextMode === "SUPERVISED"
                        ? "Will ask before takeoff"
                        : "Automatic takeoff enabled"
                    );
                  }}
                />
                <span>Ask me before takeoff</span>
              </label>

              <button
                type="button"
                className="gcard-link-btn"
                onClick={async () => {
                  await api.resetDemo();
                  resetToReady();
                  await refreshAll();
                  setAuditVerification(await api.verifyAudit());
                  setMenuOpen(false);
                  showToast("Demo data cleared");
                }}
              >
                <RotateCcw size={13} /> Reset demo data
              </button>
            </div>
          </nav>
        </div>
      )}

      {/* Modal Overlay for Secondary Menu Views */}
      {modalSection && (
        <div className="gmodal-backdrop" onClick={() => setModalSection(null)}>
          <div className="gmodal" onClick={(e) => e.stopPropagation()}>
            <div className="gmodal-head">
              <span style={{ fontWeight: 700, fontSize: 16 }}>
                {modalSection === "history"
                  ? `Past Flights · ${activeSite.name}`
                  : modalSection === "sites"
                  ? "Sites & Off-Limits Areas"
                  : modalSection === "hardware"
                  ? "Connect Real Drone & Camera"
                  : "Safety Records"}
              </span>
              <button
                type="button"
                className="gcard-menu-btn"
                onClick={() => setModalSection(null)}
                aria-label="Close"
              >
                <X size={18} />
              </button>
            </div>

            <div className="gmodal-body">
              {modalSection === "history" && (
                <div className="stack">
                  {siteMissions.length === 0 ? (
                    <div className="empty-state">No flights recorded yet for this site.</div>
                  ) : (
                    siteMissions.map((m) => {
                      const v = humanVerdict(m.final_verdict);
                      return (
                        <button
                          key={m.mission_id}
                          type="button"
                          className="galert-item"
                          onClick={() => {
                            setActiveMission(m);
                            setPreviewPlan(null);
                            setPendingTarget(null);
                            setFlowState("review");
                            setModalSection(null);
                          }}
                        >
                          <div style={{ textAlign: "left" }}>
                            <div className="galert-title">{v.label}</div>
                            <div className="galert-sub">
                              {m.alarm.zone_id.replace(/_/g, " ")} · {m.telemetry.battery_pct}% battery left
                            </div>
                          </div>
                          <ChevronRight size={17} color="var(--muted)" />
                        </button>
                      );
                    })
                  )}
                </div>
              )}

              {modalSection === "sites" && (
                <SiteConfigView
                  sites={sites}
                  activeSite={activeSite}
                  memories={memories}
                  onActivateSite={async (id) => {
                    const s = await api.activateSite(id);
                    resetToReady();
                    await refreshAll();
                    showToast(`Switched to ${s.name}`);
                  }}
                  onSaveSite={async (s) => {
                    await api.saveSite(s);
                    await refreshAll();
                    showToast("Site safety limits saved");
                  }}
                  onAddNfz={async (siteId, nfz: NoFlyZone) => {
                    await api.addNfz(siteId, nfz);
                    await refreshAll();
                    showToast("Off-limits area added");
                  }}
                  onRemoveNfz={async (siteId, nfzId) => {
                    await api.removeNfz(siteId, nfzId);
                    await refreshAll();
                    showToast("Off-limits area removed");
                  }}
                  onDeleteMemory={async (id) => {
                    await api.deleteMemory(id);
                    await refreshAll();
                    showToast("Normal spot removed");
                  }}
                />
              )}

              {modalSection === "hardware" && (
                <HardwareView
                  fleetStatus={fleetStatus}
                  vmsEvents={vmsEvents}
                  systemFsm={systemFsm}
                  onSaveConfig={async (cfg: FleetConfig) => {
                    await api.updateFleetConfig(cfg);
                    await refreshAll();
                    showToast("Drone connection saved");
                  }}
                />
              )}

              {modalSection === "audit" && (
                <AuditView
                  verification={auditVerification}
                  missions={missions}
                  ledgerEntries={ledgerEntries}
                  stats={fleetStatus.stats}
                  onVerifyNow={async () => {
                    const v = await api.verifyAudit();
                    setAuditVerification(v);
                    showToast(v.valid ? "Records verified intact" : "Record mismatch detected");
                  }}
                />
              )}
            </div>
          </div>
        </div>
      )}

      {toast && <div className="toast-pill">{toast}</div>}
    </div>
  );
}
