import { useCallback, useEffect, useState } from "react";
import { RotateCcw } from "lucide-react";
import { api } from "./api";
import { AuditView } from "./components/AuditView";
import { HardwareView } from "./components/HardwareView";
import { MissionInspector } from "./components/MissionInspector";
import { OperationsDrawer } from "./components/OperationsDrawer";
import { SiteConfigView } from "./components/SiteConfigView";
import { SpatialAirspaceView } from "./components/SpatialAirspaceView";
import { TopBar, type AppView, type ThemeMode } from "./components/TopBar";
import type {
  AuditVerification,
  FleetConfig,
  FleetStatus,
  FlightPlan,
  LedgerEntry,
  MemoryEntry,
  MissionRecord,
  NoFlyZone,
  SiteProfile,
  SystemFsmStatus,
  TelemetrySnapshot,
} from "./types";

const THEME_CYCLE: ThemeMode[] = ["light", "dusk", "dark"];

export default function App() {
  const [view, setView] = useState<AppView>("ops");
  const [theme, setTheme] = useState<ThemeMode>(() => {
    const saved = localStorage.getItem("droneops_theme");
    return saved === "dark" || saved === "dusk" ? saved : "light";
  });
  const [fleetStatus, setFleetStatus] = useState<FleetStatus | null>(null);
  const [sites, setSites] = useState<SiteProfile[]>([]);
  const [missions, setMissions] = useState<MissionRecord[]>([]);
  const [memories, setMemories] = useState<MemoryEntry[]>([]);
  const [vmsEvents, setVmsEvents] = useState<Array<Record<string, any>>>([]);
  const [ledgerEntries, setLedgerEntries] = useState<LedgerEntry[]>([]);
  const [systemFsm, setSystemFsm] = useState<SystemFsmStatus | null>(null);
  const [activeMission, setActiveMission] = useState<MissionRecord | null>(null);
  const [liveTelemetry, setLiveTelemetry] = useState<TelemetrySnapshot | null>(null);
  const [previewPlan, setPreviewPlan] = useState<{
    lat: number;
    lon: number;
    flight_plan: FlightPlan;
    inside_perimeter: boolean;
  } | null>(null);
  const [auditVerification, setAuditVerification] = useState<AuditVerification | null>(null);
  const [wsConnected, setWsConnected] = useState(false);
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

  const refreshAll = useCallback(async (selectLatest = false) => {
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

    setActiveMission((prev) => {
      const siteList = missionList.filter((m) => m.site_id === status.active_site.site_id);
      if (selectLatest) return siteList[0] || missionList[0] || null;
      if (prev) {
        const found = missionList.find((m) => m.mission_id === prev.mission_id);
        if (found && found.site_id === status.active_site.site_id) return found;
      }
      return siteList[0] || null;
    });
  }, []);

  useEffect(() => {
    refreshAll(true).catch((err) => setErrorMsg(String(err)));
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
      ws.onopen = () => setWsConnected(true);
      ws.onclose = () => {
        setWsConnected(false);
        if (!closed) setTimeout(connect, 2500);
      };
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
            if (msg.mission) setActiveMission(msg.mission);
            refreshAll(false).catch(() => {});
          } else if (
            msg.event === "estop_changed" ||
            msg.event === "site_changed" ||
            msg.event === "fleet_updated" ||
            msg.event === "memory_added" ||
            msg.event === "memory_deleted" ||
            msg.event === "reset"
          ) {
            refreshAll(msg.event === "reset").catch(() => {});
          }
        } catch {
          // ignore malformed frame
        }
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
      <div className="page">
        <div className="panel" style={{ padding: 28, fontSize: 15 }}>
          {errorMsg ? `Unable to reach DroneOps backend: ${errorMsg}` : "Starting DroneOps X2 console..."}
        </div>
      </div>
    );
  }

  const activeSite = fleetStatus.active_site;
  const stats = fleetStatus.stats;
  const siteMissions = missions.filter((m) => m.site_id === activeSite.site_id);

  return (
    <div>
      <TopBar
        view={view}
        onViewChange={setView}
        sites={sites}
        activeSiteId={activeSite.site_id}
        onSelectSite={async (siteId) => {
          try {
            const s = await api.activateSite(siteId);
            setPreviewPlan(null);
            await refreshAll(false);
            showToast(`Switched to ${s.name}`);
          } catch (err) {
            handleError(err);
          }
        }}
        fleetConfig={fleetStatus.config}
        onAutonomyChange={async (mode) => {
          try {
            await api.updateFleetConfig({ ...fleetStatus.config, autonomy_mode: mode });
            await refreshAll(false);
            showToast(`Control mode: ${mode}`);
          } catch (err) {
            handleError(err);
          }
        }}
        theme={theme}
        onCycleTheme={() =>
          setTheme((cur) => THEME_CYCLE[(THEME_CYCLE.indexOf(cur) + 1) % THEME_CYCLE.length])
        }
        onTriggerEstop={async () => {
          await api.triggerEstop("Operator Emergency Stop");
          await refreshAll(false);
          showToast("E-STOP Engaged");
        }}
        onClearEstop={async () => {
          await api.clearEstop();
          await refreshAll(false);
          showToast("E-STOP Cleared");
        }}
      />

      <main className="page">
        {errorMsg && (
          <div
            className="card"
            style={{
              borderColor: "var(--danger)",
              background: "var(--danger-soft)",
              marginBottom: 14,
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
            }}
          >
            <span style={{ color: "var(--danger-text)", fontWeight: 500 }}>{errorMsg}</span>
            <button type="button" className="btn btn-sm" onClick={() => setErrorMsg(null)}>
              Dismiss
            </button>
          </div>
        )}

        <section className="summary-strip" aria-label="Operational Summary">
          <div className="summary-metrics">
            <span className="status-live-pill">
              <span className={`dot ${wsConnected ? "" : "warn"}`} />
              {fleetStatus.config.drone_adapter === "digital_twin"
                ? "Digital Twin"
                : fleetStatus.config.drone_adapter.toUpperCase()}{" "}
              · FSM {systemFsm?.fsm.state ?? "DOCKED"}
            </span>
            <span className="summary-stat">
              Missions <strong>{stats.total_missions ?? 0}</strong>
            </span>
            <span className="summary-stat">
              Hazards <strong style={{ color: "var(--coral-text)" }}>{stats.verified_incidents ?? 0}</strong>
            </span>
            <span className="summary-stat">
              Safe Detours <strong style={{ color: "var(--accent-text)" }}>{stats.nfz_detours ?? 0}</strong>
            </span>
            <span className="summary-stat">
              Auto-Recovered <strong>{stats.auto_recoveries ?? 0}</strong>
            </span>
            <span className="summary-stat">
              Silenced / Stopped{" "}
              <strong style={{ color: "var(--success-text)" }}>
                {(stats.suppressed_false_positives ?? 0) + (stats.aborted_preflight ?? 0)}
              </strong>
            </span>
          </div>

          <div style={{ display: "flex", gap: 8 }}>
            <a className="btn btn-sm" href="/docs" target="_blank" rel="noreferrer">
              API Docs
            </a>
            <a className="btn btn-sm" href="/metrics" target="_blank" rel="noreferrer">
              Metrics
            </a>
            <button
              type="button"
              className="btn btn-sm"
              onClick={async () => {
                await api.resetDemo();
                setActiveMission(null);
                setPreviewPlan(null);
                await refreshAll(false);
                setAuditVerification(await api.verifyAudit());
                showToast("Mission log cleared");
              }}
            >
              <RotateCcw size={13} /> Reset Demo
            </button>
          </div>
        </section>

        {view === "ops" && (
          <section className="ops-grid">
            <div className="ops-left">
              <SpatialAirspaceView
                site={activeSite}
                activeMission={activeMission}
                liveTelemetry={liveTelemetry}
                memories={memories}
                previewPlan={previewPlan}
                onMapClickCoordinate={async (lat, lon) => {
                  try {
                    const res = await api.planFlight({ lat, lon, site_id: activeSite.site_id });
                    setPreviewPlan({
                      lat,
                      lon,
                      flight_plan: res.flight_plan,
                      inside_perimeter: res.inside_perimeter,
                    });
                  } catch (err) {
                    handleError(err);
                  }
                }}
                onDispatchCoordinate={async (lat, lon) => {
                  setBusy(true);
                  try {
                    const m = await api.sendAlarm({
                      site_id: activeSite.site_id,
                      source: "tactical-map-dispatch",
                      zone_id: "map_pin_target",
                      lat,
                      lon,
                      rule: "Inspect operator-selected GPS coordinate for anomalies",
                      severity: "high",
                    });
                    setPreviewPlan(null);
                    setActiveMission(m);
                    await refreshAll(false);
                  } catch (err) {
                    handleError(err);
                  } finally {
                    setBusy(false);
                  }
                }}
              />

              <MissionInspector
                mission={activeMission}
                liveTelemetry={liveTelemetry}
                liveVideoUrl={fleetStatus.config.live_video_url}
                onApprove={async (id) => {
                  setBusy(true);
                  try {
                    const m = await api.approveMission(id);
                    setActiveMission(m);
                    await refreshAll(false);
                    showToast("Launch approved & completed");
                  } catch (err) {
                    handleError(err);
                  } finally {
                    setBusy(false);
                  }
                }}
                onReject={async (id) => {
                  const m = await api.rejectMission(id);
                  setActiveMission(m);
                  await refreshAll(false);
                  showToast("Launch cancelled");
                }}
                onPinMemory={async (missionId, note, ttl) => {
                  await api.pinMemory({
                    mission_id: missionId,
                    operator_note: note,
                    ttl_hours: ttl,
                  });
                  await refreshAll(false);
                  showToast("Pinned to GPS memory — future alerts silenced");
                }}
              />
            </div>

            <OperationsDrawer
              site={activeSite}
              missions={siteMissions}
              activeMission={activeMission}
              busy={busy}
              onRunScenario={async (scenarioId) => {
                setBusy(true);
                setPreviewPlan(null);
                try {
                  const m = await api.runScenario(scenarioId, activeSite.site_id);
                  setActiveMission(m);
                  await refreshAll(false);
                } catch (err) {
                  handleError(err);
                } finally {
                  setBusy(false);
                }
              }}
              onSelectMission={(m) => {
                setPreviewPlan(null);
                setActiveMission(m);
              }}
              onSelectMissionById={(mid) => {
                const found = missions.find((x) => x.mission_id === mid);
                if (found) {
                  setPreviewPlan(null);
                  setActiveMission(found);
                }
              }}
              onSendCustomAlarm={async (payload) => {
                setBusy(true);
                setPreviewPlan(null);
                try {
                  const m = await api.sendAlarm(payload);
                  setActiveMission(m);
                  await refreshAll(false);
                } catch (err) {
                  handleError(err);
                } finally {
                  setBusy(false);
                }
              }}
              onUploadFrame={async (fd) => {
                const res = await api.uploadFrame(fd);
                setActiveMission(res.mission);
                await refreshAll(false);
                showToast("Uploaded frame inspected");
              }}
              onAskDebugger={(q) => api.askDebugger(q)}
            />
          </section>
        )}

        {view === "sites" && (
          <SiteConfigView
            sites={sites}
            activeSite={activeSite}
            memories={memories}
            onActivateSite={async (id) => {
              const s = await api.activateSite(id);
              await refreshAll(false);
              showToast(`Activated ${s.name}`);
            }}
            onSaveSite={async (s) => {
              await api.saveSite(s);
              await refreshAll(false);
              showToast("Site safety settings saved");
            }}
            onAddNfz={async (siteId, nfz: NoFlyZone) => {
              await api.addNfz(siteId, nfz);
              await refreshAll(false);
              showToast("No-Fly Zone added");
            }}
            onRemoveNfz={async (siteId, nfzId) => {
              await api.removeNfz(siteId, nfzId);
              await refreshAll(false);
              showToast("No-Fly Zone removed");
            }}
            onDeleteMemory={async (id) => {
              await api.deleteMemory(id);
              await refreshAll(false);
              showToast("Silenced pin removed");
            }}
          />
        )}

        {view === "hardware" && (
          <HardwareView
            fleetStatus={fleetStatus}
            vmsEvents={vmsEvents}
            systemFsm={systemFsm}
            onSaveConfig={async (cfg: FleetConfig) => {
              await api.updateFleetConfig(cfg);
              await refreshAll(false);
              showToast("Hardware adapter settings saved");
            }}
          />
        )}

        {view === "audit" && (
          <AuditView
            verification={auditVerification}
            missions={missions}
            ledgerEntries={ledgerEntries}
            stats={stats}
            onVerifyNow={async () => {
              const v = await api.verifyAudit();
              setAuditVerification(v);
              showToast(v.valid ? "Audit chain verified intact" : "Audit tamper detected");
            }}
          />
        )}
      </main>

      {toast && <div className="toast-pill">{toast}</div>}
    </div>
  );
}
