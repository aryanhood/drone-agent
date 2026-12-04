import { useEffect, useState } from "react";
import {
  AlertTriangle,
  ArrowLeft,
  Check,
  CheckCircle2,
  ChevronRight,
  Menu,
  Navigation,
  ShieldAlert,
  Sparkles,
  X,
  XCircle,
} from "lucide-react";
import { humanFinding, humanReason, humanScenario, humanVerdict, shortObjectTag } from "../humanize";
import type {
  EnergyBudget,
  FleetConfig,
  FlightPlan,
  MissionRecord,
  ScenarioDef,
  SiteProfile,
  TelemetrySnapshot,
} from "../types";

export type GuidedFlowState = "ready" | "check" | "flying" | "review";

export interface PendingCheckTarget {
  kind: "scenario" | "map";
  title: string;
  subtitle: string;
  scenario?: ScenarioDef;
  lat: number;
  lon: number;
  windKmh: number;
  batteryPct: number;
  dockOnline: boolean;
  insidePerimeter: boolean;
  flightPlan: FlightPlan | null;
  energyBudget: EnergyBudget | null;
}

interface GuidedCardProps {
  sites: SiteProfile[];
  activeSite: SiteProfile;
  fleetConfig: FleetConfig;
  adapterStatus: Record<string, unknown>;
  flowState: GuidedFlowState;
  pendingTarget: PendingCheckTarget | null;
  activeMission: MissionRecord | null;
  liveTelemetry: TelemetrySnapshot | null;
  busy: boolean;
  onOpenMenu: () => void;
  onSelectSite: (siteId: string) => void;
  onPickScenario: (sc: ScenarioDef) => void;
  onBackToReady: () => void;
  onConfirmSend: () => void;
  onApproveLaunch: (missionId: string) => void;
  onRejectLaunch: (missionId: string) => void;
  onPinNormal: (missionId: string, note: string) => Promise<void>;
}

function activeFlightStepIndex(tel: TelemetrySnapshot | null, awaiting: boolean): number {
  if (awaiting) return -1;
  const s = tel?.state ?? "LAUNCHING";
  if (s === "PREFLIGHT" || s === "LAUNCHING" || s === "DOCKED") return 0;
  if (s === "TRANSIT") return 1;
  if (s === "INSPECTING" || s === "REPOSITIONING") return 2;
  if (s === "RTH" || s === "LANDED") return 3;
  return 1;
}

export function GuidedCard({
  sites,
  activeSite,
  fleetConfig,
  adapterStatus,
  flowState,
  pendingTarget,
  activeMission,
  liveTelemetry,
  busy,
  onOpenMenu,
  onSelectSite,
  onPickScenario,
  onBackToReady,
  onConfirmSend,
  onApproveLaunch,
  onRejectLaunch,
  onPinNormal,
}: GuidedCardProps) {
  const [showFirstShot, setShowFirstShot] = useState(false);
  const [showLiveFeed, setShowLiveFeed] = useState(false);
  const [markingNormal, setMarkingNormal] = useState(false);
  const [normalNote, setNormalNote] = useState("");
  const [savingNormal, setSavingNormal] = useState(false);

  useEffect(() => {
    setShowFirstShot(false);
    setShowLiveFeed(false);
    setMarkingNormal(false);
    if (activeMission) {
      setNormalNote(`Routine activity near ${activeMission.alarm.zone_id.replace(/_/g, " ")}`);
    }
  }, [activeMission?.mission_id]);

  const connected = Boolean(adapterStatus.connected ?? true);
  const currentTel = liveTelemetry ?? activeMission?.telemetry ?? null;
  const estopActive = fleetConfig.estop_active;

  let statusDotClass = "gcard-dot-ready";
  let statusText = "Ready in dock";
  if (estopActive) {
    statusDotClass = "gcard-dot-red";
    statusText = "Drone stopped";
  } else if (!connected && fleetConfig.drone_adapter !== "digital_twin") {
    statusDotClass = "gcard-dot-red";
    statusText = "Drone offline";
  } else if (flowState === "flying") {
    statusDotClass = activeMission?.final_verdict === "AWAITING_APPROVAL" ? "gcard-dot-amber" : "gcard-dot-blue";
    statusText =
      activeMission?.final_verdict === "AWAITING_APPROVAL" ? "Waiting for your go-ahead" : "Drone is flying";
  }

  const batteryNow = currentTel ? Math.round(currentTel.battery_pct) : 84;
  const windNow = currentTel ? currentTel.wind_kmh : 14;
  const windDesc = windNow >= 30 ? "Windy" : windNow >= 20 ? "Breezy" : "Wind calm";

  const avoidingSnap =
    activeMission?.telemetry_history?.find(
      (snap) => snap.perception_envelope?.status === "AVOIDING",
    ) ?? null;
  const activeEnvelope =
    liveTelemetry?.perception_envelope ??
    avoidingSnap?.perception_envelope ??
    currentTel?.perception_envelope ??
    null;

  // Review state helpers
  const activeVision =
    showFirstShot && activeMission?.initial_vision ? activeMission.initial_vision : activeMission?.vision;
  const frameSrc = activeVision
    ? activeVision.frame_name.startsWith("/")
      ? activeVision.frame_name
      : `/frames/${encodeURIComponent(activeVision.frame_name)}`
    : null;
  const verdictMeta = activeMission ? humanVerdict(activeMission.final_verdict) : null;
  const reviewSentence = activeMission
    ? activeMission.final_verdict === "ABORTED_PREFLIGHT"
      ? humanReason(activeMission.dispatch.reason_code, activeMission.summary)
      : activeMission.final_verdict === "SUPPRESSED_FALSE_POSITIVE"
      ? "Matches a spot you previously marked as normal — no alarm raised."
      : activeMission.final_verdict === "PERCEPTION_HOLD"
      ? verdictMeta?.hint || activeMission.summary
      : humanFinding(activeMission.vision, activeMission.summary)
    : "";

  // Check state preflight evaluation
  const checkWeatherOk = pendingTarget ? pendingTarget.windKmh <= activeSite.safety.max_wind_kmh : true;
  const checkBatteryOk = pendingTarget
    ? pendingTarget.batteryPct >= activeSite.safety.min_launch_battery_pct &&
      (pendingTarget.energyBudget ? pendingTarget.energyBudget.safe : true)
    : true;
  const checkPathOk = pendingTarget
    ? pendingTarget.insidePerimeter && Boolean(pendingTarget.flightPlan?.valid)
    : true;
  const checkDockOk = pendingTarget ? pendingTarget.dockOnline && !estopActive : !estopActive;
  const checkReadyToSend = checkWeatherOk && checkBatteryOk && checkPathOk && checkDockOk;

  const estFlightSec = pendingTarget?.energyBudget
    ? Math.max(25, Math.round(pendingTarget.energyBudget.estimated_flight_time_s))
    : pendingTarget?.flightPlan
    ? Math.max(25, Math.round(pendingTarget.flightPlan.routed_distance_m / 9))
    : 45;

  let pathText = `Clear path (~${estFlightSec} sec flight)`;
  if (pendingTarget && !pendingTarget.insidePerimeter) {
    pathText = "Outside your site boundary";
  } else if (pendingTarget && !pendingTarget.flightPlan?.valid) {
    pathText = "Inside an off-limits area";
  } else if (pendingTarget?.flightPlan?.detour_applied) {
    pathText = `Safe path around restricted zone (~${estFlightSec} sec)`;
  }

  let blockedExplanation = "";
  if (!checkDockOk) {
    blockedExplanation = estopActive
      ? "Emergency Stop is active. Resume operations in the top right before flying."
      : "The drone dock is offline right now.";
  } else if (!checkWeatherOk) {
    blockedExplanation = `Wind (${Math.round(pendingTarget?.windKmh ?? 0)} km/h) is too strong to fly safely right now.`;
  } else if (!checkPathOk) {
    blockedExplanation = pendingTarget?.insidePerimeter
      ? "This spot is inside an off-limits area, so the drone stays safely docked."
      : "This spot is outside your site boundary.";
  } else if (!checkBatteryOk) {
    blockedExplanation = "Battery needs more charge before making a round trip.";
  }

  return (
    <aside className="gcard" aria-label="Drone Guide">
      {/* Persistent Search / Location Bar */}
      <div className="gcard-header">
        <button
          type="button"
          className="gcard-menu-btn"
          onClick={onOpenMenu}
          aria-label="Open menu"
          title="Open menu"
        >
          <Menu size={19} />
        </button>

        <select
          className="gcard-site-select"
          aria-label="Choose location"
          value={activeSite.site_id}
          onChange={(e) => onSelectSite(e.target.value)}
        >
          {sites.map((s) => (
            <option key={s.site_id} value={s.site_id}>
              {s.name}
            </option>
          ))}
        </select>
      </div>

      {/* Simple 1-line status strip */}
      <div className="gcard-status-strip">
        <span className="gcard-status-left">
          <span className={`gcard-dot ${statusDotClass}`} />
          <strong>{statusText}</strong>
        </span>
        <span className="gcard-status-right">
          Battery {batteryNow}% · {windDesc}
        </span>
      </div>

      <div className="gcard-body">
        {/* STATE 1: READY (Incoming alerts + click map guidance) */}
        {flowState === "ready" && (
          <div className="stack">
            <div className="gcard-section-title">
              Active Alerts ({activeSite.scenarios.length})
            </div>

            {activeSite.scenarios.map((sc) => {
              const copy = humanScenario(sc);
              return (
                <button
                  key={sc.scenario_id}
                  type="button"
                  className="galert-item"
                  onClick={() => onPickScenario(sc)}
                >
                  <div style={{ textAlign: "left" }}>
                    <div className="galert-title">{copy.title}</div>
                    <div className="galert-sub">{copy.subtitle}</div>
                  </div>
                  <ChevronRight size={17} color="var(--muted)" style={{ flexShrink: 0 }} />
                </button>
              );
            })}

            <div className="gcard-tip">
              <Navigation size={15} color="var(--accent)" style={{ flexShrink: 0 }} />
              <span>Click any map coordinate to dispatch or inspect an ad-hoc corridor.</span>
            </div>
          </div>
        )}

        {/* STATE 2: BEFORE TAKEOFF CHECK */}
        {flowState === "check" && pendingTarget && (
          <div className="stack">
            <button type="button" className="gcard-back-btn" onClick={onBackToReady}>
              <ArrowLeft size={15} /> Back to alerts
            </button>

            <div>
              <div style={{ fontSize: 17, fontWeight: 700, color: "var(--text)" }}>
                {pendingTarget.title}
              </div>
              <div style={{ fontSize: 13.5, color: "var(--subtext)", marginTop: 3 }}>
                {pendingTarget.subtitle}
              </div>
            </div>

            <div className="gcheck-list">
              <div className="gcheck-row">
                {checkWeatherOk ? (
                  <CheckCircle2 size={17} color="var(--success)" />
                ) : (
                  <XCircle size={17} color="var(--danger)" />
                )}
                <div>
                  <div className="gcheck-k">Weather</div>
                  <div className="gcheck-v">
                    {checkWeatherOk
                      ? `Safe to fly (${Math.round(pendingTarget.windKmh)} km/h wind)`
                      : `Too windy right now (${Math.round(pendingTarget.windKmh)} km/h)`}
                  </div>
                </div>
              </div>

              <div className="gcheck-row">
                {checkBatteryOk ? (
                  <CheckCircle2 size={17} color="var(--success)" />
                ) : (
                  <XCircle size={17} color="var(--danger)" />
                )}
                <div>
                  <div className="gcheck-k">Battery</div>
                  <div className="gcheck-v">
                    {checkBatteryOk
                      ? `Enough for round trip (${Math.round(pendingTarget.batteryPct)}%)`
                      : `Needs charging (${Math.round(pendingTarget.batteryPct)}%)`}
                  </div>
                </div>
              </div>

              <div className="gcheck-row">
                {checkPathOk ? (
                  <CheckCircle2 size={17} color="var(--success)" />
                ) : (
                  <XCircle size={17} color="var(--danger)" />
                )}
                <div>
                  <div className="gcheck-k">Flight path</div>
                  <div className="gcheck-v">{pathText}</div>
                </div>
              </div>
            </div>

            {checkReadyToSend ? (
              <button
                type="button"
                className="btn btn-primary"
                style={{ width: "100%", minHeight: 44, fontSize: 15 }}
                disabled={busy}
                onClick={onConfirmSend}
              >
                {busy
                  ? "Starting..."
                  : fleetConfig.autonomy_mode === "SUPERVISED"
                  ? "Send Drone (Asks Before Takeoff)"
                  : "Send Drone"}
              </button>
            ) : (
              <div className="stack">
                <div className="gcard-block-notice">
                  <AlertTriangle size={17} color="var(--danger)" style={{ flexShrink: 0 }} />
                  <span>{blockedExplanation}</span>
                </div>
                <button
                  type="button"
                  className="btn"
                  style={{ width: "100%" }}
                  onClick={onBackToReady}
                >
                  Choose Another Spot
                </button>
              </div>
            )}
          </div>
        )}

        {/* STATE 3: IN FLIGHT */}
        {flowState === "flying" && (
          <div className="stack">
            <div style={{ fontSize: 17, fontWeight: 700 }}>
              {activeMission?.final_verdict === "AWAITING_APPROVAL"
                ? "Awaiting Launch Approval"
                : "Mission Active"}
            </div>

            {(() => {
              const awaiting = activeMission?.final_verdict === "AWAITING_APPROVAL";
              const idx = activeFlightStepIndex(liveTelemetry, awaiting);
              const steps = ["Taking off", "Flying there", "Checking view", "Returning home"];
              return (
                <div className="gprogress-list">
                  {steps.map((label, i) => {
                    const done = idx > i;
                    const active = idx === i;
                    return (
                      <div
                        key={label}
                        className={`gprogress-item ${done ? "done" : active ? "active" : ""}`}
                      >
                        <span className="gprogress-dot">
                          {done ? <Check size={12} /> : i + 1}
                        </span>
                        <span>{label}</span>
                      </div>
                    );
                  })}
                </div>
              );
            })()}

            {activeMission?.final_verdict === "AWAITING_APPROVAL" ? (
              <div className="approval-bar" style={{ marginTop: 4 }}>
                <div style={{ fontSize: 13.5 }}>
                  Everything looks safe. Launch the drone now?
                </div>
                <div style={{ display: "flex", gap: 8, width: "100%" }}>
                  <button
                    type="button"
                    className="btn btn-success"
                    style={{ flex: 1 }}
                    disabled={busy}
                    onClick={() => onApproveLaunch(activeMission.mission_id)}
                  >
                    Approve Takeoff
                  </button>
                  <button
                    type="button"
                    className="btn"
                    disabled={busy}
                    onClick={() => onRejectLaunch(activeMission.mission_id)}
                  >
                    Cancel
                  </button>
                </div>
              </div>
            ) : (
              <div style={{ fontSize: 13.5, color: "var(--subtext)" }}>
                Monitoring trajectory and 4D perception envelope. Tap <strong>Stop Drone</strong> anytime.
              </div>
            )}

            {activeEnvelope && (
              <div className="genvelope-box">
                <div className="genvelope-head">
                  <span>4D Spatial Envelope ({Math.round(activeEnvelope.half_width_m * 2)}m square)</span>
                  <span className={`genvelope-pill genvelope-${activeEnvelope.status.toLowerCase()}`}>
                    {activeEnvelope.status}
                  </span>
                </div>
                <div className="genvelope-meta">
                  Sensors: LiDAR · mmWave Radar · ADS-B · Vision
                </div>
                {activeEnvelope.avoidance.action !== "NONE" && (
                  <div className="genvelope-reason">{activeEnvelope.avoidance.reason}</div>
                )}
              </div>
            )}
          </div>
        )}

        {/* STATE 4: REVIEW & DECIDE */}
        {flowState === "review" && activeMission && verdictMeta && (
          <div className="stack">
            <button type="button" className="gcard-back-btn" onClick={onBackToReady}>
              <ArrowLeft size={15} /> Back to alerts
            </button>

            <div className={`gverdict-card gverdict-${verdictMeta.tone}`}>
              <div className="gverdict-title">{verdictMeta.label}</div>
              <div className="gverdict-msg">{reviewSentence}</div>
            </div>

            {activeEnvelope && (
              <div className="genvelope-box">
                <div className="genvelope-head">
                  <span>4D Spatial Envelope ({Math.round(activeEnvelope.half_width_m * 2)}m × {Math.round(activeEnvelope.half_width_m * 2)}m)</span>
                  <span className={`genvelope-pill genvelope-${activeEnvelope.status.toLowerCase()}`}>
                    {activeEnvelope.status}
                  </span>
                </div>
                <div className="genvelope-meta">
                  {activeEnvelope.tracks.length} tracked obstacle{activeEnvelope.tracks.length === 1 ? "" : "s"} · LiDAR + Radar + ADS-B
                </div>
                {activeEnvelope.avoidance.action !== "NONE" && (
                  <div className="genvelope-reason">{activeEnvelope.avoidance.reason}</div>
                )}
              </div>
            )}

            {activeMission.recovery_attempts.length > 0 && (
              <div className="recovery-box" style={{ marginTop: 0 }}>
                <Sparkles size={14} style={{ verticalAlign: "middle", marginRight: 6, color: "var(--accent)" }} />
                Sun glare blocked the first view, so the drone moved lower and switched to the heat camera.
                {activeMission.initial_vision && (
                  <button
                    type="button"
                    className="gcard-link-btn"
                    style={{ marginTop: 6 }}
                    onClick={() => setShowFirstShot((v) => !v)}
                  >
                    {showFirstShot ? "Show clearer heat view" : "See first blurry view"}
                  </button>
                )}
              </div>
            )}

            {fleetConfig.live_video_url && (
              <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center" }}>
                <span style={{ fontSize: 12.5, color: "var(--subtext)" }}>Camera feed</span>
                <button
                  type="button"
                  className="btn btn-sm"
                  onClick={() => setShowLiveFeed((v) => !v)}
                >
                  {showLiveFeed ? "Show photo" : "View live video"}
                </button>
              </div>
            )}

            {showLiveFeed && fleetConfig.live_video_url ? (
              <div className="frame-wrap">
                <img src={fleetConfig.live_video_url} alt="Live drone video" />
                <div className="frame-hud-chip">Live Video</div>
              </div>
            ) : (
              frameSrc && (
                <div className="frame-wrap">
                  <img src={frameSrc} alt="Drone inspection view" />
                  <div className="frame-hud-chip">
                    {activeVision?.camera_mode === "thermal" ? "Heat camera" : "Daylight camera"}
                  </div>
                  {activeVision?.bbox && activeVision.bbox.length === 4 && (
                    <div
                      className="bbox-overlay"
                      style={{
                        left: `${(activeVision.bbox[0] / 960) * 100}%`,
                        top: `${(activeVision.bbox[1] / 540) * 100}%`,
                        width: `${(activeVision.bbox[2] / 960) * 100}%`,
                        height: `${(activeVision.bbox[3] / 540) * 100}%`,
                      }}
                    >
                      <div className="bbox-label">{shortObjectTag(activeVision.label)}</div>
                    </div>
                  )}
                </div>
              )
            )}

            {activeMission.final_verdict === "VERIFIED_INCIDENT" && (
              <div className="gcard-normal-box">
                {!markingNormal ? (
                  <button
                    type="button"
                    className="btn"
                    style={{ width: "100%" }}
                    onClick={() => setMarkingNormal(true)}
                  >
                    <ShieldAlert size={15} /> Mark as Normal Here
                  </button>
                ) : (
                  <div className="stack">
                    <label style={{ fontSize: 12.5, fontWeight: 600, color: "var(--subtext)" }}>
                      What is happening here? (stops repeat false alarms)
                    </label>
                    <input
                      type="text"
                      value={normalNote}
                      onChange={(e) => setNormalNote(e.target.value)}
                      style={{
                        width: "100%",
                        minHeight: 38,
                        borderRadius: 9,
                        border: "1px solid var(--border-strong)",
                        padding: "7px 11px",
                        background: "var(--surface)",
                        color: "var(--text)",
                      }}
                    />
                    <div style={{ display: "flex", gap: 8 }}>
                      <button
                        type="button"
                        className="btn btn-coral btn-sm"
                        style={{ flex: 1 }}
                        disabled={savingNormal || !normalNote.trim()}
                        onClick={async () => {
                          setSavingNormal(true);
                          try {
                            await onPinNormal(activeMission.mission_id, normalNote.trim());
                            setMarkingNormal(false);
                          } finally {
                            setSavingNormal(false);
                          }
                        }}
                      >
                        {savingNormal ? "Saving..." : "Save & Silence Here"}
                      </button>
                      <button
                        type="button"
                        className="btn btn-sm"
                        onClick={() => setMarkingNormal(false)}
                      >
                        <X size={14} />
                      </button>
                    </div>
                  </div>
                )}
              </div>
            )}

            <button
              type="button"
              className="btn btn-primary"
              style={{ width: "100%", minHeight: 42 }}
              onClick={onBackToReady}
            >
              Done — Back to Map
            </button>

            <details style={{ fontSize: 12.5, color: "var(--subtext)" }}>
              <summary style={{ cursor: "pointer", fontWeight: 600 }}>Flight details</summary>
              <div style={{ marginTop: 8, display: "grid", gridTemplateColumns: "1fr 1fr", gap: 8 }}>
                <div>Wind: {activeMission.telemetry.wind_kmh} km/h</div>
                <div>Battery left: {activeMission.telemetry.battery_pct}%</div>
                <div>Flight height: {activeMission.telemetry.altitude_m} m</div>
                <div>
                  Distance:{" "}
                  {activeMission.flight_plan?.valid
                    ? `${activeMission.flight_plan.routed_distance_m.toFixed(0)} m`
                    : "Docked"}
                </div>
              </div>
            </details>
          </div>
        )}
      </div>
    </aside>
  );
}
