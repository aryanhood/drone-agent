import { useEffect, useState } from "react";
import { Check, CheckCircle2, Download, Eye, ShieldAlert, Sparkles, X, XCircle } from "lucide-react";
import type { MissionRecord, TelemetrySnapshot } from "../types";

interface MissionInspectorProps {
  mission: MissionRecord | null;
  liveTelemetry: TelemetrySnapshot | null;
  liveVideoUrl?: string;
  onApprove: (missionId: string) => void;
  onReject: (missionId: string) => void;
  onPinMemory: (missionId: string, note: string, ttlHours: number | null) => Promise<void>;
}

const GPS_FIX_LABELS: Record<number, string> = {
  0: "No GPS",
  1: "No Fix",
  2: "2D Fix",
  3: "3D Fix",
  4: "DGPS",
  5: "RTK Float",
  6: "RTK Fixed",
};

export function humanVerdictLabel(verdict: string): string {
  switch (verdict) {
    case "VERIFIED_INCIDENT":
      return "Hazard Verified";
    case "ALL_CLEAR":
      return "All Clear";
    case "SUPPRESSED_FALSE_POSITIVE":
      return "Known False Alarm (Silenced)";
    case "AWAITING_APPROVAL":
      return "Waiting for Approval";
    case "ABORTED_PREFLIGHT":
      return "Flight Blocked for Safety";
    case "PERCEPTION_HOLD":
      return "Camera View Unclear — Held";
    case "ESTOP_ABORTED":
      return "Stopped by E-STOP";
    case "REJECTED_BY_OPERATOR":
      return "Cancelled by Operator";
    default:
      return verdict;
  }
}

export function badgeClass(verdict: string): string {
  if (verdict === "VERIFIED_INCIDENT") return "badge badge-incident";
  if (verdict === "SUPPRESSED_FALSE_POSITIVE" || verdict === "ALL_CLEAR")
    return "badge badge-suppressed";
  if (verdict === "PERCEPTION_HOLD" || verdict === "AWAITING_APPROVAL")
    return "badge badge-hold";
  return "badge badge-abort";
}

export function MissionInspector({
  mission,
  liveTelemetry,
  liveVideoUrl,
  onApprove,
  onReject,
  onPinMemory,
}: MissionInspectorProps) {
  const [subTab, setSubTab] = useState<"overview" | "safety" | "trace" | "exports">("overview");
  const [showInitialFrame, setShowInitialFrame] = useState(false);
  const [showLiveStream, setShowLiveStream] = useState(false);
  const [fbNote, setFbNote] = useState("");
  const [ttlHours, setTtlHours] = useState<string>("");
  const [pinning, setPinning] = useState(false);

  useEffect(() => {
    setShowInitialFrame(false);
    setSubTab("overview");
    if (mission) {
      setFbNote(
        mission.alarm.zone_id.includes("cracker") || mission.alarm.zone_id.includes("reefer")
          ? `Routine steam / vent release at ${mission.alarm.zone_id}`
          : `Authorized site activity at ${mission.alarm.zone_id}`
      );
    }
  }, [mission?.mission_id]);

  if (!mission) {
    return (
      <div className="panel">
        <div className="panel-head">
          <span className="panel-title">
            <Eye size={17} color="var(--accent)" /> Inspection Report
          </span>
        </div>
        <div className="panel-body">
          <div className="empty-state">
            Launch a mission on the right, click anywhere on the 2D airspace map, or upload an aerial photo to inspect live telemetry and verification.
          </div>
        </div>
      </div>
    );
  }

  const tel = liveTelemetry ?? mission.telemetry;
  const activeVision =
    showInitialFrame && mission.initial_vision ? mission.initial_vision : mission.vision;
  const frameSrc = activeVision
    ? activeVision.frame_name.startsWith("/")
      ? activeVision.frame_name
      : `/frames/${encodeURIComponent(activeVision.frame_name)}`
    : null;
  const maxLat = mission.traces?.length
    ? Math.max(1, ...mission.traces.map((t) => t.latency_ms))
    : 1;

  return (
    <div className="panel">
      <div className="panel-head">
        <span className="panel-title">
          <Eye size={17} color="var(--accent)" /> Inspection Report
        </span>
        <span className="mono" style={{ fontSize: 12.5, color: "var(--subtext)" }}>
          {mission.mission_id} · {mission.total_latency_ms} ms
        </span>
      </div>

      <div className="panel-body">
        <div className="verdict-box">
          <div
            style={{
              display: "flex",
              flexWrap: "wrap",
              alignItems: "center",
              justifyContent: "space-between",
              gap: 10,
              marginBottom: 8,
            }}
          >
            <div style={{ display: "flex", alignItems: "center", gap: 10, flexWrap: "wrap" }}>
              <span className={badgeClass(mission.final_verdict)}>
                {humanVerdictLabel(mission.final_verdict)}
              </span>
              <span className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
                {mission.final_verdict}
              </span>
            </div>
            <span className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
              {mission.adapter_used.toUpperCase()} · {mission.autonomy_mode}
            </span>
          </div>
          <div style={{ fontSize: 14, color: "var(--text)" }}>{mission.summary}</div>
        </div>

        {mission.final_verdict === "AWAITING_APPROVAL" && (
          <div className="approval-bar">
            <div>
              <strong>Ready for Takeoff:</strong> Safety checks and collision-free path passed. Launch drone?
            </div>
            <div style={{ display: "flex", gap: 8 }}>
              <button
                type="button"
                className="btn btn-success btn-sm"
                onClick={() => onApprove(mission.mission_id)}
              >
                <Check size={14} /> Approve &amp; Launch
              </button>
              <button
                type="button"
                className="btn btn-estop btn-sm"
                onClick={() => onReject(mission.mission_id)}
              >
                <X size={14} /> Cancel
              </button>
            </div>
          </div>
        )}

        <div className="sub-tabs" role="tablist">
          <button
            type="button"
            className={`tab-btn ${subTab === "overview" ? "active" : ""}`}
            onClick={() => setSubTab("overview")}
          >
            Overview &amp; Feed
          </button>
          <button
            type="button"
            className={`tab-btn ${subTab === "safety" ? "active" : ""}`}
            onClick={() => setSubTab("safety")}
          >
            Safety &amp; Energy ({mission.dispatch.checks.length})
          </button>
          <button
            type="button"
            className={`tab-btn ${subTab === "trace" ? "active" : ""}`}
            onClick={() => setSubTab("trace")}
          >
            Agent Trace ({mission.traces.length})
          </button>
          <button
            type="button"
            className={`tab-btn ${subTab === "exports" ? "active" : ""}`}
            onClick={() => setSubTab("exports")}
          >
            Exports (ROS 2 / QGC)
          </button>
        </div>

        {subTab === "overview" && (
          <>
            <div className="telemetry-grid">
              <div className="metric-cell">
                <div className="metric-k">Wind Speed</div>
                <div className="metric-v">{tel.wind_kmh} km/h</div>
                <div className="metric-sub">Gust Δ {tel.wind_gust_spread_kmh} km/h</div>
              </div>
              <div className="metric-cell">
                <div className="metric-k">Battery Reserve</div>
                <div className="metric-v">
                  {tel.battery_pct}%
                  {mission.energy_budget ? ` → ${mission.energy_budget.projected_landing_battery_pct}%` : ""}
                </div>
                <div className="metric-sub">State: {tel.state}</div>
              </div>
              <div className="metric-cell">
                <div className="metric-k">Altitude &amp; Optics</div>
                <div className="metric-v">
                  {tel.altitude_m} m · {tel.camera_mode.toUpperCase()}
                </div>
                <div className="metric-sub">
                  {activeVision
                    ? `GSD ${activeVision.quality.gsd_cm_px} cm/px · Glare ${Math.round(activeVision.quality.glare_ratio * 100)}%`
                    : "Preflight"}
                </div>
              </div>
              <div className="metric-cell">
                <div className="metric-k">Flight Path</div>
                <div className="metric-v">
                  {mission.flight_plan?.valid
                    ? `${mission.flight_plan.routed_distance_m.toFixed(0)} m`
                    : "Blocked"}
                </div>
                <div className="metric-sub">
                  {mission.flight_plan?.valid
                    ? mission.flight_plan.detour_applied
                      ? `Detour (${mission.flight_plan.min_nfz_clearance_m.toFixed(0)}m clear)`
                      : "Direct corridor"
                    : mission.dispatch.reason_code}
                </div>
              </div>
            </div>

            <div className="telemetry-grid" style={{ marginTop: 10 }}>
              <div className="metric-cell">
                <div className="metric-k">GNSS Navigation</div>
                <div className="metric-v">
                  {GPS_FIX_LABELS[tel.gps_fix_type ?? 3] ?? `Fix ${tel.gps_fix_type}`} · {tel.gps_sats} sats
                </div>
                <div className="metric-sub">
                  HDOP {tel.hdop} · VDOP {tel.vdop ?? 1.2}
                </div>
              </div>
              <div className="metric-cell">
                <div className="metric-k">Inertial / EKF</div>
                <div className="metric-v">
                  {tel.ekf_healthy === false || tel.sensor_health_ok === false ? "FAULT" : "Healthy"}
                </div>
                <div className="metric-sub">
                  Mag {(tel.ekf_mag_ratio ?? 0).toFixed(2)} · Vib {(tel.vibration_rms ?? 0).toFixed(1)} m/s²
                </div>
              </div>
              <div className="metric-cell">
                <div className="metric-k">Power / BMS</div>
                <div className="metric-v">
                  {tel.voltage_v} V{tel.min_cell_voltage_v != null ? ` · ${tel.min_cell_voltage_v.toFixed(2)}V/c` : ""}
                </div>
                <div className="metric-sub">
                  {(tel.battery_current_a ?? 0).toFixed(1)} A
                  {tel.battery_temp_c != null ? ` · ${tel.battery_temp_c.toFixed(1)}°C` : ""}
                </div>
              </div>
              <div className="metric-cell">
                <div className="metric-k">C2 Link &amp; Datum</div>
                <div className="metric-v">
                  {tel.link_quality_pct}%{tel.snr_db != null ? ` · ${tel.snr_db} dB` : ""}
                </div>
                <div className="metric-sub">
                  {tel.telemetry_source ?? "SIMULATED"} · {tel.altitude_datum ?? "AGL_RELATIVE"}
                </div>
              </div>
            </div>

            {mission.recovery_attempts.length > 0 && (
              <div className="recovery-box">
                <div
                  style={{
                    display: "flex",
                    flexWrap: "wrap",
                    justifyContent: "space-between",
                    alignItems: "center",
                    gap: 10,
                  }}
                >
                  <div>
                    <Sparkles size={15} style={{ verticalAlign: "middle", marginRight: 6, color: "var(--accent)" }} />
                    <strong>Auto-Recovered View:</strong>{" "}
                    {mission.recovery_attempts[mission.recovery_attempts.length - 1].action_taken}
                  </div>
                  {mission.initial_vision && (
                    <button
                      type="button"
                      className="btn btn-sm"
                      onClick={() => setShowInitialFrame((s) => !s)}
                    >
                      {showInitialFrame ? "View Clear Thermal Frame" : "View Initial Glare Frame"}
                    </button>
                  )}
                </div>
              </div>
            )}

            {liveVideoUrl && (
              <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginTop: 12 }}>
                <span className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
                  Live Video Stream Configured ({liveVideoUrl})
                </span>
                <button
                  type="button"
                  className="btn btn-sm"
                  onClick={() => setShowLiveStream((v) => !v)}
                >
                  {showLiveStream ? "Show Captured Snapshot" : "View Live Video Stream"}
                </button>
              </div>
            )}

            <div className="frame-wrap" style={{ marginTop: 14 }}>
              {showLiveStream && liveVideoUrl ? (
                <>
                  <img src={liveVideoUrl} alt="Live drone video stream" />
                  <div className="frame-hud-chip">LIVE STREAM · {tel.camera_mode.toUpperCase()}</div>
                </>
              ) : frameSrc ? (
                <>
                  <img src={frameSrc} alt="Aerial EO/Thermal inspection frame" />
                  <div className="frame-hud-chip">
                    {activeVision?.frame_source === "simulator"
                      ? "SIMULATOR SNAPSHOT"
                      : `SNAPSHOT (${activeVision?.frame_source ?? "captured"})`}{" "}
                    · {activeVision?.camera_mode.toUpperCase()} · {activeVision?.quality.altitude_m}m · GSD{" "}
                    {activeVision?.quality.gsd_cm_px} cm/px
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
                      <div className="bbox-label">
                        {activeVision.label} ({Math.round(activeVision.confidence * 100)}%)
                      </div>
                    </div>
                  )}
                </>
              ) : (
                <div className="empty-state">
                  Drone remained docked safely ({mission.dispatch.reason_code}).
                </div>
              )}
            </div>

            <div
              className="mono"
              style={{
                fontSize: 12,
                color: "var(--subtext)",
                marginTop: 10,
                wordBreak: "break-all",
              }}
            >
              Audit Seal: {mission.audit_sha256.slice(0, 24)}... · Vision:{" "}
              {activeVision ? activeVision.provider : "n/a"}
            </div>

            {mission.final_verdict === "VERIFIED_INCIDENT" && (
              <div className="feedback-box">
                <div style={{ fontWeight: 700, fontSize: 14, marginBottom: 4 }}>
                  <ShieldAlert size={15} style={{ verticalAlign: "middle", marginRight: 6 }} />
                  Not a Real Threat? Silence Future Alerts Here
                </div>
                <p style={{ fontSize: 13, color: "var(--subtext)", marginBottom: 10 }}>
                  Pin this spot to the site&apos;s GPS memory so routine steam vents or authorized work won&apos;t wake operators again.
                </p>
                <div style={{ display: "flex", gap: 8, flexWrap: "wrap" }}>
                  <input
                    type="text"
                    value={fbNote}
                    onChange={(e) => setFbNote(e.target.value)}
                    style={{
                      flex: "1 1 220px",
                      minHeight: 38,
                      background: "var(--surface)",
                      border: "1px solid var(--border-strong)",
                      borderRadius: 9,
                      color: "var(--text)",
                      padding: "7px 11px",
                      fontSize: 13.5,
                    }}
                  />
                  <input
                    type="number"
                    placeholder="TTL (hrs)"
                    value={ttlHours}
                    onChange={(e) => setTtlHours(e.target.value)}
                    style={{
                      width: 108,
                      minHeight: 38,
                      background: "var(--surface)",
                      border: "1px solid var(--border-strong)",
                      borderRadius: 9,
                      color: "var(--text)",
                      padding: "7px 11px",
                      fontSize: 13.5,
                    }}
                  />
                  <button
                    type="button"
                    className="btn btn-coral btn-sm"
                    disabled={pinning || !fbNote.trim()}
                    onClick={async () => {
                      setPinning(true);
                      try {
                        await onPinMemory(
                          mission.mission_id,
                          fbNote.trim(),
                          ttlHours ? Number(ttlHours) : null
                        );
                      } finally {
                        setPinning(false);
                      }
                    }}
                  >
                    Pin to GPS Memory
                  </button>
                </div>
              </div>
            )}
          </>
        )}

        {subTab === "safety" && (
          <div className="stack">
            {mission.energy_budget && (
              <div className="telemetry-grid" style={{ marginTop: 4 }}>
                <div className="metric-cell">
                  <div className="metric-k">Est. Flight Time</div>
                  <div className="metric-v">{mission.energy_budget.estimated_flight_time_s}s</div>
                  <div className="metric-sub">
                    Min GS {mission.energy_budget.min_groundspeed_mps ?? "—"} m/s
                  </div>
                </div>
                <div className="metric-cell">
                  <div className="metric-k">Crab Angle</div>
                  <div className="metric-v">{mission.energy_budget.max_crab_angle_deg ?? 0}°</div>
                  <div className="metric-sub">
                    {mission.energy_budget.wind_triangle_feasible === false
                      ? "Infeasible wind"
                      : "Wind triangle OK"}
                  </div>
                </div>
                <div className="metric-cell">
                  <div className="metric-k">Total Drain</div>
                  <div className="metric-v">{mission.energy_budget.total_drain_pct}%</div>
                  <div className="metric-sub">
                    Out {mission.energy_budget.outbound_drain_pct}% · RTH {mission.energy_budget.rth_drain_pct}%
                  </div>
                </div>
                <div className="metric-cell">
                  <div className="metric-k">Landing Reserve</div>
                  <div className="metric-v">{mission.energy_budget.projected_landing_battery_pct}%</div>
                  <div className="metric-sub">Req ≥ {mission.energy_budget.reserve_required_pct}%</div>
                </div>
              </div>
            )}

            {mission.dispatch.checks.length === 0 ? (
              <div className="empty-state">No preflight dispatch gate checks recorded for this upload.</div>
            ) : (
              mission.dispatch.checks.map((chk) => (
                <div key={chk.rule} className="check-row">
                  <div style={{ display: "flex", alignItems: "center", gap: 8 }}>
                    {chk.passed ? (
                      <CheckCircle2 size={16} color="var(--success)" />
                    ) : (
                      <XCircle size={16} color="var(--danger)" />
                    )}
                    <span className="mono" style={{ fontWeight: 600 }}>
                      {chk.rule}
                    </span>
                  </div>
                  <div className="mono" style={{ fontSize: 12.5, color: "var(--subtext)" }}>
                    {String(chk.observed)} (limit {String(chk.limit)})
                  </div>
                </div>
              ))
            )}
          </div>
        )}

        {subTab === "trace" && (
          <div className="stack">
            {mission.traces.map((t) => {
              const pct = Math.max(5, Math.round((t.latency_ms / maxLat) * 100));
              return (
                <div key={`${t.step_index}-${t.action}`} className="card">
                  <div
                    style={{
                      display: "flex",
                      justifyContent: "space-between",
                      alignItems: "center",
                      gap: 8,
                      fontSize: 13,
                    }}
                  >
                    <span>
                      <strong style={{ color: "var(--accent-text)" }}>{t.agent}</strong> · {t.action}
                    </span>
                    <span className="mono" style={{ color: "var(--subtext)", fontSize: 12 }}>
                      {t.latency_ms} ms · {t.status}
                    </span>
                  </div>
                  <div className="trace-bar-bg">
                    <div className="trace-bar" style={{ width: `${pct}%` }} />
                  </div>
                  <details>
                    <summary style={{ cursor: "pointer", fontSize: 12.5, color: "var(--subtext)" }}>
                      View technical inputs &amp; outputs
                    </summary>
                    <pre>{JSON.stringify({ inputs: t.inputs, outputs: t.outputs }, null, 2)}</pre>
                  </details>
                </div>
              );
            })}
          </div>
        )}

        {subTab === "exports" && (
          <div className="stack">
            <p style={{ fontSize: 13.5, color: "var(--subtext)" }}>
              Export collision-free mission waypoints and geofences directly to ROS 2 navigation stacks, QGroundControl, MAVLink autopilots, or GIS tools.
            </p>
            {mission.flight_plan?.valid ? (
              <div style={{ display: "flex", gap: 10, flexWrap: "wrap" }}>
                <a
                  className="btn btn-primary"
                  href={`/api/v1/missions/${encodeURIComponent(mission.mission_id)}/export/ros2`}
                  download
                >
                  <Download size={14} /> ROS 2 nav_msgs/Path
                </a>
                <a
                  className="btn"
                  href={`/api/v1/missions/${encodeURIComponent(mission.mission_id)}/export/qgc`}
                  download
                >
                  <Download size={14} /> QGC .plan
                </a>
                <a
                  className="btn"
                  href={`/api/v1/missions/${encodeURIComponent(mission.mission_id)}/export/waypoints`}
                  download
                >
                  <Download size={14} /> MAVLink .waypoints
                </a>
                <a
                  className="btn"
                  href={`/api/v1/missions/${encodeURIComponent(mission.mission_id)}/export/geojson`}
                  download
                >
                  <Download size={14} /> GeoJSON
                </a>
              </div>
            ) : (
              <div className="empty-state">
                No flight trajectory generated ({mission.dispatch.reason_code}).
              </div>
            )}
          </div>
        )}
      </div>
    </div>
  );
}
