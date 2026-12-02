import { useEffect, useState } from "react";
import { Check, Download, Eye, ShieldAlert, Sparkles, X } from "lucide-react";
import type { MissionRecord, TelemetrySnapshot } from "../types";

interface MissionInspectorProps {
  mission: MissionRecord | null;
  liveTelemetry: TelemetrySnapshot | null;
  onApprove: (missionId: string) => void;
  onReject: (missionId: string) => void;
  onPinMemory: (missionId: string, note: string, ttlHours: number | null) => Promise<void>;
}

export function humanVerdictLabel(verdict: string): string {
  switch (verdict) {
    case "VERIFIED_INCIDENT":
      return "Hazard Verified";
    case "ALL_CLEAR":
      return "All Clear";
    case "SUPPRESSED_FALSE_POSITIVE":
      return "Known False Alarm (Silenced)";
    case "AWAITING_APPROVAL":
      return "Waiting for Your Approval";
    case "ABORTED_PREFLIGHT":
      return "Flight Stopped for Safety";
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
  onApprove,
  onReject,
  onPinMemory,
}: MissionInspectorProps) {
  const [showInitialFrame, setShowInitialFrame] = useState(false);
  const [fbNote, setFbNote] = useState("");
  const [ttlHours, setTtlHours] = useState<string>("");
  const [pinning, setPinning] = useState(false);

  useEffect(() => {
    setShowInitialFrame(false);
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
            <Eye size={18} color="var(--accent)" /> Inspection Report
          </span>
        </div>
        <div className="panel-body">
          <div className="empty-state">
            Choose a mission on the right, click anywhere on the map, or upload a drone photo to see the live inspection report.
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

  return (
    <div className="panel">
      <div className="panel-head">
        <span className="panel-title">
          <Eye size={18} color="var(--accent)" /> Inspection Report
        </span>
        <span className="mono" style={{ fontSize: 13, color: "var(--subtext)" }}>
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
              <span className="mono" style={{ fontSize: 12.5, color: "var(--subtext)" }}>
                {mission.final_verdict}
              </span>
            </div>

            {mission.flight_plan?.valid && (
              <div style={{ display: "flex", gap: 6, flexWrap: "wrap" }}>
                <a
                  className="btn btn-sm"
                  href={`/api/v1/missions/${encodeURIComponent(mission.mission_id)}/export/qgc`}
                  download
                >
                  <Download size={13} /> QGC .plan
                </a>
                <a
                  className="btn btn-sm"
                  href={`/api/v1/missions/${encodeURIComponent(mission.mission_id)}/export/waypoints`}
                  download
                >
                  <Download size={13} /> .waypoints
                </a>
                <a
                  className="btn btn-sm"
                  href={`/api/v1/missions/${encodeURIComponent(mission.mission_id)}/export/geojson`}
                  download
                >
                  <Download size={13} /> GeoJSON
                </a>
              </div>
            )}
          </div>
          <div style={{ fontSize: 14.5, color: "var(--text)" }}>{mission.summary}</div>
        </div>

        {mission.final_verdict === "AWAITING_APPROVAL" && (
          <div className="approval-bar">
            <div>
              <strong>Ready for Takeoff:</strong> Safety checks and collision-free path passed. Launch drone?
            </div>
            <div style={{ display: "flex", gap: 8 }}>
              <button
                type="button"
                className="btn btn-success"
                onClick={() => onApprove(mission.mission_id)}
              >
                <Check size={15} /> Approve &amp; Launch
              </button>
              <button
                type="button"
                className="btn btn-estop"
                onClick={() => onReject(mission.mission_id)}
              >
                <X size={15} /> Cancel
              </button>
            </div>
          </div>
        )}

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
            <div className="metric-k">Altitude &amp; Detail</div>
            <div className="metric-v">
              {tel.altitude_m} m · {tel.camera_mode.toUpperCase()}
            </div>
            <div className="metric-sub">
              {activeVision ? `GSD ${activeVision.quality.gsd_cm_px} cm/px · Glare ${Math.round(activeVision.quality.glare_ratio * 100)}%` : "Preflight"}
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

        <div className="frame-wrap" style={{ marginTop: 14 }}>
          {frameSrc ? (
            <>
              <img src={frameSrc} alt="Aerial EO/Thermal inspection frame" />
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
              Drone stayed safely inside the dock ({mission.dispatch.reason_code}).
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
            <div style={{ fontWeight: 700, fontSize: 14.5, marginBottom: 4 }}>
              <ShieldAlert size={15} style={{ verticalAlign: "middle", marginRight: 6 }} />
              Not a Real Threat? Silence Future Alerts Here
            </div>
            <p style={{ fontSize: 13.5, color: "var(--subtext)", marginBottom: 10 }}>
              Pin this spot to the site&apos;s GPS memory so routine steam vents or authorized work won&apos;t wake operators again.
            </p>
            <div style={{ display: "flex", gap: 8, flexWrap: "wrap" }}>
              <input
                type="text"
                value={fbNote}
                onChange={(e) => setFbNote(e.target.value)}
                style={{
                  flex: "1 1 220px",
                  minHeight: 40,
                  background: "var(--surface)",
                  border: "1px solid var(--border-strong)",
                  borderRadius: 10,
                  color: "var(--text)",
                  padding: "8px 12px",
                  fontSize: 14,
                }}
              />
              <input
                type="number"
                placeholder="TTL (hrs)"
                value={ttlHours}
                onChange={(e) => setTtlHours(e.target.value)}
                style={{
                  width: 112,
                  minHeight: 40,
                  background: "var(--surface)",
                  border: "1px solid var(--border-strong)",
                  borderRadius: 10,
                  color: "var(--text)",
                  padding: "8px 12px",
                  fontSize: 14,
                }}
              />
              <button
                type="button"
                className="btn btn-coral"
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
      </div>
    </div>
  );
}
