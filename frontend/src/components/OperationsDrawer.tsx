import { useEffect, useState } from "react";
import { MessageSquareCode, Play, Upload } from "lucide-react";
import type { DebugAnswer, MissionRecord, SiteProfile } from "../types";
import { badgeClass, humanVerdictLabel } from "./MissionInspector";

interface OperationsDrawerProps {
  site: SiteProfile;
  missions: MissionRecord[];
  activeMission: MissionRecord | null;
  busy: boolean;
  onRunScenario: (scenarioId: string) => void;
  onSelectMission: (m: MissionRecord) => void;
  onSelectMissionById: (missionId: string) => void;
  onSendCustomAlarm: (payload: Record<string, unknown>) => void;
  onUploadFrame: (formData: FormData) => Promise<void>;
  onAskDebugger: (question: string) => Promise<DebugAnswer>;
}

function scenarioBadgeClass(expected: string): string {
  const l = expected.toLowerCase();
  if (l.includes("abort") || l.includes("block")) return "badge badge-abort";
  if (l.includes("memory") || l.includes("suppress")) return "badge badge-suppressed";
  if (l.includes("recovery") || l.includes("thermal")) return "badge badge-indigo";
  return "badge badge-incident";
}

export function OperationsDrawer({
  site,
  missions,
  activeMission,
  busy,
  onRunScenario,
  onSelectMission,
  onSelectMissionById,
  onSendCustomAlarm,
  onUploadFrame,
  onAskDebugger,
}: OperationsDrawerProps) {
  const [tab, setTab] = useState<"fly" | "history" | "ask">("fly");

  // Custom alarm / fault test synced when site switches
  const [zoneId, setZoneId] = useState("south_jetty");
  const [customLat, setCustomLat] = useState(String(site.dock_home.lat));
  const [customLon, setCustomLon] = useState(String(site.dock_home.lon));
  const [rule, setRule] = useState("Detect unauthorized vehicle or thermal hazard");
  const [wind, setWind] = useState("");
  const [bat, setBat] = useState("");
  const [alt, setAlt] = useState("");
  const [severity, setSeverity] = useState("high");

  useEffect(() => {
    const firstZone = Object.keys(site.zone_frames)[0] || "perimeter_zone";
    setZoneId(firstZone);
    setCustomLat(String(site.dock_home.lat));
    setCustomLon(String(site.dock_home.lon));
  }, [site.site_id, site.dock_home.lat, site.dock_home.lon]);

  // Photo upload
  const [uploadFile, setUploadFile] = useState<File | null>(null);
  const [uploadRule, setUploadRule] = useState(
    "Detect thermal anomaly, smoke plume, or perimeter intrusion"
  );
  const [uploadMode, setUploadMode] = useState<"eo" | "thermal">("eo");
  const [uploadAlt, setUploadAlt] = useState("35");
  const [uploading, setUploading] = useState(false);

  // Ask AI
  const [dbgQ, setDbgQ] = useState("");
  const [dbgAns, setDbgAns] = useState<DebugAnswer | null>(null);
  const [dbgLoading, setDbgLoading] = useState(false);

  const ask = async (q: string) => {
    setDbgQ(q);
    setDbgLoading(true);
    try {
      const res = await onAskDebugger(q);
      setDbgAns(res);
    } finally {
      setDbgLoading(false);
    }
  };

  return (
    <div className="panel">
      <div className="tabs">
        <button
          type="button"
          className={`tab-btn ${tab === "fly" ? "active" : ""}`}
          onClick={() => setTab("fly")}
        >
          Dispatch
        </button>
        <button
          type="button"
          className={`tab-btn ${tab === "history" ? "active" : ""}`}
          onClick={() => setTab("history")}
        >
          Missions ({missions.length})
        </button>
        <button
          type="button"
          className={`tab-btn ${tab === "ask" ? "active" : ""}`}
          onClick={() => setTab("ask")}
        >
          Log Debugger
        </button>
      </div>

      <div className="panel-body">
        {tab === "fly" && (
          <div className="stack">
            <div style={{ fontSize: 12.5, fontWeight: 700, color: "var(--subtext)", letterSpacing: "0.03em" }}>
              SCENARIO DISPATCH · {site.name.toUpperCase()}
            </div>

            {site.scenarios.map((sc) => (
              <div key={sc.scenario_id} className="card">
                <div style={{ fontWeight: 700, fontSize: 14.5 }}>{sc.title}</div>
                <div style={{ fontSize: 13, color: "var(--subtext)", margin: "5px 0 11px" }}>
                  {sc.challenge}
                </div>
                <div
                  style={{
                    display: "flex",
                    alignItems: "center",
                    justifyContent: "space-between",
                    gap: 10,
                  }}
                >
                  <span className={scenarioBadgeClass(sc.expected)}>{sc.expected}</span>
                  <button
                    type="button"
                    className="btn btn-primary btn-sm"
                    disabled={busy}
                    onClick={() => onRunScenario(sc.scenario_id)}
                  >
                    <Play size={13} /> Launch
                  </button>
                </div>
              </div>
            ))}

            <details className="card">
              <summary
                style={{
                  cursor: "pointer",
                  fontWeight: 700,
                  fontSize: 13.5,
                  color: "var(--accent-text)",
                }}
              >
                <Upload size={14} style={{ verticalAlign: "middle", marginRight: 7 }} />
                Inspect a Real Drone Photo (EXIF GPS)
              </summary>
              <form
                style={{ marginTop: 12 }}
                onSubmit={async (e) => {
                  e.preventDefault();
                  if (!uploadFile) return;
                  setUploading(true);
                  try {
                    const fd = new FormData();
                    fd.append("file", uploadFile);
                    fd.append("rule", uploadRule);
                    fd.append("camera_mode", uploadMode);
                    if (uploadAlt) fd.append("alt_m", uploadAlt);
                    fd.append("site_id", site.site_id);
                    await onUploadFrame(fd);
                  } finally {
                    setUploading(false);
                  }
                }}
              >
                <label className="upload-dropzone" style={{ marginBottom: 12 }}>
                  <Upload size={20} color="var(--accent)" />
                  <span style={{ fontWeight: 600, fontSize: 13.5 }}>
                    {uploadFile ? uploadFile.name : "Choose a JPEG or PNG aerial photo"}
                  </span>
                  <span style={{ fontSize: 12, color: "var(--subtext)" }}>
                    EXIF GPS coordinates are extracted automatically
                  </span>
                  <input
                    type="file"
                    accept="image/*"
                    style={{ display: "none" }}
                    onChange={(e) => setUploadFile(e.target.files?.[0] || null)}
                  />
                </label>
                <div className="field">
                  <label>Inspection Instruction</label>
                  <input value={uploadRule} onChange={(e) => setUploadRule(e.target.value)} />
                </div>
                <div className="row-2">
                  <div className="field">
                    <label>Camera Type</label>
                    <select
                      value={uploadMode}
                      onChange={(e) => setUploadMode(e.target.value as "eo" | "thermal")}
                    >
                      <option value="eo">Visual Camera (EO)</option>
                      <option value="thermal">Thermal Camera (IR)</option>
                    </select>
                  </div>
                  <div className="field">
                    <label>Altitude (m)</label>
                    <input
                      type="number"
                      value={uploadAlt}
                      onChange={(e) => setUploadAlt(e.target.value)}
                    />
                  </div>
                </div>
                <button
                  type="submit"
                  className="btn btn-primary"
                  style={{ width: "100%" }}
                  disabled={!uploadFile || uploading}
                >
                  {uploading ? "Analyzing Photo..." : "Analyze Uploaded Photo"}
                </button>
              </form>
            </details>

            <details className="card">
              <summary
                style={{
                  cursor: "pointer",
                  fontWeight: 700,
                  fontSize: 13.5,
                  color: "var(--coral-text)",
                }}
              >
                + Custom Alarm &amp; Fault Injection
              </summary>
              <form
                style={{ marginTop: 12 }}
                onSubmit={(e) => {
                  e.preventDefault();
                  const payload: Record<string, unknown> = {
                    site_id: site.site_id,
                    source: "custom-flink-ui",
                    zone_id: zoneId,
                    lat: Number(customLat),
                    lon: Number(customLon),
                    rule,
                    severity,
                  };
                  if (wind !== "") payload.wind_kmh_override = Number(wind);
                  if (bat !== "") payload.battery_pct_override = Number(bat);
                  if (alt !== "") payload.altitude_m_override = Number(alt);
                  onSendCustomAlarm(payload);
                }}
              >
                <div className="row-2">
                  <div className="field">
                    <label>Zone Name</label>
                    <input value={zoneId} onChange={(e) => setZoneId(e.target.value)} />
                  </div>
                  <div className="field">
                    <label>Severity</label>
                    <select value={severity} onChange={(e) => setSeverity(e.target.value)}>
                      <option value="high">High</option>
                      <option value="critical">Critical</option>
                      <option value="medium">Medium</option>
                      <option value="low">Low</option>
                    </select>
                  </div>
                </div>
                <div className="row-2">
                  <div className="field">
                    <label>Latitude</label>
                    <input value={customLat} onChange={(e) => setCustomLat(e.target.value)} />
                  </div>
                  <div className="field">
                    <label>Longitude</label>
                    <input value={customLon} onChange={(e) => setCustomLon(e.target.value)} />
                  </div>
                </div>
                <div className="field">
                  <label>Inspection Instruction</label>
                  <input value={rule} onChange={(e) => setRule(e.target.value)} />
                </div>
                <div className="row-3">
                  <div className="field">
                    <label>Wind (km/h)</label>
                    <input
                      type="number"
                      step="0.5"
                      placeholder="e.g. 42"
                      value={wind}
                      onChange={(e) => setWind(e.target.value)}
                    />
                  </div>
                  <div className="field">
                    <label>Battery (%)</label>
                    <input
                      type="number"
                      step="1"
                      placeholder="e.g. 18"
                      value={bat}
                      onChange={(e) => setBat(e.target.value)}
                    />
                  </div>
                  <div className="field">
                    <label>Alt (m)</label>
                    <input
                      type="number"
                      step="1"
                      placeholder="e.g. 35"
                      value={alt}
                      onChange={(e) => setAlt(e.target.value)}
                    />
                  </div>
                </div>
                <button type="submit" className="btn btn-coral" style={{ width: "100%" }} disabled={busy}>
                  Send Test Alarm
                </button>
              </form>
            </details>
          </div>
        )}

        {tab === "history" && (
          <div className="stack">
            {missions.length === 0 ? (
              <div className="empty-state">No flights recorded for this site yet.</div>
            ) : (
              missions.slice(0, 20).map((m) => (
                <div
                  key={m.mission_id}
                  className="card"
                  style={{
                    cursor: "pointer",
                    borderColor:
                      activeMission?.mission_id === m.mission_id ? "var(--accent)" : undefined,
                    display: "flex",
                    justifyContent: "space-between",
                    alignItems: "center",
                    gap: 10,
                  }}
                  onClick={() => onSelectMission(m)}
                >
                  <div>
                    <div style={{ fontWeight: 700, fontSize: 13.5 }}>{m.alarm.zone_id}</div>
                    <div className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
                      {m.mission_id} · {m.total_latency_ms} ms
                    </div>
                  </div>
                  <span className={badgeClass(m.final_verdict)}>
                    {humanVerdictLabel(m.final_verdict)}
                  </span>
                </div>
              ))
            )}
          </div>
        )}

        {tab === "ask" && (
          <div>
            <p style={{ fontSize: 13.5, color: "var(--subtext)", marginBottom: 12 }}>
              Ask plain-English questions about flight paths, safety stops, glare recovery, and silenced false alarms.
            </p>
            <div className="chip-row">
              {[
                "Which mission used an NFZ detour?",
                "Which mission recovered autonomously from glare?",
                "Why did a mission abort preflight?",
                "Which alerts were suppressed by spatial memory?",
              ].map((q) => (
                <button key={q} type="button" className="chip" onClick={() => ask(q)}>
                  {q}
                </button>
              ))}
            </div>
            <div style={{ display: "flex", gap: 8 }}>
              <input
                value={dbgQ}
                onChange={(e) => setDbgQ(e.target.value)}
                onKeyDown={(e) => {
                  if (e.key === "Enter" && dbgQ.trim()) ask(dbgQ.trim());
                }}
                placeholder="Ask a question about recent flights..."
                style={{
                  flex: 1,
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
                className="btn btn-primary btn-sm"
                disabled={dbgLoading || !dbgQ.trim()}
                onClick={() => ask(dbgQ.trim())}
              >
                <MessageSquareCode size={14} /> Ask
              </button>
            </div>
            <div
              style={{
                marginTop: 12,
                background: "var(--elevated)",
                border: "1px solid var(--border)",
                borderRadius: 12,
                padding: 14,
                fontSize: 13.5,
                whiteSpace: "pre-wrap",
                minHeight: 130,
              }}
            >
              {dbgLoading ? (
                "Checking flight logs and telemetry..."
              ) : dbgAns ? (
                <>
                  <div className="mono" style={{ fontSize: 11.5, color: "var(--subtext)", marginBottom: 8 }}>
                    {dbgAns.provider} · {dbgAns.latency_ms} ms
                  </div>
                  <div>{dbgAns.answer}</div>
                  {dbgAns.cited_missions.length > 0 && (
                    <div className="chip-row" style={{ marginTop: 10, marginBottom: 0 }}>
                      {dbgAns.cited_missions.map((mid) => (
                        <button
                          key={mid}
                          type="button"
                          className="chip mono"
                          onClick={() => onSelectMissionById(mid)}
                        >
                          Jump: {mid}
                        </button>
                      ))}
                    </div>
                  )}
                </>
              ) : (
                <span style={{ color: "var(--subtext)" }}>
                  Tap a quick question above or type your own question.
                </span>
              )}
            </div>
          </div>
        )}
      </div>
    </div>
  );
}
