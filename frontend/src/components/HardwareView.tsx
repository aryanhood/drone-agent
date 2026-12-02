import { useEffect, useState } from "react";
import { Activity, Cpu, Terminal, Webhook } from "lucide-react";
import type { FleetConfig, FleetStatus, SystemFsmStatus } from "../types";

interface HardwareViewProps {
  fleetStatus: FleetStatus;
  vmsEvents: Array<Record<string, any>>;
  systemFsm: SystemFsmStatus | null;
  onSaveConfig: (cfg: FleetConfig) => Promise<void>;
}

export function HardwareView({ fleetStatus, vmsEvents, systemFsm, onSaveConfig }: HardwareViewProps) {
  const [adapter, setAdapter] = useState<FleetConfig["drone_adapter"]>(
    fleetStatus.config.drone_adapter
  );
  const [mavUri, setMavUri] = useState(fleetStatus.config.mavlink_uri);
  const [mavSecret, setMavSecret] = useState(fleetStatus.config.mavlink_signing_secret || "");
  const [ros2Url, setRos2Url] = useState(fleetStatus.config.ros2_bridge_url || "ws://127.0.0.1:9090");
  const [compUrl, setCompUrl] = useState(fleetStatus.config.companion_url);
  const [camUrl, setCamUrl] = useState(fleetStatus.config.camera_snapshot_url);
  const [liveVidUrl, setLiveVidUrl] = useState(fleetStatus.config.live_video_url || "");
  const [saving, setSaving] = useState(false);

  useEffect(() => {
    setAdapter(fleetStatus.config.drone_adapter);
    setMavUri(fleetStatus.config.mavlink_uri);
    setMavSecret(fleetStatus.config.mavlink_signing_secret || "");
    setRos2Url(fleetStatus.config.ros2_bridge_url || "ws://127.0.0.1:9090");
    setCompUrl(fleetStatus.config.companion_url);
    setCamUrl(fleetStatus.config.camera_snapshot_url);
    setLiveVidUrl(fleetStatus.config.live_video_url || "");
  }, [fleetStatus.config]);

  return (
    <div className="two-col">
      <div className="stack">
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Cpu size={17} color="var(--accent)" /> Drone Hardware &amp; ROS 2 HAL
            </span>
            <span className={`badge ${fleetStatus.adapter_status.connected ? "badge-suppressed" : "badge-abort"}`}>
              {Boolean(fleetStatus.adapter_status.connected) ? "Connected" : "Offline"}
            </span>
          </div>
          <div className="panel-body">
            <div className="field">
              <label>Flight Controller Adapter</label>
              <select
                value={adapter}
                onChange={(e) => setAdapter(e.target.value as FleetConfig["drone_adapter"])}
              >
                <option value="digital_twin">Digital Twin Simulator (Built-in Physics)</option>
                <option value="mavlink">MAVLink v2 (UDP / TCP / Serial — PX4 / ArduPilot)</option>
                <option value="ros2_bridge">ROS 2 Bridge (rosbridge WebSocket + MAVROS2)</option>
                <option value="http_companion">HTTP Companion Bridge (HMAC-Signed Edge Gateway)</option>
              </select>
            </div>
            <div className="row-2">
              <div className="field">
                <label>MAVLink v2 Transport URI (udp: / tcp: / serial:)</label>
                <input
                  placeholder="udp:0.0.0.0:14540 | tcp:127.0.0.1:5760 | serial:COM3:115200"
                  value={mavUri}
                  onChange={(e) => setMavUri(e.target.value)}
                />
              </div>
              <div className="field">
                <label>MAVLink v2 SHA-256 Signing Secret (Optional)</label>
                <input
                  type="password"
                  placeholder="Shared secret for RF packet signing"
                  value={mavSecret}
                  onChange={(e) => setMavSecret(e.target.value)}
                />
              </div>
            </div>
            <div className="row-2">
              <div className="field">
                <label>ROS 2 Bridge WebSocket URL</label>
                <input
                  placeholder="ws://127.0.0.1:9090"
                  value={ros2Url}
                  onChange={(e) => setRos2Url(e.target.value)}
                />
              </div>
              <div className="field">
                <label>HTTP Companion Bridge URL</label>
                <input
                  placeholder="http://192.168.1.50:9000"
                  value={compUrl}
                  onChange={(e) => setCompUrl(e.target.value)}
                />
              </div>
            </div>
            <div className="row-2">
              <div className="field">
                <label>Live Camera Snapshot URL (http:// or rtsp://)</label>
                <input
                  placeholder="http://192.168.1.51/snapshot.jpg"
                  value={camUrl}
                  onChange={(e) => setCamUrl(e.target.value)}
                />
              </div>
              <div className="field">
                <label>Live Video Stream URL (MJPEG / WebRTC HTTP)</label>
                <input
                  placeholder="http://192.168.1.51:8889/cam"
                  value={liveVidUrl}
                  onChange={(e) => setLiveVidUrl(e.target.value)}
                />
              </div>
            </div>
            <button
              type="button"
              className="btn btn-primary"
              disabled={saving}
              onClick={async () => {
                setSaving(true);
                try {
                  await onSaveConfig({
                    ...fleetStatus.config,
                    drone_adapter: adapter,
                    mavlink_uri: mavUri,
                    mavlink_signing_secret: mavSecret,
                    ros2_bridge_url: ros2Url,
                    companion_url: compUrl,
                    camera_snapshot_url: camUrl,
                    live_video_url: liveVidUrl,
                  });
                } finally {
                  setSaving(false);
                }
              }}
            >
              {saving ? "Applying..." : "Save Connection Settings"}
            </button>

            <div
              className="card"
              style={{
                marginTop: 14,
                borderColor: "var(--coral)",
                background: "var(--warning-soft, rgba(245, 158, 11, 0.08))",
                fontSize: 12.5,
              }}
            >
              <strong>Hardware Safety Notice:</strong> Software C2 E-STOP triggers <code>MAV_CMD_NAV_RETURN_TO_LAUNCH</code> over
              the telemetry link. Real outdoor BVLOS flights still require an independent RF Flight Termination System (FTS),
              RTK base + visual dock precision landing, physical dock canopy/charger interlocks, and onboard Sense-and-Avoid.
            </div>

            <details style={{ marginTop: 14 }}>
              <summary style={{ cursor: "pointer", fontSize: 13, color: "var(--subtext)" }}>
                View Raw Adapter Diagnostics
              </summary>
              <pre>{JSON.stringify(fleetStatus.adapter_status, null, 2)}</pre>
            </details>
          </div>
        </div>

        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Activity size={17} color="var(--accent)" /> Aircraft FSM &amp; EventBus Telemetry
            </span>
            {systemFsm && (
              <span className="badge badge-info mono">FSM: {systemFsm.fsm.state}</span>
            )}
          </div>
          <div className="panel-body">
            {systemFsm ? (
              <div className="stack">
                <div className="telemetry-grid" style={{ margin: 0 }}>
                  <div className="metric-cell">
                    <div className="metric-k">Aircraft State</div>
                    <div className="metric-v">{systemFsm.fsm.state}</div>
                    <div className="metric-sub">
                      {systemFsm.fsm.estop_active ? "E-STOP Latched" : "Ready"}
                    </div>
                  </div>
                  <div className="metric-cell">
                    <div className="metric-k">FSM Transitions</div>
                    <div className="metric-v">{systemFsm.fsm.transition_count}</div>
                    <div className="metric-sub">Deterministic guard</div>
                  </div>
                  <div className="metric-cell">
                    <div className="metric-k">Bus Messages</div>
                    <div className="metric-v">{systemFsm.event_bus.total_published}</div>
                    <div className="metric-sub">Typed pub/sub</div>
                  </div>
                  <div className="metric-cell">
                    <div className="metric-k">VLM Engine</div>
                    <div className="metric-v" style={{ fontSize: 13 }}>
                      {fleetStatus.vlm_provider.split(" ")[0]}
                    </div>
                    <div className="metric-sub">{fleetStatus.vlm_provider}</div>
                  </div>
                </div>
                <details>
                  <summary style={{ cursor: "pointer", fontSize: 13, color: "var(--subtext)" }}>
                    Inspect EventBus Topic Counts &amp; FSM History
                  </summary>
                  <pre>{JSON.stringify(systemFsm, null, 2)}</pre>
                </details>
              </div>
            ) : (
              <div className="empty-state">Loading FSM &amp; EventBus status...</div>
            )}
          </div>
        </div>
      </div>

      <div className="stack">
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Webhook size={17} color="var(--accent)" /> Outbound Signed Alert Webhooks ({vmsEvents.length})
            </span>
          </div>
          <div className="panel-body stack">
            {vmsEvents.length === 0 ? (
              <div className="empty-state">No alert webhooks sent yet.</div>
            ) : (
              vmsEvents.slice(0, 10).map((ev) => (
                <div key={ev.delivery_id} className="card">
                  <div
                    style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 8 }}
                  >
                    <span className="badge badge-suppressed">HTTP {ev.status_code}</span>
                    <span className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
                      {ev.event_type}
                    </span>
                  </div>
                  <div className="mono" style={{ fontSize: 12, color: "var(--subtext)", marginTop: 6 }}>
                    HMAC-SHA256: {String(ev.signature_sha256).slice(0, 28)}...
                  </div>
                  <details>
                    <summary style={{ cursor: "pointer", fontSize: 12.5, color: "var(--subtext)", marginTop: 6 }}>
                      Inspect Signed Payload
                    </summary>
                    <pre>{JSON.stringify(ev.payload, null, 2)}</pre>
                  </details>
                </div>
              ))
            )}
          </div>
        </div>

        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Terminal size={17} color="var(--accent)" /> ROS 2, CLI &amp; MCP Commands
            </span>
          </div>
          <div className="panel-body">
            <p style={{ fontSize: 13.5, color: "var(--subtext)", marginBottom: 10 }}>
              Run the ROS 2 companion node, verify the cryptographic ledger, or export mission paths:
            </p>
            <pre
              className="mono"
              style={{
                background: "var(--elevated)",
                padding: 12,
                borderRadius: 10,
                border: "1px solid var(--border)",
                fontSize: 12.5,
                overflowX: "auto",
              }}
            >
{`ros2 run drone_ops_ros2_bridge drone_ops_bridge
drone-ops export-plan <MISSION_ID> --format ros2
drone-ops verify-audit
drone-ops mcp`}
            </pre>
          </div>
        </div>
      </div>
    </div>
  );
}
