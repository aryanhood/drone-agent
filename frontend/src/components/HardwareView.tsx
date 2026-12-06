import { useEffect, useState } from "react";
import { Bell, Cpu } from "lucide-react";
import { humanVerdict } from "../humanize";
import type { FleetConfig, FleetStatus, SystemFsmStatus } from "../types";

interface HardwareViewProps {
  fleetStatus: FleetStatus;
  vmsEvents: Array<Record<string, any>>;
  systemFsm: SystemFsmStatus | null;
  onSaveConfig: (cfg: FleetConfig) => Promise<void>;
}

function readableEventName(eventType: string): string {
  const code = eventType.replace("drone.mission.", "").toUpperCase();
  return humanVerdict(code).label;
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

  const isSim = adapter === "digital_twin";
  const isConnected = Boolean(fleetStatus.adapter_status.connected);

  return (
    <div className="stack">
      <div className="two-col">
        {/* Card 1: Drone & Camera Connection */}
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Cpu size={17} color="var(--accent)" /> Drone &amp; Camera Connection
            </span>
            <span className={`badge ${isConnected ? "badge-suppressed" : "badge-abort"}`}>
              {isSim ? "Simulator Ready" : isConnected ? "Connected" : "Offline"}
            </span>
          </div>
          <div className="panel-body">
            <div className="field">
              <label>How do you want to fly?</label>
              <select
                value={adapter}
                onChange={(e) => setAdapter(e.target.value as FleetConfig["drone_adapter"])}
              >
                <option value="digital_twin">Practice Simulator (Built-in)</option>
                <option value="mavlink">Real Drone (MAVLink Radio / Cable)</option>
                <option value="ros2_bridge">ROS 2 Companion Computer</option>
                <option value="http_companion">Custom Edge Gateway</option>
              </select>
            </div>

            {isSim && (
              <div className="gcard-tip" style={{ marginBottom: 14 }}>
                Using the built-in practice simulator. Switch above whenever you want to connect physical hardware.
              </div>
            )}

            {adapter === "mavlink" && (
              <div className="row-2">
                <div className="field">
                  <label>Drone address (UDP, TCP, or Serial)</label>
                  <input
                    placeholder="udp:0.0.0.0:14540 | tcp:127.0.0.1:5760 | serial:COM3:115200"
                    value={mavUri}
                    onChange={(e) => setMavUri(e.target.value)}
                  />
                </div>
                <div className="field">
                  <label>Security key (optional)</label>
                  <input
                    type="password"
                    placeholder="Shared secret for signed commands"
                    value={mavSecret}
                    onChange={(e) => setMavSecret(e.target.value)}
                  />
                </div>
              </div>
            )}

            {adapter === "ros2_bridge" && (
              <div className="field">
                <label>ROS 2 bridge address</label>
                <input
                  placeholder="ws://127.0.0.1:9090"
                  value={ros2Url}
                  onChange={(e) => setRos2Url(e.target.value)}
                />
              </div>
            )}

            {adapter === "http_companion" && (
              <div className="field">
                <label>Edge gateway URL</label>
                <input
                  placeholder="http://192.168.1.50:9000"
                  value={compUrl}
                  onChange={(e) => setCompUrl(e.target.value)}
                />
              </div>
            )}

            <div className="row-2">
              <div className="field">
                <label>Camera photo link (optional)</label>
                <input
                  placeholder="http://192.168.1.51/snapshot.jpg"
                  value={camUrl}
                  onChange={(e) => setCamUrl(e.target.value)}
                />
              </div>
              <div className="field">
                <label>Live video stream link (optional)</label>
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
              {saving ? "Saving..." : "Save Connection"}
            </button>

            <div
              className="card"
              style={{
                marginTop: 14,
                borderColor: "var(--coral)",
                background: "var(--warning-soft, rgba(245, 158, 11, 0.08))",
                fontSize: 13,
              }}
            >
              <strong>Real-World Safety Reminder:</strong> Clicking <em>Stop Drone</em> tells the aircraft to return home over its
              main radio link. Real outdoor flights still require an independent emergency shutoff switch/parachute, a precision landing
              target on the box, dock lid/charger safety sensors, and onboard obstacle avoidance.
            </div>
          </div>
        </div>

        {/* Card 2: Notifications Sent to Security Team */}
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Bell size={17} color="var(--accent)" /> Alerts Sent ({vmsEvents.length})
            </span>
          </div>
          <div className="panel-body stack">
            {vmsEvents.length === 0 ? (
              <div className="empty-state">No external alerts sent yet.</div>
            ) : (
              vmsEvents.slice(0, 8).map((ev) => (
                <div key={ev.delivery_id} className="card">
                  <div
                    style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 8 }}
                  >
                    <strong style={{ fontSize: 14 }}>{readableEventName(String(ev.event_type))}</strong>
                    <span className="badge badge-suppressed">Delivered</span>
                  </div>
                  <div style={{ fontSize: 12.5, color: "var(--subtext)", marginTop: 4 }}>
                    {ev.timestamp ? new Date(String(ev.timestamp)).toLocaleString() : "Sent to alert system"}
                  </div>
                  <details>
                    <summary style={{ cursor: "pointer", fontSize: 12.5, color: "var(--subtext)", marginTop: 6 }}>
                      Technical details
                    </summary>
                    <pre>{JSON.stringify(ev.payload, null, 2)}</pre>
                  </details>
                </div>
              ))
            )}
          </div>
        </div>
      </div>

      {/* Collapsed Engineer Section */}
      <details className="card">
        <summary style={{ cursor: "pointer", fontWeight: 700, fontSize: 13.5, color: "var(--subtext)" }}>
          For Engineers (Advanced Diagnostics &amp; Commands)
        </summary>
        <div className="two-col" style={{ marginTop: 14 }}>
          <div className="stack">
            <div style={{ fontWeight: 700, fontSize: 13 }}>Adapter &amp; State Telemetry</div>
            <pre>{JSON.stringify({ adapter: fleetStatus.adapter_status, fsm: systemFsm }, null, 2)}</pre>
          </div>
          <div className="stack">
            <div style={{ fontWeight: 700, fontSize: 13 }}>ROS 2 &amp; CLI Tools</div>
            <pre>
{`ros2 run drone_ops_ros2_bridge drone_ops_bridge
drone-ops export-plan <MISSION_ID> --format ros2
drone-ops verify-audit
drone-ops mcp`}
            </pre>
          </div>
        </div>
      </details>
    </div>
  );
}
