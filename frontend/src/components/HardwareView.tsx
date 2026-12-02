import { useState } from "react";
import { Cpu, Terminal, Webhook } from "lucide-react";
import type { FleetConfig, FleetStatus } from "../types";

interface HardwareViewProps {
  fleetStatus: FleetStatus;
  vmsEvents: Array<Record<string, any>>;
  onSaveConfig: (cfg: FleetConfig) => Promise<void>;
}

export function HardwareView({ fleetStatus, vmsEvents, onSaveConfig }: HardwareViewProps) {
  const [adapter, setAdapter] = useState<FleetConfig["drone_adapter"]>(
    fleetStatus.config.drone_adapter
  );
  const [mavUri, setMavUri] = useState(fleetStatus.config.mavlink_uri);
  const [compUrl, setCompUrl] = useState(fleetStatus.config.companion_url);
  const [camUrl, setCamUrl] = useState(fleetStatus.config.camera_snapshot_url);
  const [saving, setSaving] = useState(false);

  return (
    <div className="two-col">
      <div className="stack">
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Cpu size={18} color="var(--accent)" /> Drone Hardware Connection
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
                <option value="mavlink">MAVLink v2 UDP (PX4 / ArduPilot / SITL)</option>
                <option value="http_companion">HTTP Companion Bridge (DJI Cloud / ROS 2)</option>
              </select>
            </div>
            <div className="field">
              <label>MAVLink v2 UDP Address</label>
              <input value={mavUri} onChange={(e) => setMavUri(e.target.value)} />
            </div>
            <div className="field">
              <label>Companion Bridge URL</label>
              <input
                placeholder="http://192.168.1.50:9000"
                value={compUrl}
                onChange={(e) => setCompUrl(e.target.value)}
              />
            </div>
            <div className="field">
              <label>Live Camera Snapshot URL (Optional)</label>
              <input
                placeholder="http://192.168.1.51/snapshot.jpg"
                value={camUrl}
                onChange={(e) => setCamUrl(e.target.value)}
              />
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
                    companion_url: compUrl,
                    camera_snapshot_url: camUrl,
                  });
                } finally {
                  setSaving(false);
                }
              }}
            >
              {saving ? "Applying..." : "Save Connection Settings"}
            </button>

            <details style={{ marginTop: 14 }}>
              <summary style={{ cursor: "pointer", fontSize: 13.5, color: "var(--subtext)" }}>
                View Raw Adapter Diagnostics
              </summary>
              <pre>{JSON.stringify(fleetStatus.adapter_status, null, 2)}</pre>
            </details>
          </div>
        </div>

        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Terminal size={18} color="var(--accent)" /> CLI &amp; MCP Server Commands
            </span>
          </div>
          <div className="panel-body">
            <p style={{ fontSize: 14, color: "var(--subtext)", marginBottom: 10 }}>
              Connect AI agents via MCP 2.x or export mission files directly from the command line:
            </p>
            <pre
              className="mono"
              style={{
                background: "var(--elevated)",
                padding: 12,
                borderRadius: 10,
                border: "1px solid var(--border)",
                fontSize: 13,
              }}
            >
{`drone-ops mcp
drone-ops verify-audit
drone-ops export-plan <MISSION_ID> --format qgc`}
            </pre>
          </div>
        </div>
      </div>

      <div className="panel">
        <div className="panel-head">
          <span className="panel-title">
            <Webhook size={18} color="var(--accent)" /> Outbound Alert Webhooks ({vmsEvents.length})
          </span>
        </div>
        <div className="panel-body stack">
          {vmsEvents.length === 0 ? (
            <div className="empty-state">No alert webhooks sent yet.</div>
          ) : (
            vmsEvents.slice(0, 12).map((ev) => (
              <div key={ev.delivery_id} className="card">
                <div
                  style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 8 }}
                >
                  <span className="badge badge-suppressed">HTTP {ev.status_code}</span>
                  <span className="mono" style={{ fontSize: 12.5, color: "var(--subtext)" }}>
                    {ev.event_type}
                  </span>
                </div>
                <div className="mono" style={{ fontSize: 12.5, color: "var(--subtext)", marginTop: 6 }}>
                  HMAC-SHA256: {String(ev.signature_sha256).slice(0, 28)}...
                </div>
                <details>
                  <summary style={{ cursor: "pointer", fontSize: 13, color: "var(--subtext)", marginTop: 6 }}>
                    Inspect Signed Payload
                  </summary>
                  <pre>{JSON.stringify(ev.payload, null, 2)}</pre>
                </details>
              </div>
            ))
          )}
        </div>
      </div>
    </div>
  );
}
