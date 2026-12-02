import { Activity, MapPin, Moon, OctagonAlert, ShieldCheck, Sliders, Sun, Sunset } from "lucide-react";
import type { FleetConfig, SiteProfile } from "../types";

export type AppView = "ops" | "sites" | "hardware" | "audit";
export type ThemeMode = "light" | "dusk" | "dark";

interface TopBarProps {
  view: AppView;
  onViewChange: (v: AppView) => void;
  sites: SiteProfile[];
  activeSiteId: string;
  onSelectSite: (siteId: string) => void;
  fleetConfig: FleetConfig;
  onAutonomyChange: (mode: FleetConfig["autonomy_mode"]) => void;
  theme: ThemeMode;
  onCycleTheme: () => void;
  onTriggerEstop: () => void;
  onClearEstop: () => void;
}

export function TopBar({
  view,
  onViewChange,
  sites,
  activeSiteId,
  onSelectSite,
  fleetConfig,
  onAutonomyChange,
  theme,
  onCycleTheme,
  onTriggerEstop,
  onClearEstop,
}: TopBarProps) {
  const themeLabel =
    theme === "light" ? "Daylight" : theme === "dusk" ? "Calm Dusk" : "Night";

  return (
    <>
      <header className="topbar">
        <div className="topbar-left">
          <div className="brand">
            <div className="brand-mark">X2</div>
            <div className="brand-title">DroneOps</div>
          </div>

          <select
            className="select-pill"
            aria-label="Active Deployment Site"
            value={activeSiteId}
            onChange={(e) => onSelectSite(e.target.value)}
          >
            {sites.map((s) => (
              <option key={s.site_id} value={s.site_id}>
                {s.name}
              </option>
            ))}
          </select>

          <nav className="nav-pills" aria-label="Primary Navigation">
            <button
              type="button"
              className={`nav-pill ${view === "ops" ? "active" : ""}`}
              onClick={() => onViewChange("ops")}
            >
              <Activity size={15} /> Mission
            </button>
            <button
              type="button"
              className={`nav-pill ${view === "sites" ? "active" : ""}`}
              onClick={() => onViewChange("sites")}
            >
              <MapPin size={15} /> Sites
            </button>
            <button
              type="button"
              className={`nav-pill ${view === "hardware" ? "active" : ""}`}
              onClick={() => onViewChange("hardware")}
            >
              <Sliders size={15} /> Hardware
            </button>
            <button
              type="button"
              className={`nav-pill ${view === "audit" ? "active" : ""}`}
              onClick={() => onViewChange("audit")}
            >
              <ShieldCheck size={15} /> Audit
            </button>
          </nav>
        </div>

        <div className="topbar-right">
          <span
            className={`badge ${fleetConfig.drone_adapter === "digital_twin" ? "badge-info" : "badge-hold"}`}
            title="Distinguishes built-in physics simulator from live aircraft hardware links"
          >
            {fleetConfig.drone_adapter === "digital_twin" ? "SIMULATOR" : "LIVE HARDWARE"}
          </span>
          <select
            className="select-pill"
            style={{ maxWidth: 168 }}
            aria-label="Autonomy Mode"
            value={fleetConfig.autonomy_mode}
            onChange={(e) =>
              onAutonomyChange(e.target.value as FleetConfig["autonomy_mode"])
            }
          >
            <option value="AUTONOMOUS">Mode: Autonomous</option>
            <option value="SUPERVISED">Mode: Supervised</option>
            <option value="MANUAL_STANDBY">Mode: Standby</option>
          </select>

          <button
            type="button"
            className="btn btn-sm"
            style={{ minHeight: 36 }}
            onClick={onCycleTheme}
            aria-label={`Theme: ${themeLabel} (click to cycle)`}
            title="Cycle Daylight / Calm Dusk (6h shift) / Night theme"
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

          <button
            type="button"
            className="btn btn-estop"
            onClick={onTriggerEstop}
            disabled={fleetConfig.estop_active}
          >
            <OctagonAlert size={15} /> E-STOP
          </button>
        </div>
      </header>

      {fleetConfig.estop_active && (
        <div className="estop-banner">
          <div>
            <strong>Emergency Stop Active:</strong>{" "}
            {fleetConfig.estop_reason || "Operator safety lock engaged"} — all launches are locked.
          </div>
          <button type="button" className="btn btn-sm" onClick={onClearEstop}>
            Clear E-STOP
          </button>
        </div>
      )}
    </>
  );
}
