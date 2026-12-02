import { Activity, MapPin, Moon, OctagonAlert, ShieldCheck, Sliders, Sun } from "lucide-react";
import type { FleetConfig, SiteProfile } from "../types";

export type AppView = "ops" | "sites" | "hardware" | "audit";

interface TopBarProps {
  view: AppView;
  onViewChange: (v: AppView) => void;
  sites: SiteProfile[];
  activeSiteId: string;
  onSelectSite: (siteId: string) => void;
  fleetConfig: FleetConfig;
  onAutonomyChange: (mode: FleetConfig["autonomy_mode"]) => void;
  theme: "light" | "dark";
  onToggleTheme: () => void;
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
  onToggleTheme,
  onTriggerEstop,
  onClearEstop,
}: TopBarProps) {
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
              <Activity size={16} /> Mission
            </button>
            <button
              type="button"
              className={`nav-pill ${view === "sites" ? "active" : ""}`}
              onClick={() => onViewChange("sites")}
            >
              <MapPin size={16} /> Sites
            </button>
            <button
              type="button"
              className={`nav-pill ${view === "hardware" ? "active" : ""}`}
              onClick={() => onViewChange("hardware")}
            >
              <Sliders size={16} /> Hardware
            </button>
            <button
              type="button"
              className={`nav-pill ${view === "audit" ? "active" : ""}`}
              onClick={() => onViewChange("audit")}
            >
              <ShieldCheck size={16} /> Audit
            </button>
          </nav>
        </div>

        <div className="topbar-right">
          <select
            className="select-pill"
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
            className="btn btn-icon"
            onClick={onToggleTheme}
            aria-label={theme === "light" ? "Switch to Dark Mode" : "Switch to Light Mode"}
            title={theme === "light" ? "Switch to Dark Mode" : "Switch to Light Mode"}
          >
            {theme === "light" ? <Moon size={17} /> : <Sun size={17} />}
          </button>

          <button
            type="button"
            className="btn btn-estop"
            onClick={onTriggerEstop}
            disabled={fleetConfig.estop_active}
          >
            <OctagonAlert size={16} /> E-STOP
          </button>
        </div>
      </header>

      {fleetConfig.estop_active && (
        <div className="estop-banner">
          <div>
            <strong>Emergency Stop Active:</strong>{" "}
            {fleetConfig.estop_reason || "Operator safety lock engaged"} — all launches are paused.
          </div>
          <button type="button" className="btn btn-sm" onClick={onClearEstop}>
            Clear E-STOP
          </button>
        </div>
      )}
    </>
  );
}
