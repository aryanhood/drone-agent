import type { ScenarioDef, VisionResult } from "./types";

export interface HumanScenarioCopy {
  title: string;
  subtitle: string;
  severityLabel: string;
}

const SCENARIO_COPY: Record<string, HumanScenarioCopy> = {
  tank_farm_intrusion: {
    title: "Motion near West Tank",
    subtitle: "Fence sensor noticed activity near Crude Tank Farm West.",
    severityLabel: "High priority",
  },
  steam_vent_false_positive: {
    title: "Steam or smoke near Unit B",
    subtitle: "Heat sensor spotted a warm cloud by the pipes.",
    severityLabel: "Medium priority",
  },
  rotterdam_wind_abort: {
    title: "Windy weather check",
    subtitle: "Strong coastal gusts reported across the terminal.",
    severityLabel: "Weather notice",
  },
  metallic_glare_hold: {
    title: "Solar Glare on Tank 14 Roof",
    subtitle: "High specular glare detected — optical-to-thermal failover armed.",
    severityLabel: "Inspection",
  },
  crane_boom_daa: {
    title: "Dynamic Obstacle Corridor (4D DAA)",
    subtitle: "Moving harbor UAV & crane boom enter the 40m LiDAR/radar safety square.",
    severityLabel: "4D Avoidance",
  },
  inverter_thermal_hotspot: {
    title: "Hot spot at Solar Row 4",
    subtitle: "Power equipment running warmer than normal.",
    severityLabel: "High priority",
  },
  desert_glare_recovery: {
    title: "Glare check on Solar Panel B",
    subtitle: "Bright desert glare on panels — drone can drop lower for a clear shot.",
    severityLabel: "Inspection",
  },
  high_wind_shear_abort: {
    title: "Desert wind warning",
    subtitle: "Strong afternoon gusts across the solar field.",
    severityLabel: "Weather notice",
  },
  berth_night_intrusion: {
    title: "Motion near Berth 7",
    subtitle: "Night thermal camera check along the container dock.",
    severityLabel: "High priority",
  },
  crane_exhaust_false_positive: {
    title: "Warm exhaust near Cranes",
    subtitle: "Heat alert near the refrigerated containers.",
    severityLabel: "Medium priority",
  },
  tropical_squall_abort: {
    title: "Storm gust check",
    subtitle: "Heavy squall winds moving across the port.",
    severityLabel: "Weather notice",
  },
};

export function humanScenario(sc: ScenarioDef): HumanScenarioCopy {
  const mapped = SCENARIO_COPY[sc.scenario_id];
  if (mapped) return mapped;
  const cleanTitle = sc.title.replace(/\s*\([^)]*\)/g, "").replace(/→/g, "-").trim();
  return {
    title: cleanTitle || "Site Alert",
    subtitle: sc.challenge || "Tap to check weather, battery, and flight path.",
    severityLabel: "Site alert",
  };
}

export function humanFinding(vision: VisionResult | null | undefined, fallback: string): string {
  if (!vision) return fallback;
  if (!vision.detected) {
    return "The drone checked the area carefully and nothing unusual was found.";
  }
  const cleanLabel = vision.label.replace(/_/g, " ").trim();
  if (cleanLabel && !cleanLabel.includes("unreliable")) {
    const article = /^[aeiou]/i.test(cleanLabel) ? "an" : "a";
    return `Spotted ${article} ${cleanLabel} in the camera view.`;
  }
  return fallback;
}

export function shortObjectTag(label: string): string {
  const map: Record<string, string> = {
    unauthorized_vehicle_and_person: "Vehicle & person",
    thermal_hotspot: "Hot spot",
    steam_plume_or_smoke: "Steam / smoke",
  };
  if (map[label]) return map[label];
  return label.replace(/_/g, " ").trim();
}

export function humanReason(reasonCode: string, fallbackSummary: string): string {
  switch (reasonCode) {
    case "ESTOP_ACTIVE":
      return "Emergency Stop is on. Resume operations before flying.";
    case "REJECTED_BY_OPERATOR":
      return "You cancelled this flight before takeoff.";
    case "MANUAL_STANDBY_MODE":
      return "Automatic flights are paused right now.";
    case "DOCK_OFFLINE":
      return "The drone dock is offline and cannot launch right now.";
    case "LOW_BATTERY_BLOCK":
    case "INSUFFICIENT_ENERGY_RESERVE":
      return "Battery is too low to fly there and return safely.";
    case "BATTERY_CELL_UNDERVOLTAGE":
    case "BATTERY_THERMAL_LIMIT":
      return "Battery health check stopped takeoff to protect the pack.";
    case "HIGH_WIND_ABORT":
    case "EXCESSIVE_GUST_SHEAR":
    case "WIND_TRIANGLE_INFEASIBLE":
      return "Wind is too strong to fly safely right now.";
    case "NO_FLY_ZONE_BLOCK":
      return "That spot is inside an off-limits area.";
    case "OUTSIDE_SITE_PERIMETER":
      return "That spot is outside your site boundary.";
    case "NO_SAFE_CORRIDOR":
      return "No clear flight path around restricted areas.";
    case "GNSS_NO_3D_FIX":
    case "GNSS_DEGRADED":
      return "Waiting for a stronger GPS lock before takeoff.";
    case "EKF_INERTIAL_UNHEALTHY":
    case "EXCESSIVE_VIBRATION":
      return "Drone sensors need a quick check before takeoff.";
    case "C2_LINK_DEGRADED":
      return "Radio signal is too weak for a safe flight.";
    case "ALTITUDE_DATUM_MISMATCH":
      return "Waiting for accurate height reading before takeoff.";
    default:
      return fallbackSummary;
  }
}

export function humanVerdict(verdict: string): {
  label: string;
  tone: "incident" | "clear" | "suppressed" | "hold" | "abort";
  hint: string;
} {
  switch (verdict) {
    case "VERIFIED_INCIDENT":
      return {
        label: "Something unusual spotted",
        tone: "incident",
        hint: "Review the photo below. If it is normal work, mark it so future alarms stay quiet.",
      };
    case "ALL_CLEAR":
      return {
        label: "All clear",
        tone: "clear",
        hint: "The drone checked the spot and nothing unusual was found.",
      };
    case "SUPPRESSED_FALSE_POSITIVE":
      return {
        label: "Known normal spot",
        tone: "suppressed",
        hint: "Matches a spot you previously marked as normal.",
      };
    case "PERCEPTION_HOLD":
      return {
        label: "Camera view unclear",
        tone: "hold",
        hint: "Weather or lighting made it hard to see clearly, so the drone came home safely.",
      };
    case "ABORTED_PREFLIGHT":
      return {
        label: "Stay docked for safety",
        tone: "abort",
        hint: "Safety check prevented launch so nothing gets damaged.",
      };
    case "ESTOP_ABORTED":
      return {
        label: "Stopped by operator",
        tone: "abort",
        hint: "You triggered Emergency Stop.",
      };
    case "REJECTED_BY_OPERATOR":
      return {
        label: "Flight cancelled",
        tone: "abort",
        hint: "Takeoff was cancelled before launch.",
      };
    case "AWAITING_APPROVAL":
      return {
        label: "Waiting for your go-ahead",
        tone: "hold",
        hint: "Everything looks safe — confirm when you want the drone to launch.",
      };
    default:
      return {
        label: verdict,
        tone: "hold",
        hint: "",
      };
  }
}
