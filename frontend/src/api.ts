import type {
  AuditVerification,
  DebugAnswer,
  FleetConfig,
  FleetStatus,
  LedgerEntry,
  MemoryEntry,
  MissionRecord,
  NoFlyZone,
  SiteProfile,
  SystemFsmStatus,
} from "./types";

async function req<T>(path: string, init?: RequestInit): Promise<T> {
  const res = await fetch(path, {
    headers: init?.body instanceof FormData ? undefined : { "Content-Type": "application/json" },
    ...init,
  });
  if (!res.ok) {
    const text = await res.text();
    throw new Error(text || `HTTP ${res.status}`);
  }
  return res.json() as Promise<T>;
}

export const api = {
  getFleetStatus: () => req<FleetStatus>("/api/v1/fleet/status"),
  updateFleetConfig: (cfg: FleetConfig) =>
    req<FleetConfig>("/api/v1/fleet/config", { method: "PUT", body: JSON.stringify(cfg) }),
  triggerEstop: (reason = "Operator Emergency Stop") =>
    req<{ estop_active: boolean }>("/api/v1/fleet/estop", {
      method: "POST",
      body: JSON.stringify({ reason }),
    }),
  clearEstop: () => req<{ estop_active: boolean }>("/api/v1/fleet/estop/clear", { method: "POST" }),

  listSites: () => req<SiteProfile[]>("/api/v1/sites"),
  saveSite: (site: SiteProfile) =>
    req<SiteProfile>("/api/v1/sites", { method: "POST", body: JSON.stringify(site) }),
  activateSite: (siteId: string) =>
    req<SiteProfile>(`/api/v1/sites/${encodeURIComponent(siteId)}/activate`, { method: "POST" }),
  addNfz: (siteId: string, nfz: NoFlyZone) =>
    req<SiteProfile>(`/api/v1/sites/${encodeURIComponent(siteId)}/nfz`, {
      method: "POST",
      body: JSON.stringify(nfz),
    }),
  removeNfz: (siteId: string, nfzId: string) =>
    req<SiteProfile>(
      `/api/v1/sites/${encodeURIComponent(siteId)}/nfz/${encodeURIComponent(nfzId)}`,
      { method: "DELETE" }
    ),

  planFlight: (body: {
    lat: number;
    lon: number;
    alt_m?: number;
    site_id?: string;
    wind_kmh?: number;
    battery_pct?: number;
  }) => req<{ inside_perimeter: boolean; flight_plan: any; energy_budget: any }>("/api/v1/flight/plan", {
    method: "POST",
    body: JSON.stringify(body),
  }),

  runScenario: (scenarioId: string, siteId?: string) =>
    req<MissionRecord>(
      `/api/v1/scenarios/${encodeURIComponent(scenarioId)}/run${
        siteId ? `?site_id=${encodeURIComponent(siteId)}` : ""
      }`,
      { method: "POST" }
    ),

  sendAlarm: (payload: Record<string, unknown>) =>
    req<MissionRecord>("/api/v1/flinks/alarm", { method: "POST", body: JSON.stringify(payload) }),

  approveMission: (missionId: string) =>
    req<MissionRecord>(`/api/v1/missions/${encodeURIComponent(missionId)}/approve`, {
      method: "POST",
    }),
  rejectMission: (missionId: string, reason = "Rejected by operator") =>
    req<MissionRecord>(`/api/v1/missions/${encodeURIComponent(missionId)}/reject`, {
      method: "POST",
      body: JSON.stringify({ reason }),
    }),

  uploadFrame: (formData: FormData) =>
    req<{ exif_gps: { lat: number | null; lon: number | null; alt_m: number | null }; mission: MissionRecord }>(
      "/api/v1/missions/inspect-upload",
      { method: "POST", body: formData }
    ),

  listMissions: (limit = 40, siteId?: string) =>
    req<MissionRecord[]>(
      `/api/v1/missions?limit=${limit}${siteId ? `&site_id=${encodeURIComponent(siteId)}` : ""}`
    ),

  listMemory: (siteId?: string) =>
    req<MemoryEntry[]>(
      `/api/v1/memory${siteId ? `?site_id=${encodeURIComponent(siteId)}` : ""}`
    ),
  pinMemory: (body: {
    mission_id: string;
    operator_note: string;
    ttl_hours?: number | null;
    allow_suppress_critical?: boolean;
  }) => req<MemoryEntry>("/api/v1/memory/feedback", { method: "POST", body: JSON.stringify(body) }),
  deleteMemory: (memoryId: string) =>
    req<{ deleted: boolean }>(`/api/v1/memory/${encodeURIComponent(memoryId)}`, {
      method: "DELETE",
    }),

  listVmsEvents: () => req<Array<Record<string, any>>>("/api/v1/mock-vms/events"),
  verifyAudit: () => req<AuditVerification>("/api/v1/audit/verify"),
  listAuditLedger: (limit = 80) => req<LedgerEntry[]>(`/api/v1/audit/ledger?limit=${limit}`),
  getSystemFsm: () => req<SystemFsmStatus>("/api/v1/system/fsm"),
  askDebugger: (question: string, mission_id?: string) =>
    req<DebugAnswer>("/api/v1/debug/ask", {
      method: "POST",
      body: JSON.stringify({ question, mission_id }),
    }),
  resetDemo: () => req<{ reset: boolean }>("/api/v1/reset", { method: "POST" }),
};
