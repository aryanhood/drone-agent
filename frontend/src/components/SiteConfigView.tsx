import { useEffect, useState } from "react";
import { Download, MapPin, Plus, Shield, Trash2 } from "lucide-react";
import type { MemoryEntry, NoFlyZone, SiteProfile } from "../types";

interface SiteConfigViewProps {
  sites: SiteProfile[];
  activeSite: SiteProfile;
  memories: MemoryEntry[];
  onActivateSite: (siteId: string) => void;
  onSaveSite: (site: SiteProfile) => Promise<void>;
  onAddNfz: (siteId: string, nfz: NoFlyZone) => Promise<void>;
  onRemoveNfz: (siteId: string, nfzId: string) => Promise<void>;
  onDeleteMemory: (memoryId: string) => Promise<void>;
}

export function SiteConfigView({
  sites,
  activeSite,
  memories,
  onActivateSite,
  onSaveSite,
  onAddNfz,
  onRemoveNfz,
  onDeleteMemory,
}: SiteConfigViewProps) {
  const [newName, setNewName] = useState("");
  const [newRegion, setNewRegion] = useState("North America");
  const [newIndustry, setNewIndustry] = useState("Energy / Substation");
  const [newLat, setNewLat] = useState("37.4220");
  const [newLon, setNewLon] = useState("-122.0841");
  const [newRadiusM, setNewRadiusM] = useState("450");

  const [maxWind, setMaxWind] = useState(String(activeSite.safety.max_wind_kmh));
  const [minBat, setMinBat] = useState(String(activeSite.safety.min_launch_battery_pct));
  const [maxAlt, setMaxAlt] = useState(String(activeSite.safety.max_inspection_alt_m));
  const [maxGsd, setMaxGsd] = useState(String(activeSite.safety.max_gsd_cm_px));

  const [nfzName, setNfzName] = useState("Temporary Crane Area");
  const [nfzLat, setNfzLat] = useState(String((activeSite.dock_home.lat + 0.0008).toFixed(5)));
  const [nfzLon, setNfzLon] = useState(String((activeSite.dock_home.lon + 0.0008).toFixed(5)));
  const [nfzBuf, setNfzBuf] = useState("20");

  useEffect(() => {
    setMaxWind(String(activeSite.safety.max_wind_kmh));
    setMinBat(String(activeSite.safety.min_launch_battery_pct));
    setMaxAlt(String(activeSite.safety.max_inspection_alt_m));
    setMaxGsd(String(activeSite.safety.max_gsd_cm_px));
    setNfzLat(String((activeSite.dock_home.lat + 0.0008).toFixed(5)));
    setNfzLon(String((activeSite.dock_home.lon + 0.0008).toFixed(5)));
  }, [activeSite.site_id, activeSite.dock_home.lat, activeSite.dock_home.lon, activeSite.safety]);

  const handleCreateSite = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!newName.trim()) return;
    const lat = Number(newLat);
    const lon = Number(newLon);
    const rDegLat = Number(newRadiusM) / 111111;
    const rDegLon = Number(newRadiusM) / (111111 * Math.max(0.2, Math.cos((lat * Math.PI) / 180)));
    const slug = newName.trim().toLowerCase().replace(/[^a-z0-9]+/g, "_");
    const created: SiteProfile = {
      ...activeSite,
      site_id: `${slug}_${Date.now().toString().slice(-4)}`,
      name: newName.trim(),
      region: newRegion.trim(),
      industry: newIndustry.trim(),
      description: `Custom location (${newRadiusM} m site radius)`,
      dock_id: `DOCK_${slug.slice(0, 8).toUpperCase()}`,
      drone_id: `DRONE_${slug.slice(0, 8).toUpperCase()}`,
      dock_home: { lat, lon },
      perimeter: [
        { lat: Number((lat - rDegLat).toFixed(6)), lon: Number((lon - rDegLon).toFixed(6)) },
        { lat: Number((lat + rDegLat).toFixed(6)), lon: Number((lon - rDegLon).toFixed(6)) },
        { lat: Number((lat + rDegLat).toFixed(6)), lon: Number((lon + rDegLon).toFixed(6)) },
        { lat: Number((lat - rDegLat).toFixed(6)), lon: Number((lon + rDegLon).toFixed(6)) },
      ],
      no_fly_zones: [],
      scenarios: [],
      zone_frames: {},
    };
    await onSaveSite(created);
    onActivateSite(created.site_id);
    setNewName("");
  };

  return (
    <div className="two-col">
      <div className="stack">
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <MapPin size={18} color="var(--accent)" /> Your Sites
            </span>
            <a
              className="btn btn-sm"
              href={`/api/v1/sites/${encodeURIComponent(activeSite.site_id)}/export.geojson`}
              download
            >
              <Download size={14} /> Download map
            </a>
          </div>
          <div className="panel-body stack">
            {sites.map((s) => (
              <div
                key={s.site_id}
                className="card"
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  alignItems: "center",
                  gap: 12,
                  borderColor: s.site_id === activeSite.site_id ? "var(--accent)" : undefined,
                }}
              >
                <div>
                  <div style={{ fontWeight: 700, fontSize: 15 }}>{s.name}</div>
                  <div style={{ fontSize: 13, color: "var(--subtext)", marginTop: 2 }}>
                    {s.region} · {s.no_fly_zones.length} off-limits area(s)
                  </div>
                </div>
                <button
                  type="button"
                  className={`btn btn-sm ${s.site_id === activeSite.site_id ? "btn-primary" : ""}`}
                  onClick={() => onActivateSite(s.site_id)}
                >
                  {s.site_id === activeSite.site_id ? "Active" : "Use This Site"}
                </button>
              </div>
            ))}
          </div>
        </div>

        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Plus size={18} color="var(--accent)" /> Add a New Location
            </span>
          </div>
          <div className="panel-body">
            <form onSubmit={handleCreateSite}>
              <div className="field">
                <label>Location Name</label>
                <input
                  placeholder="e.g. West Solar Yard"
                  value={newName}
                  onChange={(e) => setNewName(e.target.value)}
                />
              </div>
              <div className="row-2">
                <div className="field">
                  <label>Region</label>
                  <input value={newRegion} onChange={(e) => setNewRegion(e.target.value)} />
                </div>
                <div className="field">
                  <label>Site Type</label>
                  <input value={newIndustry} onChange={(e) => setNewIndustry(e.target.value)} />
                </div>
              </div>
              <div className="row-3">
                <div className="field">
                  <label>Latitude</label>
                  <input value={newLat} onChange={(e) => setNewLat(e.target.value)} />
                </div>
                <div className="field">
                  <label>Longitude</label>
                  <input value={newLon} onChange={(e) => setNewLon(e.target.value)} />
                </div>
                <div className="field">
                  <label>Site radius (m)</label>
                  <input value={newRadiusM} onChange={(e) => setNewRadiusM(e.target.value)} />
                </div>
              </div>
              <button type="submit" className="btn btn-primary" style={{ width: "100%" }}>
                Save &amp; Switch to Location
              </button>
            </form>
          </div>
        </div>
      </div>

      <div className="stack">
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">
              <Shield size={18} color="var(--accent)" /> Flight Safety Rules &amp; Off-Limits Areas
            </span>
          </div>
          <div className="panel-body">
            <div className="row-2">
              <div className="field">
                <label>Strongest safe wind (km/h)</label>
                <input type="number" value={maxWind} onChange={(e) => setMaxWind(e.target.value)} />
              </div>
              <div className="field">
                <label>Minimum battery to launch (%)</label>
                <input type="number" value={minBat} onChange={(e) => setMinBat(e.target.value)} />
              </div>
              <div className="field">
                <label>Maximum flight height (m)</label>
                <input type="number" value={maxAlt} onChange={(e) => setMaxAlt(e.target.value)} />
              </div>
              <div className="field">
                <label>Photo clarity limit (cm/px)</label>
                <input type="number" step="0.1" value={maxGsd} onChange={(e) => setMaxGsd(e.target.value)} />
              </div>
            </div>
            <button
              type="button"
              className="btn btn-primary"
              style={{ marginBottom: 16 }}
              onClick={() =>
                onSaveSite({
                  ...activeSite,
                  safety: {
                    ...activeSite.safety,
                    max_wind_kmh: Number(maxWind),
                    min_launch_battery_pct: Number(minBat),
                    max_inspection_alt_m: Number(maxAlt),
                    max_gsd_cm_px: Number(maxGsd),
                  },
                })
              }
            >
              Save Safety Rules
            </button>

            <div style={{ fontSize: 13, fontWeight: 700, color: "var(--subtext)", marginBottom: 8 }}>
              Off-Limits Areas ({activeSite.no_fly_zones.length})
            </div>
            <div className="stack" style={{ marginBottom: 14 }}>
              {activeSite.no_fly_zones.map((n) => (
                <div
                  key={n.nfz_id}
                  className="card"
                  style={{ display: "flex", justifyContent: "space-between", alignItems: "center" }}
                >
                  <div>
                    <div style={{ fontWeight: 700, fontSize: 14.5 }}>
                      {n.name.replace(/\s*\bNFZ\b/gi, "").trim()}
                    </div>
                    <div style={{ fontSize: 12.5, color: "var(--subtext)" }}>
                      Keep {n.buffer_m} m away · Up to {n.max_alt_m} m high
                    </div>
                  </div>
                  <button
                    type="button"
                    className="btn btn-sm"
                    aria-label="Remove off-limits area"
                    onClick={() => onRemoveNfz(activeSite.site_id, n.nfz_id)}
                  >
                    <Trash2 size={14} />
                  </button>
                </div>
              ))}
            </div>

            <form
              onSubmit={async (e) => {
                e.preventDefault();
                const clat = Number(nfzLat);
                const clon = Number(nfzLon);
                const d = 0.00035;
                await onAddNfz(activeSite.site_id, {
                  nfz_id: `nfz_${Date.now().toString().slice(-4)}`,
                  name: nfzName,
                  polygon: [
                    { lat: clat - d, lon: clon - d },
                    { lat: clat + d, lon: clon - d },
                    { lat: clat + d, lon: clon + d },
                    { lat: clat - d, lon: clon + d },
                  ],
                  min_alt_m: 0,
                  max_alt_m: 250,
                  buffer_m: Number(nfzBuf),
                  reason: "User-added off-limits area",
                });
              }}
            >
              <div className="row-2">
                <div className="field">
                  <label>Area Name</label>
                  <input value={nfzName} onChange={(e) => setNfzName(e.target.value)} />
                </div>
                <div className="field">
                  <label>Safety space around it (m)</label>
                  <input type="number" value={nfzBuf} onChange={(e) => setNfzBuf(e.target.value)} />
                </div>
              </div>
              <div className="row-2">
                <div className="field">
                  <label>Center Latitude</label>
                  <input value={nfzLat} onChange={(e) => setNfzLat(e.target.value)} />
                </div>
                <div className="field">
                  <label>Center Longitude</label>
                  <input value={nfzLon} onChange={(e) => setNfzLon(e.target.value)} />
                </div>
              </div>
              <button type="submit" className="btn" style={{ width: "100%" }}>
                + Add Off-Limits Area
              </button>
            </form>
          </div>
        </div>

        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">Marked Normal Spots ({memories.length})</span>
          </div>
          <div className="panel-body stack">
            {memories.length === 0 ? (
              <div className="empty-state">No spots marked as normal for this site yet.</div>
            ) : (
              memories.map((m) => (
                <div
                  key={m.memory_id}
                  className="card"
                  style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 10 }}
                >
                  <div>
                    <div style={{ fontSize: 13.5, fontWeight: 700 }}>
                      {m.zone_id.replace(/_/g, " ")}
                    </div>
                    <div style={{ fontSize: 13.5, marginTop: 2 }}>{m.operator_note}</div>
                    <div style={{ fontSize: 12, color: "var(--subtext)", marginTop: 2 }}>
                      Ignored {m.hit_count} repeat alert(s) · {m.expires_at ? "Temporary" : "Always active"}
                    </div>
                  </div>
                  <button
                    type="button"
                    className="btn btn-sm"
                    aria-label="Remove normal spot"
                    onClick={() => onDeleteMemory(m.memory_id)}
                  >
                    <Trash2 size={14} />
                  </button>
                </div>
              ))
            )}
          </div>
        </div>
      </div>
    </div>
  );
}
