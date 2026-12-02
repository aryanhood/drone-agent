import { useEffect, useMemo, useRef, useState } from "react";
import { Compass, Layers, LocateFixed, Minus, Navigation, Plus, Send } from "lucide-react";
import type { FlightPlan, MemoryEntry, MissionRecord, SiteProfile, TelemetrySnapshot } from "../types";

interface TacticalMapProps {
  site: SiteProfile;
  activeMission: MissionRecord | null;
  liveTelemetry: TelemetrySnapshot | null;
  memories: MemoryEntry[];
  previewPlan: { lat: number; lon: number; flight_plan: FlightPlan; inside_perimeter: boolean } | null;
  onMapClickCoordinate: (lat: number, lon: number) => void;
  onDispatchCoordinate: (lat: number, lon: number) => void;
}

const TILE_SIZE = 256;

function latLonToWorldPx(lat: number, lon: number, zoom: number): [number, number] {
  const scale = TILE_SIZE * Math.pow(2, zoom);
  const x = ((lon + 180) / 360) * scale;
  const sinLat = Math.sin((lat * Math.PI) / 180);
  const clamped = Math.min(Math.max(sinLat, -0.9999), 0.9999);
  const y = (0.5 - Math.log((1 + clamped) / (1 - clamped)) / (4 * Math.PI)) * scale;
  return [x, y];
}

function worldPxToLatLon(x: number, y: number, zoom: number): [number, number] {
  const scale = TILE_SIZE * Math.pow(2, zoom);
  const lon = (x / scale) * 360 - 180;
  const n = Math.PI - (2 * Math.PI * y) / scale;
  const lat = (180 / Math.PI) * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)));
  return [lat, lon];
}

export function TacticalMap({
  site,
  activeMission,
  liveTelemetry,
  memories,
  previewPlan,
  onMapClickCoordinate,
  onDispatchCoordinate,
}: TacticalMapProps) {
  const containerRef = useRef<HTMLDivElement>(null);
  const [size, setSize] = useState({ w: 720, h: 375 });
  const [center, setCenter] = useState<[number, number]>([site.dock_home.lat, site.dock_home.lon]);
  const [zoom, setZoom] = useState<number>(16.0);
  const [mapStyle, setMapStyle] = useState<"tactical" | "satellite">("tactical");
  const [clickedCoord, setClickedCoord] = useState<{ lat: number; lon: number } | null>(null);
  const dragRef = useRef<{
    active: boolean;
    startX: number;
    startY: number;
    moved: boolean;
    startCenter: [number, number];
  }>({
    active: false,
    startX: 0,
    startY: 0,
    moved: false,
    startCenter: [site.dock_home.lat, site.dock_home.lon],
  });

  useEffect(() => {
    setCenter([site.dock_home.lat, site.dock_home.lon]);
    setZoom(16.0);
    setClickedCoord(null);
  }, [site.site_id, site.dock_home.lat, site.dock_home.lon]);

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;
    const update = () => setSize({ w: el.clientWidth || 720, h: el.clientHeight || 375 });
    update();
    const obs = new ResizeObserver(update);
    obs.observe(el);
    return () => obs.disconnect();
  }, []);

  const project = (lat: number, lon: number): [number, number] => {
    const [cx, cy] = latLonToWorldPx(center[0], center[1], zoom);
    const [px, py] = latLonToWorldPx(lat, lon, zoom);
    return [size.w / 2 + (px - cx), size.h / 2 + (py - cy)];
  };

  const unproject = (sx: number, sy: number): [number, number] => {
    const [cx, cy] = latLonToWorldPx(center[0], center[1], zoom);
    return worldPxToLatLon(cx + (sx - size.w / 2), cy + (sy - size.h / 2), zoom);
  };

  const metersPerPx = useMemo(() => {
    return (156543.03392 * Math.cos((center[0] * Math.PI) / 180)) / Math.pow(2, zoom);
  }, [center, zoom]);

  const tileGrid = useMemo(() => {
    if (mapStyle !== "satellite") return [];
    const intZ = Math.max(1, Math.min(18, Math.floor(zoom)));
    const [cx, cy] = latLonToWorldPx(center[0], center[1], intZ);
    const scaleFactor = Math.pow(2, zoom - intZ);
    const halfW = size.w / (2 * scaleFactor);
    const halfH = size.h / (2 * scaleFactor);
    const minTx = Math.floor((cx - halfW) / TILE_SIZE);
    const maxTx = Math.floor((cx + halfW) / TILE_SIZE);
    const minTy = Math.floor((cy - halfH) / TILE_SIZE);
    const maxTy = Math.floor((cy + halfH) / TILE_SIZE);
    const maxIndex = Math.pow(2, intZ);

    const tiles: Array<{ key: string; url: string; left: number; top: number; tilePx: number }> = [];
    for (let tx = minTx; tx <= maxTx; tx++) {
      for (let ty = minTy; ty <= maxTy; ty++) {
        if (ty < 0 || ty >= maxIndex) continue;
        const wrappedX = ((tx % maxIndex) + maxIndex) % maxIndex;
        const left = size.w / 2 + (tx * TILE_SIZE - cx) * scaleFactor;
        const top = size.h / 2 + (ty * TILE_SIZE - cy) * scaleFactor;
        tiles.push({
          key: `${intZ}_${wrappedX}_${ty}`,
          url: `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${intZ}/${ty}/${wrappedX}`,
          left,
          top,
          tilePx: TILE_SIZE * scaleFactor + 0.5,
        });
      }
    }
    return tiles;
  }, [mapStyle, center, zoom, size.w, size.h]);

  const activePlan = previewPlan?.flight_plan || activeMission?.flight_plan || null;
  const droneTel = liveTelemetry || activeMission?.telemetry || null;
  const targetPoint = previewPlan
    ? { lat: previewPlan.lat, lon: previewPlan.lon, label: "Selected Point" }
    : activeMission
    ? { lat: activeMission.alarm.lat, lon: activeMission.alarm.lon, label: activeMission.alarm.zone_id }
    : null;

  const perimStr = site.perimeter.map((p) => project(p.lat, p.lon).join(",")).join(" ");
  const dockPt = project(site.dock_home.lat, site.dock_home.lon);
  const dronePt = droneTel ? project(droneTel.lat, droneTel.lon) : dockPt;

  const scaleMeters = Math.max(50, Math.round((100 * metersPerPx) / 50) * 50);
  const scalePx = Math.round(scaleMeters / metersPerPx);

  return (
    <div className="panel">
      <div className="panel-head">
        <span className="panel-title">
          <Navigation size={18} color="var(--accent)" /> Site Map &amp; Flight Path
        </span>
        <div style={{ display: "flex", gap: 8, alignItems: "center" }}>
          <button
            type="button"
            className="btn btn-sm"
            onClick={() => setMapStyle((s) => (s === "tactical" ? "satellite" : "tactical"))}
          >
            <Layers size={14} /> {mapStyle === "tactical" ? "Grid View" : "Satellite"}
          </button>
          <button type="button" className="btn btn-sm" onClick={() => setZoom((z) => Math.min(18.5, z + 0.5))} title="Zoom in">
            <Plus size={14} />
          </button>
          <button type="button" className="btn btn-sm" onClick={() => setZoom((z) => Math.max(13.5, z - 0.5))} title="Zoom out">
            <Minus size={14} />
          </button>
          <button
            type="button"
            className="btn btn-sm"
            onClick={() => {
              setCenter([site.dock_home.lat, site.dock_home.lon]);
              setZoom(16.0);
            }}
            title="Center on Dock"
          >
            <LocateFixed size={14} /> Center
          </button>
        </div>
      </div>

      <div className="panel-body">
        {clickedCoord && (
          <div
            className="card"
            style={{
              marginBottom: 12,
              display: "flex",
              flexWrap: "wrap",
              alignItems: "center",
              justifyContent: "space-between",
              gap: 10,
            }}
          >
            <div>
              <div style={{ fontWeight: 600, fontSize: 14 }}>
                Selected Spot:{" "}
                <span className="mono">
                  {clickedCoord.lat.toFixed(5)}, {clickedCoord.lon.toFixed(5)}
                </span>
              </div>
              {previewPlan?.flight_plan && (
                <div
                  style={{
                    fontSize: 13.5,
                    color: previewPlan.flight_plan.valid ? "var(--success-text)" : "var(--danger-text)",
                  }}
                >
                  {previewPlan.flight_plan.valid
                    ? `${previewPlan.flight_plan.detour_applied ? "Safe detour planned around No-Fly Zone" : "Direct path clear"} · ${previewPlan.flight_plan.routed_distance_m.toFixed(0)} m`
                    : previewPlan.flight_plan.reason}
                </div>
              )}
            </div>
            <div style={{ display: "flex", gap: 8 }}>
              <button
                type="button"
                className="btn btn-primary btn-sm"
                disabled={!previewPlan?.flight_plan?.valid}
                onClick={() => onDispatchCoordinate(clickedCoord.lat, clickedCoord.lon)}
              >
                <Send size={13} /> Fly Here
              </button>
              <button type="button" className="btn btn-sm" onClick={() => setClickedCoord(null)}>
                Cancel
              </button>
            </div>
          </div>
        )}

        <div
          ref={containerRef}
          className="map-viewport"
          onWheel={(e) => {
            e.preventDefault();
            setZoom((z) => Math.min(18.5, Math.max(13.5, z + (e.deltaY < 0 ? 0.35 : -0.35))));
          }}
          onMouseDown={(e) => {
            dragRef.current = {
              active: true,
              startX: e.clientX,
              startY: e.clientY,
              moved: false,
              startCenter: center,
            };
          }}
          onMouseMove={(e) => {
            if (!dragRef.current.active) return;
            const dx = e.clientX - dragRef.current.startX;
            const dy = e.clientY - dragRef.current.startY;
            if (Math.abs(dx) > 4 || Math.abs(dy) > 4) {
              dragRef.current.moved = true;
            }
            const [cx, cy] = latLonToWorldPx(
              dragRef.current.startCenter[0],
              dragRef.current.startCenter[1],
              zoom
            );
            setCenter(worldPxToLatLon(cx - dx, cy - dy, zoom));
          }}
          onMouseUp={(e) => {
            const wasMoved = dragRef.current.moved;
            dragRef.current.active = false;
            if (!wasMoved && containerRef.current) {
              const rect = containerRef.current.getBoundingClientRect();
              const [lat, lon] = unproject(e.clientX - rect.left, e.clientY - rect.top);
              const rounded = { lat: Number(lat.toFixed(6)), lon: Number(lon.toFixed(6)) };
              setClickedCoord(rounded);
              onMapClickCoordinate(rounded.lat, rounded.lon);
            }
          }}
        >
          {mapStyle === "satellite" && (
            <div style={{ position: "absolute", inset: 0, overflow: "hidden", opacity: 0.78 }}>
              {tileGrid.map((t) => (
                <img
                  key={t.key}
                  src={t.url}
                  alt=""
                  draggable={false}
                  style={{
                    position: "absolute",
                    left: t.left,
                    top: t.top,
                    width: t.tilePx,
                    height: t.tilePx,
                    pointerEvents: "none",
                  }}
                />
              ))}
            </div>
          )}

          <svg
            width={size.w}
            height={size.h}
            style={{ position: "absolute", inset: 0, cursor: "crosshair" }}
          >
            <defs>
              <pattern id="enu-grid" width="44" height="44" patternUnits="userSpaceOnUse">
                <path
                  d="M 44 0 L 0 0 0 44"
                  fill="none"
                  stroke={mapStyle === "tactical" ? "rgba(148,163,184,0.12)" : "rgba(255,255,255,0.08)"}
                  strokeWidth="1"
                />
              </pattern>
            </defs>
            <rect width={size.w} height={size.h} fill="url(#enu-grid)" />

            <polygon
              points={perimStr}
              fill="rgba(59, 130, 246, 0.08)"
              stroke="#60a5fa"
              strokeWidth="2"
            />

            {site.no_fly_zones.map((nfz) => {
              const pts = nfz.polygon.map((p) => project(p.lat, p.lon).join(",")).join(" ");
              const avgLat = nfz.polygon.reduce((a, p) => a + p.lat, 0) / nfz.polygon.length;
              const avgLon = nfz.polygon.reduce((a, p) => a + p.lon, 0) / nfz.polygon.length;
              const [lx, ly] = project(avgLat, avgLon);
              return (
                <g key={nfz.nfz_id}>
                  <polygon
                    points={pts}
                    fill="rgba(239, 68, 68, 0.1)"
                    stroke="rgba(239, 68, 68, 0.3)"
                    strokeWidth={Math.max(4, (nfz.buffer_m / metersPerPx) * 2)}
                    strokeLinejoin="round"
                  />
                  <polygon
                    points={pts}
                    fill="rgba(239, 68, 68, 0.28)"
                    stroke="#f87171"
                    strokeWidth="2"
                    strokeDasharray="5 4"
                  />
                  <text
                    x={lx}
                    y={ly + 4}
                    textAnchor="middle"
                    fill="#fecaca"
                    stroke="#0f172a"
                    strokeWidth="3"
                    paintOrder="stroke"
                    fontSize="11.5"
                    fontWeight="600"
                    fontFamily="var(--font-sans)"
                  >
                    {nfz.name}
                  </text>
                </g>
              );
            })}

            {activePlan && activePlan.detour_applied && targetPoint && (
              <line
                x1={dockPt[0]}
                y1={dockPt[1]}
                x2={project(targetPoint.lat, targetPoint.lon)[0]}
                y2={project(targetPoint.lat, targetPoint.lon)[1]}
                stroke="#f87171"
                strokeWidth="1.6"
                strokeDasharray="5 5"
                opacity="0.7"
              />
            )}

            {activePlan && activePlan.waypoints.length > 1 && (
              <g>
                <polyline
                  points={activePlan.waypoints
                    .map((w) => project(w.lat, w.lon).join(","))
                    .join(" ")}
                  fill="none"
                  stroke="#fb923c"
                  strokeWidth="3"
                  strokeLinecap="round"
                  strokeLinejoin="round"
                />
                {activePlan.waypoints.map((w) => {
                  const [wx, wy] = project(w.lat, w.lon);
                  return (
                    <circle
                      key={`wp-${w.seq}`}
                      cx={wx}
                      cy={wy}
                      r={w.action === "INSPECT" ? 5.5 : 4}
                      fill={w.action === "INSPECT" ? "#f97316" : "#fde047"}
                      stroke="#0f172a"
                      strokeWidth="1.5"
                    />
                  );
                })}
              </g>
            )}

            {memories.map((mem) => {
              const [mx, my] = project(mem.lat, mem.lon);
              return (
                <g key={mem.memory_id}>
                  <circle
                    cx={mx}
                    cy={my}
                    r="7"
                    fill="rgba(250, 204, 21, 0.25)"
                    stroke="#facc15"
                    strokeWidth="2"
                  />
                  <text
                    x={mx - 4}
                    y={my - 12}
                    fill="#fde047"
                    stroke="#0f172a"
                    strokeWidth="3"
                    paintOrder="stroke"
                    fontSize="11"
                    fontWeight="600"
                    fontFamily="var(--font-mono)"
                  >
                    PIN: {mem.zone_id}
                  </text>
                </g>
              );
            })}

            {targetPoint && (
              <g>
                {(() => {
                  const [tx, ty] = project(targetPoint.lat, targetPoint.lon);
                  return (
                    <>
                      <circle
                        cx={tx}
                        cy={ty}
                        r="12"
                        fill="rgba(249, 115, 22, 0.18)"
                        stroke="#fb923c"
                        strokeWidth="2"
                      />
                      <text
                        x={tx + 15}
                        y={ty + 4}
                        fill="#f8fafc"
                        stroke="#0f172a"
                        strokeWidth="3"
                        paintOrder="stroke"
                        fontSize="12"
                        fontWeight="600"
                        fontFamily="var(--font-mono)"
                      >
                        {targetPoint.label}
                      </text>
                    </>
                  );
                })()}
              </g>
            )}

            <rect
              x={dockPt[0] - 8}
              y={dockPt[1] - 8}
              width="16"
              height="16"
              rx="4"
              fill="#10b981"
              stroke="#ecfdf5"
              strokeWidth="1.8"
            />
            <text
              x={dockPt[0] + 13}
              y={dockPt[1] + 4}
              fill="#a7f3d0"
              stroke="#0f172a"
              strokeWidth="3"
              paintOrder="stroke"
              fontSize="11.5"
              fontWeight="600"
              fontFamily="var(--font-mono)"
            >
              {site.dock_id}
            </text>

            {droneTel && (
              <g
                transform={`translate(${dronePt[0]}, ${dronePt[1]}) rotate(${droneTel.heading_deg || 0})`}
              >
                <polygon points="0,-11 8,8 0,3.5 -8,8" fill="#38bdf8" stroke="#0f172a" strokeWidth="1.4" />
              </g>
            )}
          </svg>

          <div className="map-float-pill mono" style={{ top: 12, left: 12 }}>
            <Compass size={14} color="#38bdf8" />
            N ↑ · {droneTel ? `Wind ${droneTel.wind_kmh} km/h` : site.region}
          </div>

          <div className="map-float-pill" style={{ bottom: 12, left: 12, pointerEvents: "none" }}>
            Click anywhere on map to preview route &amp; fly
          </div>

          <div className="map-float-pill mono" style={{ bottom: 12, right: 12, pointerEvents: "none" }}>
            <span
              style={{
                display: "inline-block",
                width: Math.min(120, Math.max(28, scalePx)),
                height: 3,
                background: "#f8fafc",
              }}
            />
            {scaleMeters} m
          </div>
        </div>

        <div className="map-legend">
          <span className="legend-item">
            <span className="swatch" style={{ background: "#60a5fa" }} /> Site Boundary
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#f87171" }} /> No-Fly Zone
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#fb923c" }} /> Safe Flight Path
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#10b981" }} /> Drone Dock
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#38bdf8" }} /> Drone Position
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#facc15" }} /> Silenced Pin
          </span>
        </div>
      </div>
    </div>
  );
}
