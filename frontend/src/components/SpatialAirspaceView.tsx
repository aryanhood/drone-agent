import { useEffect, useMemo, useRef, useState } from "react";
import {
  Box,
  Compass,
  Layers,
  LocateFixed,
  Minus,
  Navigation,
  Pause,
  Play,
  Plus,
  Send,
} from "lucide-react";
import type { FlightPlan, MemoryEntry, MissionRecord, SiteProfile, TelemetrySnapshot } from "../types";

export interface SpatialAirspaceViewProps {
  site: SiteProfile;
  activeMission: MissionRecord | null;
  liveTelemetry: TelemetrySnapshot | null;
  memories: MemoryEntry[];
  previewPlan: { lat: number; lon: number; flight_plan: FlightPlan; inside_perimeter: boolean } | null;
  onMapClickCoordinate: (lat: number, lon: number) => void;
  onDispatchCoordinate: (lat: number, lon: number) => void;
}

const TILE_SIZE = 256;
const EARTH_R = 6_371_000;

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

function latLonToEnu(lat: number, lon: number, originLat: number, originLon: number): [number, number] {
  const cos0 = Math.cos((originLat * Math.PI) / 180);
  const east = ((lon - originLon) * Math.PI) / 180 * cos0 * EARTH_R;
  const north = ((lat - originLat) * Math.PI) / 180 * EARTH_R;
  return [east, north];
}

export function SpatialAirspaceView({
  site,
  activeMission,
  liveTelemetry,
  memories,
  previewPlan,
  onMapClickCoordinate,
  onDispatchCoordinate,
}: SpatialAirspaceViewProps) {
  const containerRef = useRef<HTMLDivElement>(null);
  const [size, setSize] = useState({ w: 720, h: 410 });
  const [center, setCenter] = useState<[number, number]>([site.dock_home.lat, site.dock_home.lon]);
  const [zoom, setZoom] = useState<number>(16.0);
  const [viewMode, setViewMode] = useState<"2d" | "3d" | "satellite">("2d");
  const [clickedCoord, setClickedCoord] = useState<{ lat: number; lon: number } | null>(null);
  const [cursorCoord, setCursorCoord] = useState<{ lat: number; lon: number } | null>(null);

  // 3D AR Orbit Camera state
  const [camYawDeg, setCamYawDeg] = useState<number>(-34);
  const [camPitchDeg, setCamPitchDeg] = useState<number>(32);
  const [camZoom3D, setCamZoom3D] = useState<number>(1.0);

  // Trajectory Replay Scrubber state
  const history = activeMission?.telemetry_history ?? [];
  const [scrubIdx, setScrubIdx] = useState<number | null>(null);
  const [playing, setPlaying] = useState(false);

  const dragRef = useRef<{
    active: boolean;
    startX: number;
    startY: number;
    moved: boolean;
    startCenter: [number, number];
    startYaw: number;
    startPitch: number;
  }>({
    active: false,
    startX: 0,
    startY: 0,
    moved: false,
    startCenter: [site.dock_home.lat, site.dock_home.lon],
    startYaw: -34,
    startPitch: 32,
  });

  useEffect(() => {
    setCenter([site.dock_home.lat, site.dock_home.lon]);
    setZoom(16.0);
    setClickedCoord(null);
  }, [site.site_id, site.dock_home.lat, site.dock_home.lon]);

  useEffect(() => {
    if (!previewPlan) {
      setClickedCoord(null);
    }
  }, [previewPlan]);

  useEffect(() => {
    setScrubIdx(null);
    setPlaying(false);
  }, [activeMission?.mission_id]);

  useEffect(() => {
    if (!playing || history.length <= 1) return;
    const timer = window.setInterval(() => {
      setScrubIdx((prev) => {
        const next = prev === null ? 0 : prev + 1;
        if (next >= history.length) {
          setPlaying(false);
          return history.length - 1;
        }
        return next;
      });
    }, 520);
    return () => window.clearInterval(timer);
  }, [playing, history.length]);

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;
    const update = () => setSize({ w: el.clientWidth || 720, h: el.clientHeight || 410 });
    update();
    const obs = new ResizeObserver(update);
    obs.observe(el);
    return () => obs.disconnect();
  }, []);

  // Non-passive wheel handler so zoom works smoothly without scrolling the outer page
  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      if (viewMode === "3d") {
        setCamZoom3D((z) => Math.min(2.2, Math.max(0.55, z + (e.deltaY < 0 ? 0.1 : -0.1))));
      } else {
        setZoom((z) => Math.min(18.5, Math.max(13.5, z + (e.deltaY < 0 ? 0.35 : -0.35))));
      }
    };
    el.addEventListener("wheel", onWheel, { passive: false });
    return () => el.removeEventListener("wheel", onWheel);
  }, [viewMode]);

  const project2D = (lat: number, lon: number): [number, number] => {
    const [cx, cy] = latLonToWorldPx(center[0], center[1], zoom);
    const [px, py] = latLonToWorldPx(lat, lon, zoom);
    return [size.w / 2 + (px - cx), size.h / 2 + (py - cy)];
  };

  const unproject2D = (sx: number, sy: number): [number, number] => {
    const [cx, cy] = latLonToWorldPx(center[0], center[1], zoom);
    return worldPxToLatLon(cx + (sx - size.w / 2), cy + (sy - size.h / 2), zoom);
  };

  // 3D ENU perspective projector centered on dock_home
  const project3D = (east: number, north: number, up: number): { x: number; y: number; depth: number } => {
    const yaw = (camYawDeg * Math.PI) / 180;
    const pitch = (camPitchDeg * Math.PI) / 180;

    // Rotate around vertical Z (yaw)
    const x1 = east * Math.cos(yaw) - north * Math.sin(yaw);
    const y1 = east * Math.sin(yaw) + north * Math.cos(yaw);
    const z1 = up;

    // Pitch camera elevation (tilt down towards ground)
    const yc = y1 * Math.sin(pitch) + z1 * Math.cos(pitch);
    const depth = y1 * Math.cos(pitch) - z1 * Math.sin(pitch);

    const camDist = 680 / camZoom3D;
    const focal = 560;
    const denom = Math.max(120, camDist + depth);
    const scale = focal / denom;
    return {
      x: size.w / 2 + x1 * scale,
      y: size.h * 0.62 - yc * scale,
      depth,
    };
  };

  const projectGeo3D = (lat: number, lon: number, altM: number) => {
    const [e, n] = latLonToEnu(lat, lon, site.dock_home.lat, site.dock_home.lon);
    return project3D(e, n, altM);
  };

  const metersPerPx = useMemo(() => {
    return (156543.03392 * Math.cos((center[0] * Math.PI) / 180)) / Math.pow(2, zoom);
  }, [center, zoom]);

  const tileGrid = useMemo(() => {
    if (viewMode !== "satellite") return [];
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
  }, [viewMode, center, zoom, size.w, size.h]);

  const activePlan = previewPlan?.flight_plan || activeMission?.flight_plan || null;
  const scrubbedSnap =
    scrubIdx !== null && history[scrubIdx] ? history[scrubIdx] : null;
  const droneTel = liveTelemetry || scrubbedSnap || activeMission?.telemetry || null;

  const targetPoint = previewPlan
    ? { lat: previewPlan.lat, lon: previewPlan.lon, label: "Selected Point" }
    : activeMission
    ? { lat: activeMission.alarm.lat, lon: activeMission.alarm.lon, label: activeMission.alarm.zone_id }
    : null;

  const perimStr = site.perimeter.map((p) => project2D(p.lat, p.lon).join(",")).join(" ");
  const dockPt = project2D(site.dock_home.lat, site.dock_home.lon);
  const dronePt = droneTel ? project2D(droneTel.lat, droneTel.lon) : dockPt;

  const scaleMeters = Math.max(50, Math.round((100 * metersPerPx) / 50) * 50);
  const scalePx = Math.round(scaleMeters / metersPerPx);

  // Build 3D ENU grid lines
  const gridLines3D = useMemo(() => {
    if (viewMode !== "3d") return [];
    const lines: Array<{ x1: number; y1: number; x2: number; y2: number; major: boolean }> = [];
    for (let v = -360; v <= 360; v += 60) {
      const a = project3D(v, -360, 0);
      const b = project3D(v, 360, 0);
      lines.push({ x1: a.x, y1: a.y, x2: b.x, y2: b.y, major: v === 0 });
      const c = project3D(-360, v, 0);
      const d = project3D(360, v, 0);
      lines.push({ x1: c.x, y1: c.y, x2: d.x, y2: d.y, major: v === 0 });
    }
    return lines;
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [viewMode, camYawDeg, camPitchDeg, camZoom3D, size.w, size.h]);

  // Vertical Elevation Profile points
  const elevationPoints = useMemo(() => {
    const pts: Array<{ label: string; alt: number }> = [];
    if (history.length > 1) {
      history.forEach((h, idx) => {
        pts.push({ label: idx === 0 ? "DOCK" : h.state.slice(0, 4), alt: h.altitude_m });
      });
    } else if (activePlan && activePlan.waypoints.length > 0) {
      pts.push({ label: "DOCK", alt: 0 });
      activePlan.waypoints.forEach((w) => pts.push({ label: w.action.slice(0, 4), alt: w.alt_m }));
      activePlan.rth_waypoints.forEach((w) => pts.push({ label: w.action.slice(0, 4), alt: w.alt_m }));
    }
    return pts;
  }, [history, activePlan]);

  return (
    <div className="panel">
      <div className="panel-head">
        <span className="panel-title">
          <Navigation size={17} color="var(--accent)" /> Airspace &amp; Spatial Twin
        </span>
        <div style={{ display: "flex", gap: 6, alignItems: "center", flexWrap: "wrap" }}>
          <div className="nav-pills" style={{ padding: 3 }}>
            <button
              type="button"
              className={`nav-pill ${viewMode === "2d" ? "active" : ""}`}
              style={{ padding: "4px 10px", fontSize: 12.5 }}
              onClick={() => setViewMode("2d")}
            >
              2D Tactical
            </button>
            <button
              type="button"
              className={`nav-pill ${viewMode === "3d" ? "active" : ""}`}
              style={{ padding: "4px 10px", fontSize: 12.5 }}
              onClick={() => setViewMode("3d")}
            >
              <Box size={13} /> 3D Spatial
            </button>
            <button
              type="button"
              className={`nav-pill ${viewMode === "satellite" ? "active" : ""}`}
              style={{ padding: "4px 10px", fontSize: 12.5 }}
              onClick={() => setViewMode("satellite")}
            >
              <Layers size={13} /> Satellite
            </button>
          </div>
          <button
            type="button"
            className="btn btn-sm"
            onClick={() =>
              viewMode === "3d"
                ? setCamZoom3D((z) => Math.min(2.2, z + 0.15))
                : setZoom((z) => Math.min(18.5, z + 0.5))
            }
            title="Zoom in"
          >
            <Plus size={14} />
          </button>
          <button
            type="button"
            className="btn btn-sm"
            onClick={() =>
              viewMode === "3d"
                ? setCamZoom3D((z) => Math.max(0.55, z - 0.15))
                : setZoom((z) => Math.max(13.5, z - 0.5))
            }
            title="Zoom out"
          >
            <Minus size={14} />
          </button>
          <button
            type="button"
            className="btn btn-sm"
            onClick={() => {
              setCenter([site.dock_home.lat, site.dock_home.lon]);
              setZoom(16.0);
              setCamYawDeg(-34);
              setCamPitchDeg(32);
              setCamZoom3D(1.0);
            }}
            title="Center view"
          >
            <LocateFixed size={14} /> Center
          </button>
        </div>
      </div>

      <div className="panel-body">
        {clickedCoord && viewMode !== "3d" && (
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
              <div style={{ fontWeight: 600, fontSize: 13.5 }}>
                Target Coordinate:{" "}
                <span className="mono">
                  {clickedCoord.lat.toFixed(5)}, {clickedCoord.lon.toFixed(5)}
                </span>
              </div>
              {previewPlan?.flight_plan && (
                <div
                  style={{
                    fontSize: 13,
                    color: previewPlan.flight_plan.valid ? "var(--success-text)" : "var(--danger-text)",
                  }}
                >
                  {previewPlan.flight_plan.valid
                    ? `${previewPlan.flight_plan.detour_applied ? "Collision-free A* NFZ detour" : "Direct corridor clear"} · ${previewPlan.flight_plan.routed_distance_m.toFixed(0)} m (clearance ${previewPlan.flight_plan.min_nfz_clearance_m.toFixed(0)} m)`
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
          onMouseDown={(e) => {
            e.preventDefault();
            dragRef.current = {
              active: true,
              startX: e.clientX,
              startY: e.clientY,
              moved: false,
              startCenter: center,
              startYaw: camYawDeg,
              startPitch: camPitchDeg,
            };
          }}
          onMouseMove={(e) => {
            if (containerRef.current && viewMode !== "3d") {
              const rect = containerRef.current.getBoundingClientRect();
              const [clat, clon] = unproject2D(e.clientX - rect.left, e.clientY - rect.top);
              setCursorCoord({ lat: clat, lon: clon });
            }
            if (!dragRef.current.active) return;
            const dx = e.clientX - dragRef.current.startX;
            const dy = e.clientY - dragRef.current.startY;
            if (Math.abs(dx) > 4 || Math.abs(dy) > 4) {
              dragRef.current.moved = true;
            }
            if (viewMode === "3d") {
              setCamYawDeg(dragRef.current.startYaw + dx * 0.35);
              setCamPitchDeg(Math.min(78, Math.max(12, dragRef.current.startPitch + dy * 0.25)));
            } else {
              const [cx, cy] = latLonToWorldPx(
                dragRef.current.startCenter[0],
                dragRef.current.startCenter[1],
                zoom
              );
              setCenter(worldPxToLatLon(cx - dx, cy - dy, zoom));
            }
          }}
          onMouseLeave={() => {
            dragRef.current.active = false;
            setCursorCoord(null);
          }}
          onMouseUp={(e) => {
            const wasMoved = dragRef.current.moved;
            dragRef.current.active = false;
            if (!wasMoved && viewMode !== "3d" && containerRef.current) {
              const rect = containerRef.current.getBoundingClientRect();
              const [lat, lon] = unproject2D(e.clientX - rect.left, e.clientY - rect.top);
              const rounded = { lat: Number(lat.toFixed(6)), lon: Number(lon.toFixed(6)) };
              setClickedCoord(rounded);
              onMapClickCoordinate(rounded.lat, rounded.lon);
            }
          }}
        >
          {viewMode === "satellite" && (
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

          {viewMode !== "3d" ? (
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
                    stroke={viewMode === "2d" ? "rgba(148,163,184,0.12)" : "rgba(255,255,255,0.08)"}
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
                const pts = nfz.polygon.map((p) => project2D(p.lat, p.lon).join(",")).join(" ");
                const avgLat = nfz.polygon.reduce((a, p) => a + p.lat, 0) / nfz.polygon.length;
                const avgLon = nfz.polygon.reduce((a, p) => a + p.lon, 0) / nfz.polygon.length;
                const [lx, ly] = project2D(avgLat, avgLon);
                return (
                  <g key={nfz.nfz_id}>
                    <polygon
                      points={pts}
                      fill="rgba(239, 68, 68, 0.1)"
                      stroke="rgba(239, 68, 68, 0.32)"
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
                  x2={project2D(targetPoint.lat, targetPoint.lon)[0]}
                  y2={project2D(targetPoint.lat, targetPoint.lon)[1]}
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
                      .map((w) => project2D(w.lat, w.lon).join(","))
                      .join(" ")}
                    fill="none"
                    stroke="#fb923c"
                    strokeWidth="3"
                    strokeLinecap="round"
                    strokeLinejoin="round"
                  />
                  {activePlan.waypoints.map((w) => {
                    const [wx, wy] = project2D(w.lat, w.lon);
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
                const [mx, my] = project2D(mem.lat, mem.lon);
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
                    const [tx, ty] = project2D(targetPoint.lat, targetPoint.lon);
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
                <g transform={`translate(${dronePt[0]}, ${dronePt[1]}) rotate(${droneTel.heading_deg || 0})`}>
                  {droneTel.altitude_m > 1 && (
                    <polygon
                      points="0,0 -24,-54 24,-54"
                      fill={
                        droneTel.camera_mode === "thermal"
                          ? "rgba(251, 146, 60, 0.24)"
                          : "rgba(56, 189, 248, 0.22)"
                      }
                      stroke={droneTel.camera_mode === "thermal" ? "#fb923c" : "#38bdf8"}
                      strokeWidth="1"
                      strokeDasharray="3 3"
                    />
                  )}
                  <polygon points="0,-11 8,8 0,3.5 -8,8" fill="#38bdf8" stroke="#0f172a" strokeWidth="1.4" />
                </g>
              )}
            </svg>
          ) : (
            /* 3D Spatial AR Perspective Canvas */
            <svg
              width={size.w}
              height={size.h}
              style={{ position: "absolute", inset: 0, cursor: "grab" }}
            >
              <defs>
                <radialGradient id="spatial-glow" cx="50%" cy="55%" r="60%">
                  <stop offset="0%" stopColor="rgba(37, 99, 235, 0.16)" />
                  <stop offset="100%" stopColor="rgba(6, 10, 17, 0)" />
                </radialGradient>
              </defs>
              <rect width={size.w} height={size.h} fill="url(#spatial-glow)" />

              {/* ENU Ground Grid */}
              {gridLines3D.map((ln, i) => (
                <line
                  key={`g-${i}`}
                  x1={ln.x1}
                  y1={ln.y1}
                  x2={ln.x2}
                  y2={ln.y2}
                  stroke={ln.major ? "rgba(56, 189, 248, 0.26)" : "rgba(148, 163, 184, 0.12)"}
                  strokeWidth={ln.major ? 1.3 : 0.8}
                />
              ))}

              {/* Site Perimeter Ground Boundary */}
              <polygon
                points={site.perimeter
                  .map((p) => {
                    const pt = projectGeo3D(p.lat, p.lon, 0);
                    return `${pt.x},${pt.y}`;
                  })
                  .join(" ")}
                fill="rgba(59, 130, 246, 0.08)"
                stroke="#60a5fa"
                strokeWidth="1.8"
              />

              {/* Extruded 3D No-Fly Zone Airspace Volumes */}
              {site.no_fly_zones.map((nfz) => {
                const topAlt = Math.min(nfz.max_alt_m, 110);
                const basePts = nfz.polygon.map((p) => projectGeo3D(p.lat, p.lon, nfz.min_alt_m));
                const roofPts = nfz.polygon.map((p) => projectGeo3D(p.lat, p.lon, topAlt));
                const cx = roofPts.reduce((a, b) => a + b.x, 0) / roofPts.length;
                const cy = roofPts.reduce((a, b) => a + b.y, 0) / roofPts.length;
                return (
                  <g key={`3d-${nfz.nfz_id}`}>
                    <polygon
                      points={basePts.map((p) => `${p.x},${p.y}`).join(" ")}
                      fill="rgba(239, 68, 68, 0.2)"
                      stroke="rgba(248, 113, 113, 0.65)"
                      strokeWidth="1.4"
                    />
                    {basePts.map((bp, idx) => {
                      const nextIdx = (idx + 1) % basePts.length;
                      const rp = roofPts[idx];
                      const bp2 = basePts[nextIdx];
                      const rp2 = roofPts[nextIdx];
                      return (
                        <polygon
                          key={`wall-${idx}`}
                          points={`${bp.x},${bp.y} ${bp2.x},${bp2.y} ${rp2.x},${rp2.y} ${rp.x},${rp.y}`}
                          fill="rgba(239, 68, 68, 0.14)"
                          stroke="rgba(248, 113, 113, 0.45)"
                          strokeWidth="1"
                        />
                      );
                    })}
                    <polygon
                      points={roofPts.map((p) => `${p.x},${p.y}`).join(" ")}
                      fill="rgba(239, 68, 68, 0.25)"
                      stroke="#f87171"
                      strokeWidth="1.8"
                      strokeDasharray="4 3"
                    />
                    <text
                      x={cx}
                      y={cy}
                      textAnchor="middle"
                      fill="#fecaca"
                      stroke="#0f172a"
                      strokeWidth="3"
                      paintOrder="stroke"
                      fontSize="11.5"
                      fontWeight="600"
                    >
                      {nfz.name} ({nfz.max_alt_m}m)
                    </text>
                  </g>
                );
              })}

              {/* 3D Flight Path + Ground Shadow Ribbon */}
              {activePlan && activePlan.waypoints.length > 1 && (
                <g>
                  <polyline
                    points={activePlan.waypoints
                      .map((w) => {
                        const gp = projectGeo3D(w.lat, w.lon, 0);
                        return `${gp.x},${gp.y}`;
                      })
                      .join(" ")}
                    fill="none"
                    stroke="rgba(251, 146, 60, 0.32)"
                    strokeWidth="2"
                    strokeDasharray="4 4"
                  />
                  <polyline
                    points={activePlan.waypoints
                      .map((w) => {
                        const ap = projectGeo3D(w.lat, w.lon, w.alt_m);
                        return `${ap.x},${ap.y}`;
                      })
                      .join(" ")}
                    fill="none"
                    stroke="#fb923c"
                    strokeWidth="3.2"
                    strokeLinecap="round"
                    strokeLinejoin="round"
                  />
                  {activePlan.waypoints.map((w) => {
                    const gp = projectGeo3D(w.lat, w.lon, 0);
                    const ap = projectGeo3D(w.lat, w.lon, w.alt_m);
                    return (
                      <g key={`wp3d-${w.seq}`}>
                        <line
                          x1={gp.x}
                          y1={gp.y}
                          x2={ap.x}
                          y2={ap.y}
                          stroke="rgba(253, 224, 71, 0.45)"
                          strokeWidth="1.2"
                          strokeDasharray="3 3"
                        />
                        <circle
                          cx={ap.x}
                          cy={ap.y}
                          r={w.action === "INSPECT" ? 5.5 : 4}
                          fill={w.action === "INSPECT" ? "#f97316" : "#fde047"}
                          stroke="#0f172a"
                          strokeWidth="1.4"
                        />
                      </g>
                    );
                  })}
                </g>
              )}

              {/* Dock Launchpad in 3D */}
              {(() => {
                const dp = projectGeo3D(site.dock_home.lat, site.dock_home.lon, 0);
                return (
                  <g>
                    <circle cx={dp.x} cy={dp.y} r="9" fill="#10b981" stroke="#ecfdf5" strokeWidth="2" />
                    <text
                      x={dp.x + 12}
                      y={dp.y + 4}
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
                  </g>
                );
              })()}

              {/* 3D Drone + AR Sensor Frustum Cone */}
              {droneTel &&
                (() => {
                  const airPt = projectGeo3D(droneTel.lat, droneTel.lon, droneTel.altitude_m);
                  const groundPt = projectGeo3D(droneTel.lat, droneTel.lon, 0);
                  const coneColor =
                    droneTel.camera_mode === "thermal"
                      ? "rgba(251, 146, 60, 0.25)"
                      : "rgba(56, 189, 248, 0.24)";
                  const coneStroke = droneTel.camera_mode === "thermal" ? "#fb923c" : "#38bdf8";
                  const footprintR = Math.max(10, Math.min(34, droneTel.altitude_m * 0.42));
                  return (
                    <g>
                      {droneTel.altitude_m > 1 && (
                        <>
                          <polygon
                            points={`${airPt.x},${airPt.y} ${groundPt.x - footprintR},${groundPt.y + 5} ${groundPt.x + footprintR},${groundPt.y + 5}`}
                            fill={coneColor}
                            stroke={coneStroke}
                            strokeWidth="1"
                            strokeDasharray="3 3"
                          />
                          <ellipse
                            cx={groundPt.x}
                            cy={groundPt.y}
                            rx={footprintR}
                            ry={footprintR * 0.45}
                            fill={coneColor}
                            stroke={coneStroke}
                            strokeWidth="1.2"
                          />
                        </>
                      )}
                      <circle cx={airPt.x} cy={airPt.y} r="7" fill="#38bdf8" stroke="#f8fafc" strokeWidth="2" />
                      <text
                        x={airPt.x + 11}
                        y={airPt.y - 6}
                        fill="#e0f2fe"
                        stroke="#0f172a"
                        strokeWidth="3"
                        paintOrder="stroke"
                        fontSize="11.5"
                        fontWeight="700"
                        fontFamily="var(--font-mono)"
                      >
                        {droneTel.altitude_m.toFixed(0)}m AGL · {droneTel.camera_mode.toUpperCase()}
                      </text>
                    </g>
                  );
                })()}
            </svg>
          )}

          {/* Top-Row Minimalist Frosted AR Spatial HUD */}
          <div className="map-overlay-row" style={{ top: 10 }}>
            <div className="map-float-pill mono">
              <Compass size={13} color="#38bdf8" />
              <span>
                {droneTel
                  ? `HDG ${Math.round(droneTel.heading_deg)}° · ${droneTel.altitude_m.toFixed(0)}m · ${droneTel.wind_kmh} km/h · ${Math.round(droneTel.battery_pct)}% · ${droneTel.camera_mode.toUpperCase()}`
                  : `${site.region} · ${site.dock_id}`}
              </span>
            </div>

            <div className="map-float-pill mono" style={{ flexShrink: 0 }}>
              {viewMode === "3d"
                ? `Drag to orbit · ${Math.round(camYawDeg)}°/${Math.round(camPitchDeg)}°`
                : cursorCoord
                ? `${cursorCoord.lat.toFixed(5)}, ${cursorCoord.lon.toFixed(5)}`
                : "Click map to plan"}
            </div>
          </div>

          {/* Bottom-Row Playback Scrubber & Scale Bar */}
          {(history.length > 1 || viewMode !== "3d") && (
            <div className="map-overlay-row" style={{ bottom: 10 }}>
              {history.length > 1 ? (
                <div className="playback-bar" onMouseDown={(e) => e.stopPropagation()}>
                  <button
                    type="button"
                    className="btn btn-sm"
                    style={{ minHeight: 24, padding: "2px 8px", borderRadius: 999 }}
                    onClick={() => {
                      if (playing) {
                        setPlaying(false);
                      } else {
                        if (scrubIdx === null || scrubIdx >= history.length - 1) setScrubIdx(0);
                        setPlaying(true);
                      }
                    }}
                  >
                    {playing ? <Pause size={12} /> : <Play size={12} />}
                  </button>
                  <input
                    type="range"
                    min={0}
                    max={history.length - 1}
                    value={scrubIdx ?? history.length - 1}
                    onChange={(e) => {
                      setPlaying(false);
                      setScrubIdx(Number(e.target.value));
                    }}
                    aria-label="Mission Trajectory Replay"
                  />
                  <span className="mono" style={{ whiteSpace: "nowrap" }}>
                    {(droneTel?.state || "DOCKED").slice(0, 10)} {(scrubIdx ?? history.length - 1) + 1}/{history.length}
                  </span>
                </div>
              ) : (
                <div />
              )}

              {viewMode !== "3d" && (
                <div className="map-float-pill mono" style={{ flexShrink: 0 }}>
                  <span
                    style={{
                      display: "inline-block",
                      width: Math.min(96, Math.max(26, scalePx)),
                      height: 3,
                      background: "#f8fafc",
                    }}
                  />
                  {scaleMeters} m
                </div>
              )}
            </div>
          )}
        </div>

        {/* Vertical Elevation & NFZ Clearance Profile */}
        {elevationPoints.length >= 2 && (
          <div className="elevation-strip">
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                fontSize: 12,
                color: "var(--subtext)",
                marginBottom: 4,
              }}
            >
              <span style={{ fontWeight: 600 }}>Vertical Altitude Profile (m AGL)</span>
              <span className="mono">
                Max {Math.max(...elevationPoints.map((p) => p.alt)).toFixed(0)}m ·{" "}
                {activeMission?.recovery_attempts?.length
                  ? "Includes Autonomous Glare Descent"
                  : "NFZ-Cleared Corridor"}
              </span>
            </div>
            <svg width="100%" height="56" viewBox="0 0 600 56" preserveAspectRatio="none">
              {(() => {
                const maxAlt = Math.max(50, ...elevationPoints.map((p) => p.alt)) * 1.15;
                const coords = elevationPoints.map((pt, idx) => {
                  const x = (idx / Math.max(1, elevationPoints.length - 1)) * 580 + 10;
                  const y = 48 - (pt.alt / maxAlt) * 40;
                  return { x, y, ...pt };
                });
                const poly = coords.map((c) => `${c.x},${c.y}`).join(" ");
                return (
                  <>
                    <polyline
                      points={poly}
                      fill="none"
                      stroke="var(--accent)"
                      strokeWidth="2.4"
                      strokeLinecap="round"
                      strokeLinejoin="round"
                    />
                    {coords.map((c, idx) => (
                      <circle key={idx} cx={c.x} cy={c.y} r="3.2" fill="var(--coral)" />
                    ))}
                  </>
                );
              })()}
            </svg>
          </div>
        )}

        <div className="map-legend">
          <span className="legend-item">
            <span className="swatch" style={{ background: "#60a5fa" }} /> Site Boundary
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#f87171" }} /> No-Fly Zone
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#fb923c" }} /> Safe A* Path
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#10b981" }} /> Drone Dock
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#38bdf8" }} /> Drone &amp; Sensor FOV
          </span>
          <span className="legend-item">
            <span className="swatch" style={{ background: "#facc15" }} /> Silenced Pin
          </span>
        </div>
      </div>
    </div>
  );
}
