import { useEffect, useMemo, useRef, useState } from "react";
import {
  Box,
  Compass,
  Layers,
  LocateFixed,
  Map as MapIcon,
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
  fullScreen?: boolean;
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
  fullScreen = false,
  onMapClickCoordinate,
  onDispatchCoordinate,
}: SpatialAirspaceViewProps) {
  const containerRef = useRef<HTMLDivElement>(null);
  const [size, setSize] = useState({
    w: fullScreen ? (typeof window !== "undefined" ? window.innerWidth : 1280) : 720,
    h: fullScreen ? (typeof window !== "undefined" ? window.innerHeight : 760) : 410,
  });
  const [center, setCenter] = useState<[number, number]>([site.dock_home.lat, site.dock_home.lon]);
  const [zoom, setZoom] = useState<number>(16.0);
  const [viewMode, setViewMode] = useState<"map" | "satellite" | "3d">(fullScreen ? "map" : "satellite");
  const [clickedCoord, setClickedCoord] = useState<{ lat: number; lon: number } | null>(null);
  const [cursorCoord, setCursorCoord] = useState<{ lat: number; lon: number } | null>(null);

  // 3D Orbit Camera state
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
    const avoidIdx = (activeMission?.telemetry_history ?? []).findIndex(
      (snap) => snap.perception_envelope?.status === "AVOIDING",
    );
    setScrubIdx(avoidIdx >= 0 ? avoidIdx : null);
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
    const update = () => {
      const fallbackW = fullScreen && typeof window !== "undefined" ? window.innerWidth : 720;
      const fallbackH = fullScreen && typeof window !== "undefined" ? window.innerHeight : 410;
      setSize({ w: el.clientWidth || fallbackW, h: el.clientHeight || fallbackH });
    };
    update();
    const obs = new ResizeObserver(update);
    obs.observe(el);
    return () => obs.disconnect();
  }, [fullScreen]);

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

  const project3D = (east: number, north: number, up: number): { x: number; y: number; depth: number } => {
    const yaw = (camYawDeg * Math.PI) / 180;
    const pitch = (camPitchDeg * Math.PI) / 180;
    const x1 = east * Math.cos(yaw) - north * Math.sin(yaw);
    const y1 = east * Math.sin(yaw) + north * Math.cos(yaw);
    const z1 = up;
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
    if (viewMode === "3d") return [];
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
        const url =
          viewMode === "satellite"
            ? `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${intZ}/${ty}/${wrappedX}`
            : `https://tile.openstreetmap.org/${intZ}/${wrappedX}/${ty}.png`;
        tiles.push({
          key: `${viewMode}_${intZ}_${wrappedX}_${ty}`,
          url,
          left,
          top,
          tilePx: TILE_SIZE * scaleFactor + 0.5,
        });
      }
    }
    return tiles;
  }, [viewMode, center, zoom, size.w, size.h]);

  const activePlan = previewPlan?.flight_plan || activeMission?.flight_plan || null;
  const scrubbedSnap = scrubIdx !== null && history[scrubIdx] ? history[scrubIdx] : null;
  const droneTel = liveTelemetry || scrubbedSnap || activeMission?.telemetry || null;

  const targetPoint = previewPlan
    ? { lat: previewPlan.lat, lon: previewPlan.lon, label: "Selected Spot" }
    : activeMission
    ? { lat: activeMission.alarm.lat, lon: activeMission.alarm.lon, label: "Target" }
    : null;

  const perimStr = site.perimeter.map((p) => project2D(p.lat, p.lon).join(",")).join(" ");
  const dockPt = project2D(site.dock_home.lat, site.dock_home.lon);
  const dronePt = droneTel ? project2D(droneTel.lat, droneTel.lon) : dockPt;

  const scaleMeters = Math.max(50, Math.round((100 * metersPerPx) / 50) * 50);
  const scalePx = Math.round(scaleMeters / metersPerPx);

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

  const elevationPoints = useMemo(() => {
    if (fullScreen) return [];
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
  }, [fullScreen, history, activePlan]);

  const mapCanvas = (
    <div
      ref={containerRef}
      className={fullScreen ? "map-viewport map-viewport-full" : "map-viewport"}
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
          if (!fullScreen) {
            setClickedCoord(rounded);
          }
          onMapClickCoordinate(rounded.lat, rounded.lon);
        }
      }}
    >
      {viewMode !== "3d" && (
        <div
          className={`map-tile-layer ${viewMode === "map" ? "map-tile-street" : "map-tile-sat"}`}
        >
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
          style={{ position: "absolute", inset: 0, cursor: "pointer" }}
        >
          {/* Site Fence / Boundary */}
          <polygon
            points={perimStr}
            fill={viewMode === "map" ? "rgba(26, 115, 232, 0.05)" : "rgba(59, 130, 246, 0.08)"}
            stroke="#1a73e8"
            strokeWidth="2"
            strokeDasharray={fullScreen ? "6 4" : undefined}
          />

          {/* Restricted Off-Limits Zones */}
          {site.no_fly_zones.map((nfz) => {
            const pts = nfz.polygon.map((p) => project2D(p.lat, p.lon).join(",")).join(" ");
            const avgLat = nfz.polygon.reduce((a, p) => a + p.lat, 0) / nfz.polygon.length;
            const avgLon = nfz.polygon.reduce((a, p) => a + p.lon, 0) / nfz.polygon.length;
            const [lx, ly] = project2D(avgLat, avgLon);
            const cleanName = fullScreen ? nfz.name.replace(/\s*\bNFZ\b/gi, "").trim() : nfz.name;
            const labelW = Math.min(200, Math.max(84, cleanName.length * 6.8 + 18));
            return (
              <g key={nfz.nfz_id}>
                <polygon
                  points={pts}
                  fill="rgba(220, 38, 38, 0.16)"
                  stroke="rgba(220, 38, 38, 0.45)"
                  strokeWidth="1.5"
                  strokeDasharray="4 4"
                />
                {fullScreen ? (
                  <g transform={`translate(${lx}, ${ly})`}>
                    <rect
                      x={-labelW / 2}
                      y={-11}
                      width={labelW}
                      height={22}
                      rx={11}
                      fill="rgba(255,255,255,0.92)"
                      stroke="rgba(220,38,38,0.35)"
                      strokeWidth="1"
                    />
                    <text
                      x={0}
                      y={4}
                      textAnchor="middle"
                      fill="#b91c1c"
                      fontSize="11.5"
                      fontWeight="600"
                    >
                      {cleanName}
                    </text>
                  </g>
                ) : (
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
                )}
              </g>
            );
          })}

          {/* Safe Flight Path (Google Maps crisp white-cased blue route) */}
          {activePlan && activePlan.waypoints.length > 1 && (
            <g>
              <polyline
                points={activePlan.waypoints.map((w) => project2D(w.lat, w.lon).join(",")).join(" ")}
                fill="none"
                stroke="#ffffff"
                strokeWidth="6.5"
                strokeLinecap="round"
                strokeLinejoin="round"
                opacity="0.92"
              />
              <polyline
                points={activePlan.waypoints.map((w) => project2D(w.lat, w.lon).join(",")).join(" ")}
                fill="none"
                stroke={activePlan.valid ? "#1a73e8" : "#dc2626"}
                strokeWidth="3.6"
                strokeLinecap="round"
                strokeLinejoin="round"
              />
            </g>
          )}

          {/* Marked Normal Pins */}
          {memories.map((mem) => {
            const [mx, my] = project2D(mem.lat, mem.lon);
            return (
              <g key={mem.memory_id}>
                <circle cx={mx} cy={my} r="7" fill="#f59e0b" stroke="#ffffff" strokeWidth="2.2" />
                {fullScreen ? (
                  <g transform={`translate(${mx}, ${my - 18})`}>
                    <rect x={-30} y={-9} width={60} height={18} rx={9} fill="rgba(255,255,255,0.94)" stroke="#f59e0b" strokeWidth="1" />
                    <text x={0} y={3.5} textAnchor="middle" fill="#92400e" fontSize="10.5" fontWeight="600">
                      Normal
                    </text>
                  </g>
                ) : (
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
                )}
              </g>
            );
          })}

          {/* Selected Spot / Alert Pin */}
          {targetPoint && (
            <g>
              {(() => {
                const [tx, ty] = project2D(targetPoint.lat, targetPoint.lon);
                return (
                  <>
                    <circle cx={tx} cy={ty} r="14" fill="rgba(234, 67, 53, 0.22)" />
                    <circle cx={tx} cy={ty} r="7" fill="#ea4335" stroke="#ffffff" strokeWidth="2.5" />
                  </>
                );
              })()}
            </g>
          )}

          {/* Drone Dock Pin */}
          <g>
            <circle cx={dockPt[0]} cy={dockPt[1]} r="9" fill="#059669" stroke="#ffffff" strokeWidth="2.6" />
            {fullScreen ? (
              <g transform={`translate(${dockPt[0] + 34}, ${dockPt[1]})`}>
                <rect x={-22} y={-10} width={44} height={20} rx={10} fill="rgba(255,255,255,0.94)" stroke="#059669" strokeWidth="1.2" />
                <text x={0} y={4} textAnchor="middle" fill="#065f46" fontSize="11" fontWeight="700">
                  Dock
                </text>
              </g>
            ) : (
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
            )}
          </g>

          {/* Moving 4D Perception Safety Square & Dynamic Obstacle Tracks */}
          {droneTel?.perception_envelope && droneTel.perception_envelope.corners.length === 4 && (() => {
            const env = droneTel.perception_envelope;
            const envColors =
              env.status === "AVOIDING"
                ? { stroke: "#ef4444", fill: "rgba(239, 68, 68, 0.16)", labelBg: "#b91c1c" }
                : env.status === "TRACKING"
                ? { stroke: "#f59e0b", fill: "rgba(245, 158, 11, 0.14)", labelBg: "#b45309" }
                : { stroke: "#10b981", fill: "rgba(16, 185, 129, 0.11)", labelBg: "#047857" };
            const cornerPts = env.corners.map((c) => project2D(c.lat, c.lon));
            const topCorner = cornerPts.reduce((a, b) => (b[1] < a[1] ? b : a), cornerPts[0]);
            const boxLabel =
              env.status === "AVOIDING"
                ? "40m Envelope · AVOIDING"
                : env.status === "TRACKING"
                ? "40m Envelope · TRACKING"
                : "40m DAA Envelope";
            return (
              <g>
                <polygon
                  points={cornerPts.map((p) => p.join(",")).join(" ")}
                  fill={envColors.fill}
                  stroke={envColors.stroke}
                  strokeWidth="2.2"
                  strokeDasharray="6 3"
                />
                <g transform={`translate(${topCorner[0]}, ${topCorner[1] - 12})`}>
                  <rect
                    x={-68}
                    y={-9}
                    width={136}
                    height={18}
                    rx={9}
                    fill={envColors.labelBg}
                    opacity="0.92"
                  />
                  <text x={0} y={3.5} textAnchor="middle" fill="#ffffff" fontSize="10" fontWeight="700">
                    {boxLabel}
                  </text>
                </g>

                {env.tracks.map((trk, idx) => {
                  const [ox, oy] = project2D(trk.lat, trk.lon);
                  const trkColor =
                    trk.threat_level === "CRITICAL"
                      ? "#ef4444"
                      : trk.threat_level === "WARNING"
                      ? "#f59e0b"
                      : "#38bdf8";
                  const predPt =
                    trk.predicted_lat !== null && trk.predicted_lon !== null
                      ? project2D(trk.predicted_lat, trk.predicted_lon)
                      : null;
                  const tagText = trk.ttc_s !== null ? `${trk.label} · TTC ${trk.ttc_s.toFixed(1)}s` : trk.label;
                  const tagW = Math.min(220, Math.max(96, tagText.length * 6.2 + 16));
                  const labelY = idx % 2 === 0 ? oy + 19 : oy - 19;
                  return (
                    <g key={trk.track_id}>
                      {predPt && (
                        <line
                          x1={ox}
                          y1={oy}
                          x2={predPt[0]}
                          y2={predPt[1]}
                          stroke={trkColor}
                          strokeWidth="2"
                          strokeDasharray="4 3"
                        />
                      )}
                      {predPt && (
                        <circle
                          cx={predPt[0]}
                          cy={predPt[1]}
                          r="3.5"
                          fill="none"
                          stroke={trkColor}
                          strokeWidth="1.6"
                        />
                      )}
                      <polygon
                        points={`${ox},${oy - 7} ${ox + 7},${oy} ${ox},${oy + 7} ${ox - 7},${oy}`}
                        fill={trkColor}
                        stroke="#ffffff"
                        strokeWidth="1.8"
                      />
                      <g transform={`translate(${ox}, ${labelY})`}>
                        <rect
                          x={-tagW / 2}
                          y={-8}
                          width={tagW}
                          height={16}
                          rx={8}
                          fill="rgba(15, 23, 42, 0.88)"
                          stroke={trkColor}
                          strokeWidth="1"
                        />
                        <text x={0} y={3} textAnchor="middle" fill="#f8fafc" fontSize="9.5" fontWeight="600">
                          {tagText}
                        </text>
                      </g>
                    </g>
                  );
                })}
              </g>
            );
          })()}

          {/* Live / Replayed Drone Marker */}
          {droneTel && (
            <g transform={`translate(${dronePt[0]}, ${dronePt[1]}) rotate(${droneTel.heading_deg || 0})`}>
              {droneTel.altitude_m > 1 && (
                <polygon
                  points="0,0 -22,-48 22,-48"
                  fill={droneTel.camera_mode === "thermal" ? "rgba(249, 115, 22, 0.22)" : "rgba(26, 115, 232, 0.20)"}
                  stroke={droneTel.camera_mode === "thermal" ? "#f97316" : "#1a73e8"}
                  strokeWidth="1"
                  strokeDasharray="3 3"
                />
              )}
              <circle cx="0" cy="0" r="12" fill="rgba(26, 115, 232, 0.16)" />
              <polygon points="0,-10 7.5,7.5 0,3.5 -7.5,7.5" fill="#1a73e8" stroke="#ffffff" strokeWidth="2" />
            </g>
          )}
        </svg>
      ) : (
        /* 3D Perspective View */
        <svg width={size.w} height={size.h} style={{ position: "absolute", inset: 0, cursor: "grab" }}>
          <defs>
            <radialGradient id="spatial-glow" cx="50%" cy="55%" r="60%">
              <stop offset="0%" stopColor="rgba(37, 99, 235, 0.16)" />
              <stop offset="100%" stopColor="rgba(6, 10, 17, 0)" />
            </radialGradient>
          </defs>
          <rect width={size.w} height={size.h} fill="url(#spatial-glow)" />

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
                  {nfz.name}
                </text>
              </g>
            );
          })}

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
                stroke="rgba(56, 189, 248, 0.35)"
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
                stroke="#38bdf8"
                strokeWidth="3.2"
                strokeLinecap="round"
                strokeLinejoin="round"
              />
            </g>
          )}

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
                >
                  Dock
                </text>
              </g>
            );
          })()}

          {droneTel &&
            (() => {
              const airPt = projectGeo3D(droneTel.lat, droneTel.lon, droneTel.altitude_m);
              const groundPt = projectGeo3D(droneTel.lat, droneTel.lon, 0);
              const coneColor =
                droneTel.camera_mode === "thermal" ? "rgba(251, 146, 60, 0.25)" : "rgba(56, 189, 248, 0.24)";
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
                  {droneTel.perception_envelope && droneTel.perception_envelope.corners.length === 4 && (() => {
                    const env3d = droneTel.perception_envelope;
                    const envStroke =
                      env3d.status === "AVOIDING"
                        ? "#ef4444"
                        : env3d.status === "TRACKING"
                        ? "#f59e0b"
                        : "#10b981";
                    const envFill =
                      env3d.status === "AVOIDING"
                        ? "rgba(239, 68, 68, 0.16)"
                        : env3d.status === "TRACKING"
                        ? "rgba(245, 158, 11, 0.14)"
                        : "rgba(16, 185, 129, 0.12)";
                    const pts3d = env3d.corners.map((c) => projectGeo3D(c.lat, c.lon, droneTel.altitude_m));
                    return (
                      <g>
                        <polygon
                          points={pts3d.map((p) => `${p.x},${p.y}`).join(" ")}
                          fill={envFill}
                          stroke={envStroke}
                          strokeWidth="2"
                          strokeDasharray="5 3"
                        />
                        {env3d.tracks.map((trk) => {
                          const tp = projectGeo3D(trk.lat, trk.lon, trk.alt_m);
                          const pp =
                            trk.predicted_lat !== null && trk.predicted_lon !== null && trk.predicted_alt_m !== null
                              ? projectGeo3D(trk.predicted_lat, trk.predicted_lon, trk.predicted_alt_m)
                              : null;
                          const tc = trk.threat_level === "CRITICAL" ? "#ef4444" : "#f59e0b";
                          return (
                            <g key={`3d-${trk.track_id}`}>
                              {pp && (
                                <line
                                  x1={tp.x}
                                  y1={tp.y}
                                  x2={pp.x}
                                  y2={pp.y}
                                  stroke={tc}
                                  strokeWidth="2"
                                  strokeDasharray="4 3"
                                />
                              )}
                              <polygon
                                points={`${tp.x},${tp.y - 6} ${tp.x + 6},${tp.y} ${tp.x},${tp.y + 6} ${tp.x - 6},${tp.y}`}
                                fill={tc}
                                stroke="#ffffff"
                                strokeWidth="1.5"
                              />
                            </g>
                          );
                        })}
                      </g>
                    );
                  })()}
                  <circle cx={airPt.x} cy={airPt.y} r="7" fill="#38bdf8" stroke="#f8fafc" strokeWidth="2" />
                </g>
              );
            })()}
        </svg>
      )}

      {/* Non-fullscreen legacy HUD bars */}
      {!fullScreen && (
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
      )}

      {/* Fullscreen Google Maps-style floating bottom-right controls */}
      {fullScreen && (
        <div
          className="gmap-controls"
          onMouseDown={(e) => e.stopPropagation()}
          onClick={(e) => e.stopPropagation()}
        >
          <div className="gmap-layer-pills">
            <button
              type="button"
              className={`gmap-layer-btn ${viewMode === "map" ? "active" : ""}`}
              onClick={() => setViewMode("map")}
            >
              <MapIcon size={14} /> Map
            </button>
            <button
              type="button"
              className={`gmap-layer-btn ${viewMode === "satellite" ? "active" : ""}`}
              onClick={() => setViewMode("satellite")}
            >
              <Layers size={14} /> Satellite
            </button>
            <button
              type="button"
              className={`gmap-layer-btn ${viewMode === "3d" ? "active" : ""}`}
              onClick={() => setViewMode("3d")}
            >
              <Box size={14} /> 3D
            </button>
          </div>

          <div className="gmap-zoom-stack">
            <button
              type="button"
              className="gmap-icon-btn"
              onClick={() =>
                viewMode === "3d"
                  ? setCamZoom3D((z) => Math.min(2.2, z + 0.15))
                  : setZoom((z) => Math.min(18.5, z + 0.5))
              }
              title="Zoom in"
              aria-label="Zoom in"
            >
              <Plus size={16} />
            </button>
            <button
              type="button"
              className="gmap-icon-btn"
              onClick={() =>
                viewMode === "3d"
                  ? setCamZoom3D((z) => Math.max(0.55, z - 0.15))
                  : setZoom((z) => Math.max(13.5, z - 0.5))
              }
              title="Zoom out"
              aria-label="Zoom out"
            >
              <Minus size={16} />
            </button>
            <button
              type="button"
              className="gmap-icon-btn"
              onClick={() => {
                setCenter([site.dock_home.lat, site.dock_home.lon]);
                setZoom(16.0);
                setCamYawDeg(-34);
                setCamPitchDeg(32);
                setCamZoom3D(1.0);
              }}
              title="Center on dock"
              aria-label="Center on dock"
            >
              <LocateFixed size={16} />
            </button>
          </div>
        </div>
      )}

      {/* Playback scrubber (bottom-center in fullscreen, or bottom row in compact) */}
      {(history.length > 1 || (!fullScreen && viewMode !== "3d")) && (
        <div
          className={fullScreen ? "gmap-playback-wrap" : "map-overlay-row"}
          style={fullScreen ? undefined : { bottom: 10 }}
        >
          {history.length > 1 ? (
            <div
              className="playback-bar"
              onMouseDown={(e) => e.stopPropagation()}
              onClick={(e) => e.stopPropagation()}
            >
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
                aria-label={playing ? "Pause replay" : "Play replay"}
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
                aria-label="Flight replay"
              />
              {!fullScreen && (
                <span className="mono" style={{ whiteSpace: "nowrap" }}>
                  {(droneTel?.state || "DOCKED").slice(0, 10)} {(scrubIdx ?? history.length - 1) + 1}/{history.length}
                </span>
              )}
            </div>
          ) : (
            <div />
          )}

          {!fullScreen && viewMode !== "3d" && (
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
  );

  if (fullScreen) {
    return <div className="map-fullscreen">{mapCanvas}</div>;
  }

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
              className={`nav-pill ${viewMode === "map" ? "active" : ""}`}
              style={{ padding: "4px 10px", fontSize: 12.5 }}
              onClick={() => setViewMode("map")}
            >
              Map
            </button>
            <button
              type="button"
              className={`nav-pill ${viewMode === "3d" ? "active" : ""}`}
              style={{ padding: "4px 10px", fontSize: 12.5 }}
              onClick={() => setViewMode("3d")}
            >
              <Box size={13} /> 3D View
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
                    ? `Clear corridor · ${previewPlan.flight_plan.routed_distance_m.toFixed(0)} m`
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

        {mapCanvas}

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
              <span style={{ fontWeight: 600 }}>Flight Height Profile</span>
              <span className="mono">
                Max {Math.max(...elevationPoints.map((p) => p.alt)).toFixed(0)} m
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
      </div>
    </div>
  );
}
