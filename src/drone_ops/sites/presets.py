"""Global customer site presets: Rotterdam Refinery, Mojave Solar, and Singapore Port."""

from __future__ import annotations

import statistics
from typing import Any

from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    GeoPoint,
    NoFlyZone,
    SafetyEnvelope,
    ScenarioDef,
    SiteProfile,
)


def build_default_sites() -> list[SiteProfile]:
    """Return built-in global industrial site configurations."""
    rotterdam = SiteProfile(
        site_id="rotterdam_refinery",
        name="Rotterdam Petrochemical Terminal",
        region="Europe · Netherlands",
        industry="Oil & Gas Refining",
        description="550-hectare coastal refinery & tank farm running 'Rounds by Exception' BVLOS patrols.",
        dock_id="DOCK_X2_PERNIS_01",
        drone_id="DRONE_M3TD_EU01",
        dock_home=GeoPoint(lat=51.8830, lon=4.3540),
        perimeter=[
            GeoPoint(lat=51.8810, lon=4.3505),
            GeoPoint(lat=51.8860, lon=4.3505),
            GeoPoint(lat=51.8860, lon=4.3595),
            GeoPoint(lat=51.8810, lon=4.3595),
        ],
        no_fly_zones=[
            NoFlyZone(
                nfz_id="flare_stack_nfz",
                name="Flare Stack Thermal NFZ",
                polygon=[
                    GeoPoint(lat=51.8834, lon=4.3552),
                    GeoPoint(lat=51.8842, lon=4.3552),
                    GeoPoint(lat=51.8842, lon=4.3562),
                    GeoPoint(lat=51.8834, lon=4.3562),
                ],
                min_alt_m=0.0,
                max_alt_m=300.0,
                buffer_m=18.0,
                reason="Live 1,200F hydrocarbon flare stack exclusion zone",
            )
        ],
        airframe=AirframeProfile(
            model_name="DJI Matrice 4TD (Dock 3 · LiDAR + Radar + EO/IR)",
            cruise_speed_mps=10.5,
            max_airspeed_mps=16.0,
            hover_drain_pct_per_min=2.2,
            cruise_drain_pct_per_min=2.6,
            climb_drain_pct_per_10m=0.15,
            sensor_width_mm=9.6,
            focal_length_mm=6.7,
            image_width_px=2560,
            has_thermal=True,
        ),
        safety=SafetyEnvelope(),
        zone_frames={
            "tank_farm_west": "north_gate_intruder.png",
            "cracker_unit_b": "steam_vent_artifact.png",
            "tank_14_roof": "low_vis_glare.png",
            "south_jetty": "clear_perimeter.png",
            "flare_nfz": "clear_perimeter.png",
        },
        scenarios=[
            ScenarioDef(
                scenario_id="tank_farm_intrusion",
                title="Crude Tank Farm West Breach (NFZ Detour)",
                challenge="Alarm lies directly across Flare Stack NFZ; planner must A* detour and localize intruder.",
                expected="A* NFZ Detour + VERIFIED_INCIDENT",
                alarm={
                    "site_id": "rotterdam_refinery",
                    "source": "scada-perimeter",
                    "zone_id": "tank_farm_west",
                    "lat": 51.8848,
                    "lon": 4.3568,
                    "rule": "Verify perimeter breach or unauthorized vehicle near Crude Tank Farm West",
                    "severity": "critical",
                    "scenario": "tank_farm_intrusion",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 84.0,
                    "wind_kmh": 14.2,
                    "wind_samples_kmh": [13.8, 14.2, 14.6],
                    "wind_dir_deg": 240.0,
                    "altitude_m": 32.0,
                    "heading_deg": 45.0,
                    "frame_name": "north_gate_intruder.png",
                },
            ),
            ScenarioDef(
                scenario_id="steam_vent_false_positive",
                title="Cracker Unit B Steam Vent (Spatial Memory)",
                challenge="Routine steam relief mimics smoke until operator pins GPS correction.",
                expected="Run 1: Incident -> Pin GPS -> Run 2: Suppressed",
                alarm={
                    "site_id": "rotterdam_refinery",
                    "source": "scada-thermal",
                    "zone_id": "cracker_unit_b",
                    "lat": 51.8824,
                    "lon": 4.3578,
                    "rule": "Detect abnormal smoke, steam leak, or thermal anomaly at Cracker Unit B manifold",
                    "severity": "high",
                    "scenario": "steam_vent_false_positive",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 79.0,
                    "wind_kmh": 16.5,
                    "wind_samples_kmh": [16.1, 16.5, 16.8],
                    "wind_dir_deg": 210.0,
                    "altitude_m": 35.0,
                    "heading_deg": 122.0,
                    "frame_name": "steam_vent_artifact.png",
                },
            ),
            ScenarioDef(
                scenario_id="rotterdam_wind_abort",
                title="Rotterdam Coastal Gust Safety Abort",
                challenge="Sustained North Sea gusts [44.0, 46.5, 45.2] km/h exceed 35 km/h BVLOS limit.",
                expected="ABORTED_PREFLIGHT (Hard Safety Gate)",
                alarm={
                    "site_id": "rotterdam_refinery",
                    "source": "vms-motion",
                    "zone_id": "south_jetty",
                    "lat": 51.8842,
                    "lon": 4.3522,
                    "rule": "Inspect South Jetty perimeter during North Sea wind alert",
                    "severity": "medium",
                    "scenario": "rotterdam_wind_abort",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 88.0,
                    "wind_kmh": 45.2,
                    "wind_samples_kmh": [44.0, 46.5, 45.2],
                    "wind_dir_deg": 300.0,
                    "altitude_m": 30.0,
                    "heading_deg": 280.0,
                    "frame_name": "clear_perimeter.png",
                },
            ),
            ScenarioDef(
                scenario_id="metallic_glare_hold",
                title="Tank 14 Roof Glare -> Autonomous Recovery",
                challenge="85m EO frame is blinded by solar glare; drone autonomously descends to 35m and switches to Thermal IR.",
                expected="Auto-Recovery (85m EO -> 35m Thermal)",
                alarm={
                    "site_id": "rotterdam_refinery",
                    "source": "scada-perimeter",
                    "zone_id": "tank_14_roof",
                    "lat": 51.8819,
                    "lon": 4.3554,
                    "rule": "Inspect Floating-Roof Tank 14 seal for water pooling or rim damage",
                    "severity": "high",
                    "scenario": "metallic_glare_hold",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 76.0,
                    "wind_kmh": 12.0,
                    "wind_samples_kmh": [11.8, 12.0, 12.4],
                    "wind_dir_deg": 180.0,
                    "altitude_m": 85.0,
                    "heading_deg": 175.0,
                    "frame_name": "low_vis_glare.png",
                    "recovery_frame_name": "low_vis_glare_thermal.png",
                },
            ),
            ScenarioDef(
                scenario_id="crane_boom_daa",
                title="Port Crane Boom & Harbor UAV (4D Dynamic Avoidance)",
                challenge="Moving harbor UAV & crane boom enter the 40m LiDAR/mmWave Radar envelope mid-transit; 4D CPA triggers a geofence-safe detour.",
                expected="4D CPA Detour + VERIFIED_INCIDENT",
                alarm={
                    "site_id": "rotterdam_refinery",
                    "source": "scada-perimeter",
                    "zone_id": "south_jetty",
                    "lat": 51.8836,
                    "lon": 4.3526,
                    "rule": "Inspect Jetty West corridor while avoiding dynamic harbor UAV and mobile crane boom",
                    "severity": "high",
                    "scenario": "crane_boom_daa",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 86.0,
                    "wind_kmh": 13.5,
                    "wind_samples_kmh": [13.2, 13.5, 13.8],
                    "wind_dir_deg": 230.0,
                    "altitude_m": 32.0,
                    "heading_deg": 305.0,
                    "frame_name": "north_gate_intruder.png",
                    "dynamic_obstacles": [
                        {
                            "track_id": "trk_harbor_uav",
                            "label": "Intruding Harbor UAV",
                            "category": "uav",
                            "sensor_sources": ["lidar_3d", "mmwave_radar", "adsb"],
                            "lat": 51.88322,
                            "lon": 4.35325,
                            "alt_m": 32.0,
                            "vx_mps": 1.4,
                            "vy_mps": 1.6,
                            "vz_mps": 0.0,
                            "radius_m": 4.5,
                        },
                        {
                            "track_id": "trk_crane_boom",
                            "label": "Jib Crane Boom",
                            "category": "crane",
                            "sensor_sources": ["lidar_3d", "mmwave_radar", "optical_depth"],
                            "lat": 51.88345,
                            "lon": 4.35288,
                            "alt_m": 28.0,
                            "vx_mps": 0.4,
                            "vy_mps": -0.3,
                            "vz_mps": 0.0,
                            "radius_m": 4.0,
                        },
                    ],
                },
            ),
        ],
    )

    mojave = SiteProfile(
        site_id="mojave_solar",
        name="Mojave Utility Solar & 500kV Substation",
        region="North America · California, USA",
        industry="Renewable Energy & Grid",
        description="420-MW utility PV array with automated thermal inverter fault & perimeter inspection.",
        dock_id="DOCK_X2_MOJAVE_01",
        drone_id="DRONE_M3TD_US04",
        dock_home=GeoPoint(lat=35.0110, lon=-117.6740),
        perimeter=[
            GeoPoint(lat=35.0085, lon=-117.6780),
            GeoPoint(lat=35.0140, lon=-117.6780),
            GeoPoint(lat=35.0140, lon=-117.6695),
            GeoPoint(lat=35.0085, lon=-117.6695),
        ],
        no_fly_zones=[
            NoFlyZone(
                nfz_id="hv_corridor_nfz",
                name="500kV High-Voltage Corridor",
                polygon=[
                    GeoPoint(lat=35.0113, lon=-117.6728),
                    GeoPoint(lat=35.0124, lon=-117.6728),
                    GeoPoint(lat=35.0124, lon=-117.6716),
                    GeoPoint(lat=35.0113, lon=-117.6716),
                ],
                min_alt_m=0.0,
                max_alt_m=220.0,
                buffer_m=22.0,
                reason="500kV EMI & energized line clearance corridor",
            )
        ],
        airframe=AirframeProfile(
            model_name="Skydio X10D (EO+LWIR)",
            cruise_speed_mps=12.0,
            max_airspeed_mps=18.0,
            hover_drain_pct_per_min=2.0,
            cruise_drain_pct_per_min=2.4,
            climb_drain_pct_per_10m=0.14,
            sensor_width_mm=9.6,
            focal_length_mm=6.8,
            image_width_px=2560,
            has_thermal=True,
        ),
        safety=SafetyEnvelope(max_wind_kmh=38.0),
        zone_frames={
            "inverter_bank_c": "solar_hotspot_thermal.png",
            "east_fenceline": "north_gate_intruder.png",
            "tracker_row_9": "low_vis_glare.png",
            "substation_west": "clear_perimeter.png",
        },
        scenarios=[
            ScenarioDef(
                scenario_id="inverter_thermal_hotspot",
                title="Inverter Bank C Thermal Hotspot (HV Detour)",
                challenge="Routes around 500kV corridor to localize overheated combiner box.",
                expected="A* Detour + VERIFIED_INCIDENT",
                alarm={
                    "site_id": "mojave_solar",
                    "source": "scada-inverter",
                    "zone_id": "inverter_bank_c",
                    "lat": 35.0129,
                    "lon": -117.6705,
                    "rule": "Inspect Inverter Bank C for thermal runaway or cell hotspot",
                    "severity": "critical",
                    "scenario": "inverter_thermal_hotspot",
                    "camera_mode": "thermal",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 91.0,
                    "wind_kmh": 18.0,
                    "wind_samples_kmh": [17.5, 18.0, 18.4],
                    "altitude_m": 28.0,
                    "frame_name": "solar_hotspot_thermal.png",
                },
            ),
            ScenarioDef(
                scenario_id="desert_glare_recovery",
                title="Tracker Row 9 Desert Albedo Recovery",
                challenge="Midday specular reflection blinds 78m EO pass; drone descends to 35m thermal.",
                expected="Auto-Recovery -> ALL_CLEAR / Thermal",
                alarm={
                    "site_id": "mojave_solar",
                    "source": "scada-grid",
                    "zone_id": "tracker_row_9",
                    "lat": 35.0096,
                    "lon": -117.6714,
                    "rule": "Inspect Tracker Row 9 panel alignment",
                    "severity": "medium",
                    "scenario": "desert_glare_recovery",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 83.0,
                    "wind_kmh": 14.0,
                    "wind_samples_kmh": [13.6, 14.0, 14.3],
                    "altitude_m": 78.0,
                    "frame_name": "low_vis_glare.png",
                    "recovery_frame_name": "low_vis_glare_thermal.png",
                },
            ),
            ScenarioDef(
                scenario_id="high_wind_shear_abort",
                title="Mojave Wind Shear Safety Abort",
                challenge="Desert thermal gusts [42.0, 44.5, 43.1] km/h exceed envelope.",
                expected="ABORTED_PREFLIGHT",
                alarm={
                    "site_id": "mojave_solar",
                    "source": "anemometer-02",
                    "zone_id": "substation_west",
                    "lat": 35.0125,
                    "lon": -117.6762,
                    "rule": "Check West substation perimeter",
                    "severity": "medium",
                    "scenario": "high_wind_shear_abort",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 85.0,
                    "wind_kmh": 43.1,
                    "wind_samples_kmh": [42.0, 44.5, 43.1],
                    "altitude_m": 30.0,
                    "frame_name": "clear_perimeter.png",
                },
            ),
        ],
    )

    singapore = SiteProfile(
        site_id="singapore_port",
        name="Singapore Tuas Maritime Container Terminal",
        region="APAC · Singapore",
        industry="Maritime & Port Security",
        description="Automated deep-water container berths with STS crane NFZ avoidance & night thermal patrols.",
        dock_id="DOCK_X2_TUAS_01",
        drone_id="DRONE_M3TD_SG02",
        dock_home=GeoPoint(lat=1.2640, lon=103.8220),
        perimeter=[
            GeoPoint(lat=1.2618, lon=103.8185),
            GeoPoint(lat=1.2668, lon=103.8185),
            GeoPoint(lat=1.2668, lon=103.8265),
            GeoPoint(lat=1.2618, lon=103.8265),
        ],
        no_fly_zones=[
            NoFlyZone(
                nfz_id="sts_crane_nfz",
                name="STS Gantry Crane Boom Zone",
                polygon=[
                    GeoPoint(lat=1.2644, lon=103.8230),
                    GeoPoint(lat=1.2654, lon=103.8230),
                    GeoPoint(lat=1.2654, lon=103.8242),
                    GeoPoint(lat=1.2644, lon=103.8242),
                ],
                min_alt_m=0.0,
                max_alt_m=140.0,
                buffer_m=20.0,
                reason="Active Ship-to-Shore gantry crane swing envelope",
            )
        ],
        airframe=AirframeProfile(
            model_name="DJI Matrice 3TD (Marine)",
            cruise_speed_mps=11.0,
            max_airspeed_mps=16.0,
            hover_drain_pct_per_min=2.3,
            cruise_drain_pct_per_min=2.7,
            climb_drain_pct_per_10m=0.15,
            sensor_width_mm=9.6,
            focal_length_mm=6.7,
            image_width_px=2560,
            has_thermal=True,
        ),
        safety=SafetyEnvelope(),
        zone_frames={
            "berth_4_apron": "port_berth_thermal.png",
            "reefer_stack_b": "steam_vent_artifact.png",
            "customs_gate_west": "clear_perimeter.png",
        },
        scenarios=[
            ScenarioDef(
                scenario_id="berth_night_intrusion",
                title="Berth 4 Unauthorized Craft (Crane Detour)",
                challenge="Navigates around active STS crane boom to verify night thermal breach.",
                expected="A* Detour + VERIFIED_INCIDENT",
                alarm={
                    "site_id": "singapore_port",
                    "source": "radar-ais",
                    "zone_id": "berth_4_apron",
                    "lat": 1.2658,
                    "lon": 103.8252,
                    "rule": "Verify unauthorized vessel or personnel near Berth 4 apron",
                    "severity": "critical",
                    "scenario": "berth_night_intrusion",
                    "camera_mode": "thermal",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 87.0,
                    "wind_kmh": 19.0,
                    "wind_samples_kmh": [18.4, 19.0, 19.5],
                    "altitude_m": 32.0,
                    "frame_name": "port_berth_thermal.png",
                },
            ),
            ScenarioDef(
                scenario_id="crane_exhaust_false_positive",
                title="Reefer Stack B Exhaust (Spatial Memory)",
                challenge="Reefer cooling vapor triggers false smoke alert until pinned to GPS memory.",
                expected="Run 1: Alert -> Pin -> Run 2: Suppressed",
                alarm={
                    "site_id": "singapore_port",
                    "source": "vms-thermal",
                    "zone_id": "reefer_stack_b",
                    "lat": 1.2627,
                    "lon": 103.8246,
                    "rule": "Inspect Reefer Stack B for fire or smoke plume",
                    "severity": "high",
                    "scenario": "crane_exhaust_false_positive",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 82.0,
                    "wind_kmh": 15.0,
                    "wind_samples_kmh": [14.7, 15.0, 15.4],
                    "altitude_m": 34.0,
                    "frame_name": "steam_vent_artifact.png",
                },
            ),
            ScenarioDef(
                scenario_id="tropical_squall_abort",
                title="Strait Squall Wind Abort",
                challenge="Sudden squall [46.0, 48.2, 47.0] km/h aborts launch preflight.",
                expected="ABORTED_PREFLIGHT",
                alarm={
                    "site_id": "singapore_port",
                    "source": "met-buoy",
                    "zone_id": "customs_gate_west",
                    "lat": 1.2649,
                    "lon": 103.8200,
                    "rule": "Inspect West customs gate during squall warning",
                    "severity": "medium",
                    "scenario": "tropical_squall_abort",
                },
                defaults={
                    "dock_online": True,
                    "battery_pct": 90.0,
                    "wind_kmh": 47.0,
                    "wind_samples_kmh": [46.0, 48.2, 47.0],
                    "altitude_m": 30.0,
                    "frame_name": "clear_perimeter.png",
                },
            ),
        ],
    )

    return [rotterdam, mojave, singapore]


def resolve_scenario_defaults(site: SiteProfile, alarm: AlarmWebhook) -> dict[str, Any]:
    """Resolve telemetry defaults, median wind filtering, and frame for an incoming alarm."""
    matched_scenario = None
    if alarm.scenario:
        for sc in site.scenarios:
            if sc.scenario_id == alarm.scenario:
                matched_scenario = sc
                break

    if matched_scenario:
        defaults = dict(matched_scenario.defaults)
    else:
        defaults = {
            "dock_online": True,
            "battery_pct": 82.0,
            "wind_kmh": 15.0,
            "wind_samples_kmh": [14.8, 15.0, 15.2],
            "wind_dir_deg": 220.0,
            "altitude_m": 34.0,
            "heading_deg": 90.0,
            "frame_name": site.zone_frames.get(alarm.zone_id, "clear_perimeter.png"),
        }

    defaults["wind_filter_applied"] = False
    if alarm.wind_samples_kmh is not None:
        samples = [float(s) for s in alarm.wind_samples_kmh]
        defaults["wind_samples_kmh"] = samples
        defaults["wind_kmh"] = round(float(statistics.median(samples)), 2)
        defaults["wind_gust_spread_kmh"] = round(max(samples) - min(samples), 2)
        defaults["wind_filter_applied"] = len(samples) >= 3
    elif alarm.wind_kmh_override is not None:
        defaults["wind_kmh"] = float(alarm.wind_kmh_override)
        defaults["wind_samples_kmh"] = [float(alarm.wind_kmh_override)]
        defaults["wind_gust_spread_kmh"] = 0.0
    else:
        samples = [float(s) for s in defaults.get("wind_samples_kmh", [defaults["wind_kmh"]])]
        defaults["wind_kmh"] = round(float(statistics.median(samples)), 2)
        defaults["wind_gust_spread_kmh"] = round(max(samples) - min(samples), 2)

    if alarm.wind_dir_deg is not None:
        defaults["wind_dir_deg"] = alarm.wind_dir_deg
    if alarm.battery_pct_override is not None:
        defaults["battery_pct"] = alarm.battery_pct_override
    if alarm.altitude_m_override is not None:
        defaults["altitude_m"] = alarm.altitude_m_override
    if alarm.dock_online_override is not None:
        defaults["dock_online"] = alarm.dock_online_override
    defaults["gps_sats"] = alarm.gps_sats_override if alarm.gps_sats_override is not None else 16
    defaults["hdop"] = alarm.hdop_override if alarm.hdop_override is not None else 0.9
    defaults["link_quality_pct"] = (
        alarm.link_quality_override if alarm.link_quality_override is not None else 96.0
    )
    if alarm.gps_fix_type_override is not None:
        defaults["gps_fix_type"] = alarm.gps_fix_type_override
    if alarm.vdop_override is not None:
        defaults["vdop"] = alarm.vdop_override
    if alarm.ekf_healthy_override is not None:
        defaults["ekf_healthy"] = alarm.ekf_healthy_override
    if alarm.ekf_mag_ratio_override is not None:
        defaults["ekf_mag_ratio"] = alarm.ekf_mag_ratio_override
    if alarm.vibration_rms_override is not None:
        defaults["vibration_rms"] = alarm.vibration_rms_override
    if alarm.min_cell_voltage_override is not None:
        defaults["min_cell_voltage_v"] = alarm.min_cell_voltage_override
    if alarm.battery_temp_c_override is not None:
        defaults["battery_temp_c"] = alarm.battery_temp_c_override
    return defaults
