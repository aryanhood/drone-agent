# Dynamic Envelope

[![CI](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml/badge.svg)](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml)
[![Python 3.11+](https://img.shields.io/badge/Python-3.11%2B-3776AB.svg)](https://www.python.org/)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

Deterministic 4D Detect-and-Avoid (DAA), multi-drone fleet deconfliction, and dock-first emergency diversion library (`dynamic-envelope`) for autonomous Drone-in-a-Box fleets.

---

## Results

| Check | Result |
|---|---|
| Unit & physics tests (`pytest -v`) | **60 / 60 passed** (Python 3.11 & 3.12) |
| Solver throughput (`100` evaluations) | **< 50 ms** (**>2,000 Hz**; 50 Hz real-time budget) |
| Packaging & static checks | PEP 561 typed (`py.typed`), wheel + sdist built, **0 Ruff errors** |

---

## Impact

- **Real-time airspace safety with zero ML latency:** Pure-Python ENU geometry runs at >2,000 Hz with no GPU or network dependency.
- **Manned + unmanned separation:** Combines 60 s velocity-scaled ADS-B well-clear for helicopters/aircraft with a 40 m heading-aligned tactical safety envelope for UAVs and cranes.
- **Physics-aware diversion:** Prefers healthy powered alternate docks over unpowered RALP pads while accounting for wind vectors, `50 °C` desert battery derating, NFZs, and active traffic.

---

## Hard Problems Solved

1. **Missed 4D conflicts on climbing/descending tracks:** Checking only discrete instants (`t=0`, `t_cpa_2d`, `t_cpa_3d`) missed aircraft entering the vertical band while already inside the horizontal cylinder. Replaced with exact closed-form horizontal quadratic ∩ vertical linear interval overlap over `[0, horizon_s]`, returning true entry `ttc_s`.
2. **Traffic-blind & heat-blind diversions:** Forwarded `wind_from_deg` and `ambient_temp_c` (`+1.2%/°C` derating above `35 °C`) through `evaluate_envelope`, and rejected diversion pads whose cruise or descent leg conflicts with active traffic.
3. **Elevated-site altitude bug & 3rd-drone collisions:** DJI Cloud OSD `height` is WGS84 ellipsoid height (corrupting AGL checks at elevated sites like Bhadla `~230 m`). Switched `pose_from_dji_osd` to prefer `elevation` (AGL) first, and hardened `evaluate_fleet_deconfliction` to validate vertical layers against NFZs and non-conflicting 3rd drones.

---

## Example

```python
from dynamic_envelope import AirspaceConfig, DronePose, GeoPoint, ObstacleTrack, evaluate_envelope

home = GeoPoint(lat=51.8830, lon=4.3540)
perimeter = [
    GeoPoint(lat=51.8700, lon=4.3320), GeoPoint(lat=51.8960, lon=4.3320),
    GeoPoint(lat=51.8960, lon=4.3760), GeoPoint(lat=51.8700, lon=4.3760),
]
airspace = AirspaceConfig(origin=home, perimeter=perimeter, no_fly_zones=[])
pose = DronePose(lat=51.88327, lon=4.35342, alt_m=60.0, heading_deg=0.0, vy_mps=5.0, battery_pct=78.0)

state = evaluate_envelope(
    airspace=airspace,
    pose=pose,
    obstacles=[ObstacleTrack(label="Medevac Heli", category="helicopter", lat=51.8960, lon=4.35342, alt_m=78.0, vy_mps=-45.0, radius_m=5.0)],
)
print(state.status, state.avoidance.deconfliction_mode, state.avoidance.action, state.avoidance.target_alt_m)
```

---

## Quick Start

```bash
pip install -e ".[dev]"
ruff check src tests && ruff format --check src tests && pytest -v
```

**License:** [Apache-2.0](LICENSE) · Author: Aryan Hood ([LinkedIn](https://www.linkedin.com/in/aryanhood/))
