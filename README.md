# Dynamic Envelope

Dynamic Envelope keeps a moving safety box around a flying drone, predicts when a nearby obstacle will come too close, and picks a way around it that stays inside the site and leaves enough battery.

Package name: `dynamic-envelope`.

![Dynamic Envelope dashboard](https://raw.githubusercontent.com/aryanhood/droneoperations-agent/e9177e7/assets/screenshots/02_dynamic_envelope_map.png)

## How it works

The safety box is 40 m by 40 m and reaches 15 m above and below the drone. It turns with the drone's heading. For each obstacle, such as a crane, a ship mast or another aircraft, the module works out the closest point of approach and the time until contact. It then tries four moves in order: go right, go left, climb, or hold and wait. It rejects any move that leaves the site, enters a no-fly zone, goes above the height limit or uses too much battery. It can also read drone position messages in the DJI Cloud API format.

## Example

```python
from dynamic_envelope import AirspaceConfig, ObstacleTrack, evaluate_envelope, pose_from_dji_osd

pose = pose_from_dji_osd(osd_json)
state = evaluate_envelope(
    airspace=AirspaceConfig(origin=home, perimeter=perimeter, no_fly_zones=nfzs),
    pose=pose,
    obstacles=[
        ObstacleTrack(
            label="Jib Crane Boom",
            category="crane",
            sensor_sources=["lidar_3d", "mmwave_radar"],
            lat=51.8832, lon=4.3532, alt_m=32.0,
            vx_mps=1.2, vy_mps=-1.5,
        )
    ],
)
# state.status is "CLEAR", "TRACKING" or "AVOIDING"
# state.avoidance says which move to make and whether it is safe for the geofence and battery
```

## Results

| Check | Result |
|---|---|
| Unit tests | 5 of 5 pass |
| Speed test | 100 evaluations finish in under 0.5 seconds |

## Run it in 3 steps

```bash
pip install -e ".[dev]"
ruff check src tests
pytest -v
```

## License

Apache-2.0.

## Built with

Python, Pydantic, pytest, Ruff.

Author: Aryan Hood | [LinkedIn](https://www.linkedin.com/in/aryanhood/)
