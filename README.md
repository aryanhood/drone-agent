# Dynamic Envelope

[![CI](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml/badge.svg)](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml)

Collision-avoidance module of the [SkyCrew](https://github.com/aryanhood/aryanhood-skycrew-platform) platform. Keeps drones clear of aircraft, cranes and no-fly zones in real time.

<p>
  <img src="assets/daa_envelope_zoom.png" width="49%" alt="4D obstacle avoidance envelope" />
  <img src="assets/dock_first_diversion.png" width="49%" alt="Dock-first emergency diversion" />
</p>

## Features

- Detects conflicts early and picks a safe detour
- Diverts to the nearest healthy dock on failure
- Separates multiple drones in the same airspace
- Runs over 2,000 checks per second, no GPU needed

## Quick Start

```bash
pip install -e ".[dev]"
pytest -v
```

**Stack:** Python

**License:** [Apache-2.0](LICENSE)
