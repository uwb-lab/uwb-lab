# UWB Lab (`uwb-lab`) — Lightweight 50 Hz Embedded UWB Runtime & Calibration Lab

[![License: CC BY-NC-ND 4.0](https://img.shields.io/badge/License-CC_BY--NC--ND_4.0-lightgrey.svg)](https://creativecommons.org/licenses/by-nc-nd/4.0/)

Standalone embedded UWB positioning and calibration appliance with native C11 graphics, SSH and terminal configuration, CSV export, and a custom binary telemetry protocol (`0x55AA`) — built for Arduino UNO Q (2 GB & 4 GB) and 50 Hz DWM1001 RF nodes without Wayland or a Linux desktop environment.

- **Website:** [https://uwb-lab.com](https://uwb-lab.com)
- **Contact / Commercial Licensing:** [admin@uwb-lab.com](mailto:admin@uwb-lab.com)
- **License:** [Creative Commons Attribution–NonCommercial–NoDerivatives 4.0 International (CC BY-NC-ND 4.0)](LICENSE)

> **Non-Commercial & Static Verification Notice:** Released under **CC BY-NC-ND 4.0** (non-commercial use only; no modified redistribution without written permission). Provided strictly **"AS IS"** at your own risk with **zero liability**. Verify all hardware and software in a **completely static bench and room environment** before any movement or flight testing.

![50 Hz DWM1001 Passive TDoA Sphere Intersection Topology](docs/uwb_topology_figure.png)

## Architecture & Four Appliance Interfaces

Engineered as a BusyBox-style lightweight embedded C11 runtime:

`UWB RF (50 Hz) -> C11 solver -> minimal-load 2D renderer -> Linux DRM -> HDMI`

1. **HDMI (Linux DRM):** Native `1920×1080` single-screen 2D panel (`XY / XZ / YZ` views, 10 pairwise anchor links, `NO TX!` offline alerts, `AUTOGEO`, `AUTO-JIT`, and embedded 8-line terminal) with negligible CPU/RAM overhead and zero Wayland or desktop session.
2. **SSH & Embedded Terminal:** Direct CLI and human-readable text configuration (`config/room_config.json`).
3. **CSV Push / Export (`:8080` & `scp`):** Automated transfer of `latest.csv`, `flight_log.csv`, `live.json`, and `uwb_screen_latest.png` to remote workstations (plus local archival via `uwb_offline_guide.html`).
4. **Custom Binary Telemetry Protocol (`0x55AA`):** Compact fixed UDP frames (`5601`) carrying coordinates, timestamps, and diagnostics between Drone (`192.168.1.20`) and Lab (`192.168.1.10`) without heavy ROS2/MAVLink middleware.

![Live 1920x1080 Linux DRM Screen on Arduino UNO Q 4 GB](docs/uwb_uno4gb_screen.png)

## Demonstrated Scope vs. Planned Validation

- **Demonstrated (Static & Bench):** 50 Hz DWM1001 ring/tag cadence, `10/10` static `AUTOGEO` anchor geometry fit (`0.1 cm` fit residual), `NO TX!` offline detection, native C11 Linux DRM / SSH / CSV export on Arduino UNO Q 4 GB, and `0x55AA` binary UDP telemetry.
- **Planned Next:** Closed-loop flight controller integration against external reference truth, multi-drone endurance tests, and optional A0 ground-optics Z refinement.
- **Solver Scope:** Ships with a compact INS-ready Kalman solver (optical navigation omitted) so makers and R&D teams can inspect and run it easily. Complex multi-sensor fusion schemes and commercial binary firmware licenses are available on demand via [admin@uwb-lab.com](mailto:admin@uwb-lab.com).

## Step 0: Flash All 6 DWM1001 Boards (`0–4` + `5` / `255`)

All six Decawave DWM1001 (`nRF52832`) modules must be flashed with their role-specific 50 Hz firmware binary before connecting Arduino UNO Q:

| Role | `NODE_ID` | Description | Binary in `fw/` |
| --- | --- | --- | --- |
| Master Anchor | `0` | Initiator + USB/UART bridge to UNO Q | `fw/A0_50hz.hex` |
| Wall Anchors | `1..4` | Stationary room corners | `fw/A1_50hz.hex` .. `fw/A4_50hz.hex` |
| Drone Tag (TDoA) | `255` | Passive RX-only TDoA listener | `fw/TAG_255_50hz.hex` |
| Drone Tag (TWR) | `5` | Active slot-5 Two-Way Ranging tag | `fw/TAG_5_50hz.hex` |

No `arm-none-eabi-gcc` compiler or Nordic SDK is needed on Arduino UNO Q—the 50 Hz RF timing binaries ship externally precompiled as ARM `.hex` files (`fw/README_FW.txt`), and flash over SWD via Segger `JLinkExe`:

```bash
chmod +x flash_dwm1001.sh
./flash_dwm1001.sh --list
for ROLE in A0 A1 A2 A3 A4 TAG_255; do   # use TAG_5 for active slot-5 TWR
  ./flash_dwm1001.sh "$ROLE" <JLINK_SN>
done
```

## Quick Build & Run on Arduino UNO Q (2 GB / 4 GB)

```bash
# 1. Run C11 unit tests & offline 1920x1080 render simulation
make test sim && ./build/test_uwb

# 2. Build & run Lab Station (HDMI DRM or --headless) on 1920x1080 board (e.g. 192.168.1.10)
make -j4 host && sudo ./run_lab.sh

# 3. Build & run Drone node (e.g. 192.168.1.20)
make -j4 drone && ./run_drone.sh --lab 192.168.1.10
```

See [`USER_GUIDE.md`](USER_GUIDE.md) and the 2-page PDF [`docs/uwb_lab_brief.pdf`](docs/uwb_lab_brief.pdf) for full configuration (`config/room_config.json`), `AUTOGEO` calibration, and `:8080` export commands.

## License & Safety Disclaimers

**Creative Commons Attribution–NonCommercial–NoDerivatives 4.0 International (CC BY-NC-ND 4.0)**

- **CC BY-NC-ND 4.0 License:** All documentation, C11 source bundles, and binary DWM1001 firmware packages are released under [CC BY-NC-ND 4.0](https://creativecommons.org/licenses/by-nc-nd/4.0/): non-commercial use only, proper attribution required, and no modified redistribution without written permission ([admin@uwb-lab.com](mailto:admin@uwb-lab.com)).
- **Use Strictly at Your Own Risk — Zero Liability:** Everything is provided strictly “AS IS” without warranty of any kind. The author and contributors assume **absolutely no responsibility or liability** for hardware damage, RF compliance, flight crashes, data loss, property damage, or personal injury.
- **Thorough Static Environment Check Required:** Thoroughly inspect and verify both software and hardware in a **completely static bench and room environment** (confirming all 6 flashed DWM1001 IDs 0–4 and 5/255, wiring, anchor survey, and stationary pose stability) before any dynamic movement or flight testing.
