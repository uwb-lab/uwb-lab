# UWB Lab (`~/uwb`) — Lightweight Embedded UWB Runtime & Field Guide

## Architecture & Highlights
- **Standalone Embedded UWB Appliance:** A BusyBox-style C11 UWB runtime with built-in 2D visualization, text/SSH configuration, CSV export, and custom `0x55AA` binary telemetry—operating without a separate PC.
- **50 Hz Firmware Know-How (All 6 Boards Required):** All six DWM1001 boards—`0, 1, 2, 3, 4` (anchors A0–A4) plus `255` (passive TDoA drone) or `5` (active slot-5 TWR drone)—**must be flashed** with precompiled `.hex` images via Segger J-Link CLI (`flash_dwm1001.sh`). No ARM compiler or Nordic SDK is needed on UNO Q.
- **Pipeline (`UWB -> C11 solver -> lightweight 2D renderer -> Linux DRM -> HDMI`):** Negligible CPU/RAM footprint on Arduino UNO Q 2 GB / 4 GB with zero Wayland, window manager, or Linux desktop overhead.
- **Four Interfaces:** (1) HDMI Linux DRM 2D panel (`1920×1080`), (2) SSH & terminal CLI + `room_config.json`, (3) CSV push/export (`:8080` / `scp`), and (4) Custom `0x55AA` UDP binary telemetry (`5601`). Compact INS-ready Kalman solver; complex multi-sensor fusion schemes are available on demand.

## Step 0: Flash All 6 DWM1001 Boards (`0–4`, `5`, `255`)
- **Board Mapping:** `A0` (`NODE_ID=0`, Master), `A1..A4` (`NODE_ID=1..4`, Wall Anchors), `TAG_255` (`NODE_ID=255`, RX-Only Passive TDoA), `TAG_5` (`NODE_ID=5`, Active Slot-5 TWR).
- **List Connected Segger J-Link SNs:** `chmod +x flash_dwm1001.sh && ./flash_dwm1001.sh --list`
- **Flash Loop CLI:**
  ```bash
  for ROLE in A0 A1 A2 A3 A4 TAG_255; do   # replace TAG_255 with TAG_5 for active TWR
    ./flash_dwm1001.sh "$ROLE" <JLINK_SN>
  done
  ```

## Configuration (`~/uwb/config/room_config.json`) & Run
- **`units` / `lab_ip` / `drone_ip`:** `units: 2` (inches + live meters) or `1` (meters); example defaults `192.168.1.10` (Lab) / `192.168.1.20` (Drone).
- **`save_file` / `udp_port` / `http_csv_port`:** `uwb_restore.csv` checkpoint, `5601` binary UDP (`0x55AA`), `8080` 1 Hz HTTP export (`0` disables HTTP).
- **Extract & Run:** `tar -xf uwb.tar.gz -C ~ && cd ~/uwb && make -j4 host && sudo ./run_lab.sh` (or `./build/uwb_lab --headless`); Drone: `make -j4 drone && ./run_drone.sh --lab 192.168.1.10`.

## Static Verification & Field Calibration Workflow
- **Mandatory Static Validation:** First verify all 6 flashed modules, wiring, `AUTOGEO (A0)` geometry (`10/10` links, RMS error), `PIN`/`ZLK`/`ON` toggles, `NO TX!` alerts, and stationary pose in a **completely static environment** before any dynamic run or flight.
- **Checkpoint & Download (`:8080` / `scp`):** `SAVE CSV` / `LOAD CSV` work even during `LIVE RUN`; pull `uwb_screen_latest.png`, `latest.csv`, and `flight_log.csv` via `curl http://192.168.1.10:8080/...`, or embed them locally into `uwb_offline_guide.html`.

## License & Disclaimer (CC BY-NC-ND 4.0)
- **License:** Creative Commons Attribution–NonCommercial–NoDerivatives 4.0 International (**CC BY-NC-ND 4.0**).
- **Zero Liability:** Provided **"AS IS"** at your own risk with **absolutely no warranty and zero responsibility** for hardware damage, flight crashes, RF issues, or losses.
