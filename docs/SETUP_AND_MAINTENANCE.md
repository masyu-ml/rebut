# CUBE-NAV V8 — Setup and maintenance

[Back to team operating guide](../README.md)

Intelligent guided vehicle | Setup, wiring and operation

This repository-ready package contains the documented V8 automatic-delivery baseline. Executable source, default calibration values, map, protocol and voice samples are unchanged. Local Wi-Fi credentials and link keys are kept out of version control. The historical reference sketches are omitted from this distribution; keep the original archive for comparison. Preserve the actual robot's measured calibration before flashing.

## Team instructions — wiring and power

> **Note:** Wag nyo na alisin yung mga wiring ng microcontroller. Oks na yan. Yung list dito ay reference lang, just in case may matanggal. Patayin at tanggalin muna ang battery at anumang USB/external power bago galawin ang wiring.

### ESP32-S3 → ESP32 WROOM-DA

- GPIO 18 (TX) → GPIO 16 (RX)
- GPIO 17 (RX) → GPIO 17 (TX)
- GND → GND

### LC-102 → ESP32-S3

- TX → GPIO 8 (RX)
- RX → GPIO 9 (TX)
- GND → GND
- VCC → Compatible regulated power supply

### L298N → ESP32-S3

- IN1 → GPIO 4
- IN2 → GPIO 5
- ENA → GPIO 6
- IN3 → GPIO 7
- IN4 → GPIO 15
- ENB → GPIO 16
- GND → GND

Keep ENA and ENB jumpers removed for PWM control. All controllers and the motor driver must share a common ground.

### L298N → Motors

- OUT1 → Left motor terminal 1
- OUT2 → Left motor terminal 2
- OUT3 → Right motor terminal 1
- OUT4 → Right motor terminal 2

### Wago lever connectors — our existing harness

- Orange → Red wire of the battery holder (positive, +)
- Blue → Black wire of the battery holder (negative, −)

> **Power warning:** Wag magkamaling ma-reverse yung red at black wires pag isasaksak sa power rails. Pwedeng masira ang electronics o mag-short circuit. Kapag nakakabit na nang tama ang power-rail wiring, wag na itong galawin; battery lang ang i-disconnect kapag patay ang robot. Kung may duda, chat nyo na lang ako sa GC.

The orange/blue assignments refer only to our existing harness, not a universal connector color standard. Check polarity with a multimeter before reconnecting the battery; never rely solely on connector color. Use insulated connections, keep exposed conductors from touching, and verify regulator and motor voltage ratings before applying power. A fully charged 4S lithium-ion pack reaches 16.8 V. Do not connect battery voltage directly to ESP32 or sensor logic pins. Disconnect USB and any other supply before rewiring.

## 1. Requirements

- Windows host PC (or laptop), Python 3.10 or newer, and a browser. Use the same Python environment that already runs V8 if available.
- Arduino IDE with the Espressif ESP32 board package, only if uploading firmware. Use the working board, flash size and partition settings for your modules.
- Navigation ESP32-S3, LC-102, L298N, WROOM-DA audio board, and the existing camera firmware. The ZIP includes navigation and audio firmware; it does not include the camera sketch.
- Your trained, trusted `best.pt` model (Fragile and Priority/Urgent classes). Model weights are not included.
- One trusted private Wi-Fi network for the robot, camera, host and optional second laptop.

## 2. Open the project

Clone the repository or extract the ZIP completely. Open the project folder in VS Code or another editor. The folder layout is:

```text
CUBE_NAV_V8/
  hub/                       Python server and dashboard
    server.py                HTTP/UDP gateway and mission queue
    index.html               Browser interface (HTML/CSS/JavaScript)
    planner.py               Dashboard-side A* and L/R/S conversion
    udp_camera.py            UDP JPEG receiver
    label_ai.py              YOLO inference worker
    vision_overlay.py        Detection overlays
    config.example.json      Map, marker IDs and camera/network settings
    config.json              Local copy (not committed)
  firmware/
    CUBE_NAV_S3/             Navigation sketch and config.example.h
    CUBE_NAV_WROOM/          Audio sketch and PCM voice data
  tests/                     Unit and simulated integration tests
  START_DASHBOARD.bat         Local dashboard launcher
  INSTALL_CAMERA_DEPENDENCIES.bat
  INSTALL_AI_DEPENDENCIES.bat
  requirements.txt
  .gitignore                 Excludes local credentials and model weights
```

Do not launch `index.html` by double-clicking it; its controls need the Python HTTP API. Open the URL printed by the server instead.

## 3. Install dependencies (first setup only)

Open Command Prompt in the extracted project folder. Check `python --version`. If Python is not found, install Python and enable its PATH option. Run:

```bat
python -m pip install -r requirements.txt
python -m pip install ultralytics
```

Alternatively, double-click the two `INSTALL_*_DEPENDENCIES.bat` files. These install into the Python interpreter selected by `python`. The contrib OpenCV package provides ArUco. Avoid mixing multiple OpenCV wheel variants in one environment. If the existing environment works, reuse it. GPU acceleration is optional; model performance depends on the host and installed PyTorch build.

## 4. Configure and flash (only when needed)

Before the first launch or compilation, copy the configuration templates from the project root (Windows CMD):

```bat
copy firmware\CUBE_NAV_S3\config.example.h firmware\CUBE_NAV_S3\config.h
copy hub\config.example.json hub\config.json
```

If you already have a working V8 installation, copy your existing local configurations instead, keeping all V8 settings. Do not overwrite an existing calibrated configuration with the template. Set the host `link_key` to match the currently flashed S3. If configuring a new S3, replace the example SSID, password and link key with your actual values in the local copies. The templates are tracked; the local files are ignored by Git. The camera IP in the template is an example; update it if necessary.


If the robot already runs V8, this comments-only package does **not** require reflashing either ESP32. If setting up a new navigation board:

1. Stop the robot and disconnect motor power. Open `firmware/CUBE_NAV_S3/CUBE_NAV_S3.ino` in Arduino IDE; keep the companion `config.h` in the same folder.
2. In `config.h`, set your actual `WIFI_SSID`, `WIFI_PASS`, and matching `LINK_KEY`. Set the same `link_key` in `hub/config.json`. The placeholder is not a usable production secret; use a matching private key on both ends. The shared LAN key is not encryption. Never publish your real Wi-Fi credentials.
3. Preserve your calibrated `ALIGN_*`, `TURN_*`, `STRAIGHT_*`, `UTURN_*` and `PAD_*` settings. Do not replace the entire config with an older version that lacks V8 parameters.
4. Choose your existing ESP32-S3 board and serial port; click Verify, then Upload. The motor pins and LC-102 binary UART polarity are unchanged.
5. Leave the working WROOM and camera firmware in place. For a new WROOM only, open `firmware/CUBE_NAV_WROOM/CUBE_NAV_WROOM.ino` with `voice_data.h`; use the module's actual flash size and a partition large enough for the audio data (the original 4 MB setup uses Huge APP, 3 MB No OTA). Check wiring and board settings before upload. Use your existing compatible camera firmware for a new camera board.

Both enable flags in the S3 template are true. Keep the chassis supported with wheels off the floor for initial power-on testing; use `ENABLE_MOTORS=false` for a non-motion bench test if desired (changing firmware settings requires upload).

## 5. Launch the dashboard

For local operation on the host, double-click `START_DASHBOARD.bat`, or run from the project root:

```bat
cd hub
python server.py --open
```

Open <http://127.0.0.1:8765> if the browser does not open automatically. Keep the server terminal running.

### Access from a second laptop

On the host, first stop the running hub with Ctrl+C while the robot is safely stopped. Run `ipconfig` to find the Wi-Fi adapter's IPv4 address. For example, if it is `192.168.1.4`:

```bat
cd hub
python server.py --lan 192.168.1.4 --open
```

If already inside `hub`, omit `cd hub`. On both laptops open `http://192.168.1.4:8765` (substitute the actual host IP). Both must be on the same trusted network; no Python or model installation is needed on the second laptop. Allow the Python server on Windows Firewall private networks only. Do not forward ports or expose controls publicly. Only one hub process should run; the second laptop uses the same hub.

## 6. Run a delivery

1. Power the navigation and camera nodes. Verify robot, sensor, audio and camera connectivity in the dashboard.
2. Open AI Model, select your trusted `best.pt`, and wait for successful loading.
3. In Delivery Operations, select the starting station and one to three distinct destinations. Present the handling label until detection is stable, then confirm it. Confirm the collection time.
4. Place the robot facing the outgoing guide line; confirm alignment. Check that the planned route matches the physical map. Begin the first test with wheels elevated and a physical motor power cutoff accessible.
5. Start delivery. The hub plans the outbound and return legs; the S3 follows the line and executes IR-triggered junction instructions. Destination ArUco verification triggers the arrival announcement, collection countdown and subsequent leg. The return leg begins automatically and uses a U-turn. The home marker triggers the completion announcement.
6. Use Stop if the robot behaves unexpectedly; confirm it has physically stopped. Cut motor power if needed. After stopping or a fault, inspect the position before starting a new mission.

Station IDs: D1=0, D2=1, D3=2, D4=4 (`DICT_4X4_50`). J1–J6 do not use markers. Markers can be accepted after the last junction even before the terminal pad is reached. A terminal pad helps standardize stopping position but is not a mandatory arrival condition in this unchanged V8 baseline. Both handling labels currently share the same PD profile.

## 7. Troubleshooting

| Symptom | Check |
|---|---|
| `WinError 10048` | Stop the other hub. Run `netstat -ano -p UDP \| findstr :5017`; identify the PID with `tasklist /FI "PID eq <PID>"`. Close only the old server. |
| Second laptop cannot load page | Host IP, Wi-Fi network, private firewall rules for TCP 8765; check that the host was started with `--lan`. |
| Robot offline | Matching key, Wi-Fi, host UDP 5017 and navigation UDP 5016. |
| No camera | Camera IP hint, UDP 5005/5007 on host and camera discovery; UDP 5006 for camera commands. |
| No YOLO result | Load `best.pt`, verify class names, check confidence and fresh camera feed. |
| No handoff | Inspect route `index`/`total`, expected marker, `mode`, `fault` and `hold_remaining_ms`. |
| Turn timeout or overshoot | Stop, check the axle position and motor power, then adjust calibration in small increments. |

Open `/api/state` at the running dashboard URL for the live JSON snapshot. It is not a persistent log; refreshing is read-only. The firmware's binary UART values are `0` for tape and `1` for floor; the displayed `mask` uses `1` for detected tape.

## 8. Tests

With the hub closed, run from the project root:

```bat
python -m unittest discover -s tests -p "test_*.py"
python tests/smoke_auto_mission.py
python tests/smoke_udp_dashboard.py
```

Optional browser smoke test: install `playwright` and Chromium using `python -m pip install playwright` and `python -m playwright install chromium`, then run `python tests/smoke_browser_vision.py`. These tests simulate robot and camera behavior; they do not certify physical operation. Keep the robot powered off while running integration tests.

## Comment conventions

Comments document protocol boundaries, polarity, timing units, state-machine invariants and reasons for non-obvious choices. Avoid restating syntax or adding tutorial narration. Historical reference files are retained in the original archive, outside this package. `config.json` is strict JSON, so its settings are documented here rather than with invalid JSON comments. The PCM table remains intact.

References: [Google C++ Style Guide — Comments](https://google.github.io/styleguide/cppguide.html#Comments), [PEP 8 — Comments](https://peps.python.org/pep-0008/#comments), [Linux kernel coding style — Commenting](https://www.kernel.org/doc/html/latest/process/coding-style.html#commenting).

---

## Original V8 architecture and calibration notes


Original V8 combines the V7 interface and transport, the October binary PD controller, and the Fixed A* + Voice mission sequence. The original software test record is retained separately.

## Mission architecture

Python A* preplans all outbound/next/home legs against the existing 10-node graph. Each leg's L/R/S sequence, expected terminal marker and mission ID go to the S3 via the existing UDP protocol. No onboard A* and no ArUco markers at J1–J6. The S3 controls binary PD, IR junction debounce/latch, stop/alignment/turn, terminal verification, voice synchronization, countdown and autonomous U-turn locally. The hub automatically dispatches the next planned leg when matching ARRIVED telemetry arrives. The return leg has the origin station's marker ID and plays MISSION_COMPLETE only after expected-marker verification. Wrong, premature, or in-turn markers are not accepted. Stop cancels the itinerary as well as sending STOP; communication and camera watchdogs remain. Do not run the old hub against the new sketch; both must be V8.

D1=0, D2=1, D3=2, D4=4, using DICT_4X4_50. J1–J6 are inferred by route order, not uniquely identified; extra/missed junctions can desynchronize counting. After the last expected junction, a terminal-like pad or sustained line loss causes a stop and WAIT_MARKER (8 s default), not an immediate UNEXPECTED_PAD. The expected station marker can also be accepted while tracking after all maneuvers complete. Marker failure results in a stopped fault, never false delivery confirmation. Ensure markers are actually visible to the camera from the stopping pose. If the camera is lost at continuation or the robot faults, the itinerary is cancelled rather than resuming on its own. The current planner treats every station as a terminal with one outgoing path and expects the robot to turn around there before leaving.

## Physical calibration (only config.h)

| Setting | V8 starting value |
|---|---:|
| ALIGN_PWM / TURN_PWM / STRAIGHT_PWM | 190 / 190 / 190 |
| ALIGN_MS | 500 |
| PAD_PAUSE_MS | 200 |
| TURN_MIN_MS / TURN_MAX_MS | 260 / 3200 |
| STRAIGHT_MIN_MS / STRAIGHT_MAX_MS | 250 / 3200 |
| UTURN_PWM | 190 |
| UTURN_MIN_MS / UTURN_MAX_MS | 700 / 4200 |
| MARKER_WAIT_MS | 8000 |

Old October maneuver starting values, not a calibration guarantee. If you have already found better values for this chassis, keep your measured values. The old controller used binary `[SERMODE=0]`, `0` = black, KP 35, KD 0.40, base 190, minimum base 188, derivative alpha .15, recovery 220/184; these are retained. The two label classes still use the same established PD profile; urgent-vs-fragile speed tuning is not validated or added here. The original old U-turn behavior is ported with an additional departure-from-old-line check and three centered fresh samples before tracking resumes. No encoder/IMU heading measurement is implemented; a 180-degree turn is inferred from time and line reacquisition.

## Hardware testing order

- Wheels elevated: verify Wi-Fi, sensor and WROOM online; confirm binary raw values are 0/1 and mask is 1 on tape. Test Stop and motor directions. Physical power cutoff must remain accessible.
- Test D1 -> D3 straight route first: J1, J4, correct D3 marker ID 2, handoff announcement, countdown, U-turn, return SS, D1 marker ID 0 and completion. Keep camera and backend connected. Stop if alignment overshoots, wheels stall, or sensor cannot reacquire. Then test D1 -> D2 with left turns. Adjust alignment/turn timing in config.h only, in small increments.
- Test two or three deliveries after a single delivery plus return works. Do not assume software test success implies physical safety/reliability. Check `/api/state` for live route, status, fault, `auto_run`, `auto_error`, `itinerary` and `completed_deliveries`.

## Verification

See `SOFTWARE_TEST_RESULTS_V8.txt` for the historical V8 test record and `DOCUMENTATION_REVISION_CHECKS.txt` for checks run on this annotated package. Arduino compilation and physical testing were not repeated for this revision. Historical reference sketches in the original archive are for comparison only; do not flash them. Vercel production deployment is not changed.
