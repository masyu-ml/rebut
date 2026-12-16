# CUBE-NAV V8

Intelligent Guided Vehicle — team setup and operating instructions

CUBE-NAV follows a marked indoor route, recognizes package handling labels, delivers to selected stations, and automatically returns to its starting station. This is the existing V8 source code with documentation for our group. The firmware and dashboard behavior have not been redesigned.

## 1. Before turning on the robot

> **Note:** Wag nyo na alisin yung mga wiring ng microcontroller. Oks na yan. Yung list sa Section 5 ay reference lang, just in case may matanggal. Kung may natanggal at hindi sure kung saan ikakabit, chat nyo na lang ako sa GC.

- Make sure the robot is switched off before connecting its battery. Check that no loose wire or exposed terminal can touch another wire.
- Check the black tape and verification pads on the floor. Keep the route clear of people and objects.
- Keep the camera and station markers unobstructed. Make sure the payload is secure.
- Keep the battery disconnect or motor power switch accessible. If the robot moves unexpectedly, stop it from the dashboard; cut motor power if it does not stop.

**Wag magkamaling ma-reverse yung red at black wires sa power rails.** Pwedeng mag-short circuit o masira ang electronics. Kapag nakakabit na nang tama ang wiring, wag na itong galawin; battery lang ang i-disconnect kapag naka-off ang robot. Disconnect the battery, USB and other power sources before touching wiring. Kung hindi sure, chat nyo ako sa GC.

## 2. Open the dashboard

### If the main laptop is already set up

1. Turn on CUBE-NAV and its camera, and connect the main laptop to the same Wi-Fi network.
2. Open the extracted CUBE-NAV V8 folder and double-click `START_DASHBOARD.bat`.
3. A Command Prompt window and browser should open. If the browser does not open, go to [http://127.0.0.1:8765](http://127.0.0.1:8765).
4. Keep the Command Prompt window open while using the robot. Wait until the robot, sensor, audio and camera indicators show that they are connected.

Do not double-click `hub/index.html`: the website needs the Python server to communicate with the robot. **Do not reupload the ESP32 sketches just to open the dashboard.**

### First-time installation on a new host laptop (Windows)

1. On GitHub, choose **Code → Download ZIP**, then right-click the downloaded ZIP and select **Extract All**. Open the extracted folder.
2. Install [Python](https://www.python.org/downloads/windows/) (use the same version as the working host if possible; Python 3.10+). Enable **Add Python to PATH** during installation.
3. Double-click `INSTALL_CAMERA_DEPENDENCIES.bat` and wait until it finishes. Then double-click `INSTALL_AI_DEPENDENCIES.bat`. Internet access is needed for these installations.
4. Ask Matthew for the current private `hub/config.json` and trained `best.pt` model. Put `config.json` inside `hub/`. Do not replace it with a different map or link key. Keep these files private. If configuring manually, copy `hub/config.example.json` to `hub/config.json` and use the exact link key of the flashed S3.
5. Launch `START_DASHBOARD.bat`. Open **AI Model** in the dashboard, select the supplied `best.pt`, and wait until the model is loaded.

The trained model, existing camera firmware and private Wi-Fi settings are not included in the repository. The navigation and WROOM sketches are included for maintenance, not routine operation. If the robot cannot join the new Wi-Fi network, ask Matthew before changing its firmware.

### Use the website on a second laptop

The main laptop runs the Python server; the second laptop only opens a browser. No Python installation or firmware upload is needed on the second laptop.

1. Connect both laptops and the robot to the same trusted Wi-Fi network.
2. On the main laptop, open Command Prompt and run `ipconfig`. Find the **IPv4 Address** under the Wi-Fi adapter (for example, `192.168.1.4`).
3. With the robot stopped, close any existing CUBE-NAV server using Ctrl+C. Open the V8 `hub` folder, type `cmd` in the File Explorer address bar and press Enter.
4. Run the command below, replacing the example IP with the actual main laptop IP:

   ```bat
   python server.py --lan 192.168.1.4 --open
   ```

5. On the second laptop, open `http://192.168.1.4:8765` (use the same actual IP). If Windows asks about firewall access, allow private networks only.

Only one server should be running. Do not expose the dashboard to the public internet.

## 3. Run a delivery

1. In **Delivery Operations**, select the starting station and the destination(s). For a simple test, use D1 → D3.
2. Place the robot on the starting guide line facing the correct direction. Check that the selected station matches its physical position.
3. Show the Fragile or Priority label to the camera. Once the detected label is correct, click **Confirm handling label** and listen for its voice confirmation.
4. Select and confirm the handoff time. Confirm the starting-position checkbox only when the robot is actually aligned.
5. Review the planned route, then start the delivery. Keep the route clear and supervise the robot throughout the run.
6. At a verified destination, the robot stops, plays the handoff voice and runs the countdown. Collect the package while the robot is stopped and move clear before the timer ends. It will automatically turn around and continue to the next destination or return home.
7. At the original station, the robot stops and plays its mission-complete voice. Confirm it is stopped before handling the battery or wiring.

Station markers: D1 = ID 0, D2 = ID 1, D3 = ID 2, D4 = ID 4. Junctions J1–J6 use black IR verification pads, not ArUco markers. Do not move the markers or change the map without checking with Matthew. Both label classes currently use the same PD speed profile in V8.

## 4. If something goes wrong

| Problem | What to do |
|---|---|
| Dashboard won't open | Check the server window. Make sure it is running and use the correct URL. |
| `WinError 10048` | Another server may already be running. Stop the old CUBE-NAV server before launching again. |
| Robot offline | Check power, same Wi-Fi network and server. Do not change the link key yourself. |
| Camera or label not detected | Check camera power and live feed. Make sure `best.pt` is loaded and the label is visible. |
| Robot stops at the wrong place or won't turn | Press Stop. If needed, cut motor power. Do not hold a stalled motor under power or push the robot while it is driving. |
| No handoff voice / timer | Check that the correct station marker is visible. Stop the robot safely and report the issue. |

For troubleshooting, open [http://127.0.0.1:8765/api/state](http://127.0.0.1:8765/api/state) on the host (or use its LAN IP on the second laptop). Refresh the page, copy the JSON and send it to the GC with a screenshot or description of the issue. This is the current status, not a saved history. Do not reflash or change calibration without consulting Matthew.

## 5. Wiring reference (only if a wire comes loose)

**Disconnect all power first.** GPIO numbers refer to the labeled pins on the board, not their position in a row. TX connects to RX. Keep the existing wires in place whenever possible.

### ESP32-S3 → ESP32 WROOM-DA

- GPIO 18 (TX) → GPIO 16 (RX)
- GPIO 17 (RX) → GPIO 17 (TX)
- GND → GND

### LC-102 → ESP32-S3

- TX → GPIO 8 (RX)
- RX → GPIO 9 (TX)
- GND → GND
- VCC → Existing compatible regulated power supply

### L298N → ESP32-S3

- IN1 → GPIO 4
- IN2 → GPIO 5
- ENA → GPIO 6
- IN3 → GPIO 7
- IN4 → GPIO 15
- ENB → GPIO 16
- GND → GND

Keep the ENA and ENB jumpers removed for PWM speed control. All components must share a common ground.

### L298N → Motors

- OUT1 → Left motor terminal 1
- OUT2 → Left motor terminal 2
- OUT3 → Right motor terminal 1
- OUT4 → Right motor terminal 2

### Wago lever connectors (our existing harness)

- Orange → Red wire of battery holder (+)
- Blue → Black wire of battery holder (−)

**Do not rely on connector color alone.** This is our harness's assignment, not a universal standard. Have Matthew verify polarity with a multimeter before connecting any loose power wire. Do not connect raw battery voltage to the ESP32 or sensor supply pins. A fully charged 4S pack reaches 16.8 V. If the battery is hot, damaged, swollen or smells unusual, stop using it.

## 6. Source code and maintenance

For routine deliveries, Sections 1–5 are all you need. Firmware uploading, GPIO configuration, calibration, networking details and software tests are documented separately in [Setup and maintenance](docs/SETUP_AND_MAINTENANCE.md).

| Folder / file | Purpose |
|---|---|
| `hub/` | Dashboard, A* planner, Python server and computer vision |
| `firmware/CUBE_NAV_S3/` | Navigation and motor control |
| `firmware/CUBE_NAV_WROOM/` | Voice playback and original audio data |
| `tests/` | Software tests and simulated missions |
| `START_DASHBOARD.bat` | Start the local website |
| `docs/` | Detailed technical instructions |

Private configuration files and model weights are excluded from Git. Existing calibration should be preserved. Historical reference sketches remain in the original V8 archive and are not needed to operate this build. Arduino compilation and physical tests were not repeated for this documentation revision.
