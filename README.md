# LEGO Rover — ESP32-S3 firmware

Rover uses three ESP32-S3 nodes on WiFi; drive and sensors are split across two micro-ROS clients on the brain (Jazzy, agent `192.168.3.172:8888`).

| Board | Hostname | Firmware env | Source |
|-------|----------|--------------|--------|
| LilyGO **T-Display-S3** | `rover-esp` | `s3_tdisplay_microros_rover_drive` | `src/microros_main.cpp` |
| UM **Pro S3[D]** | `rover-tof` | `um_pros3_tof_microros` | `src/pros3_tof_microros_main.cpp` |
| DFRobot **AI Camera** | `rover-cam` | `aicam_rover_cam` | `src/aicam_main.cpp` |

**Drive board:** motors, MPU6050, wheel ticks, TFT, WS2812 ring, piezo speaker (GPIO 17), Go/E-stop, local safety.

**Sensor board:** VL53L8CX, side VL53L0X, rear sonar + PCA9685 pan, STL-19P `/rover/scan_slice` (`lidar_link`, 4 best-effort slices per revolution; the NUC rebuilds `/rover/scan`), fleet IR TX/RX (id 0; beacon TX disabled in build to avoid cam bloom). Onboard **RGB status LED** (GPIO 18, rail via LDO2): amber = Wi-Fi joining, slow blue = no agent, dim green = linked, red blink = reconnecting.

**Camera:** MJPEG stream and I2S speaker for greetings (NUC Piper → HTTP play).

## Docs

- [`docs/PINMAP.md`](docs/PINMAP.md) — pin map (three boards)
- [`WIRING.md`](WIRING.md) — wiring summary and flash commands
- [`docs/TODO.md`](docs/TODO.md) — Rover and fleet future plans

## Flash

See `WIRING.md` → Flash. Turn `allow_drive` OFF before OTA. Wi-Fi in gitignored `platformio_private.ini` (see `platformio_private.ini.example`).

## Use

1. Power all boards (Wi-Fi + micro-ROS agent on the two ROS nodes).
2. `allow_drive` ON via MQTT `lab/robots/allow_drive/set`.
3. Tap **Go** (or `/rover/button` true) → brain session → explore publishes `/cmd_vel`.
4. Drive board enforces E-stop, stall lockout, and cmd timeout.

### Fleet PS4 manual drive (ESP-NOW)

The **T-Display** drive board (`s3_tdisplay_microros_rover_drive`) can take manual drive from the fleet PS4 bridge (NodeMCU-32S, jazz `ps4_bridge_fleet` env). Pairing matches Jazz/Roby: bridge MAC `e0:8c:fe:f9:c2:34`, Share short-press cycles target (Rover = slot **2** once jazz bridge adds it).

| Control | Action |
|---------|--------|
| **Options** | Toggle manual ON/OFF (motors never run until manual + live link) |
| **Left stick X** | Steer (expo 0.6); optional **heading hold** when stick centered and MPU ready |
| **R2** | Forward; **L2** brake-then-reverse |
| **Circle** | Speed LOW (50%) / HIGH |
| **Square** | Steer LOW (50%) / HIGH |

Manual ON + link OK overrides `/cmd_vel`. Link loss (**300 ms** failsafe), manual OFF, or controller disconnect → motors stop and ROS session drive resumes. Acks are sent on **every** packet (even while the micro-ROS agent is down) so the bridge learns Rover’s STA MAC and Wi-Fi channel. Flip steering in `platformio.ini` with `-DROVER_PS4_STEER_SIGN=-1.0f` if needed.

`/rover/drive_diag` (1 Hz) also adds `ps4_link`, `ps4_man`, `ps4_age`, `ps4_ch`, `ps4_ack`; the TFT shows `PS4 MAN` when active. `part=h` ends with `bssid=` (last octet), `ch=`, `wdisc=` (Wi-Fi disconnects) and `wrsn=` (last disconnect reason). Pro S3 `/rover/tof/wifi` is `[rssi, ant, ch, disc, uros_up, uros_lost, tx_dbm, bssid_lo]`. The drive board also serves `GET /wifi` on :80 and the cam reports `bssid`, `ch`, `wdisc` in `/status`.

### Wi-Fi and micro-ROS link

All three boards use stock Arduino-ESP32 station Wi-Fi (`src/rover_wifi.cpp`): `WIFI_ALL_CHANNEL_SCAN` + `WIFI_CONNECT_AP_BY_SIGNAL` so each join picks the strongest AP for the SSID, `setAutoReconnect(true)` for re-joins after a drop, power save off, TX power left at the driver default. There is no app-level scanning or roaming.

Both micro-ROS boards run the reconnection state machine from the official `micro_ros_platformio` reconnection example (`WAITING_AGENT` → `AGENT_AVAILABLE` → `AGENT_CONNECTED` → `AGENT_DISCONNECTED`, agent ping every 500 ms while waiting and every 200 ms while connected (connected pings allow 5 × 100 ms attempts so a busy shared agent does not drop the session), full `destroy_entities()` on loss). On the drive board every ping holds the session mutex because `imu_diag_task` publishes on the same session.

## T-Display boot beeps

Passive buzzer on GPIO 17 plays a short non-blocking sequence at boot (LEDC speaker task).

Order: power chirp → Wi-Fi (optional) → agent (optional) → hardware OK triad → or error codes (low double + N short beeps). Error codes play only after grace: **20 s** for local I2C/IMU/encoders, **45 s** for micro-ROS agent and Pro S3 ToF topics (`ROVER_BOOT_BEEP_LOCAL_GRACE_MS` / `ROVER_BOOT_BEEP_NETWORK_GRACE_MS`). Pro S3 RGB LED uses the same 45 s window before “no agent” styling.

| N | Device | Health check |
|---|--------|----------------|
| 1 | IMU (MPU6050) | `mpu.ok()` |
| 2 | Wheel ticks | GPIO 11/12 ISRs attached |
| 3 | VL53L8 (Pro S3) | `/rover/tof/status[12]` or fresh `l8_cols` |
| 4 | Side VL53 left | `[13]` or `/rover/tof/left` |
| 5 | Side VL53 right | `[14]` or `/rover/tof/right` |
| 6 | Rear sonar | `[11]` (no echo is OK) |
| 7 | PCA9685 pan | `[2] ≥ 0.5` |
| 8 | micro-ROS agent | Session + Pro S3 status path |

Spoken time-of-day greeting is streamed from the NUC to the AI cam (`GET /play?url=`), not the piezo.

## Related

- `../lego-rover-ros2/ROVER_BEHAVIOR.md` — explore behaviour
- `../c3-mini-bot/docs/SWARM.md` — fleet IR protocol

## In-place rotation

A twist with no forward command and |angular| >= 0.06 spins in place: left and right wheels get equal magnitude, opposite sign. The magnitude is clamped to 18-30% of the usable band (0% = PWM floor) so both wheels clear the stall point on any floor. Below 0.06 with no forward command the wheels stay stopped.
