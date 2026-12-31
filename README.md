# Outdoor Air Quality Station — ESP32

Current firmware: **v3.9.253**
Current Windows dashboard: **v2.32** (`aq_dashboard.py`)
Target board package: **Arduino-ESP32 4.0.0**
Backend: **self-hosted Blynk 0.41.18 / legacy Blynk protocol 0.6.1**
Primary sketch: `AirQualityOutdoor_ESP32_Blynk.ino`

This project is a dual-core ESP32 outdoor air-quality and navigation station. It acquires GPS, environmental, inertial and acoustic data while maintaining a resilient local connection to a Raspberry Pi 5 Blynk server.

The current design separates sensor acquisition from networking. Core 0 owns
all WiFi/lwIP work, Blynk protocol traffic and the independent HTTP record
stream; Core 1 owns sensors and immutable snapshot production.

## Phone hotspot and secure connection

`secrets.h` contains `HOTSPOT_WIFI_SSID`, `HOTSPOT_WIFI_PASS`,
`BLYNK_REMOTE_HOST` and `BLYNK_REMOTE_PORT` for the intended mobile setup.
The local `certificates/` directory contains the public ISRG Root X1 and X2 CAs; it
is ignored by Git and must be provided on each build machine. Keep private
keys out of the project.

Firmware v3.9.252 tries the configured hotspot first and falls back to the home
network. While connected at home, it checks for the hotspot every 5 seconds;
an absent hotspot is checked again after 5 seconds; authentication or other
connection failures use a 30-second scan cooldown. After a
hotspot disconnect, the device waits 3 seconds for recovery before trying home.
Home Wi-Fi also starts time synchronization asynchronously to reduce handover delay. The hotspot
must provide internet access for time synchronization and the Blynk server.

On the hotspot, the ordinary virtual pins and the V61/V62 pair share one
certificate-verified Blynk TLS connection. This avoids a second TLS session,
which could not allocate a large enough contiguous block on the device. The
bridge listens only on loopback and uses `WiFiClientSecure` with the public CAs
compiled from `certificates/blynk_root_ca.h`. At home, the original separate
local Blynk and coherent HTTP connections remain in use.

The hotspot sends V61 and V62 as two paced Blynk writes from the same immutable
snapshot, preserving their common timestamp. They are separate server writes,
not an atomic commit; the dashboard only displays matching timestamp pairs.
If a connection drops between writes, the dashboard waits for a later matching
pair. This path requires field testing for sustained load and server behavior.
Set `HOTSPOT_TLS_DIAGNOSTICS` in `secrets.h` to `true` for detailed TCP, TLS,
UTC clock, DNS and memory diagnostics, or `false` for concise success and failure messages.
Credentials are not logged by these diagnostics; legacy Blynk packet dumps
are disabled because they can expose the token. There is no insecure hotspot
fallback. On the hotspot, Blynk login waits until its upstream TLS handshake is
verified so TLS setup does not consume the Blynk login timeout. If time synchronization fails for 30
seconds, the firmware falls back to home Wi-Fi. Placeholder hotspot credentials
are ignored. This new connection path still requires a real-device field test.

Dashboard v2.29 reads V61 and V62 live data and history through HTTPS using
`BLYNK_REMOTE_HOST` and `BLYNK_REMOTE_PORT` from `secrets.h`; certificate and
hostname validation use the Requests trust store. Other virtual pins continue
to use the local HTTP endpoint. There is no HTTP fallback for V61/V62, so the
configured HTTPS hostname must be reachable and trusted from the dashboard.
The ESP32 uses the independent coherent HTTP upload at home; on the hotspot,
V61/V62 share the verified Blynk TLS connection.

The V61 snapshot appends the ESP32 Blynk transport state: `0` for local TCP,
`1` for certificate-verified hotspot TLS, and `-1` when unknown. Dashboard
v2.30 shows TCP or TLS next to the connection status from a matching, advancing
V61/V62 pair. After 18 seconds without a new pair, or while offline, it retains
the last reported label marked “last known”. Older firmware records remain
readable and do not invent a transport state. This is the ESP32-to-server link;
the dashboard independently uses HTTPS for its V61/V62 reads.

## Current status

Dashboard v2.21 plots IMU STALE position estimates in red while the firmware reports that state. When INAV reports LOST, the map holds the last point and adds no new points; it does not draw a line across a later reconnection. These positions are estimates and can drift.

Dashboard v2.20 uses V61/V62 history and matched live samples for all four graphs. Dust graphs the same published concentration as the dust tile; the CO graph shows the signal index rather than calibrated ppm. Hover near a plotted point to highlight it and see its time and value; the nearest visible point is chosen using both cursor coordinates so spikes can be selected. Dashboard v2.27 supports independent mouse-wheel zoom on each graph; double-click a graph to reset its view, and changing the time range resets all four. Longer-than-expected intervals are connected with a darker dotted line as estimated missing-data gaps (the threshold adapts to sample spacing, bounded between 15 and 180 seconds). CO health is green when its raw reading is available and no CO fault is reported.

Dashboard v2.19 highlights the CO signal index after warm-up. Its main label says “CO (not calibrated)” when the assumed reference is 2.0 and “CO” for a custom reference. Changing the reference does not calibrate the sensor: the value remains a signal index, not measured ppm, and the separate CO calibration status is unchanged. Dashboard v2.18 presents compact sensor panels with the primary values highlighted and diagnostics in the same panels. It groups CO fields and displays the separately transmitted A1 node, its ADC-side estimate, and the learned off/full-on endpoints. Firmware v3.9.237 learns those endpoints in RAM at startup, starts with two seconds off followed by the first 60-second heat phase, and estimates heater voltage as the learned off-node voltage minus the current A1 node voltage. It adjusts PWM toward 1.4 V in the subsequent measurement phase. Firmware v3.9.245 starts the first measurement phase at the existing duty of 64; after valid feedback stays within 0.10 V of the target for at least five seconds without a sampling gap over two seconds, it remembers the PWM duty in RAM and uses it to start later measurement phases. The feedback loop keeps adjusting, and heater calibration or a heater fault discards the learned duty. This can shorten electrical settling, but it does not shorten the 90-second measurement phase or eliminate heater thermal settling. Invalid endpoints, or A1 staying more than 0.30 V beyond the learned range for 3 seconds, disable heater PWM and report a fault until reboot. Endpoint-based voltage is an estimate, not a direct measurement across heater terminals; actual supply and board loading can affect it. Calibration restarts after each boot.

v3.9.236 adds an independent Core 1 dust sampling task: three readings about 10 ms apart are averaged roughly once per second. It targets a 320 µs LED pulse and retains the existing conversion and LED-on/off diagnostics. Actual timing depends on scheduling and shared ADC access. v3.9.235 adds a dust LED-on/off ADC comparison. v3.9.234 adds coherent sensor diagnostics and a warm-up-gated relative CO signal index. v3.9.233 reads the UV output on GPIO35 without a reference pin and adds optional UV and dust diagnostics. v3.9.232 adds prioritized connection and sensor status to the LEDs and a local three-level air indicator. v3.9.231 enabled the wired MQ-7 and GP2Y1010 sensors. v3.9.230 moved the GPS diagnostic switch to `secrets.h`; v3.9.229 is the retained field baseline. The underlying intermittent one-way
ESP32-to-server TCP loss is not fixed, but this version has produced the best
operational result: it detects an exact unanswered Blynk application or
protocol checkpoint at 12 seconds and immediately performs a controlled full
MCU restart. This avoids spending additional time on a Blynk-only socket
rotation which did not restore the affected path in the v3.9.228 field run.

The paired v3.9.229 capture on 2026-10-15 verified the complete decision path:

- application checkpoint ID 402 remained unanswered;
- HTTP was isolated when the exact checkpoint reached 10,000 ms;
- at 12,002 ms the firmware reported `[Blynk FAST LOSS RECOVERY]` and requested
  `esp_restart()` immediately;
- at the decision point WiFi was still `WL_CONNECTED`, RSSI was -55 dBm, the
  WiFi disconnect-event sequence was unchanged, and local pending-byte,
  `EAGAIN` and socket-error counters were all zero;
- the next boot reported reset reason `SOFTWARE`, firmware 3.9.229 and
  Arduino-ESP32 3.3.12; and
- the server accepted the replacement connection as session generation 2.

This confirms that v3.9.229 mitigates the outage duration; it does not claim to
remove the lower-level failure. Data generated while the MCU reboots cannot be
sent live, but eliminating the failed socket-only trial minimizes that gap.

The important behavior is:

- Core 0 exclusively owns WiFi, lwIP-facing TCP work, `Blynk.run()`, the coherent HTTP client and physical Serial output.
- Core 1 owns sensor initialization, sensor sampling, GPS parsing, IMU/INAV processing and immutable snapshot production. Core 1 never opens or drives a TCP socket.
- The persistent Blynk TCP connection carries login, inbound commands,
  PING/PONG and paced application `virtualWrite()` traffic.
- V4, dashboard and diagnostic pins use the bounded Blynk transmit queue.
  At home, V61/V62 use `PUT /{token}/telemetry/coherent` on an independent
  HTTP connection. On the hotspot they use the same verified TLS Blynk session.
- Ordinary virtual pins retain the bounded 64-slot coalescing queue. Stale
  same-pin values are replaced before paced delivery through Blynk.
- V4 remains a small non-repeating value generated every second and receives
  first priority in the Blynk transmit queue.
- V61 and V62 are produced from one immutable Core-1 snapshot and retain an
  identical GPS/device timestamp key. At home they are committed together by
  HTTP; on the hotspot they are sent as two paced Blynk writes every five seconds.
- Exact tracked Blynk application acknowledgements and protocol PING responses
  provide end-to-end evidence. Either exact request remaining unanswered for
  12 seconds triggers the bounded full-MCU restart.
- At 10 seconds, an overdue exact Blynk request pauses application writes and
  isolates HTTP so recovery is not delayed by additional traffic.
- Generic inbound silence without an exact outstanding request retains the
  conservative 70-second and socket-first recovery path.
- WiFi teardown is not used as a generic Blynk repair. WiFi recovery is reserved for actual association/IP failures.
- The optional ten-minute periodic reset remains disabled.

### Why this baseline is being kept

v3.9.228 forced HT20 before association and verified HT20 again after `GOT_IP`.
The same failure still occurred, so v3.9.229 removed the bandwidth override
entirely and restored the normal driver/AP bandwidth negotiation. The HT20
experiment is closed unless new evidence specifically implicates channel width.

Arduino-ESP32 4.0.0-RC1 was also tried and showed the same communication issue.
It therefore did not provide a recovery benefit, while moving the project from
the established ESP-IDF 5.5.5 base to the pre-release ESP-IDF 6.1 base adds a
second variable and possible compatibility regressions. The deployed baseline
will remain:

```text
Air-quality firmware: 3.9.229
Arduino-ESP32 board package: 3.3.12
WiFi bandwidth: driver/AP default (no forced HT20 or HT40)
Recovery: exact request timeout at 12 seconds -> controlled MCU restart
```

This is a historical field baseline; current builds target Arduino-ESP32 4.0.0.
Keep the 3.3.12 binary as a rollback baseline when comparing field behavior.

## Historical: why v3.9.214 changed the quiet-recovery policy

This section records an earlier stage of the investigation. Its 70-second
exact-request policy is superseded by the validated v3.9.229 12-second fast
restart described above; the generic-silence fallback remains 70 seconds.

The v3.9.213 logs exposed two policy defects around a real but transient ESP32
TCP/WiFi delay:

1. an application ACK checkpoint was pending, which correctly stopped later
   application writes and suppressed the redundant protocol PING;
2. the HTTP isolation gate watched only the suppressed protocol PING, so the
   bulk HTTP socket continued sending and retrying (`isolations=0`);
3. the 25-second application deadline expired before the previously measured
   47-58-second TCP retransmission recovery window;
4. an old 90-second HTTP circuit-breaker state could be treated as current
   shared-path proof even when only one recovered failure remained.

v3.9.214 makes recovery event-driven. Either exact Blynk proof being 3 seconds
late immediately removes HTTP from the shared path. Blynk then has a quiet
70-second retransmission window. An open HTTP circuit is retained as a pause
mechanism but cannot by itself authorize an MCU restart.

## Historical: why v3.9.211 changed recovery scope

This section describes the evidence progression that led to the current
v3.9.229 policy. Exact established-session request loss no longer waits for
HTTP corroboration before restarting; generic silence still does.

Earlier firmware repeatedly restarted only the Blynk protocol object after the established stream became one-way. That did not help when both independent transports were already affected:

1. coherent HTTP uploads timed out;
2. the established Blynk socket stopped receiving an exact PING response;
3. replacement Blynk TCP connections also timed out or authenticated into another one-way session;
4. a full MCU reset immediately restored service.

v3.9.211 therefore uses corroboration rather than timing alone:

- **Blynk failure only:** rotate only the owner-managed Blynk socket and leave WiFi intact.
- **HTTP failure only:** open the HTTP circuit breaker; do not reset Blynk, WiFi or the MCU.
- **Exact Blynk sequence hole plus recent HTTP transport evidence:** restart the complete MCU reset domain once, without first spending time on the already-disproved Blynk-only and WiFi-teardown paths.

This is prevention-oriented: application writes stop early, HTTP is isolated at the first overdue exact PING, and recovery is selected from observed failure scope.

## Task and ownership model

```text
Core 0 — communications owner
  Arduino setup()/loop()
  ESP32 WiFi events and recovery state machine
  Blynk control protocol, PING/PONG and inbound callbacks
  Persistent nonblocking HTTP batch client for coherent V61/V62 records
  Serial output and network health diagnostics

Core 1 — sensor and processing owner
  ADC, I2C, I2S and UART sensor initialization
  ENS160/AHT2x, BMI160, INMP441, GPS and optional analogue sensors
  GPS/IMU inertial-navigation processing
  Immutable SensorData and V61/V62 snapshot production
  No WiFiClient, HTTP or Blynk calls

Cross-core communication
  One-slot overwrite queues carry the newest immutable snapshots
  Diagnostic/log queues are nonblocking
  A short mutex protects shared sensor data
```

Build-time checks reject configurations where the Arduino loop, Arduino events, ESP32 WiFi task or lwIP TCP/IP task are not assigned to Core 0.

The two cores monitor each other's progress. Recovery requests are cooperative; an unresponsive task cannot be independently restarted safely because ESP-IDF driver and heap ownership crosses task boundaries. If a cooperative recovery is not acknowledged, the final safe recovery is a full MCU reset.

## Data paths

### Blynk control socket

The persistent Blynk 0.6.1 hardware socket carries:

- login, INFO and protocol PING/RESPONSE traffic;
- inbound application callbacks, including V55 remote restart;
- paced V4 liveness, dashboard, diagnostic and map `virtualWrite()` frames.

The bounded coalescing queue retains the newest value for each pin and avoids
large bursts. One exact application acknowledgement is tracked at a time. If
that request remains unanswered, later application writes are stopped so the
failure can be measured without growing the TCP backlog.

### Outbound coherent telemetry HTTP stream

Core 1 seals V61/V62 from the same immutable snapshot. At home Core 0 sends the
pair on the independent persistent HTTP connection at a five-second interval
after successful sends. This stream also provides independent evidence about
whether a failure is Blynk-only or affects the wider ESP32 TCP transmit path.
On the hotspot the separate HTTP connection is not opened; the pair is sent
through the verified Blynk TLS session instead, as described above.

```http
PUT /<token>/telemetry/coherent HTTP/1.1
Connection: keep-alive
Content-Type: application/json

["<V61 CSV>","<V62 CSV>"]
```

V61 fields:

```text
gpsUnix,deviceMs,lat,lng,sats,hdop,gpsFix,co,coRaw,heaterV,
coPhase,coFault,coNoSensor,tvoc,eCO2,aqi,uvi,sound,dust,
uvRaw,uvMv,dustRaw,dustV,dustPulseOn,dustPulseOff,dustPulseMs
```

V62 fields:

```text
gpsUnix,deviceMs,temp,hum,ensFault,roll,pitch,yaw,imuTemp,imuOk,
pps,inavState,inavLat,inavLng,inavAlt,inavSpeed,inavHeading,status,rssi,wifiQuality,
coSenseMv,coSensorV,coPwmDuty,coCalConfigured,coTrendPct,coBaselineRaw,
coReferencePpm,coTrendState,coRelativeIndex
```

The server accepts two telemetry strings and stores the complete request under one timestamp,
and pushes updates to active applications without reflecting them back to the
hardware connection. The HTTP client reuses a connection for at most 40
requests, then rotates it preventively. Its transaction timeout is 5 seconds;
repeated failures open a 90-second circuit breaker. An exact Blynk request
overdue by 10 seconds temporarily isolates this HTTP path; after the v3.9.229
restart and reconnect, normal publication resumes from the newest snapshot
without replaying a stale backlog.

## Patched Blynk library

The project is updated for a locally patched **Blynk 0.6.1** client library. `BLYNK_LIB` intentionally contains only the files changed by this project:

```text
BLYNK_LIB/src/Adapters/BlynkArduinoClient.h
BLYNK_LIB/src/Blynk/BlynkProtocol.h
```

The protocol patch adds:

- transport service and pending-TX hooks used by the ESP32 deferred writer;
- an authoritative last-inbound timestamp;
- exact tracked protocol PING ID, age, sent count and verified count;
- bounded application ACK checkpoints;
- protection against the field-observed 128-byte application-write boundary;
- transport-aware heartbeat decisions that do not mistake a deferred write for a dead peer;
- accessors used by the recovery telemetry and isolation gate.

These behaviors are guarded by `BLYNK_TRANSPORT_AWARE` and `BLYNK_APPLICATION_ACK_BARRIER`, which are defined by this ESP32 sketch. An ESP8266 sketch that does not define those macros retains the normal library behavior. This avoids changing the operating behavior of the existing ESP8266 sensor.

Before replacing installed library files, back them up. Copy the two files to the matching locations below the installed Blynk library `src` directory. Do not copy the whole project folder over the library.

Typical Windows installation:

```text
C:\Users\<user>\Documents\Arduino\libraries\Blynk\src\Adapters\BlynkArduinoClient.h
C:\Users\<user>\Documents\Arduino\libraries\Blynk\src\Blynk\BlynkProtocol.h
```

## Arduino-ESP32 requirements

Use Arduino-ESP32 **4.0.0** with:

- board: ESP32 Dev Module or the matching classic ESP32 target;
- flash mode: QIO at 40 MHz (the setting retained for the v3.9.229 baseline);
- Arduino loop: Core 0;
- Arduino events: Core 0;
- WiFi/lwIP task affinity: Core 0;
- partition large enough for the approximately 1.25 MB application; the default
  1,310,720-byte application partition was used for the 4.0.0 build.

The historical v3.9.229 application targeted the classic ESP32 with QIO/40 MHz flash,
Core-0 Arduino loop and Core-0 Arduino events. Rebuilding with another board
package, flash mode or frequency produces a different binary and must be
treated as a separate test build. The 3.3.12 binary can be kept as a historical
rollback baseline.

`ESP32_CORE_PATCH/3.3.12/libraries/WiFi/src/STA.cpp` contains the single targeted Arduino-ESP32 patch retained by this project: authentication-expiry events set `WL_CONNECTION_LOST`. It affects ESP32 Core 3.3.12 only and has no effect on ESP8266. Back up the installed core file before applying it.

## Required libraries

| Component | Purpose |
|---|---|
| Arduino-ESP32 4.0.0 | ESP32, FreeRTOS, WiFi/lwIP, ADC, UART, LEDC and ESP-IDF drivers |
| Blynk 0.6.1 plus the two project patches | Local-server protocol and transport health evidence |
| TinyGPS++ | ATGM336H NMEA parsing |
| ScioSense ENS160 | TVOC, eCO2 and AQI |
| Adafruit AHTX0 | Temperature and humidity |
| Adafruit GFX + SSD1306 | Optional OLED |

BMI160 is driven directly through I2C registers. INMP441 uses the ESP-IDF 5.x standard I2S driver.

Dashboard v2.32 also displays the V69 diagnostic message beneath V61 and V62 in the Messages section. The CSV capture remains limited to matched V61/V62 records.

Dashboard v2.31 displays the latest completed diagnostic timing with its retained maximum in parentheses. Firmware v3.9.253 sends these latest timings on V69 approximately every 10 seconds, with normal queue and congestion checks; V35–V50 and V61/V62 keep their existing meanings. The device uses its existing verified Blynk TLS connection on the hotspot, and the dashboard retrieves V69 over HTTPS. The maximum is retained since boot and may refresh later than the current timing because diagnostic pins are published round-robin. With older firmware, the current timing is shown as N/A.

## Credentials

Create `secrets.h` beside the INO and do not commit it. The file is ignored by Git; the other project headers are included normally. CSV exports are also ignored because they may contain sensor history and GPS coordinates:

```cpp
#pragma once
#define WIFI_SSID    "YourNetworkName"
#define WIFI_PASS    "YourPassword"
#define BLYNK_AUTH   "YourLegacyBlynkToken"
#define BLYNK_SERVER "YOUR_BLYNK_SERVER_IP"
#define BLYNK_PORT   8084
#define GPS_DEBUG_PRINTOUT false
#define ANALOG_DEBUG_PRINTOUT false
const float CO_initial_ppm = 2.0f;
#define CO_LED_GREEN_ORANGE_RATIO 1.25f
#define CO_LED_ORANGE_RATIO 1.5f
#define CO_LED_ORANGE_RED_RATIO 1.75f
#define CO_LED_RED_RATIO 2.0f
```

`CO_initial_ppm` sets the assumed starting reference for the CO signal index. It does not calibrate the sensor or make the index a measured CO concentration.

Set `GPS_DEBUG_PRINTOUT` to `true` to print GPS UART diagnostics and captured raw NMEA sentences to the Serial Monitor. It defaults to `false`; upload the sketch after changing it.

Set `ANALOG_DEBUG_PRINTOUT` to `true` for UV and dust raw ADC readings, calibrated UV millivolts, and the current estimated dust output voltage every five seconds. The voltage is an uncalibrated estimate; the switch defaults to `false` when omitted. Upload the sketch after changing it.

This firmware targets the self-hosted legacy server, not current Blynk Cloud. Do not add Blynk IoT template definitions.

## Windows dashboard (`aq_dashboard.py`)

Dashboard v2.21 is a read-mostly Windows monitoring application for the local legacy Blynk server. It displays the current sensor/navigation values, the coherent V61/V62 record, diagnostics, maps and bounded history graphs. All Tk widget changes are applied on the main GUI thread; independent HTTP workers have their own `requests.Session` instances.

Install the required packages:

```powershell
python -m pip install requests customtkinter matplotlib numpy tkintermapview
```

Run the dashboard from the project directory so it can read the same `secrets.h` used by the firmware:

```powershell
cd 'C:\path\to\AirQualityOutdoor_ESP32_Blynk'
python .\aq_dashboard.py
```

### Connection-state rules

`CONNECTED` is deliberately a two-factor state. Both conditions must be true:

1. the Blynk `isHardwareConnected` endpoint reports that the ESP32 hardware session is connected; and
2. the V4 application heartbeat is actively advancing.

The firmware queues a non-repeating V4 value once per second. The dashboard polls V4 once per second and continuously keeps a moving three-arrival window. The first value is a baseline and the next two must arrive within four seconds to confirm the live stream. After confirmation, V4 evidence expires 3.5 seconds after the last observed transition, so a powered-off or stalled ESP32 normally changes from green `CONNECTED` to yellow `NO LIVE DATA` on the next approximately four-second health check even if the server has not yet closed the hardware session.

A brief yellow/no-live-data indication can therefore be legitimate while the
firmware remains connected. The application ACK barrier deliberately pauses
new V4 writes while an exact checkpoint is outstanding. Field response gaps
have reached 7-12 seconds and then recovered on the same Blynk session. With
the requested strict four-second dashboard window, such a delay can produce a
one- or two-second dashboard indication even though the firmware log contains
no `SESSION END`, `Blynk LOSS` or `Disconnected` event.

An HTTP GET can return a cached V-pin value after the device stops. Receiving an HTTP response is therefore not heartbeat evidence; the observed V4 value must advance. V61/V62 is used as fallback liveness evidence only when the V4 HTTP read itself is unavailable. A readable but stale V4 cannot be masked by the slower V61/V62 path.

Dashboard states:

| Display | Meaning |
|---|---|
| `CONNECTED` | Blynk reports the ESP32 connected and live telemetry is confirmed. |
| `NO LIVE DATA` | Blynk still reports a hardware session, but V4 is no longer advancing. |
| `DEVICE OFFLINE` | Blynk explicitly reports the ESP32 hardware session disconnected. |
| `SERVER UNAVAILABLE` | The dashboard cannot obtain a valid Blynk hardware-status response. |

Internal evidence such as `Blynk + V4 heartbeat` is used by the worker but is not displayed while the dashboard is connected. The header shows only the most recent live-telemetry time.

### Opt-in RPi5 transport capture

The compact **Transport capture (V66)** card is intended for short investigations while the dashboard remains open. Press **Start 30 min capture** to write `1` to V66; press **Stop capture** to end it early. The button turns red while recording, shows the remaining time, and displays the newest server event. Both the ESP32 and server independently enforce a 30-minute maximum.

Normal operation remains quiet: with V66 off, the ESP32 emits no V68 probes and the dashboard checks only the V66 state every 15 seconds. While capture is active, Core 0 sends the small `deviceMillis,sequence` V68 probe once per second. The server records hardware login, inbound frames, PING/RESPONSE completion or failure, channel writability, idle timeout, disconnect and reconnect events. A throttled live summary is mirrored to V67 for the dashboard; V67 is secondary evidence, not the authoritative record.

The authoritative CSV is written on the Raspberry Pi under:

```text
<data.folder>/diag/transport/blynk-transport-<UTC>-dash<ID>-device<ID>.csv
```

Each row includes server UTC/epoch time, capture elapsed time, server queue delay, event type, session generation, message ID, V-pin, client value, remote endpoint, channel writability and pending-byte evidence. Rows are flushed immediately. Files older than 24 hours are deleted when a capture starts and by the server maintenance task. If the dashboard closes, the server keeps recording until V66 is turned off or the 30-minute deadline expires. A server restart intentionally returns capture to OFF. `FILE_ERROR` on V67 and V66 returning to `0` indicate that the server could not create or continue the CSV.

### System Health Core (v2.13)

The Diagnostics & Remote control card places the health display beside its
messages, with the V4 diagnostic below the RTC checkpoint. SYSTEM checks the
V20 Wi-Fi flag and the recently changing V4 heartbeat. This is a connectivity
and application activity check, not independent proof that both CPU cores are
healthy. GPS, IMU and ENS160 use V20 subsystem flags; its environmental flag
is shared by ENS160 and AHT2x. AHT2x, sound, UV and dust show **Reading** when
their published values are available; a reading alone does not prove sensor
health or freshness. Unavailable readings are neutral. CO shows green when a valid raw reading is available and no fault is reported; this is not proof of accurate concentration measurement. CO faults and missing-sensor flags still take priority.
NO₂ is not monitored by this firmware. Blynk can retain old sensor values, so
the indicators become unknown when live telemetry is lost.

### Dashboard refresh rates

| Dashboard activity | Rate | Scope |
|---|---:|---|
| V4 health poll and `DIAG (App/Telem. RND# Alive)` | 1 second | Dedicated connection-health path. |
| Matched V61/V62 sensor and navigation poll | Approximately 5 seconds | One snapshot updates all sensor and navigation groups together, matching the firmware HTTP period. |
| Other diagnostic pin sweep | 5 seconds plus HTTP duration | Engineering messages and diagnostic widgets. |
| Live graph drawing | 5 seconds | Redraws already cached samples. |
| Server history refresh | 60 seconds | Retrieves graph history from V61/V62. |

Graph history is fetched from V61/V62; live samples come from advancing matched pairs and are retained in memory every 30 seconds. CO signal-index history starts when that field is available; older calibrated CO ppm data is not mixed into it. If the server has no history for a period, the graph only shows samples captured while the dashboard is open.

V4 is intentionally removed from the five-second diagnostic sweep. The dashboard does not poll the individual sensor pins; the firmware continues publishing them for Android and other clients. The five-second reader may miss records during network delays and displays only a matched V61/V62 pair; a retained server value does not establish freshness.

### Coherent messages and reset control

V61 and V62 are read independently by the HTTP API. The dashboard updates its sensor groups and message widgets only from records whose `(gpsUnix, deviceMs)` keys match; values expire after 18 seconds without an advancing matched pair. The individual sensor-pin definitions and periodic firmware publications remain enabled for Android clients.

Use **Save V61/V62 CSV** beside the Messages card, select a new filename, and then press **Stop CSV capture** when done. The CSV contains timestamps, parsed fields and both original strings. It records successfully polled matching pairs, so network delays can cause samples to be missed. Recording stops when the application closes.

The remote-reset button sends V55 as `0 -> 1 -> 0`. Firmware requires the leading LOW to arm the edge and blocks V55 reset requests during the first 30 seconds after boot. This prevents a retained or replayed HIGH value from causing a reset loop.

`secrets.h` contains WiFi and Blynk credentials. Keep it out of source control and do not include credentials in screenshots, logs or bug reports.

## Active feature defaults

```cpp
#define DEBUGON          false
#define DISPLAYON        false
#define WIFI             true
#define WIFI_SLEEP       false
#define COsensorThere    true
#define DUSTsensorThere  true
#define ENSsensorThere   true
#define INMPsensorThere  true
#define BMI160sensorThere true
#define PPSsensorThere   true

bool ten_mins_autoreset = false;
```

Do not enable an absent analogue sensor. Floating ADC inputs must never be interpreted as a connected MQ-7 or dust sensor.

## Sensor suite and pin mapping

| Sensor or signal | ESP32 pins | Interface | Current default |
|---|---|---|---|
| ENS160 | SDA 21, SCL 22, address 0x53 | I2C | enabled |
| AHT2x | SDA 21, SCL 22, address 0x38 | I2C | enabled |
| BMI160 | SDA 21, SCL 22, address 0x69/0x68 | I2C | enabled |
| ATGM336H GPS | RX 13, TX 23, PPS 5 | UART1 + interrupt | enabled |
| INMP441 | BCLK 25, WS 26, data 33 | I2S | enabled |
| PPS indicator LED | GPIO 2 | digital output | enabled |
| MQ-7 sense / heater feedback | GPIO 36 / 39 | ADC1 through divider | enabled |
| MQ-7 heater PWM | GPIO 4 | LEDC | enabled |
| GP2Y1010 analogue / LED | GPIO 32 / 18 | ADC1 + digital output | enabled |
| ML8511 OUT | GPIO 35 | ADC1, direct; sensor powered from 3.3 V | enabled |
| Buzzer | GPIO 19 | LEDC | enabled when required |
| Status LEDs | Orange GPIO 14 (D14), green GPIO 27 (D27), red GPIO 15 (D15) | digital outputs | enabled |

### Dust pulse diagnostic

Approximately every five seconds, the firmware saves an ADC sample during the normal LED-on pulse and another one millisecond after it turns the LED-control output off. Both readings and the diagnostic device timestamp are appended to V61; the dashboard shows them under Diagnostics & Remote control and the CSV includes them. Their difference can help investigate LED switching without opening the connector. It is not a calibrated dust concentration, and a single pair does not prove that the LED, timing, power or dust sensor is correct. The existing GPIO18 drive polarity and the 10 kΩ / 10 kΩ output divider are unchanged.

### Status and air indicator LEDs

At startup orange alone stays on for at least two seconds. While waiting for Wi-Fi, red blinks (0.5 s on/off) for at least two seconds; once Wi-Fi is connected red stays on. While waiting for Blynk, green blinks (0.5 s on/off) for at least two seconds. Once connected, all three LEDs blink together (0.5 s on/off) until all enabled sensors are ready, then the air-quality display starts immediately. If a sensor remains faulty, the warm-up indication continues. The LED outputs use their own Core 1 task, so sensor I/O does not directly control blink timing. If that task cannot be created, the sketch falls back to sensor-loop updates. Once startup has completed, a later Wi-Fi failure flashes red, a Blynk failure flashes orange, and a sensor fault flashes orange; a valid level-5 air reading overrides a sensor fault. Once ready, the combined index uses green / green+orange / orange / orange+red / red for levels 1–5. The dashboard shows red, orange and green dots in a cyan-labeled Status frame below connection status based on the V62 LED mode. Blink animation uses dashboard time and may not be in phase with the physical LEDs. Dots dim and are marked unavailable if live telemetry is missing; they do not measure the physical LEDs.

The combined index is the highest of the three sensor levels, inspired by the maximum-subindex approach used in regulatory AQIs. The [EPA describes the maximum-subindex method](https://19january2021snapshot.epa.gov/outdoor-air-quality-data/about-air-data-reports_.html); the [ENS160 datasheet](https://www.sciosense.com/wp-content/uploads/2023/12/ENS160-Datasheet.pdf) describes its separate indoor VOC index. ENS160 uses its own 1–5 VOC index. Estimated dust thresholds in mg/m³ are <0.05 / 0.05–<0.10 / 0.10–<0.20 / 0.20–<0.30 / ≥0.30. Calibrated CO thresholds in ppm are ≤5 / >5–10 / >10–15 / >15–20 / >20. If calibrated CO is unavailable, the relative signal divided by its startup baseline uses <1.25 / 1.25–<1.5 / 1.5–<1.75 / 1.75–<2 / ≥2; these relative cutoffs can be changed in `secrets.h`. Dust, CO and relative thresholds are project-specific heuristics, not regulatory categories. The Sharp sensor does not distinguish PM2.5, and an uncalibrated relative CO signal is not ppm. This project indicator is not an official AQI or a CO safety alarm.

Readiness requires a valid ENS160 output after three minutes from boot, a completed calibrated MQ-7 measurement, and a valid dust reading. The ENS160 may need longer after initial startup, and this elapsed-time check does not read its internal validity flag. A sensor fault or missing input keeps the air score unavailable rather than showing green.

### MQ-7 calibration and relative signal

`CO_initial_ppm = 2.0` is configured in `secrets.h` and is an assumed household reference for the numeric **signal index**, not a measured CO concentration. After the operational three-minute warm-up and the next completed 90-second measurement phase, the firmware records the EMA raw ADC as its baseline. The dimensionless signal index is `CO_initial_ppm * currentRaw / baselineRaw`; the percentage is the relative raw-ADC change. It updates at the end of each low-heat measurement phase and resets on reboot. It can drift with warm-up, humidity, temperature, other gases and heater operation and must not be interpreted as ppm. The dashboard shows **Warming** until the baseline is available.

The sensor may require at least 48 hours of initial conditioning per the MQ-7 datasheet; the three-minute operational timer does not certify conditioning. Calibrated ppm stays unavailable until two known-concentration sensor-side A0 voltages are set in `CO_CAL_LOW_SENSOR_V` and `CO_CAL_HIGH_SENSOR_V`, with the corresponding ppm and actual sensor-circuit supply configured. The two-point interpolation assumes the documented MQ-7 resistance circuit and only reports inside the calibrated range. Establish calibration using an appropriate reference and controlled facility; do not generate CO to test it. The raw ADC, ADC millivolts, reconstructed sensor voltage, PWM duty and calibration status remain visible and are included in V61/V62 and CSV.

All ADC inputs use 12-bit resolution and per-pin 11 dB attenuation. The 5 V analogue inputs require the configured 10 kΩ / 10 kΩ divider (`divider_scale = 2.0`). Never apply 5 V directly to an ESP32 GPIO.

## Publication cadence

| Path | Current cadence | Notes |
|---|---:|---|
| Coherent V61/V62 HTTP record | 5 seconds after each completed request | newest complete snapshot; no backlog replay |
| V4 application liveness | 1 second | priority, non-repeating Blynk heartbeat value |
| Dashboard round robin | 4 seconds per selected pin | spreads V1–V32 load |
| Diagnostic round robin | 15 seconds per selected pin | spreads V34–V65 load |
| Map V33 | 120 seconds | avoids excessive map points |
| Protocol PING target | 10 seconds | exact response tracked; 12-second exact-request deadline |
| Application ACK checkpoint | every 4 Blynk application frames | HTTP isolated at 10 seconds; MCU restart at 12 seconds if still unanswered |
| Blynk heartbeat hard deadline | 189 seconds | final library-level backstop |

V55 is an edge-armed remote hard-reset control. After the 30-second boot lockout, a LOW arms the input and the following HIGH requests `esp_restart()`; the dashboard sends `0 -> 1 -> 0`. The next boot reports `SOFTWARE` on V34.

## Important diagnostics

| Pins/log group | Meaning |
|---|---|
| V4 | application value path is advancing |
| V19 | latest engineering message |
| V20 | system-status bitmask |
| V21/V22 | WiFi RSSI and quality |
| V26 | valid recent 1 PPS lock |
| V27–V32 | INAV state and fused position |
| V34 | reset cause captured at boot |
| V35–V50 | timing, PPS and I2C retained maxima/counters |
| V51 | previous-run RTC forensic checkpoint |
| V52–V54 | Core 1 stage and stall diagnostics |
| V56–V60, V63–V65 | Blynk queue/write diagnostics |

Serial health blocks include `[PERF]`, `[SERVER]`, `[SERVER RX/PONG]`, `[SYNC]`, `[TELEMETRY HTTP]`, `[Blynk PROTOCOL PING]` and `[Blynk APPLICATION ACK]`.

Useful interpretation:

- `protocol PING sent == verified`, zero queue backlog and recent inbound activity indicate a healthy Blynk path.
- HTTP `paused=1` after an exact application ACK or protocol PING becomes
  overdue is expected: the path is isolated at 10 seconds. If proof arrives
  before 12 seconds, traffic can resume; otherwise v3.9.229 restarts the MCU.
- `[Blynk/HTTP ISOLATION] exact Blynk proof overdue` followed by `proof
  recovered` without `SESSION END` is a successful same-session recovery.
- `[Blynk FAST LOSS RECOVERY]` followed by reset reason `SOFTWARE` is the
  expected v3.9.229 bounded recovery for an exact 12-second sequence hole.
- A short dashboard `NO LIVE DATA` indication without a firmware `SESSION END`, `Blynk LOSS` or `Disconnected` record is a strict liveness-window result, not a Blynk session loss.
- `ESP reset reason: SOFTWARE` together with `[RESET] ... PROVEN_SHARED_TCP_PATH` is a deliberate recovery.
- `ESP reset reason: BROWNOUT` and `Brownout detector was triggered` indicate real supply undervoltage, not a Blynk or INO recovery. Do not disable the brownout detector; power-cycle and correct the supply/cable/load.

## Recovery ladder

1. The application ACK barrier pauses later application writes while its exact checkpoint is outstanding.
2. At 10 seconds, close/pause the HTTP data plane when either an exact
   application ACK checkpoint or protocol PING remains unanswered.
3. At 12 seconds, if that exact request is still unanswered on an established
   socket with unchanged WiFi association, perform the controlled full-MCU
   restart immediately. Do not spend time on a socket-only trial first.
4. If there is no exact outstanding request and only generic inbound silence is
   observed, retain the conservative 70-second, Blynk-socket-first path.
5. A replacement session that also becomes one-way, two independent failure
   generations, or corroborating unresolved HTTP failures can still escalate
   the generic path to a complete MCU restart.
6. If WiFi actually loses association/IP, use the separate single-owner WiFi recovery state machine.
7. Task-WDT and cross-core viability supervision remain final protection against a true task stall.

Raw PCB aborts are disabled in the normal Blynk cleanup path. Owner-managed socket close is used instead.

## Current field validation

The 2026-10-15 serial log confirms that the deployed image identifies itself
as firmware 3.9.229 on Arduino-ESP32 3.3.12. The paired server capture confirms
that the first exact sequence-hole signature causes one software restart and a
fresh authenticated server session, without the former socket-trial delay.

## Historical build and simulation record

The v3.9.214 build used Arduino-ESP32 3.3.12, QIO/40 MHz flash,
Arduino Runs On Core 0 and Events Run On Core 0. It compiled successfully:

```text
Sketch:           1,057,142 bytes (80%)
Global variables:    78,536 bytes (23%)
Dynamic RAM left:   251,792 bytes
```

The new quiet-recovery regression executes a complete two-hour timeline at
100 ms resolution. One hundred deterministic/randomized sessions produced
2,000 modeled hours:

```text
199 late 47-58-second ACK recoveries
409 HTTP quiet-path isolations
0 Blynk socket rotations
0 MCU resets
0 V61/V62 timestamp-pair mismatches
0 Core-1 network calls
0 watchdog resets
0 false shared-path resets
```

The authoritative simulation is:

```text
simulation/blynk_quiet_recovery_v319214_2hour_sim.py
```

Run it from the project root:

```powershell
python .\simulation\blynk_quiet_recovery_v319214_2hour_sim.py
```

The earlier v3.9.210 post-run and v3.9.211 reset-domain models were also rerun
as compatibility checks. V61/V62 atomic pairing, Core ownership, queue bounds,
V4 priority, watchdog safety and narrow/shared recovery selection remain
covered.

## Related files

- `AirQualityOutdoor_ESP32_Blynk.ino` — current firmware.
- `aq_dashboard.py` — Windows dashboard v2.21 with strict Blynk + live-data connection health.
- `coherent_telemetry.py`, `telemetry_capture.py`, `led_indicator.py`, and `graph_tools.py` — dashboard telemetry decoding, CSV capture, LED display and graph interactions.
- `V55Handler.h` and `V66Handler.h` — firmware command handlers.
- `BLYNK_LIB/` — only the two modified Blynk library files.
- `ESP32_CORE_PATCH/3.3.12/` — targeted ESP32-only WiFi status patch.
- `blynk.service` — optional local Raspberry Pi service unit; ignored by Git.
- `simulation/blynk_quiet_recovery_v319214_2hour_sim.py` — optional local two-hour/100-ms recovery model; ignored by Git.
- `backup/` — local rollback copies; ignored by Git.
- `README_System_Health_Diagnostics.md` — historical diagnostic detail; where it conflicts with this README or v3.9.229 source, the source and this current README take precedence.

## Change safety

Always back up the current INO, patched library/core file, README, service unit or server JAR before replacing it. Keep the firmware, patched Blynk files, Java server JAR and service unit as one versioned deployment set; changing only one layer can invalidate recovery assumptions measured across the whole stack.
