// Forward declaration required because the Arduino build process may generate
// function prototypes before the RTC checkpoint struct definition below.
struct RtcCheckpoint;

// Firmware version - printed on boot and sent to Blynk for tracking
#define FIRMWARE_VERSION "3.9.52"

// v3.9.50 ATGM336H/AT6558 GPS CONFIGURATION FIX — USE PCAS, NOT PMTK
//   Field testing proved that this ATGM336H receiver does not respond to the
//   PMTK251 baud command/PMTK001 ACK scheme used by the previous firmware.
//   The receiver's documented AT6558/ATGM336H command family is PCAS instead:
//     PCAS01 = UART baud rate
//     PCAS02 = update/fix interval
//     PCAS03 = NMEA sentence selection
//     PCAS00 = save configuration to flash
//   FIX: initGPS() now uses PCAS commands for this receiver. NMEA output is
//   reduced to GGA+RMC before the baud change, PCAS01 selects 115200, actual
//   NMEA reception verifies the new speed, PCAS02 selects 100ms/10Hz, and
//   PCAS00 saves the configuration. GPS+BDS constellation selection is left
//   unchanged. PCAS commands do not use the PMTK001 ACK mechanism, so baud
//   verification is deliberately based on real NMEA bytes at the new speed.
//
//   Checksum note: direct XOR gives PCAS03 GGA+RMC = *02, PCAS01,5 = *19,
//   PCAS02,100 = *1E, PCAS00 = *01. The supplied reference lists PCAS02,100
//   as *1D; that checksum is incorrect for the stated XOR algorithm.
//

// v3.9.51 GPS CONFIGURATION PERSISTENCE POLICY
//   - Only perform GPS reconfiguration and PCAS00 flash-save when auto-detection
//     finds the receiver at 9600 baud. This is the known factory/default state
//     from which we deliberately migrate the receiver to 115200 + 10Hz.
//   - If auto-detection finds ANY baud rate above 9600, the receiver is treated
//     as already configured. The firmware does NOT send PCAS03/PCAS01/PCAS02
//     and, critically, does NOT issue PCAS00 on that boot. It simply keeps the
//     detected working baud and continues with normal GPS operation.
//   - PCAS00 is therefore a one-time persistence operation for the 9600 ->
//     115200 + 10Hz migration, rather than a flash write on every ESP32 boot.
//   - The existing baud ladder is retained as a fallback only if the migration
//     from 9600 cannot verify 115200; PCAS00 is NOT sent after such a fallback.
//
// v3.9.52 ARDUINO-ESP32 CORE 3.3.11 MIGRATION — MINIMAL API-ONLY UPDATE
//   - Keeps all application behaviour, pins, timing, GPS PCAS persistence policy,
//     Blynk transport, WiFi recovery, I2C recovery, INAV, diagnostics, and sensor
//     scheduling unchanged. Only APIs removed/changed by Arduino-ESP32 3.x are
//     translated to their current equivalents.
//   - LEDC: replaces the removed 2.x channel-first API (ledcSetup/ledcAttachPin/
//     channel-first ledcWrite) with the 3.x pin-based API while retaining the
//     explicit channels 0 and 8 so CO PWM and buzzer remain in separate groups.
//   - I2S: uses the ESP-IDF 5.5 standard I2S driver (driver/i2s_std.h) already
//     intended by the v2.2 design notes. The microphone remains 16kHz, 32-bit,
//     stereo capture on GPIO25/26/33 and the existing two-slot RMS selection is
//     preserved. This removes the legacy I2S driver dependency completely.
//   - Task WDT: migrates the old esp_task_wdt_init(10,true) call to the ESP-IDF
//     5.x esp_task_wdt_config_t API and reconfigures an already-initialized TWDT
//     to the same 10-second/panic intent. Sensor-task subscription/feed logic is
//     unchanged.
//   - Adds a compile-time guard so this exact build is not accidentally flashed
//     with an older Arduino-ESP32 core.
// ============================================================================

// v3.9.49 GPS ACK-READ TIMING FIX + CORRECTION OF v3.9.48's CONCLUSION
//   Field result after v3.9.48: still no ACK ever seen, across every rate,
//   even with PMTK314 now sent first. This disproves v3.9.48's theory that
//   heavy default sentence output was preventing the module from replying —
//   if that were the cause, moving PMTK314 first should have helped, and it
//   did not change the outcome at all.
//   CORRECTION: v3.9.48 also misread its own evidence. It treated seeing
//   "$GNGGA,..." lines in the capture as proof the RMC+GGA filter had NOT
//   taken effect. That reasoning was wrong — GGA is one of the two sentence
//   types the filter deliberately KEEPS enabled (see the PMTK314 field
//   mapping: GLL=0 RMC=1 VTG=0 GGA=1 GSA=0 GSV=0 ...). Seeing GGA in the
//   output is expected regardless of whether the filter applied, so it was
//   never actually evidence against the v3.9.48 fix — the reorder itself is
//   left in place (it is still correct per the documented guidance to
//   reduce output before requesting a rate the current config cannot
//   support), it just was not the actual cause of the missing ACK.
//   Re-examined the ACK-read code itself and found two real bugs there
//   instead: (1) it started listening for a reply immediately after
//   flush() with NO settle delay — flush() only guarantees our own bytes
//   finished transmitting, it says nothing about the module's own
//   processing/reply latency, so the listen window could easily elapse (or
//   land mid-capture) before any real ACK was ever sent; (2) it only ever
//   read ONE line before giving up — if the module's ACK was queued behind
//   an already-in-progress regular NMEA sentence (likely, since a module
//   normally finishes what it is sending before starting something new),
//   that unrelated sentence would be captured and the read would stop
//   there, never reaching the actual ACK.
//   Fix: added a 50ms settle delay before listening, and the read now scans
//   up to GPS_ACK_MAX_LINES (6) lines within a 400ms window, specifically
//   matching lines that start with "$PMTK001" (the real ACK prefix for this
//   command family) instead of accepting whatever line arrived first. Non-
//   matching lines are now also logged (as "non-ACK line N, ignoring") so
//   the next boot log will show clearly whether an ACK is present further
//   down the stream, or is genuinely absent entirely.
//
// v3.9.48 GPS COMMAND ORDER FIX — SENTENCE FILTER BEFORE BAUD SWITCH
//   Field evidence from v3.9.47's ACK-response diagnostic: the captured
//   "responses" to PMTK251 were not ACK sentences at all — they were plain
//   GGA/GSV fragments (e.g. "$GNGGA,185249.000,,,,,0,...",
//   "8,,25,63,270,,28,20,304,,0*67", one even binary-looking), on every
//   attempt, at every candidate baud rate (115200 and 57600 failed
//   IDENTICALLY, which rules out a baud-specific electrical/timing limit —
//   a real limit would show lower rates doing better, not failing the same
//   way). This means the module's transmit buffer was so busy with its full
//   DEFAULT NMEA sentence set (not just RMC+GGA — that filter was
//   previously only applied AFTER the baud ladder) that our listen window
//   never caught an actual reply, only regular ongoing traffic.
//   Fix: moved the PMTK314 sentence-filter command (limit output to
//   RMC+GGA only) to run FIRST, immediately after auto-detection, at the
//   confirmed-working detectedBaud — before the baud-switch ladder even
//   starts. This deliberately reverses the "baud before rate/filter"
//   ordering used in v3.9.44-47, which was based on generic guidance from
//   other MTK-family module reports; that guidance assumes a module that
//   reliably receives commands in the first place, which the evidence above
//   suggests was not true here at the module's heavy default output level.
//   Reducing output load BEFORE asking for a baud change gives the module
//   much more room to actually receive and process PMTK251 afterward.
//   Known open question, not yet confirmed either way: some MTK-family
//   modules reset their output pipeline on a baud change (see v3.9.45/46
//   notes), which could in principle revert this sentence filter partway
//   through the ladder. Deliberately NOT adding speculative re-send-before-
//   each-attempt logic for this — the v3.9.47 ACK-read diagnostic is already
//   in place and will show directly on the next boot whether an actual
//   PMTK_ACK response appears now, which will confirm or rule this out with
//   real evidence rather than another guess.
//
// v3.9.47 GPS PMTK251 COMMAND VERIFIED CORRECT + ACK-RESPONSE DIAGNOSTIC
//   Field result after v3.9.46: 115200 failed after 2 attempts, THEN 57600
//   also failed after 2 attempts, in exactly the same pattern. Re-verified
//   every PMTK251 checksum in the ladder (115200/57600/38400/19200) by
//   direct XOR calculation — all four are correct as sent. The command
//   itself is not the problem.
//   Two different rates failing identically rules out a baud-specific
//   electrical/timing limit (a real limit would more likely show lower
//   rates succeeding where higher ones fail). Research turned up a directly
//   relevant real-world report on this exact MTK command family: the module
//   can reply to PMTK251 with an explicit PMTK_ACK sentence —
//   $PMTK001,251,3*36 (succeeded) or $PMTK001,251,2*37 ("valid packet, but
//   action failed") — and that a rejection can happen if the requested baud
//   cannot support the module's CURRENTLY CONFIGURED update rate/sentence
//   list. We were never reading this response at all; failure/success was
//   only ever inferred indirectly from whether NMEA reappeared afterward,
//   which cannot distinguish "module explicitly rejected the command" from
//   "module never received it" from "module accepted it but needs more
//   settle time than we gave it."
//   Fix (diagnostic only, no behavior change yet): read and print whatever
//   the module sends back within 300ms of the PMTK251 command, BEFORE
//   switching the ESP32's own UART away from the rate the command was sent
//   at. This will show the module's actual PMTK_ACK response (or its
//   absence) directly in the boot log on the next run, which turns "why does
//   it fail" from inference into direct evidence — the next log capture
//   will show definitively whether this is an explicit rejection, a timeout
//   with no response, or something else, and the fix can then target the
//   real cause instead of another guess.
//   NOTE: did NOT reorder the existing PMTK251 (baud) -> PMTK220 (rate) ->
//   PMTK314 (sentence filter) sequence — both independent sources found
//   during this investigation agree baud should be changed first, which
//   this file already does.
//
// v3.9.46 GPS BAUD LADDER + RATE-MATCHED UPDATE FREQUENCY
//   Two related fixes on top of v3.9.45:
//   1. Previously only 115200 was ever attempted before falling all the way
//      back to the auto-detected rate (often 9600) on failure. Replaced
//      with a proper ladder: 115200 -> 57600 -> 38400 -> 19200, each rung
//      tried GPS_BAUD_LADDER_ATTEMPTS (2) times before moving to the next
//      rate down, only falling back to the confirmed-working detectedBaud
//      if every rung fails. This gives a much better chance of landing on
//      SOME higher rate than 9600 even when 115200 specifically does not
//      work on a given unit/wiring.
//   2. 9600 baud structurally CANNOT sustain 10Hz RMC+GGA NMEA output: at
//      8N1 framing, 9600 baud provides ~9600 bits/s of capacity, while
//      RMC+GGA at 10Hz needs roughly 14500 bits/s (calculated from typical
//      sentence lengths) — a 0.66x margin, i.e. it cannot keep up even in
//      principle. This matches MediaTek's own PMTK documentation, which
//      explicitly warns to reduce NMEA sentence output or lower the update
//      rate if the host baud rate cannot support it. Previously the update
//      rate was unconditionally requested at 10Hz regardless of which baud
//      the device ended up on — meaning a 9600 fallback was being asked to
//      do something it physically cannot do, on top of already being a
//      fallback. Fixed: the update-rate request now follows the settled
//      baud (10Hz for any settled rate >=19200, which all have ample
//      margin; 5Hz only if settled at 9600, which fits with margin). All
//      PMTK251/PMTK220 checksums for every rate in the ladder were
//      calculated and verified directly, not guessed.
//   Status messages (Serial + engMsg) now report the actual settled baud
//   AND actual update rate in use, instead of a value that could be stale
//   after a ladder fallback.
//
// v3.9.45 GPS BAUD-SWITCH RETRY + PMTK314 CHECKSUM FIX
//   Field result after v3.9.44: the single-attempt verification (250ms
//   settle + 1.5s listen) correctly detected the failure and safely
//   reverted to 9600 baud instead of running dark — but the switch to
//   115200 still never succeeded, on every boot.
//   Investigated why: this GPS module's command family (PMTK251, shared by
//   several GlobalTop/MTK-chipset-based modules) is documented in the field
//   by other users of the same command set to sometimes RESET/reboot the
//   module's NMEA output pipeline after a baud-rate change, not just switch
//   UART speed cleanly. A single ~1.5s verification window may not reliably
//   outlast that reset, especially on a cold/warm start.
//   Fix: restructured the single attempt into a retry loop
//   (GPS_BAUD_SWITCH_ATTEMPTS=3). Each attempt: re-send PMTK251 (at
//   whatever baud the module is confirmed listening on), switch the ESP32's
//   UART, then verify for 2.5s (up from 1.5s). The settle delay before
//   switching widens on each retry (250ms x attempt number) in case the
//   module needs more time to come back up after a reset. Only reverts to
//   the confirmed-working detectedBaud after ALL attempts fail — this does
//   not mask a genuine incompatibility (if this specific unit/firmware truly
//   cannot reach 115200, every attempt fails the same way and the revert
//   still happens, just after real attempts instead of one).
//   Also fixed, found while reviewing this code: the PMTK314 (NMEA sentence
//   filter, RMC+GGA only) command's checksum was *28 but the correct XOR
//   checksum for that exact command body is *34 — verified by direct
//   calculation. A module correctly validating checksums would have
//   silently rejected this command every boot, leaving ALL NMEA sentence
//   types enabled instead of just RMC+GGA (wasted UART bandwidth and log
//   clutter, not a correctness/safety issue, since the parser only acts on
//   RMC/GGA regardless of what else is present). PMTK220 (10Hz update rate)
//   and PMTK251 (baud) checksums were independently re-verified and are
//   correct as-is.
//
// v3.9.44 GPS BAUD-SWITCH VERIFICATION FIX
//   Field symptom: PPS was locked (proving the GPS module had a satellite
//   fix and its 1PPS line was toggling) but zero NMEA data was ever parsed
//   (gpsDollarCount/gpsRawLineCount stayed 0 indefinitely while
//   gpsUartBytesReceived climbed steadily — bytes were arriving on the wire
//   but never aligned into a valid '$...' sentence).
//   Root cause: after auto-detecting the module at a working baud rate
//   (e.g. 9600) and sending PMTK251 to ask it to switch to 115200, the
//   firmware waited only 100ms before switching its OWN UART to 115200 and
//   proceeding — with no check that the module had actually applied the
//   change yet. If the module was still transmitting at the old rate when
//   the ESP32 started listening at the new one, every subsequent byte
//   landed misaligned, and nothing in the firmware ever re-checked or
//   recovered — it would silently and permanently run "dark" on GPS for the
//   rest of the session, indistinguishable from a hardware fault without
//   deep log inspection.
//   NOTE: this is unrelated to gps_serial.baudRate() sometimes reading back
//   115201 instead of 115200 — that is a normal ESP32 UART clock-divider
//   rounding artifact (~0.001% off), used only for logging, and far too
//   small on its own to cause framing errors. Left as-is.
//   Fix: gps_serial.flush() before switching (guarantees the PMTK251 command
//   bytes are actually clocked out, not just sitting in the TX buffer),
//   longer settle delay (100ms -> 250ms), and — the actual fix — an active
//   post-switch verification step that listens for 1.5s for a real '$...'
//   NMEA sentence at the new rate. If verification fails, the firmware
//   reverts to the already-confirmed-working detectedBaud instead of
//   silently proceeding blind, so the device still gets usable GPS data
//   this session. The final status message now reports the actual live
//   baud rate in use instead of an unconditional "115200" string, since a
//   revert can make that claim false.
//
// v3.9.43 WIFI/BLYNK CONNECTION RELIABILITY + SERVER-SIDE STALL RECOVERY
//   Multi-session investigation into two related but distinct problems:
//   (A) the device's own WiFi/Blynk reconnect logic, and (B) an intermittent
//   BRIEF socket write stall (errno=11/EAGAIN) caused by the Blynk SERVER
//   (a self-hosted Java process on a Raspberry Pi), not by this firmware or
//   the network. Fixes for (A) are in this file; (B) required a change on
//   the server's systemd unit (blynk.service) — see the note at the very end
//   of this changelog block, since no amount of firmware change can fix a
//   problem on the peer.
//
//   (A) WiFi/Blynk reconnect fixes, all in this file:
//   - WiFi reconnect is now event-driven: the WiFi disconnect callback sets
//     wifiDisconnectEventPending, and wifiService() reacts on the very next
//     loop() pass instead of waiting on the old 30s WIFI_RECONNECT_MS poll.
//     That poll remains only as a fallback in case an event is ever missed.
//   - Every WiFi reconnect now logs the real disconnect reason code and
//     RSSI (via engMsgf, always visible regardless of DEBUGON) instead of a
//     generic "reconnect attempt" message. This is what let us prove that an
//     earlier watchdog (see below) was self-disconnecting a healthy session:
//     reason=8 (ASSOC_LEAVE) is what the driver reports for OUR OWN
//     WiFi.disconnect() call, not an external kick or weak signal.
//   - WiFi TX power backed off from max (WIFI_POWER_19_5dBm) to a moderate
//     WIFI_POWER_15dBm. Max TX power on a nearby AP can itself provoke
//     AP-side instability; this was a plausible contributor, not confirmed
//     needed, but is a safe precaution.
//   - Added, then REMOVED, an RX-staleness watchdog (v3.9.40/41) that forced
//     a reconnect when no bytes had been read for N seconds. It repeatedly
//     tripped on a perfectly healthy, already-connected session (a PONG
//     reply lagging past the threshold was enough), which called
//     Blynk.disconnect()+WiFi.disconnect() on a working connection — this
//     was the actual cause of the "reason=8 every ~3 minutes" churn seen in
//     v3.9.41 field logs, not a real network problem. blynkLastRxMillis
//     itself is kept as a passive diagnostic value only (see [Blynk STATUS]
//     below); nothing acts on it anymore.
//   - The pre-existing probe/handshake-failure escalation ladder (probe
//     timeout -> handshake timeout -> WiFi reset after N handshake fails ->
//     ESP restart after M WiFi-reset fails) was NOT buggy, just slow by
//     construction: field logs showed ~2m38s from a genuine write-timeout to
//     a full software restart (10s probe/handshake/retry timeouts x 3 fails
//     x 3 tiers). Tightened every stage (probe 6s->4s, handshake 10s->6s,
//     retry gate 10s->4s, handshake-fails-before-WiFi-reset 3->2, WiFi-
//     reset-fails-before-ESP-restart 3->2). New worst case ~55-60s; typical
//     case (server responds within one cycle) recovers in well under 15s.
//     The tiered structure itself is kept — a single fast retry is not
//     enough on its own (a reachable TCP port does not guarantee an
//     immediate Blynk login response); see v3.9.9/v3.9.10 notes below for
//     why that matters.
//   - Diagnostics cadence (V34-V60, 22 fields — retained maxima/counters,
//     not live data) slowed from 10s to BLYNK_SEND_DIAG_MS (30s), reducing
//     steady-state write volume to the server. Confirmed by a live test that
//     this alone does not eliminate the server-side stall (see part B) —
//     kept anyway as reasonable load reduction, and paired with:
//   - TX packet pacing slowed from BLYNK_TX_INTERVAL_MS=100ms (<=10 pkt/s)
//     to 150ms (<=~6.7 pkt/s) — smoother, less bursty delivery to the
//     server, same total data (the existing per-vpin coalescing queue is
//     unchanged).
//   - New: a brief post-reconnect TX grace period
//     (BLYNK_TX_POST_RECONNECT_GRACE_MS, 2s). After a FRESH Blynk connection
//     is confirmed, telemetry sending (blynkTxService()) pauses briefly
//     before resuming, so a backed-up queue (46 pending items observed in
//     one field log) does not immediately burst at a server that has just
//     barely recovered. Blynk.run()/heartbeat/handshake are unaffected.
//   - New passive-only [Blynk STATUS] diagnostic line (every
//     BLYNK_STATUS_LOG_MS=5s while connected): connection state, WiFi
//     status/RSSI, RX age, TX queue depth, TX attempt/success age,
//     handshake/force-reconnect flags. Takes no action and never sets
//     blynkForceReconnect or calls disconnect() — see the RX-staleness
//     watchdog history above for exactly why that distinction matters.
//   - Fixed two PRE-EXISTING latent bugs, both only surfaced when DEBUGON
//     was set true for this investigation (DBG_PRINTF/DBG_PRINTLN compile to
//     a no-op when DEBUGON=false, so broken code inside them was previously
//     invisible to the compiler):
//       * Two DBG_PRINTF calls (BMI160 and ENS160/AHT2x I2C-recovery
//         messages) had a raw line break embedded in the string literal
//         instead of \n — fixed.
//       * i2cLastSdaLevel/i2cLastSclLevel were declared ~380 lines after
//         their first use inside readENS()'s diagnostics — moved the
//         declarations earlier, removed the duplicate later copy.
//   - DEBUGON is false again (normal operation). It was set true only for
//     the duration of this field investigation to make the above visible;
//     every behavioral fix above is independent of DEBUGON and stays active
//     either way.
//
//   (B) Confirmed root cause of the actual multi-minute stalls: the Blynk
//   SERVER (Java, self-hosted on a Raspberry Pi via systemd) was
//   occasionally not draining its socket for 750ms+ (errno=11/EAGAIN on our
//   write), most likely tied to G1GC allocation/marking pressure — a GC log
//   on the server showed a 180-second gap between collections followed by a
//   "Prepare Mixed" cycle landing ~4s after one such stall, plus 11
//   "humongous" old-gen regions indicating G1 region sizing was suboptimal.
//   A comparison device (ESP8266, same server, ~9x less traffic, stock
//   BlynkSimpleEsp8266 library) never showed this symptom — but cutting this
//   ESP32's own traffic 3x (the diagnostics-cadence change above) did NOT
//   stop the stalls either, which is what pointed conclusively at the server
//   rather than this device's code or traffic volume.
//   FIX WAS APPLIED ON THE SERVER, NOT HERE — blynk.service (systemd unit)
//   JVM flags changed: -Xmx 500m->700m, -XX:G1HeapRegionSize 3m->4m (3m was
//   not even a valid power-of-two value; region size must be a power of two,
//   and RAISING it — not lowering it — is what reduces humongous-object
//   allocations, since the humongous threshold is exactly half the region
//   size), -XX:InitiatingHeapOccupancyPercent=45 made explicit,
//   -XX:ConcGCThreads=1, -XX:ParallelGCThreads=4 (matches the Pi's 4 cores),
//   -XX:G1ReservePercent=15 (up from default 10, more evacuation headroom).
//   MemoryMax raised 750M->800M to keep headroom above the new -Xmx. Applied
//   and field-confirmed stable: after this change, a Blynk reconnect
//   resumes normal [Blynk TRANSPORT]/[Blynk TX] activity and data updates
//   continue, instead of cascading into the old ~2m38s recovery/restart
//   cycle.
//
// v3.9.39 BLYNK FORCED WIFI-RECOVERY FIX
//   - v3.9.38 correctly fixed clean power-on by avoiding aggressive teardown on
//     the first WiFi association. However, after a real WiFi failure the Blynk
//     protocol object can still report connected even though its TCP session is
//     dead. The v3.9.38 probe gate required !Blynk.connected(), so the recovery
//     could stop at "handshake pending" forever.
//   - v3.9.39 adds blynkForceReconnect. It is set only after a subsequent WiFi
//     re-association, forces a fresh Blynk/socket teardown, and bypasses the
//     stale Blynk.connected() gate until a NEW Blynk connection is confirmed.
//   - Clean power-on behavior is unchanged.
//   - Existing I2C recovery, bounded raw transport, WiFi reconnect state
//     machine, watchdogs, diagnostics, and telemetry logic are preserved.
//
// v3.9.38 BLYNK/WIFI RECOVERY FIX
//   - Restores the clean power-on Blynk startup path from v3.9.34.
//   - v3.9.35-3.9.37 called Blynk.disconnect() during EVERY WiFi association,
//     including the first association after power-on. That teardown is only
//     needed when recovering from a previous WiFi session.
//   - On first WiFi association: configure Blynk and immediately request the
//     bounded TCP probe, without first destroying the fresh Blynk state.
//   - On subsequent WiFi associations: keep the aggressive Blynk/raw-socket
//     teardown so a stale Blynk session cannot survive a WiFi reconnect.
//   - Keep the v3.9.17+ WiFi reconnect state machine and 250ms disconnect
//     settle window; WiFi.setAutoReconnect(false) remains intentional because
//     wifiService() is the single owner of reconnect timing.
//   - Keep the v3.9.37 explicit immediate-probe flag; no millis() subtraction
//     trick is used near boot.
// v3.9.33 compile fix: keep this threshold in the early configuration
// section so Arduino-generated function prototypes can see it.
#define I2C_DIAG_SLOW_MS 100UL

// v3.9.35 I2C SENSOR RECOVERY — fixes shared-bus loss after long runtime
//   - If ENS160/AHT2x loses I2C communication after it was previously healthy,
//     ensReady is now cleared on a failed read so the next recovery attempt can
//     actually rerun initENS(). Previously ensReady could remain true forever,
//     leaving a physically recovered device with stale library state.
//   - If BMI160 has sustained read failures, bmi160Ready is cleared and the
//     sensor is fully re-probed/reinitialized instead of remaining permanently
//     marked ready after the bus/device disappears.
//   - I2C recovery now explicitly releases the bus, performs the 9-clock recovery,
//     reinitializes Wire, and verifies the bus lines before sensor reinit.
//   - Recovery is conservative and rate-limited; no sensor/Blynk scheduling is
//     removed and no external reset pin is assumed.
//   - If the common 3.3V rail or a sensor itself has latched into a power fault,
//     software I2C recovery cannot replace a real power cycle; the firmware logs
//     that condition instead of silently remaining in a stale-ready state.
// ============================================================================

// v3.9.32 DIAGNOSTICS:
//   - Keeps Arduino-ESP32 core 2.0.17 compatibility unchanged.
//   - Preserves BMI160 0x69 as the preferred address, but auto-tests 0x69 and
//     0x68 and requires chip ID 0xD1 before selecting the active address.
//   - Adds a one-time I2C scan for AHT2x/ENS160/BMI160 addresses.
//   - Adds granular timing/error diagnostics around BMI160 and ENS160 I2C calls.
//   - Adds SDA/SCL and Wire error reporting for slow/failing I2C probes.
//   - No sensor scheduling, INAV, Blynk, WiFi, or recovery logic is removed.
// ============================================================================
// v3.9.32 GPS RAW-NMEA CAPTURE — additive diagnostic only
//   - Captures up to 6 complete lines beginning with '$' from UART1 GPIO13.
//   - Prints the exact printable characters plus escaped non-ASCII bytes.
//   - Independently calculates the NMEA XOR checksum and compares it with the
//     transmitted two-digit checksum.
//   - Does not alter the bytes passed to TinyGPS++; does not change GPS baud,
//     PPS, fix logic, INAV, Blynk, WiFi, sensor scheduling, or recovery.
//   - Fixed-size buffers are used; no Arduino String/dynamic allocation.
// ============================================================================

// ============================================================================
// Outdoor Air Quality Station — ESP32 Production Firmware v3.9.32
// Migrated & rewritten from original Arduino Mega + Esp8266EasyIoT (AM, 2017)
//
// ─── HARDWARE v2.0/2.1 ───────────────────────────────────────────────────────
//   KEPT:       MQ-7 CO board (5V heater, closed-loop via A1 feedback)
//               ML8511 UV (3.3V ratiometric, direct)
//               Sharp GP2Y1010 dust (5V, 10k+10k divider)
//               JY-901/WT901 IMU (UART2 GPIO16/17, 3.3V)
//               LEDs, buzzer, CO PWM
//
//   REPLACED:
//     DHT21          → AHT2x on ENS160 board   (I2C 0x38, 3.3V, no pull-up)
//     MICS-2710 NO2  → ENS160 TVOC/eCO2/AQI    (I2C 0x53, 3.3V, no divider)
//     Analogue mic   → INMP441 I2S 24-bit mic   (GPIO25/26/33, 3.3V)
//     u-blox GPS     → ATGM336H NMEA GPS        (UART1 GPIO13/23, 9600 baud)
//
// ─── MQ-7 HEATER BOARD — CLOSED LOOP (from datasheet analysis) ──────────────
//   Board pins:
//     VCC → ESP32 VIN (5V)
//     GND → GND
//     D2  → GPIO4  (PWM direct, 3.3V logic drives NPN base via 1kΩ — sufficient)
//     A0  → 10kΩ+10kΩ divider → GPIO36 (CO sense, smoothed by 470µF on board)
//     A1  → 10kΩ+10kΩ divider → GPIO39 (heater voltage feedback, 0–5V → 0–2.5V)
//
//   New closed-loop calibration: instead of open-loop PWM sweep, we read A1
//   (heater voltage feedback) and adjust duty cycle until A1 hits target voltage.
//   Heating phase:     target A1 = 5.0V  → duty = 255 (full on)
//   Measurement phase: target A1 = 1.4V  → duty adjusted via closed loop
//
// ─── PIN MAP v2.0 ────────────────────────────────────────────────────────────
//   GPIO36 VP — CO sense AO (10k+10k divider from board A0) - Suitable for reading analog signals
//   GPIO39 VN — CO heater feedback A1 (10k+10k divider from board A1) - Suitable for reading analog signals
//   GPIO34    — UV OUT (ML8511, direct 3.3V)
//   GPIO35    — UV REF (ML8511, direct 3.3V)
//   GPIO32    — Dust AO (GP2Y1010, 10k+10k divider)
//   GPIO21    — I2C SDA (ENS160+AHT2x)
//   GPIO22    — I2C SCL (ENS160+AHT2x)
//   GPIO13    — GPS UART1 RX ← ATGM336H TX  [moved from 22 to free I2C SCL]
//   GPIO23    — GPS UART1 TX → ATGM336H RX
//   GPIO16    — [SUPERSEDED v2.4] was JY-901 UART2 RX — now free/unused
//   GPIO17    — [SUPERSEDED v2.4] was JY-901 UART2 TX — now free/unused
//   GPIO25    — INMP441 I2S SCK (BCLK)
//   GPIO26    — INMP441 I2S WS  (LRCLK)  [ADC2 output only — no WiFi ADC conflict]
//   GPIO33    — INMP441 I2S SD  (data in) [freed from NO2 analogue]
//   GPIO4     — CO PWM (LEDC, direct to D2 on heater board)
//   GPIO18    — Dust IR LED (active LOW)
//   GPIO14    — LED green   (CO ≤ 10 ppm)
//   GPIO27    — LED orange  (CO 10–20 ppm)
//   GPIO15    — LED red     (CO > 20 ppm) [GPIO26 freed for I2S WS]
//   GPIO19    — Buzzer
//
// ─── VOLTAGE DIVIDERS v2.0 ───────────────────────────────────────────────────
//   Only 3 remain (all new sensors are 3.3V native):
//   MQ-7  A0 → 10kΩ + 10kΩ → GPIO36    Vout@5V = 2.5V ✓
//   MQ-7  A1 → 10kΩ + 10kΩ → GPIO39    Vout@5V = 2.5V ✓ (heater feedback)
//   GP2Y  Vo → 10kΩ + 10kΩ → GPIO32    Vout@5V = 2.5V ✓
//
// ─── BLYNK VIRTUAL PINS ──────────────────────────────────────────────────────
//   FAST (5s):  V2  CO ppm      V6  CO phase    V7  CO raw
//               V12 GPS lat     V13 GPS lng      V14 GPS sats
//               V15 Humidity    V16 Temperature  V17 HDOP
//               V19 Eng msg     V20 Status flags V21 RSSI dBm
//               V22 WiFi qual%
//   SLOW (10s): V1  Sound dB    V3  UVI          V4  Diagnostic
//               V5  TVOC ppb    V8  Roll         V9  Pitch
//               V10 Yaw         V11 IMU temp     V18 Dust mg/m³
//               V23 eCO2 ppm    V24 AQI          V25 Heater V (A1 feedback)
//               V34 ESP reset reason (diagnostic)
//
//               Diagnostic:
//               V35 — cumulative PPS event counter
//               V36 — milliseconds since last PPS
//               V37 — maximum Arduino loop() gap
//               V38 — maximum sensor-task cycle time
//               V39 — maximum Blynk.run() duration
//               V40 — maximum GPS processing duration
//               V41 — maximum measured I²C sensor-path duration
//               V42 — maximum FAST telemetry duration
//               V43 — maximum SLOW telemetry duration
//
//               V45 — last I²C device  (0 = none/unknown, 1 = ENS160, 2 = AHT21, 3 = BMI160)
//               V46 — last I²C operation (0 = none/unknown, 1 = read, 2 = measurement/command, 3 = configuration)
//               V47 — cumulative I²C transaction error count
//               V48 — maximum AHT21 read duration, ms
//               V49 — maximum ENS160 operation/read duration, ms
//               V50 — maximum BMI160 raw-read duration, ms
//               V52 — last Core-1 execution stage
//               V53 — maximum Core-1 stage duration, ms
//               V54 — Core-1 stall event count
//               V56 — last Blynk TX V-pin
//               V57 — last Blynk virtualWrite() duration, ms
//               V58 — maximum Blynk virtualWrite() duration, ms
//               V59 — cumulative Blynk virtualWrite() call count
//               V60 — last Blynk TX value length
//
// ─── ARCHITECTURE ────────────────────────────────────────────────────────────
//   Core 1 (app_cpu) — Arduino loop(): WiFi, Blynk.run(), BlynkTimer
//   Core 0 (pro_cpu) — sensorTask:     all sensors, CO state machine
//   Shared SensorData struct protected by FreeRTOS mutex.
//   Blynk.connect(timeout) NOT used — avoids IWDT crash on Core 1.
//
// ─── v2.1 CHANGES ────────────────────────────────────────────────────────────
//   • Replaced Adafruit_ENS160 with ScioSense_ENS160 library (correct library
//     for this sensor module). API calls updated throughout.
//   • Fixed "ADC: CONFLICT driver_ng" error:
//     Root cause: analogSetAttenuation() in Arduino core 3.x internally calls
//     the new adc_oneshot (driver_ng) API. The legacy I2S driver installs its
//     own ADC handle via the legacy ADC API. Both cannot coexist — firmware
//     aborts with "CONFLICT! driver_ng is not allowed to be used with the
//     legacy driver".
//     Fix: replaced analogSetAttenuation() with analogSetPinAttenuation()
//     called individually for each ADC pin. Per-pin calls do NOT invoke
//     driver_ng and are safe alongside the legacy I2S driver.
//     I2S (initINMP441) is also installed LAST in setup(), after all ADC
//     pin configuration is complete.
//
// ─── v2.2 CHANGES — DEFINITIVE FIX FOR ADC/I2S COLLISION ───────────────────
//   The v2.1 fix above (per-pin attenuation + install-order) reduced the
//   frequency of the "ADC: CONFLICT driver_ng is not allowed to be used
//   with the legacy driver" abort but did not eliminate it, because the
//   TRUE root cause is not ordering — it is that <driver/i2s.h> (legacy
//   I2S driver) and analogRead()/analogSetPinAttenuation() (which use the
//   new driver_ng ADC API on ESP32 Arduino core 3.x) belong to two
//   different, mutually-exclusive ESP-IDF driver families. Once the
//   legacy I2S driver is installed, ANY subsequent driver_ng ADC call
//   (including calls made later inside sensorTask, e.g. every CO/UV/dust
//   analogRead()) can abort — no init ordering fixes this permanently.
//
//   HARMONIZED FIX: migrated the INMP441 microphone driver from the legacy
//   <driver/i2s.h> API (i2s_driver_install / i2s_set_pin / i2s_read) to the
//   new standard driver <driver/i2s_std.h> API (i2s_new_channel /
//   i2s_channel_init_std_mode / i2s_channel_enable / i2s_channel_read).
//   The new i2s_std driver is part of the same "new driver" family as
//   driver_ng ADC and never touches the ADC peripheral or its driver
//   state at all — I2S and ADC are fully independent hardware blocks in
//   this API family, so no conflict is possible in either init order or
//   at runtime. This is the same class of fix as replacing legacy ADC
//   calls with driver_ng equivalents: harmonizing both libraries onto the
//   same modern driver generation removes the collision at its source
//   instead of merely avoiding it by sequencing.
//
//   All CO/UV/dust ADC logic, EMA smoothing, closed-loop heater control,
//   GPS/IMU/ENS160/AHT2x logic, Blynk architecture, and pin map are
//   UNCHANGED from v2.1 — only the internal implementation of
//   initINMP441() and readINMP441_dB() changed to use the new driver.
//   The public behaviour (function signatures, return values, dB output
//   range, SENSOR_UNAVAILABLE sentinel) is identical.
//
// ─── v2.3 CHANGES — GPS PPS + GPS/IMU INERTIAL NAVIGATION (DEAD RECKONING) ──
//   1) GPS 1PPS (pulse-per-second) output wired to GPIO5 (free since DHT21
//      was removed in v2.0) via a rising-edge interrupt. PPS gives a hard
//      diagnostic of whether the GPS has a real timing lock (a GPS can
//      output stale/repeated NMEA without a genuine fix; a clean ~1.000s
//      PPS train is a much stronger lock indicator). Reported on Blynk V26.
//
//   2) New GY-BMI160 6-DOF IMU (I2C, shares the ENS160/AHT2x bus on
//      GPIO21/22, address 0x69) driven with a minimal register-level driver
//      (no external library dependency — BMI160 registers are simple and
//      well documented, and a hand-rolled driver avoids adding another
//      library that could collide with the ADC/I2S drivers the way v2.1/2.2
//      had to work around). Provides raw gyro (dps) and accel (g) samples.
//
//   3) New function inertialNav() fuses GPS position (and, when available,
//      GPS-derived speed+course from RMC/VTG) with BMI160 gyro/accel using
//      a compact 4-state Extended Kalman Filter (state = East, North,
//      Speed, Heading — a standard "2D ground-vehicle EKF" pattern widely
//      used for exactly this GPS+MEMS-gyro dead-reckoning problem on
//      resource-constrained MCUs). Design rationale, taken from common
//      embedded GNSS/INS fusion practice:
//        • Position is NOT double-integrated from the accelerometer.
//          Double-integrating cheap MEMS accelerometer noise/bias is a
//          well-known way to get position error that grows with t^2 —
//          essentially unusable within seconds. Instead, velocity is
//          treated as a slowly-varying state that is corrected directly
//          by GPS (position deltas AND, when moving fast enough, GPS
//          Doppler speed) and held constant between fixes.
//        • Heading is propagated by integrating BMI160 gyro Z between GPS
//          fixes (classic gyro dead-reckoning) and corrected by GPS course
//          only when GPS speed exceeds INAV_MIN_COURSE_SPEED_MPS, because
//          GPS course-over-ground is meaningless / noisy near zero speed.
//        • Gyro bias is NOT estimated inside the main filter (that would
//          need it to be observable, which a position/speed/heading-only
//          GPS update does not cleanly provide). Instead it is calibrated
//          separately using a Zero-velocity Update (ZUPT): whenever the
//          accelerometer magnitude reads ~1g and the gyro reads ~0 dps for
//          a sustained period, the platform is known to be stationary, so
//          the live gyro Z reading during that window IS the bias — a
//          textbook robust technique for MEMS gyro bias tracking that is
//          far simpler and more reliable than trying to make the bias
//          observable inside the position/velocity/heading EKF.
//        • ZUPT also forces the velocity state back toward zero via a
//          tiny-variance pseudo-measurement, preventing the classic
//          "GPS jitter looks like slow drift" creep while parked.
//      All matrix operations are hand-written fixed-size (4x4 max) loops —
//      no dynamic allocation, no external linear-algebra library — so the
//      filter is cheap enough to run at the user-configurable output rate
//      (inav_update_hz, default 10 Hz) on Core 0 alongside every other
//      sensor read without measurably affecting loop timing.
//
//   4) GPS-loss state machine (independent of, and reported alongside, the
//      existing STATUS_GPS_FAULT bit which is unchanged):
//        NO_FIX_YET  — no GPS fix has ever been received since boot;
//                      inertialNav() is idle until an origin can be set.
//        GPS_FIX     — a fresh GPS fix was just used to correct the filter.
//        IMU_RECENT  — GPS fix missing, but fewer than inav_stale_after_
//                      misses "expected" fixes (based on the adaptively
//                      measured GPS update interval) have been missed.
//                      Interpolated position is trusted almost as much as
//                      a real fix.
//        IMU_STALE   — GPS has been missing longer than that, but still
//                      within inav_max_loss_minutes. Interpolation
//                      continues but accuracy is explicitly flagged as
//                      degrading.
//        LOST        — GPS missing beyond inav_max_loss_minutes.
//                      Interpolation is HALTED (position held, not
//                      advanced further) until GPS reacquires, exactly as
//                      requested, to avoid reporting arbitrarily-drifted
//                      dead-reckoned position after a long outage.
//      Engineering messages are emitted only on state TRANSITIONS (never
//      every loop) so they don't drown out other diagnostics.
//
//   5) New Blynk virtual pins (all additive — no existing pin renumbered):
//      V26 PPS locked (0/1)         V27 INAV state (0-4, see enum above)
//      V28 INAV latitude            V29 INAV longitude
//      V30 INAV altitude (m, held from last valid GPS fix — BMI160 has no
//          barometer, so altitude is intentionally NOT dead-reckoned)
//      V31 INAV speed (m/s)         V32 INAV heading (deg, 0=N, clockwise)
//      These are entirely separate from the existing raw-GPS V12/V13 —
//      V12/V13 still report exactly what they did before (raw GPS lat/lng,
//      snapped to 0 or offset when no fix, as originally implemented).
//
// ─── v2.4 CHANGES — BMI160 REPLACES JY-901 ENTIRELY [SUPERSEDES v2.3] ───────
//   JY-901/WT901 (UART2, GPIO16/17) has been removed completely. All earlier
//   references to it in this file (the v2.0 "KEPT" list, the v2.3 changelog
//   text saying "existing JY-901 ... is untouched", the old PIN MAP entries
//   for GPIO16/17) are now historical — BMI160 is the only IMU in the system.
//   GPIO16/GPIO17 are free again (no longer used for anything).
//
//   BMI160 now does double duty:
//     1) Still the sole inertial source for inertialNav() (unchanged EKF).
//     2) ALSO now feeds V8 Roll / V9 Pitch / V10 Yaw / V11 IMU temperature —
//        the job JY-901's onboard fusion used to do — via a lightweight
//        complementary filter computed right here, since raw BMI160 has no
//        onboard sensor fusion of its own:
//          • Roll/Pitch: classic 98/2 complementary filter — gyro-integrated
//            angle corrected toward the gravity-vector accelerometer angle
//            each cycle. Gravity gives an absolute, non-drifting reference
//            for these two axes, which is why a simple complementary filter
//            (rather than a full AHRS) is sufficient and cheap here.
//          • Yaw: BMI160 has no magnetometer, so gyro-only yaw would drift
//            unboundedly. Rather than duplicate a second yaw estimator,
//            V10 simply reports the SAME heading state (inavX[3]) already
//            being maintained and GPS-corrected inside inertialNav() — one
//            state, two consumers, no drift, no extra code.
//          • IMU temperature: read from BMI160's internal die-temperature
//            registers (0x20/0x21) — informational only, expect it to read
//            a few degrees above ambient due to self-heating.
//     STATUS_IMU_OK / STATUS_IMU_STUCK now reflect BMI160 I2C read health
//     (a failed/absent BMI160 read) instead of JY-901 UART frame timeout —
//     same two status bits, same meaning to anything consuming V20.
// ============================================================================
// v2.7 LONG-TERM RELIABILITY IMPROVEMENTS — additive, existing behaviour kept
//   • GPS PPS ISR now records only timing/event state; D2 LED control runs in
//     sensorTask so the LED reflects the normal application context as well as
//     PPS activity. Atomic event exchange prevents PPS events being lost.
//   • WiFi reconnect was changed to a non-blocking 20s association state
//     machine; the original blocking wifiConnect() helper remains available.
//   • sensorTask heartbeat + ESP task-watchdog subscription provide an actual
//     recovery path for a stalled sensor task. The existing optional 10-minute
//     auto-reset remains intact and disabled by default.
//   • Periodic heap/minimum-heap/largest-free-block health telemetry is emitted
//     once per minute for long-duration burn-in and memory-fragmentation checks.
//   • Existing sensor, GPS, INAV, CO, Blynk, map, display, buzzer, and status
//     logic is preserved; changes are limited to reliability/monitoring paths.
// ============================================================================
// v3.9.19 BLYNK TX CALL DIAGNOSTICS + WIFI SLEEP SWITCH — additive
//   • Added START/END serial instrumentation around the actual Blynk.virtualWrite() call.
//   • Records V-pin, value length, queue depth, slot, call duration and maximum duration.
//   • Added dedicated Core-1 stages for normal and map virtualWrite() calls.
//   • Added cumulative TX diagnostics to the periodic health output.
//   • Restored WiFi modem-sleep as the default, controlled by WIFI_SLEEP.
//     Set WIFI_SLEEP=false to disable modem-sleep for comparison testing.
//   • No telemetry intervals, queue limits, watchdog, heartbeat or recovery logic changed.
// ============================================================================
// v3.9.21 RAW NON-BLOCKING BLYNK TRANSPORT — additive
//   • Replaced the Blynk transport's underlying WiFiClient write/read path with
//     a direct lwIP TCP socket owned by the Blynk transport.
//   • Socket is permanently O_NONBLOCK; connect/write/read are gated by
//     select() with hard millisecond budgets.
//   • Write budget is 250ms, connect budget 300ms, read budget 1s.
//   • A failed/timeout write closes the socket immediately, preventing the
//     ESP32 Arduino NetworkClient 10 x 1s write-retry loop that caused the
//     observed ~10.01s Core-1 stall.
//   • Existing Blynk protocol, TX queue, heartbeat, WiFi and recovery logic
//     remain unchanged.
// ============================================================================
// ============================================================================
// v3.9.26 DISABLE DUPLICATE WiFi AUTO-RECONNECT — ROOT-CAUSE FIX FOR
// REPEATED ASSOC_LEAVE / HANDSHAKE-TIMEOUT CASCADE
//   • ROOT CAUSE FOUND: field logs showed WiFi HEALTH eventCount growing
//     far faster than actual reconnect attempts (e.g. eventCount=13 for
//     only attempts=3), with wifiLastDisconnectReason=8
//     (WIFI_REASON_ASSOC_LEAVE — the station voluntarily leaving its own
//     association, not a router-side kick). This lined up exactly with
//     repeated "[Blynk] Handshake timeout" events (three in a row, ~25s
//     apart, matching BLYNK_HANDSHAKE_TIMEOUT_MS + BLYNK_CONNECT_RETRY_MS)
//     that ultimately cascaded into the existing WiFi-reset-then-
//     esp_restart() escalation path — a full device reboot triggered by a
//     radio issue, not a Blynk server or app issue.
//   • WiFi.setAutoReconnect(true) was enabling the ESP32 WiFi driver's OWN
//     independent reconnect logic on every disconnect, running
//     concurrently with and unaware of this firmware's custom
//     wifiService()/wifiStartConnect() state machine. Two reconnect
//     mechanisms racing on the same radio is a known cause of exactly this
//     churn: one path can reassociate mid-way through what the other just
//     built, invalidating any TCP session (including an in-progress Blynk
//     handshake) that happened to be establishing at that moment — which
//     looks identical to a slow/hung server from the application's point
//     of view, even though the actual network and Blynk server were both
//     healthy throughout (confirmed via a second ESP8266 Blynk device on
//     the same network that never exhibits this failure).
//   • FIX: WiFi.setAutoReconnect(false). wifiService() already owns all
//     reconnect timing/backoff explicitly and is now the only mechanism
//     that decides when to reassociate.
// ============================================================================
// v3.9.24 NON-BLOCKING TCP PROBE — ROOT-CAUSE FIX FOR REPEATED BLYNK DROPS
//   • ROOT CAUSE FOUND: blynkServerReachable() (the pre-handshake TCP
//     reachability probe) called lwip_select() with a timeout of up to
//     several seconds, entirely BLOCKING Core 1 — the same core that must
//     keep calling Blynk.run() to service the live protocol session and
//     read inbound heartbeat/PING responses. Every probe attempt (fired
//     whenever Blynk was not currently connected) froze Core 1 for the
//     full probe duration, during which any inbound server response went
//     unread. This directly explains the "Heartbeat timeout"/repeated
//     "hardware joined" session-churn pattern seen in production even with
//     stable RSSI and a healthy LAN/router (confirmed via a second, always-
//     reliable ESP8266 Blynk board on the same network that never exhibits
//     this failure — ruling out router/WiFi RF causes).
//   • FIX: replaced the single blocking blynkServerReachable() call with a
//     non-blocking state machine — blynkProbeStart() kicks off a
//     non-blocking connect() and returns immediately; blynkProbePoll() is
//     called once per loop() pass and uses select() with a ZERO timeout, so
//     it costs microseconds regardless of connection state. The probe now
//     spans multiple loop() passes while Blynk.run(), sensor mutex
//     service, and everything else in loop() continues to execute normally
//     in between polls — Core 1 is never stalled waiting on the probe.
//   • Core-1 stage tracing (CORE1_STAGE_TCP_PROBE) now brackets only the
//     brief per-pass poll rather than the whole multi-pass wait, so the
//     stall monitor and V52/V53 diagnostics correctly reflect actual time
//     spent, not wall-clock probe duration.
//   • BLYNK_SERVER_PROBE_TIMEOUT_MS and BLYNK_PROBE_FAILS_BEFORE_WIFI_RESET
//     were also loosened (6000ms / 6 fails, from 3000ms / 3 fails) as a
//     secondary safety margin, though the non-blocking rewrite above is the
//     actual fix for the observed failure mode.
//   • SECOND ROOT CAUSE FOUND (same version, added after further field
//     testing): WRITE_BUDGET_MS was 250ms — far too tight for real WiFi
//     jitter. A single write timing out by 1ms (errno=EAGAIN, a transient,
//     non-fatal condition) was tearing down an otherwise healthy
//     connection. Raised to 1200ms; still far below any watchdog concern
//     since waitForSocket() blocks on select(), which yields to the
//     scheduler rather than spinning.
//   • THIRD ROOT CAUSE FOUND (same version, added after further field
//     testing): BoundedBlynkArduinoClient::connected() previously closed
//     the socket and reported "disconnected" SILENTLY (no log line at all)
//     on ANY errno from a MSG_PEEK probe other than EAGAIN/EWOULDBLOCK/
//     EINTR — this is the most likely explanation for "Connection lost"
//     events with no preceding WRITE/READ TIMEOUT or "peer closed" message
//     anywhere in the log. Now only genuinely fatal errno values
//     (ECONNRESET, ENOTCONN, EPIPE, EBADF) close the socket; every other
//     errno is logged and treated as transient, leaving the actual
//     dead-connection detection to read()/write(), which already have
//     their own bounded, logged timeout paths.
// ============================================================================
// v3.9.23 NETWORK + I2C RECOVERY DIAGNOSTICS — additive
//   • Restored the v3.7 I2C failure-isolation layer that was lost during the
//     v3.9.x network-diagnostics merge: device preflight, bounded bus recovery,
//     and BMI160 transaction isolation.
//   • Added I2C SDA/SCL line-state diagnostics and correlation with the CO heater
//     phase/duty so electrical/power/bus interactions can be identified.
//   • Confirmed and preserved the historical pin move: GPS RX moved from GPIO22
//     to GPIO13 so GPIO22 remains dedicated to I2C SCL.
//   • Added WiFi event disconnect-reason capture, AP/channel/BSSID diagnostics,
//     consecutive association-failure tracking and a bounded WiFi recovery path.
//   • Added a last-resort software restart after persistent WiFi outage instead
//     of allowing the station to remain offline indefinitely.
//   • Corrected raw TCP diagnostic errno capture so the original write/select
//     failure errno is not overwritten by later getsockopt()/getsockname() calls.
//   • WiFi modem sleep is OFF in this diagnostic build to remove radio power-save
//     latency/current variation as a confounding variable.
// ============================================================================
// v3.9.22 DEEP NETWORK DIAGNOSTICS — additive
//   • Added one user switch (DEBUGON) controlling the verbose diagnostic output.
//   • Added detailed raw TCP socket diagnostics: SO_ERROR, SO_SNDBUF, local/remote
//     ports, socket age, WiFi RSSI/IP/gateway and write failure errno.
//   • Added TCP keepalive configuration where supported by the ESP32/lwIP build.
//   • Added counters for EAGAIN, timeouts, socket errors and TCP reconnects.
//   • Added a compact 10-second diagnostic summary so a failure can be diagnosed
//     from one serial capture instead of adding another temporary instrumentation
//     version.
//   • All high-volume diagnostic lines are suppressed when DEBUGON=false.
//   • Existing application, sensor, INAV, Blynk queue and recovery behaviour is kept.
// ============================================================================
// ============================================================================
// v3.9.18 CORE 1 STALL DIAGNOSTICS — additive
//   • Added Core-1 stage tracing around WiFi, TCP probe, Blynk.run(), heartbeat,
//     BlynkTimer, TX queue and health/checkpoint processing.
//   • Added an independent Core-1 monitor task. If Arduino loop() stops making
//     progress for >500ms, it reports the exact last stage, elapsed time, WiFi/Blynk
//     state, sensor-task heartbeat and heap. This is diagnostic only and does not
//     reset the ESP32.
//   • Added maximum Core-1 stage duration and stall count diagnostics (V52-V54).
//   • Existing Blynk heartbeat, TX queue, WiFi sleep and recovery logic preserved.
// ============================================================================
// v3.9.17 BLYNK HEARTBEAT / WIFI RELIABILITY FIX — additive
//   • Added an explicit Blynk protocol PING every 20 seconds while connected.
//     This is independent of telemetry and is exempt from BLYNK_MSG_LIMIT.
//   • Added the missing WiFi.setSleep(false) call. Earlier comments claimed
//     modem-sleep was disabled, but the actual call was absent from the file.
//     Keeping WiFi power-save disabled removes a known source of intermittent
//     LAN packet latency/loss for long-lived TCP sessions.
//   • Re-asserted WiFi.setSleep(false) after association and enabled the ESP32
//     WiFi auto-reconnect flag.
//   • Added serial heartbeat counters so a future failure can distinguish
//     "no PING sent" from "PING sent but no Blynk response arrived".
//   • Existing bounded Blynk transport, TX queue, WDT and recovery logic are
//     preserved.
// ============================================================================
// v3.9 REMOTE HARD RESET — additive, existing behaviour kept
//   • Blynk Virtual Pin V55 is a button that requests the strongest
//     firmware-triggered ESP32 reset available through the application.
//   • The reset occurs only when Blynk delivers HIGH/1 to V55.
// v3.9.1 note: the earlier V55 reset was deferred until loop() was outside
// Blynk.run(); that implementation also never disabled interrupts and added
// explicit Blynk/WiFi teardown. v3.9.2 simplifies the reset to the direct
// esp_restart() path below, with interrupts enabled, as required by the ESP32
// restart machinery.
//   • The reset path invokes esp_restart() so the ESP32 performs a full system
//     software restart through ESP-IDF. Interrupts are NOT disabled by the sketch.
//   • This is a firmware reset, not a physical power-cycle/brownout reset.
// ============================================================================
// // v3.8 RTC CRASH DIAGNOSTICS — additive, existing behaviour kept
//   • V51 now publishes the previous-run RTC checkpoint as a latched diagnostic
//     string. The snapshot is captured before the new run starts updating RTC.
//   • V51 is never populated from the live/current-run checkpoint, so it does not
//     drift while a person is reading or recording the crash information.
//   • The same latched V51 string may be re-published by the existing 10-second
//     diagnostic pathway; its contents remain identical until the next reboot.
//   • RTC checkpoint storage remains in ESP32 RTC SRAM only; no flash writes are
//     introduced by this diagnostic feature.
// ============================================================================
// v3.7 LONG-TERM RELIABILITY IMPROVEMENTS — additive, existing behaviour kept
//   • Added ESP32 reset-cause diagnostics at startup, including human-readable 
//     reset reason reporting.
//   • Added Blynk V34 diagnostic output for the ESP32 reset reason.
//   • Added explicit ESP32 task-watchdog configuration with a 10-second timeout 
//     instead of relying on the Arduino core default.
//   • Added explicit watchdog registration and feeding for the sensor task only 
//     after a complete sensor cycle.
//   • Added sensor-task heartbeat monitoring to detect a task that is alive but 
//     no longer completing its work cycle.
//   • Added asynchronous non-blocking buzzer control so buzzer tones no longer 
//     block sensor processing or Blynk/WiFi operation.
//   • Added an asynchronous buzzer pattern state machine for multi-beep alerts 
//     without using blocking delays.
//   • Added persistent sensor-health monitoring for the INMP441 microphone with 
//     fault and recovery reporting.
//   • Added persistent sensor-health monitoring for the ML8511 UV sensor with fault 
//     and recovery reporting.
//   • Added persistent sensor-health monitoring for the GP2Y1010 dust sensor with 
//     fault and recovery reporting.
//   • Added `SENSOR_UNAVAILABLE` handling for failed INMP441, UV, and dust sensors 
//     so invalid sensors do not provide misleading measurements.
//   • Added fault persistence thresholds to prevent a single bad sensor reading 
//     from generating a false alarm.
//   • Added automatic sensor-recovery reporting when a previously failed sensor 
//     starts providing valid data again.
//   • Ensured sensor-health faults are isolated so a malfunctioning sensor does not 
//     stop the sensor task or prevent the remaining sensors from operating.
//   • Preserved all existing sensor-specific fault detection, retry, watchdog, 
//     GPS, CO, Blynk, WiFi, display, LED, buzzer, and status logic.
//   • Periodic [PERF] Serial report
//   • v3.9.3: Serialized all sketch-level LEDC operations across Core 0 and Core 1
//     to prevent a cross-core LEDC driver race that can trigger the CPU1 Interrupt-WDT.
//
// ============================================================================


#define BLYNK_HEARTBEAT 60

// v3.3 long-term reliability: Blynk v0.6.1 uses BLYNK_TIMEOUT_MS for the
// underlying WiFiClient read timeout.  The library performs blocking reads
// inside Blynk.run(), so the historical 6s default is too close to the ESP32
// task/interrupt watchdog window for an unattended device.  Keep the timeout
// at the library-supported minimum.  A handshake may therefore require more
// than one Blynk.run() call, but each individual call remains bounded and the
// Core 1 idle task can continue to be serviced between calls.
#define BLYNK_TIMEOUT_MS 3000UL

#include "secrets.h"
// secrets.h: #define WIFI_SSID / WIFI_PASS / BLYNK_AUTH / BLYNK_SERVER / BLYNK_PORT

// ============================================================================
// v3.9.33 stability tuning + selectable Blynk transport
// BLYNK CONNECTION MODE
//   0 = BOUNDED : existing raw non-blocking socket transport
//   1 = SIMPLE  : stock BlynkSimpleEsp32 transport (same transport as TEST.ino)
//
// Use this switch for long-duration A/B testing.  The application/timers stay the same; only the Blynk transport/recovery path changes.
// ============================================================================
#ifndef CONNECTION_MODE
  #define CONNECTION_MODE 0
#endif

// v3.9.43: field diagnostics of the WiFi/Blynk stall issue are complete —
// root cause confirmed as server-side (JVM GC/allocation pressure), fixed
// via blynk.service G1GC tuning. Set back to false for normal operation:
// this silences [Blynk RAW]/[Blynk TRANSPORT]/[Blynk TX]/[Blynk STATUS]/
// [WiFi] verbose lines, leaving only the essential engMsg()/perfReport()
// lines (connection state changes, [PERF], [HEALTH], etc.) — matching the
// original sketch's normal-operation verbosity.
#define DEBUGON        false
// Enable Blynk library diagnostics when either verbose debugging is enabled
// OR the stock BlynkSimpleEsp32 connection mode is being tested.
#if DEBUGON || (CONNECTION_MODE == 1)
  #define BLYNK_PRINT Serial
#endif

// v3.9.22: one master switch for verbose serial diagnostics.
// true  = deep network/Core-1/Blynk diagnostics enabled.
// false = suppress diagnostic chatter; important startup/errors still print.
#if DEBUGON
  #define DBG_PRINTLN(x) Serial.println(x)
  #define DBG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
  #define DBG_PRINTLN(x) do {} while (0)
  #define DBG_PRINTF(...) do {} while (0)
#endif

#define GPS_DEBUG_PRINTOUT true

#include <WiFi.h>

// Stability tuning: 3s is deliberately above the 1s historical value while
// remaining below the Blynk library maximum of 10s.  This gives a marginal
// network more recovery headroom without making one Blynk.run() call excessively
// long.  Blynk's current library default is 6s.

#if (CONNECTION_MODE != 0) && (CONNECTION_MODE != 1)
  #error "CONNECTION_MODE must be 0 (BOUNDED) or 1 (SIMPLE)"
#endif

// v3.9.33: Keep the custom transport compiled in both modes so the source
// remains A/B-testable without changing the diagnostics or socket implementation.
// Only the active global Blynk transport is selected below.
// v3.9.12/13: these were previously included further down (right after the
// Blynk object is constructed), but BoundedSocketClient below now implements
// its transport directly on raw lwIP sockets (lwip_socket/connect/send/recv/
// select/close, SOL_SOCKET, etc.), so the declarations must come before that
// class definition, not after it.
#include <lwip/sockets.h>
#include <lwip/netdb.h>
#include <errno.h>
#include <string.h>

// v3.7 reliability fix: Blynk v0.6.1's stock ESP32 transport calls
// WiFiClient::connect() without an explicit connection timeout. On this
// firmware that can block Core 1 long enough to trigger the ESP32 Interrupt
// WDT immediately after WiFi connects.
//
// Do NOT include BlynkSimpleEsp32.h here. That header creates its own global
// Blynk object using the stock BlynkArduinoClient transport, so replacing it
// from the sketch would cause a duplicate global object and cannot safely
// override the transport. Instead, the small ESP32 wrapper below is reproduced
// from the v0.6.1 header, with ONLY the transport type changed to the bounded
// client. All Blynk protocol/application behaviour remains the same.
#define BLYNK_SEND_ATOMIC
#include <BlynkApiArduino.h>
#include <Blynk/BlynkProtocol.h>
#include <Adapters/BlynkArduinoClient.h>

// v3.9.13 FIX: the previous fix (SO_SNDTIMEO/SO_RCVTIMEO via setsockopt) had
// NO effect — loopMax/FASTmax still froze for 11+ seconds. Root cause: this
// ESP-IDF/lwIP build simply doesn't act on SO_SNDTIMEO/SO_RCVTIMEO for TCP
// sockets (setsockopt() reports success but a blocking send()/recv() can
// still hang indefinitely whenever the peer stops draining/filling its side
// of the connection). Socket-option timeouts cannot be trusted on this
// platform at all. The only bound that has actually been proven to work in
// this file is the raw-socket, non-blocking, select()-gated technique
// blynkProbeStart()/blynkProbePoll() use for the connect probe. BoundedSocketClient
// below applies that exact same technique to the FULL transport — connect,
// read, AND write — by reimplementing the small subset of Arduino's Client
// interface that BlynkArduinoClient actually calls. The socket is put into
// O_NONBLOCK once (at connect time) and every operation is then a
// non-blocking syscall gated by select() with a hard millisecond budget, so
// none of them can ever hang the Core 1 loop() again, regardless of what the
// underlying lwIP build does or doesn't honour at the socket-option level.
// v3.9.20 transport diagnostic counters are defined with the other TX
// diagnostics later in the sketch; declare them here because the transport
// class is defined before that section.
extern volatile uint32_t blynkTransportWriteCalls;
extern volatile uint32_t blynkTransportWriteZero;
extern volatile uint32_t blynkTransportWriteMaxMs;
extern volatile uint32_t blynkTransportWriteLastMs;
extern volatile uint32_t blynkTransportReadCalls;
extern volatile uint32_t blynkTransportReadMaxMs;
extern volatile uint32_t blynkTransportReadLastMs;
extern volatile uint32_t blynkTransportConnectCalls;
extern volatile uint32_t blynkTransportConnectFailures;
extern volatile uint32_t blynkTransportWriteEagain;
extern volatile uint32_t blynkTransportWriteTimeouts;
extern volatile uint32_t blynkTransportSocketErrors;
extern volatile int32_t  blynkTransportLastErrno;
extern volatile int32_t  blynkTransportLastSoError;
extern volatile int32_t  blynkTransportLastSndBuf;
extern volatile uint16_t blynkTransportLastLocalPort;
extern volatile uint16_t blynkTransportLastRemotePort;
extern volatile uint32_t blynkTransportConnectionAgeMs;
extern volatile uint32_t blynkTransportLastFailureAgeMs;
extern volatile bool     blynkTransportKeepaliveConfigured;
extern volatile unsigned long blynkLastRxMillis;

class BoundedBlynkArduinoClient : public BlynkArduinoClient
{
  int rawSock = -1;
  unsigned long rawConnectionStarted = 0;

  static constexpr uint32_t CONNECT_BUDGET_MS = 300UL;
  // v3.9.24: raised from 250UL. This value was tuned to stay far below the
  // ESP32 Interrupt WDT (~300ms) so a hung write() call could never trip
  // it — that goal only requires "bounded," not "tightly bounded." 250ms
  // is well within normal WiFi retransmission/jitter range (a single
  // 802.11 retry or brief airtime contention can easily exceed it), so a
  // healthy connection with a momentary send-buffer stall was being
  // torn down and fully reconnected — confirmed in production logs as
  // "WRITE TIMEOUT after 251ms ... errno=11(EAGAIN)" immediately followed
  // by "Connection lost" and a fresh handshake, even though the TCP
  // session and WiFi link were otherwise fine.
  // v3.9.26: reduced from 1200ms to 750ms. 1200ms was causing Core 1 stalls
  // (SLOWmax=1200ms, Core1Stalls=1) which triggered WiFi driver corruption.
  // 750ms keeps a reasonable safety margin for WiFi jitter while preventing
  // long Core 1 stalls that could destabilize the WiFi driver.
  static constexpr uint32_t WRITE_BUDGET_MS   = 750UL;
  static constexpr uint32_t READ_BUDGET_MS    = BLYNK_TIMEOUT_MS;

  bool waitForSocket(bool wantWrite, uint32_t timeoutMs)
  {
    if (rawSock < 0) return false;

    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(rawSock, &fds);

    struct timeval tv;
    tv.tv_sec = timeoutMs / 1000UL;
    tv.tv_usec = (timeoutMs % 1000UL) * 1000UL;

    const int rc = wantWrite
      ? lwip_select(rawSock + 1, NULL, &fds, NULL, &tv)
      : lwip_select(rawSock + 1, &fds, NULL, NULL, &tv);

    return rc > 0 && FD_ISSET(rawSock, &fds);
  }

  void closeRawSocket()
  {
    if (rawSock >= 0) {
      lwip_close(rawSock);
      rawSock = -1;
    }
    isConn = false;
  }

  void printSocketDiagnostics(const char* reason, int failureErrno = -1)
  {
    int soError = 0;
    socklen_t soLen = sizeof(soError);
    int sndBuf = 0;
    socklen_t sndLen = sizeof(sndBuf);
    sockaddr_in localAddr = {};
    sockaddr_in peerAddr = {};
    socklen_t localLen = sizeof(localAddr);
    socklen_t peerLen = sizeof(peerAddr);
    bool soOk = false;
    bool sndOk = false;
    bool localOk = false;
    bool peerOk = false;

    const int savedErrno = (failureErrno >= 0) ? failureErrno : errno;
    int soErrno = 0, sndErrno = 0, localErrno = 0, peerErrno = 0;
    if (rawSock >= 0) {
      int rc = getsockopt(rawSock, SOL_SOCKET, SO_ERROR, &soError, &soLen);
      if (rc == 0) soOk = true; else soErrno = errno;
      rc = getsockopt(rawSock, SOL_SOCKET, SO_SNDBUF, &sndBuf, &sndLen);
      if (rc == 0) sndOk = true; else sndErrno = errno;
      rc = getsockname(rawSock, (sockaddr*)&localAddr, &localLen);
      if (rc == 0) localOk = true; else localErrno = errno;
      rc = getpeername(rawSock, (sockaddr*)&peerAddr, &peerLen);
      if (rc == 0) peerOk = true; else peerErrno = errno;
    }

    blynkTransportLastErrno = savedErrno;
    blynkTransportLastSoError = soOk ? soError : -1;
    blynkTransportLastSndBuf = sndOk ? sndBuf : -1;
    blynkTransportLastLocalPort = localOk ? ntohs(localAddr.sin_port) : 0;
    blynkTransportLastRemotePort = peerOk ? ntohs(peerAddr.sin_port) : 0;
    blynkTransportLastFailureAgeMs = (blynkTransportConnectionAgeMs > 0)
                                   ? blynkTransportConnectionAgeMs : 0;
    if (soOk && soError != 0) ++blynkTransportSocketErrors;

    DBG_PRINTF("[Blynk NET DIAG] reason=%s fd=%d connected=%d writeErrno=%d(%s) SO_ERROR=%d SO_SNDBUF=%d age=%lums localPort=%u remotePort=%u\n",
               reason ? reason : "?", rawSock, isConn ? 1 : 0,
               savedErrno, strerror(savedErrno), soOk ? soError : -1,
               sndOk ? sndBuf : -1,
               (unsigned long)blynkTransportConnectionAgeMs,
               localOk ? (unsigned)ntohs(localAddr.sin_port) : 0U,
               peerOk ? (unsigned)ntohs(peerAddr.sin_port) : 0U);
    DBG_PRINTF("[Blynk NET DIAG] WiFi status=%d RSSI=%ddBm IP=%s GW=%s SSID=%s heap=%u\n",
               (int)WiFi.status(), WiFi.RSSI(), WiFi.localIP().toString().c_str(),
               WiFi.gatewayIP().toString().c_str(), WIFI_SSID,
               (unsigned)ESP.getFreeHeap());
  }

  void configureKeepalive()
  {
    blynkTransportKeepaliveConfigured = false;
    if (rawSock < 0) return;

    int enable = 1;
    if (setsockopt(rawSock, SOL_SOCKET, SO_KEEPALIVE, &enable, sizeof(enable)) != 0) {
      DBG_PRINTF("[Blynk RAW] SO_KEEPALIVE failed errno=%d(%s)\n", errno, strerror(errno));
      return;
    }

    // Aggressive enough for diagnostics: a dead LAN path should be detected
    // within seconds, not after the many-hour TCP default. Use only options
    // exposed by the current lwIP headers.
#ifdef TCP_KEEPIDLE
    int idle = 10;
    if (setsockopt(rawSock, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle)) != 0)
      DBG_PRINTF("[Blynk RAW] TCP_KEEPIDLE failed errno=%d(%s)\n", errno, strerror(errno));
#endif
#ifdef TCP_KEEPINTVL
    int interval = 3;
    if (setsockopt(rawSock, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval)) != 0)
      DBG_PRINTF("[Blynk RAW] TCP_KEEPINTVL failed errno=%d(%s)\n", errno, strerror(errno));
#endif
#ifdef TCP_KEEPCNT
    int count = 3;
    if (setsockopt(rawSock, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count)) != 0)
      DBG_PRINTF("[Blynk RAW] TCP_KEEPCNT failed errno=%d(%s)\n", errno, strerror(errno));
#endif
    blynkTransportKeepaliveConfigured = true;
    DBG_PRINTLN("[Blynk RAW] TCP keepalive enabled (10s idle / 3s interval / 3 probes where supported)");
  }

public:
  // IMPORTANT: do not construct BlynkArduinoClient with a WiFiClient here.
  // BlynkProtocol uses the transport type directly, so this derived class
  // can provide the complete transport without ever entering
  // Arduino-ESP32 NetworkClient::write().
  BoundedBlynkArduinoClient()
      : BlynkArduinoClient() {}

  void disconnect()
  {
    closeRawSocket();
  }

  bool connect()
  {
    ++blynkTransportConnectCalls;
    closeRawSocket();

    IPAddress target;
    if (domain) {
      BLYNK_LOG4(BLYNK_F("Connecting to "), domain, ':', port);
      if (target.fromString(domain)) {
        // Numeric IP: no DNS involved.
      } else {
        // BLYNK_SERVER is normally a numeric LAN IP.  If a hostname is used,
        // retain the existing Arduino DNS path as a best-effort fallback.
        if (!WiFi.hostByName(domain, target)) {
          DBG_PRINTLN("[Blynk RAW] DNS lookup failed");
          return false;
        }
      }
    } else {
      target = addr;
      BLYNK_LOG_IP("Connecting to ", addr);
    }

    rawSock = lwip_socket(AF_INET, SOCK_STREAM, 0);
    if (rawSock < 0) {
      ++blynkTransportConnectFailures;
      DBG_PRINTF("[Blynk RAW] socket() failed errno=%d(%s)\n", errno, strerror(errno));
      rawSock = -1;
      return false;
    }

    // Put the socket into O_NONBLOCK permanently.  This is the critical fix:
    // no later send()/recv() can enter the Arduino NetworkClient retry loop
    // (which can consume ~10 seconds: 10 x 1s select waits).
    const int flags = lwip_fcntl(rawSock, F_GETFL, 0);
    if (flags < 0 || lwip_fcntl(rawSock, F_SETFL, flags | O_NONBLOCK) < 0) {
      ++blynkTransportConnectFailures;
      DBG_PRINTF("[Blynk RAW] fcntl(O_NONBLOCK) failed errno=%d(%s)\n", errno, strerror(errno));
      closeRawSocket();
      return false;
    }

    struct sockaddr_in serverAddr = {};
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_port = htons(port);
    serverAddr.sin_addr.s_addr = (uint32_t)target;

    const int rc = lwip_connect(rawSock,
                                (struct sockaddr*)&serverAddr,
                                sizeof(serverAddr));
    if (rc < 0 && errno != EINPROGRESS) {
      DBG_PRINTF("[Blynk RAW] connect() failed errno=%d(%s)\n", errno, strerror(errno));
      ++blynkTransportConnectFailures;
      closeRawSocket();
      return false;
    }

    if (rc < 0) {
      if (!waitForSocket(true, CONNECT_BUDGET_MS)) {
        DBG_PRINTF("[Blynk RAW] connect timeout after %lums\n",
                   (unsigned long)CONNECT_BUDGET_MS);
        ++blynkTransportConnectFailures;
        closeRawSocket();
        return false;
      }

      int sockErr = 0;
      socklen_t sockErrLen = sizeof(sockErr);
      if (getsockopt(rawSock, SOL_SOCKET, SO_ERROR, &sockErr, &sockErrLen) < 0 || sockErr != 0) {
        DBG_PRINTF("[Blynk RAW] connect SO_ERROR=%d errno=%d(%s)\n", sockErr, errno, strerror(errno));
        ++blynkTransportConnectFailures;
        closeRawSocket();
        return false;
      }
    }

    isConn = true;
    rawConnectionStarted = millis();
    blynkTransportConnectionAgeMs = 0;
    configureKeepalive();
    DBG_PRINTF("[Blynk RAW] connected fd=%d target=%s:%u RSSI=%ddBm localIP=%s gateway=%s\n",
               rawSock, target.toString().c_str(), (unsigned)port, WiFi.RSSI(),
               WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str());
    printSocketDiagnostics("CONNECT_OK");
    return true;
  }

  size_t write(const void* buf, size_t len)
  {
    const uint32_t callNo = ++blynkTransportWriteCalls;
    const unsigned long start = millis();
    DBG_PRINTF("[Blynk TRANSPORT WRITE] START call=%lu len=%u connected=%d fd=%d heap=%u\n",
                  (unsigned long)callNo, (unsigned)len,
                  isConn ? 1 : 0, rawSock, (unsigned)ESP.getFreeHeap());

    if (!isConn || rawSock < 0 || !buf || len == 0) {
      ++blynkTransportWriteZero;
      blynkTransportWriteLastMs = millis() - start;
      return 0;
    }

    const uint8_t* p = (const uint8_t*)buf;
    size_t sent = 0;
    const unsigned long deadline = start + WRITE_BUDGET_MS;

    while (sent < len) {
      const unsigned long now = millis();
      if ((long)(deadline - now) <= 0) {
        ++blynkTransportWriteZero;
        ++blynkTransportWriteTimeouts;
        blynkTransportConnectionAgeMs = rawConnectionStarted ? (now - rawConnectionStarted) : 0;
        const int writeErrno = errno;
        DBG_PRINTF("[Blynk RAW] WRITE TIMEOUT after %lums sent=%u/%u errno=%d(%s)\n",
                   (unsigned long)(now - start), (unsigned)sent, (unsigned)len, writeErrno, strerror(writeErrno));
        printSocketDiagnostics("WRITE_DEADLINE", writeErrno);
        closeRawSocket();
        blynkTransportWriteLastMs = now - start;
        if (blynkTransportWriteLastMs > blynkTransportWriteMaxMs)
          blynkTransportWriteMaxMs = blynkTransportWriteLastMs;
        return 0;
      }

      const uint32_t remainingMs = (uint32_t)(deadline - now);
      if (!waitForSocket(true, remainingMs)) {
        const unsigned long elapsed = millis() - start;
        ++blynkTransportWriteZero;
        ++blynkTransportWriteTimeouts;
        blynkTransportConnectionAgeMs = rawConnectionStarted ? (millis() - rawConnectionStarted) : 0;
        const int writeErrno = errno;
        DBG_PRINTF("[Blynk RAW] WRITE TIMEOUT after %lums sent=%u/%u errno=%d(%s)\n",
                   elapsed, (unsigned)sent, (unsigned)len, writeErrno, strerror(writeErrno));
        printSocketDiagnostics("WRITE_SELECT_TIMEOUT", writeErrno);
        closeRawSocket();
        blynkTransportWriteLastMs = elapsed;
        if (elapsed > blynkTransportWriteMaxMs) blynkTransportWriteMaxMs = elapsed;
        return 0;
      }

      const int n = lwip_send(rawSock, p + sent, len - sent, MSG_DONTWAIT);
      if (n > 0) {
        sent += (size_t)n;
        continue;
      }

      if (n == 0) {
        DBG_PRINTF("[Blynk RAW] WRITE returned 0 errno=%d\n", errno);
        closeRawSocket();
        ++blynkTransportWriteZero;
        break;
      }

      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) ++blynkTransportWriteEagain;
        continue;
      }

      DBG_PRINTF("[Blynk RAW] WRITE error errno=%d\n", errno);
      closeRawSocket();
      ++blynkTransportWriteZero;
      break;
    }

    const unsigned long elapsed = millis() - start;
    blynkTransportWriteLastMs = elapsed;
    if (elapsed > blynkTransportWriteMaxMs) blynkTransportWriteMaxMs = elapsed;

    DBG_PRINTF("[Blynk TRANSPORT WRITE] END   call=%lu result=%u/%u duration=%lums max=%lums connected=%d fd=%d\n",
                  (unsigned long)callNo, (unsigned)sent, (unsigned)len,
                  elapsed, (unsigned long)blynkTransportWriteMaxMs,
                  isConn ? 1 : 0, rawSock);
    return sent == len ? sent : 0;
  }

  size_t read(void* buf, size_t len)
  {
    const uint32_t callNo = ++blynkTransportReadCalls;
    const unsigned long start = millis();
    DBG_PRINTF("[Blynk TRANSPORT READ]  START call=%lu len=%u connected=%d fd=%d\n",
                  (unsigned long)callNo, (unsigned)len,
                  isConn ? 1 : 0, rawSock);

    if (!isConn || rawSock < 0 || !buf || len == 0) return 0;

    uint8_t* p = (uint8_t*)buf;
    size_t got = 0;
    const unsigned long deadline = start + READ_BUDGET_MS;

    while (got < len) {
      const unsigned long now = millis();
      if ((long)(deadline - now) <= 0) {
        DBG_PRINTF("[Blynk RAW] READ TIMEOUT after %lums got=%u/%u\n",
                      (unsigned long)(now - start), (unsigned)got, (unsigned)len);
        closeRawSocket();
        break;
      }

      const uint32_t remainingMs = (uint32_t)(deadline - now);
      if (!waitForSocket(false, remainingMs)) {
        DBG_PRINTF("[Blynk RAW] READ TIMEOUT after %lums got=%u/%u errno=%d\n",
                      (unsigned long)(millis() - start), (unsigned)got, (unsigned)len, errno);
        closeRawSocket();
        break;
      }

      const int n = lwip_recv(rawSock, p + got, len - got, MSG_DONTWAIT);
      if (n > 0) {
        got += (size_t)n;
        blynkLastRxMillis = millis();
        continue;
      }
      if (n == 0) {
        DBG_PRINTLN("[Blynk RAW] peer closed during READ");
        closeRawSocket();
        break;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        continue;
      }

      DBG_PRINTF("[Blynk RAW] READ error errno=%d\n", errno);
      closeRawSocket();
      break;
    }

    const unsigned long elapsed = millis() - start;
    blynkTransportReadLastMs = elapsed;
    if (elapsed > blynkTransportReadMaxMs) blynkTransportReadMaxMs = elapsed;

    DBG_PRINTF("[Blynk TRANSPORT READ]  END   call=%lu result=%u/%u duration=%lums max=%lums connected=%d fd=%d\n",
                  (unsigned long)callNo, (unsigned)got, (unsigned)len,
                  elapsed, (unsigned long)blynkTransportReadMaxMs,
                  isConn ? 1 : 0, rawSock);
    return got;
  }

  bool connected()
  {
    if (!isConn || rawSock < 0) return false;
    blynkTransportConnectionAgeMs = rawConnectionStarted ? (millis() - rawConnectionStarted) : 0;

    uint8_t dummy = 0;
    const int n = lwip_recv(rawSock, &dummy, 1, MSG_DONTWAIT | MSG_PEEK);
    if (n > 0) return true;
    if (n == 0) {
      // v3.9.24: log before tearing down — this path previously closed the
      // socket completely silently, which is why earlier production drops
      // showed "Connection lost" with no preceding transport-layer message
      // at all. n==0 on a peek means the peer sent a TCP FIN (orderly
      // close), so this branch is a genuine, correctly-detected disconnect.
      DBG_PRINTLN("[Blynk RAW] connected(): peer closed (FIN) on MSG_PEEK — treating as disconnected");
      closeRawSocket();
      return false;
    }

    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return true;

    // v3.9.24: previously, ANY other errno here silently closed the socket
    // and reported "not connected" with zero diagnostic output — this was
    // very likely the actual cause of unexplained "Connection lost" events
    // that showed no preceding WRITE/READ TIMEOUT or "peer closed" message
    // in the log. A single MSG_PEEK returning an unexpected errno is not
    // proof the connection is dead (transient errno values can occur
    // during normal TCP retransmission/congestion windows on WiFi); only
    // a small number of errno values genuinely indicate the socket is
    // unusable. Log every occurrence so future drops are diagnosable, and
    // only treat the connection as dead on errno values that actually mean
    // the socket is broken.
    const int peekErrno = errno;
    switch (peekErrno) {
      case ECONNRESET:
      case ENOTCONN:
      case EPIPE:
      case EBADF:
        DBG_PRINTF("[Blynk RAW] connected(): fatal errno=%d(%s) on MSG_PEEK — socket is dead\n",
                      peekErrno, strerror(peekErrno));
        closeRawSocket();
        return false;
      default:
        // Anything else observed here (log it so we can classify it if it
        // recurs) is treated as transient rather than an automatic kill —
        // report still-connected and let the normal read()/write() paths,
        // which already have their own bounded timeouts, be the ones that
        // actually detect a genuinely dead connection.
        DBG_PRINTF("[Blynk RAW] connected(): non-fatal errno=%d(%s) on MSG_PEEK — treating as still connected\n",
                      peekErrno, strerror(peekErrno));
        return true;
    }
  }

  int available()
  {
    if (!isConn || rawSock < 0) return 0;

    int count = 0;
    if (lwip_ioctl(rawSock, FIONREAD, &count) < 0) {
      DBG_PRINTF("[Blynk RAW] FIONREAD failed errno=%d\n", errno);
      closeRawSocket();
      return 0;
    }
    return count;
  }
};


class BlynkWifiBounded
    : public BlynkProtocol<BoundedBlynkArduinoClient>
{
    typedef BlynkProtocol<BoundedBlynkArduinoClient> Base;
public:
    BlynkWifiBounded(BoundedBlynkArduinoClient& transp)
        : Base(transp)
    {}

    void connectWiFi(const char* ssid, const char* pass)
    {
        BLYNK_LOG2(BLYNK_F("Connecting to "), ssid);
        WiFi.mode(WIFI_STA);
        if (pass && strlen(pass)) {
            WiFi.begin(ssid, pass);
        } else {
            WiFi.begin(ssid);
        }
        while (WiFi.status() != WL_CONNECTED) {
            BlynkDelay(500);
        }
        BLYNK_LOG1(BLYNK_F("Connected to WiFi"));

        IPAddress myip = WiFi.localIP();
        BLYNK_LOG_IP("IP: ", myip);
    }

    void config(const char* auth,
                const char* domain = BLYNK_DEFAULT_DOMAIN,
                uint16_t    port   = BLYNK_DEFAULT_PORT)
    {
        Base::begin(auth);
        this->conn.begin(domain, port);
    }

    void config(const char* auth,
                IPAddress   ip,
                uint16_t    port = BLYNK_DEFAULT_PORT)
    {
        Base::begin(auth);
        this->conn.begin(ip, port);
    }

    void begin(const char* auth,
               const char* ssid,
               const char* pass,
               const char* domain = BLYNK_DEFAULT_DOMAIN,
               uint16_t    port   = BLYNK_DEFAULT_PORT)
    {
        connectWiFi(ssid, pass);
        config(auth, domain, port);
        while(this->connect() != true) {}
    }

    void begin(const char* auth,
               const char* ssid,
               const char* pass,
               IPAddress   ip,
               uint16_t    port   = BLYNK_DEFAULT_PORT)
    {
        connectWiFi(ssid, pass);
        config(auth, ip, port);
        while(this->connect() != true) {}
    }
};

#if CONNECTION_MODE == 0
  static BoundedBlynkArduinoClient _boundedBlynkTransport;
  BlynkWifiBounded Blynk(_boundedBlynkTransport);
#else
  // Stock Blynk transport, intentionally identical in transport choice to TEST.ino.
  #include <BlynkSimpleEsp32.h>
#endif

#include <esp_mac.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_attr.h>              // RTC_DATA_ATTR
#include <esp_heap_caps.h>
#include <TinyGPS++.h>
#include <Wire.h>
// ENS160: use ScioSense_ENS160 library (NOT Adafruit_ENS160 which does not exist)
// Install: https://github.com/sciosense/ENS160_driver  or via Library Manager
#include "ScioSense_ENS160.h"
#include <Adafruit_AHTX0.h>      // AHT20/AHT21 temp+hum — install: Adafruit AHTX0
#include <Adafruit_SSD1306.h>
#include <driver/i2s_std.h>      // ESP-IDF 5.x standard I2S driver used by Arduino-ESP32 3.x
#include "esp_system.h"

// v3.9.52: this source is intentionally migrated for Arduino-ESP32 3.3.x.
// Refuse accidental builds with the old 2.x API set.
#ifndef ESP_ARDUINO_VERSION
  #error "Arduino-ESP32 core version macros are unavailable; use Arduino-ESP32 3.3.11"
#endif
#if ESP_ARDUINO_VERSION < ESP_ARDUINO_VERSION_VAL(3, 3, 0)
  #error "This firmware requires Arduino-ESP32 core 3.3.x (target: 3.3.11)"
#endif

// ─── PERFORMANCE / I2C DIAGNOSTICS — declarations must precede PPS ISR ───
// Internal counters/timers run continuously; V34-V50 are published only
// by the 10-second diagnostic pathway.
volatile uint32_t perfPpsLastUs = 0;
volatile uint32_t perfMaxLoopGapMs = 0;
volatile uint32_t perfMaxSensorCycleMs = 0;
volatile uint32_t perfMaxBlynkRunMs = 0;
volatile uint32_t perfMaxGpsFeedMs = 0;
volatile uint32_t perfMaxI2cPathMs = 0;
volatile uint32_t perfMaxFastSendMs = 0;
volatile uint32_t perfMaxSlowSendMs = 0;
volatile uint32_t perfMaxPpsLedResponseMs = 0;
volatile uint32_t perfLastI2cDevice = 0;
volatile uint32_t perfLastI2cOperation = 0;
volatile uint32_t perfI2cTimeoutCount = 0;
volatile uint32_t perfMaxEns160Ms = 0;
volatile uint32_t perfMaxAht21Ms = 0;
volatile uint32_t perfMaxBmi160Ms = 0;

enum : uint8_t { SENSOR_STATE_BOOT=0, SENSOR_STATE_RUN=1, SENSOR_STATE_I2C=2 };
enum : uint8_t { LOOP_STATE_BOOT=0, LOOP_STATE_RUN=1, LOOP_STATE_WIFI=2,
                 LOOP_STATE_BLYNK=3, LOOP_STATE_HEALTH=4 };
volatile uint8_t sensorTaskState = SENSOR_STATE_BOOT;
volatile uint8_t loopState = LOOP_STATE_BOOT;

static inline void perfRecordMax(volatile uint32_t& dst, uint32_t value)
{
  if (value > dst) dst = value;
}

static inline uint32_t perfPpsAgeMs()
{
  uint32_t lastUs = perfPpsLastUs;
  if (lastUs == 0) return 0;
  return (uint32_t)((micros() - lastUs) / 1000UL);
}

static inline void perfI2cBegin(uint32_t device, uint32_t operation)
{
  perfLastI2cDevice = device;
  perfLastI2cOperation = operation;
  sensorTaskState = SENSOR_STATE_I2C;
}

static inline void perfI2cTimeout()
{
  perfI2cTimeoutCount++;
}

// v2.1 previously used the legacy <driver/i2s.h> here. That header put the
// firmware at risk of the "ADC: CONFLICT driver_ng" abort because the legacy
// I2S driver and the driver_ng ADC API used by analogRead() cannot safely
// coexist. <driver/i2s_std.h> is the new-generation I2S driver family and
// does not touch the ADC driver at all — see v2.2 CHANGES note above.
// NOTE: HISTORICAL ONLY — the following legacy-driver workaround is retained
// as a changelog note. v3.9.52 now uses driver/i2s_std.h directly on core 3.x:
//   1. Call analogReadResolution() + analogSetPinAttenuation() per pin in setup() FIRST.
//   2. Do NOT call analogSetAttenuation() (global) — it uses driver_ng internally.
//   3. Call i2s_driver_install() (initINMP441) LAST in setup(), after all ADC config.
// ^ Superseded by v2.2: the above three-step workaround is no longer required
//   now that INMP441 uses <driver/i2s_std.h>, which never touches the ADC.
//   Kept here for historical context only — the current initINMP441() below
//   uses the new driver and can be initialised in ANY order relative to ADC.

// ─── FEATURE SWITCHES ────────────────────────────────────────────────────────
#define DISPLAYON      false
#define WIFI           true
// v3.9.19: user-selectable ESP32 WiFi modem-sleep.  Set false to keep
// the radio fully awake; set true to restore normal WiFi power saving.
#define WIFI_SLEEP     false
#define COsensorThere  true
// [SUPERSEDED v2.4] IMUsensorThere (JY-901 UART) removed. BMI160sensorThere
// below now gates the ONLY IMU in the system — both inertial nav AND the
// Roll/Pitch/Yaw/temp feeding V8-V11.
#define ENSsensorThere true    // ENS160 + AHT2x combo board
#define INMPsensorThere true   // INMP441 I2S microphone
#define BMI160sensorThere true // GY-BMI160 6-DOF IMU for inertial dead-reckoning (v2.3)
#define PPSsensorThere    true // GPS 1PPS lock-status interrupt (v2.3)

bool ten_mins_autoreset = false;

// ─── INERTIAL NAVIGATION — user configurable (v2.3) ─────────────────────────
float inav_update_hz          = 10.0f; // interpolation output frequency (Hz)
int   inav_stale_after_misses = 3;     // consecutive missed GPS fixes before "stale" state
int   inav_max_loss_minutes   = 2;     // stop interpolating after this many minutes without GPS
                                        // (shortened from 5 — bounds worst-case gyro dead-reckoning
                                        // drift distance; see V33 map-source note below)

#define SENSOR_UNAVAILABLE (-999.0f)

volatile bool setupDone = false;

// ─── VOLTAGE DIVIDER  10kΩ + 10kΩ → Vout@5V = 2.5V ─────────────────────────
const float R_DIVIDER_SERIES = 10.0f;
const float R_DIVIDER_GND    = 10.0f;
float divider_scale = 2.0f;
float divider_ratio = 0.5f;

// ─── OLED ────────────────────────────────────────────────────────────────────
#define OLED_RESET -1
Adafruit_SSD1306 display(128, 64, &Wire, OLED_RESET);

// ─── GPS — ATGM336H on UART1 GPIO13(RX)/GPIO23(TX) ──────────────────────────
// ATGM336H outputs standard NMEA0183 at various baud rates (9600/38400/57600/115200).
// Auto-baud detection at startup, then configured to 115200 baud + 10Hz update rate.
// PPS signal (V26) must be detected before baud detection begins (30s timeout).
// GPIO13 chosen to free GPIO22 for I2C SCL (ENS160+AHT2x).
#define GPS_RX_PIN    13
#define GPS_TX_PIN    23
#define GPS_BAUD      115200  // Target baud rate (auto-detection then PMTK config)
HardwareSerial gps_serial(1);
TinyGPSPlus    gps;

// v3.9.32 GPS UART diagnostics. These counters distinguish a GPS UART
// transport problem from a TinyGPS++ parsing/fix problem. They do not alter
// GPS processing or the PPS input on GPIO5.
volatile uint32_t gpsUartBytesReceived = 0;
volatile uint32_t gpsUartBytesThisBoot = 0;
volatile uint32_t gpsLastByteMillis = 0;
// v3.9.32 GPS parser diagnostics: distinguish valid NMEA from arbitrary UART bytes.
volatile uint32_t gpsDollarCount = 0;
volatile uint32_t gpsCrlfCount = 0;

// v3.9.32 GPS RAW-NMEA CAPTURE (diagnostic only).
// Keep a small number of complete NMEA-looking lines in RAM, then print them
// periodically. This lets us inspect the exact bytes reaching GPIO13 without
// flooding Serial while the UART is being serviced. No GPS processing is
// changed: every byte is still passed to TinyGPS++ exactly as before.
#define GPS_RAW_CAPTURE_LINES 6
#define GPS_RAW_LINE_MAX      192
static char gpsRawLines[GPS_RAW_CAPTURE_LINES][GPS_RAW_LINE_MAX];
static uint16_t gpsRawLineLengths[GPS_RAW_CAPTURE_LINES] = {0};
static uint8_t gpsRawLineCount = 0;
static uint16_t gpsRawLineWorkLen = 0;
static bool gpsRawLineActive = false;
static bool gpsRawLineOverflow = false;

static void gpsRawCaptureReset()
{
  gpsRawLineCount = 0;
  gpsRawLineWorkLen = 0;
  gpsRawLineActive = false;
  gpsRawLineOverflow = false;
  for (uint8_t i = 0; i < GPS_RAW_CAPTURE_LINES; ++i) {
    gpsRawLineLengths[i] = 0;
    gpsRawLines[i][0] = '\0';
  }
}

// Separate fixed work buffer avoids any dynamic String allocation and makes
// the capture independent of how many lines have already been completed.
static char gpsRawWorkLine[GPS_RAW_LINE_MAX];

static void gpsRawCaptureByteSafe(uint8_t c)
{
  if (c == '$') {
    gpsRawLineActive = true;
    gpsRawLineWorkLen = 0;
    gpsRawLineOverflow = false;
  }
  if (!gpsRawLineActive) return;

  if (gpsRawLineWorkLen < GPS_RAW_LINE_MAX - 1) {
    gpsRawWorkLine[gpsRawLineWorkLen++] = (char)c;
    gpsRawWorkLine[gpsRawLineWorkLen] = '\0';
  } else {
    gpsRawLineOverflow = true;
  }

  if (c == '\n') {
    if (gpsRawLineCount < GPS_RAW_CAPTURE_LINES) {
      const uint8_t slot = gpsRawLineCount++;
      const uint16_t n = gpsRawLineWorkLen < GPS_RAW_LINE_MAX - 1
                       ? gpsRawLineWorkLen : GPS_RAW_LINE_MAX - 1;
      memcpy(gpsRawLines[slot], gpsRawWorkLine, n);
      gpsRawLines[slot][n] = '\0';
      gpsRawLineLengths[slot] = n;
    }
    gpsRawLineActive = false;
    gpsRawLineWorkLen = 0;
    gpsRawLineOverflow = false;
  }
}

static int gpsHexNibble(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static bool gpsRawChecksum(const char* line, uint16_t len, uint8_t& calculated, int& transmitted)
{
  calculated = 0;
  transmitted = -1;
  if (!line || len < 5 || line[0] != '$') return false;

  int star = -1;
  for (uint16_t i = 1; i < len; ++i) {
    if (line[i] == '*') { star = (int)i; break; }
    if (line[i] == '\r' || line[i] == '\n') break;
    calculated ^= (uint8_t)line[i];
  }
  if (star < 0 || star + 2 >= len) return false;
  const int hi = gpsHexNibble(line[star + 1]);
  const int lo = gpsHexNibble(line[star + 2]);
  if (hi < 0 || lo < 0) return false;
  transmitted = (hi << 4) | lo;
  return true;
}

static void gpsPrintRawCapture()
{
  if (GPS_DEBUG_PRINTOUT == true) {
    if (gpsRawLineCount == 0) {
      Serial.println("[GPS RAW] no complete $...\n sentence captured yet");
      return;
    }

    Serial.printf("[GPS RAW] captured %u complete NMEA-looking line(s):\n",
                  (unsigned)gpsRawLineCount);

    for (uint8_t i = 0; i < gpsRawLineCount; ++i) {
      const char* line = gpsRawLines[i];
      const uint16_t len = gpsRawLineLengths[i];
      uint8_t calc = 0;
      int tx = -1;
      const bool haveChecksum = gpsRawChecksum(line, len, calc, tx);

      Serial.printf("[GPS RAW %u] ", (unsigned)(i + 1));
      for (uint16_t j = 0; j < len; ++j) {
        const uint8_t c = (uint8_t)line[j];
        if (c == '\r' || c == '\n') continue;
        if (c >= 32 && c <= 126) {
          Serial.write(c);
        } else {
          Serial.printf("\\x%02X", (unsigned)c);
        }
      }
      if (haveChecksum) {
        Serial.printf(" | checksum RX=%02X CALC=%02X %s\n",
                      (unsigned)tx, (unsigned)calc,
                      tx == calc ? "VALID" : "BAD");
      } else {
        Serial.println(" | checksum: NOT DECODABLE");
      }
    }

    gpsRawCaptureReset();
  }
}

// v3.5: Capture TinyGPS++ location-update state before any normal GPS
// latitude/longitude access below. TinyGPS++ clears location.isUpdated()
// when lat()/lng() are read, so the raw-GPS reporting path must not consume
// the update flag before inertialNav() gets a chance to use the same fix.
bool gpsLocationUpdatedThisCycle = false;

// [SUPERSEDED v2.4] JY-901 UART2 (GPIO16/17) removed entirely — BMI160 (I2C,
// declared below near the ENS160/AHT2x section) is now the only IMU.
// GPIO16/GPIO17 are free.

// ─── ENS160 + AHT2x — I2C GPIO21(SDA)/GPIO22(SCL) ──────────────────────────
// ScioSense_ENS160 API:
//   ens160.begin()           — init, returns void
//   ens160.available()       — returns bool (true if responding)
//   ens160.setMode(ENS160_OPMODE_STD) — set standard operating mode
//   ens160.set_envdata(tempC_int, hum_int) — compensation (int values)
//   ens160.measure(true)     — trigger measurement
//   ens160.measureRaw(true)  — trigger raw measurement
//   ens160.getAQI()          — uint8_t  1–5 index
//   ens160.getTVOC()         — uint16_t ppb
//   ens160.geteCO2()         — uint16_t ppm equivalent CO2
ScioSense_ENS160 ens160(ENS160_I2CADDR_1);  // 0x53 (ADD pin → VCC on this board)
Adafruit_AHTX0   aht;

// ─── INMP441 I2S microphone ──────────────────────────────────────────────────
#define I2S_PORT        I2S_NUM_0
#define I2S_SCK_PIN     25   // BCLK
#define I2S_WS_PIN      26   // LRCLK  [ADC2 output only — no WiFi ADC conflict]
#define I2S_SD_PIN      33   // SD data in [freed from NO2 analogue]
#define I2S_SAMPLE_RATE 16000
#define I2S_BUF_SAMPLES 256

// Arduino-ESP32 3.x / ESP-IDF 5.x standard I2S RX channel.
static i2s_chan_handle_t inmp441RxHandle = NULL;
// Arduino-ESP32 3.3.x: microphone uses the standard I2S_NUM_0 driver.
bool inmp441Initialized = false;

// ─── ANALOG PINS (ADC1 only) ─────────────────────────────────────────────────
// All 5V sensor outputs require 10kΩ + 10kΩ voltage divider before ESP32 ADC.
// ML8511 UV is 3.3V ratiometric — direct connection, no divider.
#define CO_ADC_PIN    36    // VP ADC1_CH0 input-only — MQ-7 A0 (CO sense, via divider)
#define CO_A1_PIN     39    // VN ADC1_CH3 input-only — MQ-7 A1 (heater feedback, via divider)
#define UV_OUT_PIN    34    //    ADC1_CH6 input-only — ML8511 OUT (direct 3.3V)
#define UV_REF_PIN    35    //    ADC1_CH7 input-only — ML8511 REF (direct 3.3V)
#define DUST_ADC_PIN  32    //    ADC1_CH4 — GP2Y1010 Vo (via 10k+10k divider)

// ─── DIGITAL PINS ────────────────────────────────────────────────────────────
#define ledPin11   14    // GREEN  CO ≤ 10 ppm
#define ledPin12   27    // ORANGE CO 10–20 ppm  (ADC2, output only — no WiFi conflict)
#define ledPin13   15    // RED    CO > 20 ppm   (GPIO26 freed for I2S WS)
#define buzzPin    19    // Passive buzzer
#define dustLED    18    // Sharp GP2Y1010 IR LED (active LOW)
#define CO_PWM_PIN  4    // CO heater D2 PWM (direct to NPN base via 1kΩ on board)
#define PPS_PIN     5    // GPS 1PPS output → ESP32 GPIO5 (free since DHT21 removed in v2.0)
                          // 3.3V push-pull, direct wire, no divider needed
#define PPS_LED_PIN 2     // ESP-32 board D2 LED — flashes for 250ms on each GPS PPS
// Some ESP32 boards wire the onboard D2/GPIO2 LED active-LOW. The current
// station board uses that polarity, so LOW means LED ON and HIGH means OFF.
// Change to true only if your particular board has an active-HIGH D2 LED.
#define PPS_LED_ACTIVE_HIGH true

// ─── PPS ISR state (v2.3) ────────────────────────────────────────────────────
// Single-word volatiles are atomic on Xtensa — no critical section needed for
// the simple diagnostic reads in ppsIsLocked().
volatile unsigned long ppsLastMicros  = 0;
volatile unsigned long ppsIntervalUs  = 0;
volatile uint32_t      ppsPulseCount  = 0;
// PPS LED requests are handled by sensorTask, not directly by the ISR.
// This keeps the ISR limited to timestamp/counter/event work and also means
// the LED is a useful indication that the normal sensor application is alive.
volatile uint32_t      ppsLedPending = 0;
portMUX_TYPE ppsLedMux = portMUX_INITIALIZER_UNLOCKED;

// PPS LED timing is owned by sensorTask (Core 0).  No cross-core LED state is
// modified by the ISR beyond the atomic pending-event counter above.
// The LED uses an absolute OFF deadline so each PPS creates one fixed 250ms
// pulse and a later PPS cannot accidentally extend an already active pulse.
unsigned long ppsLedOffMillis = 0;
bool ppsLedIsOn = false;

// v3.6: PPS LED service runs in its own small FreeRTOS task.
// This keeps the 250ms LED pulse independent of the sensorTask timing.
// A slow I2C/sensor cycle can therefore never turn a 250ms PPS pulse into
// a continuously illuminated LED.
TaskHandle_t ppsLedTaskHandle = NULL;

// Keep the LED polarity in one place. GPIO2/D2 is a board LED output, and
// different ESP32 boards wire that LED with different polarities.
// Using a helper prevents the PPS state machine from accidentally assuming
// HIGH=ON when the physical LED is active-LOW.
void setPpsLed(bool on)
{
  digitalWrite(PPS_LED_PIN, PPS_LED_ACTIVE_HIGH ? (on ? HIGH : LOW)
                                                 : (on ? LOW : HIGH));
}

// Forward declarations for performance diagnostics used by the PPS path.
static inline void perfRecordMax(volatile uint32_t& dst, uint32_t value);
static inline uint32_t perfPpsAgeMs();

void IRAM_ATTR ppsISR()
{
  unsigned long now = micros();
  if (ppsLastMicros != 0) ppsIntervalUs = now - ppsLastMicros;
  ppsLastMicros = now;
  ppsPulseCount++;
  // Performance diagnostic: timestamp the actual PPS ISR event.
  perfPpsLastUs = now;

  // Do NOT call digitalWrite() here. The ISR only records the PPS event and
  // wakes the dedicated LED task. The LED operation itself remains in normal
  // application context.
  portENTER_CRITICAL_ISR(&ppsLedMux);
  ppsLedPending++;
  portEXIT_CRITICAL_ISR(&ppsLedMux);

  if (ppsLedTaskHandle != NULL) {
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(ppsLedTaskHandle, &higherPriorityTaskWoken);
    if (higherPriorityTaskWoken) portYIELD_FROM_ISR();
  }
}

// v3.6: Dedicated PPS LED task. Every electrical PPS event received on GPIO5
// produces one fixed 250ms LED pulse. The LED is OFF at all other times.
// This is intentionally independent of sensorTask so slow sensor/I2C work
// cannot stretch the LED pulse or make it appear continuously ON.
void ppsLedTask(void *parameter)
{
  (void)parameter;

  for (;;) {
    // Sleep until the GPIO5 PPS ISR reports an event.
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    uint32_t pendingPps;
    portENTER_CRITICAL(&ppsLedMux);
    pendingPps = ppsLedPending;
    ppsLedPending = 0;
    portEXIT_CRITICAL(&ppsLedMux);

    if (pendingPps == 0) continue;

    // Performance diagnostic: measure scheduling latency from the PPS ISR
    // to the dedicated LED task. This does not affect the LED state machine.
    uint32_t perfPpsLedResponseStartUs = micros();
    uint32_t perfPpsEventUs = perfPpsLastUs;
    if (perfPpsEventUs != 0)
      perfRecordMax(perfMaxPpsLedResponseMs,
                    (uint32_t)((perfPpsLedResponseStartUs - perfPpsEventUs + 999UL) / 1000UL));

    // One PPS event = one 250ms ON pulse.
    setPpsLed(true);
    ppsLedIsOn = true;
    ppsLedOffMillis = millis() + 250UL;

    vTaskDelay(pdMS_TO_TICKS(250));

    // Always switch OFF after the fixed pulse, regardless of PPS lock state.
    setPpsLed(false);
    ppsLedIsOn = false;

    // If multiple PPS events accumulated while the 250ms pulse was active,
    // service them one-by-one. Normal GPS PPS is one event per second, so
    // under normal operation this path is not normally used.
    while (pendingPps > 1) {
      pendingPps--;

      setPpsLed(true);
      ppsLedIsOn = true;
      ppsLedOffMillis = millis() + 250UL;

      vTaskDelay(pdMS_TO_TICKS(250));

      setPpsLed(false);
      ppsLedIsOn = false;
    }
  }
}

// Locked = a pulse arrived within the last 2s AND its interval was within
// ±10% of the expected 1.000s. Tolerant enough for jitter, tight enough to
// reject a GPS that is powered but not yet timing-locked.
bool ppsIsLocked()
{
  if (ppsLastMicros == 0) return false;
  unsigned long sinceLast = micros() - ppsLastMicros;  // unsigned sub handles wrap
  if (sinceLast > 2000000UL) return false;
  unsigned long iv = ppsIntervalUs;
  if (iv < 900000UL || iv > 1100000UL) return false;
  return true;
}

// ─── LEDC ────────────────────────────────────────────────────────────────────
#define LEDC_FREQ_CO 5000
#define LEDC_RES_CO  8
// v3.9.4: keep CO and buzzer in different LEDC channel groups. ESP32 channels
// 0-7 are group 0 and 8-15 are group 1, so the two peripherals cannot share
// the same hardware timer when the buzzer frequency changes.
#define LEDC_CHANNEL_CO     0
#define LEDC_CHANNEL_BUZZER 8

// ─── GY-BMI160 6-DOF IMU — I2C, shares bus with ENS160/AHT2x (v2.3) ─────────
// Minimal register-level driver — no external library, avoids adding another
// dependency that could collide with the ADC/I2S driver families (see v2.1/
// v2.2 notes above for why that risk is taken seriously in this project).
#define BMI160_ADDR         0x69   // 0x69 --- SDO/SA0 pulled HIGH on the GY-BMI160 board
uint8_t bmi160ActiveAddr = BMI160_ADDR;  // v3.9.32: runtime address; auto-detect 0x69/0x68
#define BMI160_REG_CHIPID   0x00
#define BMI160_REG_DATA     0x0C   // GYR_X_L .. ACC_Z_H, 12 bytes contiguous
#define BMI160_REG_TEMP     0x20   // die temperature, 2 bytes (v2.4, feeds V11)
#define BMI160_REG_ACC_CONF  0x40
#define BMI160_REG_ACC_RANGE 0x41
#define BMI160_REG_GYR_CONF  0x42
#define BMI160_REG_GYR_RANGE 0x43
#define BMI160_REG_CMD       0x7E
#define BMI160_CMD_SOFTRESET   0xB6
#define BMI160_CMD_ACC_NORMAL  0x11
#define BMI160_CMD_GYR_NORMAL  0x15
#define BMI160_CHIPID_EXPECTED 0xD1
#define BMI160_ACC_RANGE_G     4.0f    // ±4g   (ACC_RANGE=0x05)
#define BMI160_GYR_RANGE_DPS   500.0f  // ±500dps (GYR_RANGE=0x02)

// ─── INERTIAL NAV — EKF tuning constants (v2.3) ─────────────────────────────
// State x = [E(m), N(m), v(m/s), heading(rad, 0=North, clockwise+)]
#define EARTH_RADIUS_M         6371000.0f
#define INAV_R_POS             25.0f     // GPS position meas. variance (m^2), ~5m std
#define INAV_R_SPEED           0.25f     // GPS speed meas. variance (m/s)^2, ~0.5 m/s std
#define INAV_R_HEADING         0.00762f  // GPS course meas. variance (rad^2), ~5deg std
#define INAV_Q_POS             0.02f     // process noise, position (m^2/predict step)
#define INAV_Q_SPEED           0.05f     // process noise, speed ((m/s)^2/predict step)
#define INAV_Q_HEADING         0.000306f // process noise, heading (rad^2/step), ~1deg std
#define INAV_ZUPT_ACCEL_TOL_G  0.03f     // |accel_mag - 1g| under this = "not accelerating"
#define INAV_ZUPT_GYRO_TOL_DPS 2.0f      // |gyro| under this = "not rotating"
#define INAV_ZUPT_DURATION_MS  500       // sustained stillness before ZUPT fires
#define INAV_ZUPT_R_V          0.01f     // tight variance on the zero-velocity pseudo-measurement
#define INAV_MIN_COURSE_SPEED_MPS 0.5f   // below this, GPS course is unreliable — skip heading update

// IMU variance-based stillness detector. ZUPT above reacts to a single
// instantaneous sample being close to "at rest" — but a cheap GPS module
// commonly reports 0.3-1.0 m/s of speed noise while genuinely stationary
// (multipath/doppler jitter), which sits ABOVE INAV_MIN_COURSE_SPEED_MPS and
// gets treated as real motion by the full GPS update. Tracking the rolling
// VARIANCE of accel/gyro magnitude (not just their instantaneous value)
// distinguishes "actually moving slowly" from "stationary, but the sensor/GPS
// reading is noisy" — a single sample can be noisy in either direction, but
// noise doesn't sustain low variance across a window the way true stillness
// does.
#define INAV_IMU_VAR_ALPHA         0.15f   // EMA smoothing factor for the variance tracker
#define INAV_IMU_ACCEL_VAR_TOL_G2  0.0016f // accel-magnitude variance tolerance (g^2), ~0.04g std
#define INAV_IMU_GYRO_VAR_TOL_DPS2 2.25f   // gyro-magnitude variance tolerance (dps^2), ~1.5dps std
#define INAV_IMU_STILL_DURATION_MS 800     // sustained low-variance time before trusting "confirmed stationary"
#define INAV_STATE_GPS_FIX     0
#define INAV_STATE_IMU_RECENT  1
#define INAV_STATE_IMU_STALE   2
#define INAV_STATE_LOST        3
#define INAV_STATE_NO_FIX_YET  4

// ─── TIMEOUTS & INTERVALS ────────────────────────────────────────────────────
#define GPS_TIMEOUT_MS        15000
#define IMU_TIMEOUT_MS         5000
#define ENS_MAX_FAILS             5
#define ENS_RETRY_MS          10000
#define ENS_MEASURE_TIMEOUT_MS 1500UL
#define CO_PHASE_MAX_MS      180000
#define WIFI_RECONNECT_MS     30000
#define ENG_MSG_INTERVAL      15000
#define BLYNK_SEND_FAST_MS     5000
// v3.9.17: Do not rely only on the legacy 60-second Blynk heartbeat.
// The legacy library can leave a long window in which a stale/half-open TCP
// session is not actively tested by the application. Send an explicit Blynk
// protocol PING every 20s while connected. PING is a protocol command (not a
// virtualWrite), so it is not subject to BLYNK_MSG_LIMIT. The normal Blynk
// protocol still owns connection state and will update lastActivityIn when the
// server replies.
#define BLYNK_FORCE_PING_MS    10000UL
#define BLYNK_SEND_SLOW_MS    10000
// v3.9.43: blynkSendDiagnostics() (V34-V60, 22 fields — retained maxima and
// counters, not live sensor data) previously ran on the same 10s cadence as
// time-sensitive SLOW telemetry. It is the single largest per-cycle
// contributor to Blynk server write load of any TX group. Slowed to 30s to
// reduce steady-state server-side load (a candidate factor in the write-
// stall/EAGAIN issue investigated in the v3.9.43 recovery-ladder fix above —
// less write volume gives the server's socket-read loop more headroom even
// if it does not fully eliminate an occasional stall). FAST/SLOW/V4 are
// unchanged and still carry all real-time sensor and position data.
#define BLYNK_SEND_DIAG_MS    30000UL
#define MAP_SEND_INTERVAL_MS  30000   // V33 Map widget point rate — deliberately slower
                                      // than FAST/SLOW telemetry to avoid flooding the
                                      // Blynk Map widget with a marker every few seconds
#define SENSOR_TASK_PERIOD_MS     25
#define GPS_FEED_MS               150
#define IMU_POLL_MS               50
#define BUZZER_GPS_INTERVAL     5000
#define VWRITE_GAP_MS            10

// ─── PERFORMANCE DIAGNOSTIC VIRTUAL PINS ───────────────────────────────────
// Internal timing/counters run continuously; these pins are published
// only once every BLYNK_SEND_DIAG_MS (30s, see v3.9.43) by blynkSendDiagnostics().
#define V35 35  // PPS event count
#define V36 36  // milliseconds since last PPS
#define V37 37  // maximum Arduino loop gap (ms)
#define V38 38  // maximum sensor-task cycle duration (ms)
#define V39 39  // maximum Blynk.run() duration (ms)
#define V40 40  // maximum GPS feed duration (ms)
#define V41 41  // maximum I2C sensor-path duration (ms)
#define V42 42  // maximum FAST telemetry duration (ms)
#define V43 43  // maximum SLOW telemetry duration (ms)
#define V44 44  // maximum PPS ISR-to-LED-task response (ms)
#define V45 45  // last I2C device ID (0=none, 1=ENS160, 2=AHT21, 3=BMI160)
#define V46 46  // last I2C operation ID (0=none, 1=read, 2=measurement/command, 3=configuration)
#define V47 47  // cumulative I2C transaction error count
#define V48 48  // maximum AHT21 read duration (ms)
#define V49 49  // maximum ENS160 operation/read duration (ms)
#define V50 50  // maximum BMI160 raw-read duration (ms)
#define V51 51  // previous-run RTC crash checkpoint summary (string)
#define V52 52  // last Core-1 execution stage (string)
#define V53 53  // maximum Core-1 stage duration (ms)
#define V54 54  // Core-1 stall event count
#define V56 56  // last Blynk TX V-pin
#define V57 57  // last Blynk virtualWrite() duration (ms)
#define V58 58  // maximum Blynk virtualWrite() duration (ms)
#define V59 59  // cumulative Blynk virtualWrite() call count
#define V60 60  // last Blynk TX value length

// ─── CO CLOSED-LOOP HEATER TARGETS ───────────────────────────────────────────
// A1 feedback divider scales 5V→2.5V at ADC. We target the ADC-side voltage.
// Physical heater voltages: heat=5.0V, measure=1.4V
// At ADC after 10k+10k divider: heat=2.5V, measure=0.7V
#define CO_HEAT_TARGET_V   2.50f   // ADC target during heating phase (=5V at sensor)
#define CO_MEAS_TARGET_V   0.70f   // ADC target during measurement phase (=1.4V at sensor)
#define CO_CLOSED_LOOP_TOL 0.05f   // ±tolerance in V at ADC before adjusting duty

// ─── STATUS FLAGS ────────────────────────────────────────────────────────────
#define STATUS_WIFI_OK   (1<<0)
#define STATUS_GPS_OK    (1<<1)
#define STATUS_IMU_OK    (1<<2)
#define STATUS_ENS_OK    (1<<3)    // was DHT_OK, now ENS160+AHT2x
#define STATUS_CO_FAULT  (1<<4)
#define STATUS_GPS_FAULT (1<<5)
#define STATUS_IMU_STUCK (1<<6)
#define STATUS_ENS_FAULT (1<<7)    // was DHT_FAULT
#define STATUS_CO_NO_SNS (1<<8)

// ─── CO CALIBRATION ──────────────────────────────────────────────────────────
// sensor_reading_clean_air: raw 12-bit ADC at GPIO36 (after divider) in fresh air
float reference_resistor_kOhm   = 9.98f;
float sensor_reading_clean_air  = 600.65f;
float sensor_reading_100_ppm_CO = -1.0f;

// ─── SHARED DATA STRUCT ──────────────────────────────────────────────────────
struct SensorData {
  float    co_ppm, co_raw, co_heater_v; // heater_v = actual A1 voltage (×divider_scale)
  byte     co_phase;
  bool     co_fault, co_no_sensor;
  float    tvoc_ppb, eco2_ppm, aqi;     // ENS160
  float    uvi;
  float    sound_db;                    // INMP441 dB SPL estimate
  float    dust_mg;
  float    temp, hum;                   // AHT2x
  bool     ens_fault;
  float    angle[3], imu_temp;
  bool     imu_ok;
  double   lat, lng;
  float    hdop, sats;
  bool     gps_fix;
  long     gps_unix_time;     // v2.5: UNIX epoch seconds from GPS UTC date/time, used as
                              // the Blynk Map (V33) point index — 0 if GPS date/time invalid
  int32_t  rssi;
  uint8_t  wifi_qual;
  uint32_t status_flags;
  char     eng_msg[128];
  int      rand_num;
  // v2.3 additions — additive only, nothing above this line changed
  bool     pps_locked;
  int      inav_state;                           // see INAV_STATE_* defines
  double   inav_lat, inav_lng;                   // EKF-fused position
  float    inav_alt;                             // held from last valid GPS fix (no baro on BMI160)
  float    inav_speed_mps, inav_heading_deg;     // EKF-fused speed/heading
};

SensorData        sd;
SemaphoreHandle_t dataMutex;

// ─── CO STATE ────────────────────────────────────────────────────────────────
byte          co_phase          = 0;    // 0=measure, 1=heat
unsigned long co_phase_start    = 0;
float         sens_val          = 0;   // EMA of CO_ADC_PIN
float         sens_val_last     = 0;
float         last_CO_ppm       = 0;
volatile float lastCoHeaterV    = 0.0f;
byte          co_duty           = 255; // closed-loop duty output
float         sensor_base_resistance_kOhm;
float         sensor_100ppm_CO_resistance_kOhm;

// ─── IMU — BMI160 fusion state (v2.4, replaces JY-901) ──────────────────────
// angle[3] = Roll, Pitch, Yaw (deg). Roll/Pitch from complementary filter,
// Yaw mirrors the EKF heading state (inavX[3]) — see inertialNav().
// imuT = BMI160 die temperature (°C).
float         angle[3]         = {0,0,0};
float         imuT             = 0;
unsigned long lastBmiOkMillis  = 0;   // last successful BMI160 read, for stuck detection
unsigned long lastFusionMillis = 0;   // for complementary filter dt

// ─── ENS160 / AHT2x state ────────────────────────────────────────────────────
int           ens_fail_count = 0;
unsigned long lastENSattempt = 0;
bool          ensReady       = false;  // true after first successful init
uint8_t       ens_i2c_fail_streak = 0;
uint8_t       bmi_i2c_fail_streak = 0;
float         hum_prev = 20.0f, temp_prev = 20.0f;

// ─── MISC STATE ──────────────────────────────────────────────────────────────
unsigned long lastGPSdata   = 0;
unsigned long lastGPSbeep   = 0;
unsigned long lastWiFiCheck = 0;
long          countReset    = 0;
bool          prevZeroVal   = false;
float         SatGPS = 0, HDOP = 0;

// ─── RESET-CAUSE DIAGNOSTICS ────────────────────────────────────────────────
// Additive diagnostic only: records why the ESP32 last restarted.
esp_reset_reason_t bootResetReason = ESP_RST_UNKNOWN;
const char* bootResetReasonText = "UNKNOWN";

// ─── SENSOR HEALTH DIAGNOSTICS — additive reliability layer ───────────────────
// These counters only detect persistent invalid/no-data conditions. They never
// stop sensorTask and never prevent the other sensors from being serviced.
// Existing sensor-specific fault/retry logic remains unchanged.
unsigned int inmpFaultCount = 0;
unsigned int uvFaultCount   = 0;
unsigned int dustFaultCount = 0;
bool inmpFaultReported = false;
bool uvFaultReported   = false;
bool dustFaultReported = false;
bool inmpLastReadHadData = false;
unsigned long lastInmpHealthMsg = 0;
unsigned long lastUvHealthMsg   = 0;
unsigned long lastDustHealthMsg = 0;

#define SENSOR_HEALTH_FAIL_LIMIT 5
#define SENSOR_HEALTH_MSG_INTERVAL 60000UL

// Report a persistent fault without ever stopping the sensor task. The existing
// engineering-message path (Blynk V19) is deliberately reused so no new Blynk
// data channel is required and no existing virtual-pin mapping changes.
void sensorHealthMsg(const char* sensor, const char* reason, unsigned long& lastMsg)
{
  unsigned long now = millis();
  if (now - lastMsg >= SENSOR_HEALTH_MSG_INTERVAL || lastMsg == 0) {
    lastMsg = now;
    engMsgf("%s FAULT: %s — other sensors continue", sensor, reason);
  }
}

// ─── ASYNCHRONOUS BUZZER STATE ───────────────────────────────────────────────
// Additive reliability change: buzzerTone() starts a tone and returns immediately.
// buzzerService() advances the tone without blocking either FreeRTOS task.
volatile bool buzzerActive = false;
volatile uint16_t buzzerActiveFrequency = 0;
volatile unsigned long buzzerStopMillis = 0;

#define BUZZER_PATTERN_MAX_STEPS 3
struct BuzzerPatternStep {
  uint16_t frequency;
  uint16_t durationMs;
  uint16_t pauseMs;
};
BuzzerPatternStep buzzerPattern[BUZZER_PATTERN_MAX_STEPS];
volatile uint8_t buzzerPatternCount = 0;
volatile uint8_t buzzerPatternIndex = 0;
volatile bool buzzerPatternRunning = false;
volatile bool buzzerLEDCReady = false; // v3.9.4: declared before buzzerTone() so Arduino/C++ sees it.
volatile unsigned long buzzerPatternNextMillis = 0;

// ─── LONG-TERM HEALTH MONITORING ─────────────────────────────────────────────
// Sensor-task heartbeat is updated once per completed sensor cycle.  The
// application watchdog below uses it as an additional diagnostic, while the
// ESP task watchdog protects against a genuinely stuck sensor task.
volatile uint32_t sensorTaskHeartbeat = 0;
unsigned long lastHealthReport = 0;
unsigned long lastHeartbeatChangeMillis = 0;
uint32_t lastHealthHeartbeat = 0;

// ─── CORE 1 STALL DIAGNOSTICS — additive v3.9.18 ─────────────────────────────
// The ESP32 remains alive when Blynk stops updating, so diagnose the Arduino
// loop itself rather than assuming a full-system failure.  The monitor task runs
// independently on Core 1 and only reports prolonged lack of loop progress.
#define CORE1_STALL_WARN_MS 500UL
#define CORE1_STAGE_WARN_INTERVAL_MS 1000UL

volatile uint32_t core1LastProgressUs = 0;
volatile uint32_t core1StageStartUs = 0;
volatile uint32_t core1MaxStageMs = 0;
volatile uint32_t core1StallCount = 0;
volatile uint16_t core1StageId = 0;
volatile bool core1StallReported = false;
unsigned long core1LastStallReportMillis = 0;
volatile uint32_t core1StallStartUs = 0;
volatile bool core1WifiConnectedSnapshot = false;
volatile bool core1BlynkConnectedSnapshot = false;

// Stage IDs are deliberately small so the most recent stage can also be saved
// in the existing RTC checkpoint without storing a long string there.
enum : uint16_t {
  CORE1_STAGE_IDLE = 0,
  CORE1_STAGE_BUZZER = 1,
  CORE1_STAGE_WIFI_SERVICE = 2,
  CORE1_STAGE_TCP_PROBE = 3,
  CORE1_STAGE_BLYNK_HANDSHAKE = 4,
  CORE1_STAGE_BLYNK_RUN = 5,
  CORE1_STAGE_BLYNK_HEARTBEAT = 6,
  CORE1_STAGE_BLYNK_TIMER = 7,
  CORE1_STAGE_BLYNK_TX = 8,
  CORE1_STAGE_HEALTH = 9,
  CORE1_STAGE_RTC = 10,
  CORE1_STAGE_MUTEX = 11,
  CORE1_STAGE_BLYNK_TX_CALL = 12,
  CORE1_STAGE_BLYNK_MAP_TX_CALL = 13
};

static const char* core1StageText(uint16_t stage)
{
  switch (stage) {
    case CORE1_STAGE_BUZZER:           return "BUZZER";
    case CORE1_STAGE_WIFI_SERVICE:     return "WIFI_SERVICE";
    case CORE1_STAGE_TCP_PROBE:        return "TCP_PROBE";
    case CORE1_STAGE_BLYNK_HANDSHAKE:  return "BLYNK_HANDSHAKE";
    case CORE1_STAGE_BLYNK_RUN:        return "BLYNK_RUN";
    case CORE1_STAGE_BLYNK_HEARTBEAT:  return "BLYNK_HEARTBEAT";
    case CORE1_STAGE_BLYNK_TIMER:      return "BLYNK_TIMER";
    case CORE1_STAGE_BLYNK_TX:         return "BLYNK_TX";
    case CORE1_STAGE_HEALTH:           return "HEALTH";
    case CORE1_STAGE_RTC:              return "RTC";
    case CORE1_STAGE_MUTEX:            return "MUTEX";
    case CORE1_STAGE_BLYNK_TX_CALL:    return "BLYNK_TX_CALL";
    case CORE1_STAGE_BLYNK_MAP_TX_CALL:return "BLYNK_MAP_TX_CALL";
    default:                           return "IDLE";
  }
}

static inline void core1StageBegin(uint16_t stage)
{
  uint32_t nowUs = micros();
  core1StageId = stage;
  core1StageStartUs = nowUs;
  core1LastProgressUs = nowUs;
}

static inline void core1StageEnd()
{
  uint32_t nowUs = micros();
  uint32_t startUs = core1StageStartUs;
  uint32_t elapsedMs = (uint32_t)((nowUs - startUs) / 1000UL);
  if (elapsedMs > core1MaxStageMs) core1MaxStageMs = elapsedMs;
  core1StageId = CORE1_STAGE_IDLE;
  core1StageStartUs = nowUs;
  core1LastProgressUs = nowUs;
}

void core1StallMonitorTask(void* pvParam)
{
  (void)pvParam;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!setupDone) continue;

    uint32_t nowUs = micros();
    uint32_t lastUs = core1LastProgressUs;
    uint32_t ageMs = (uint32_t)((nowUs - lastUs) / 1000UL);
    uint16_t stage = core1StageId;

    if (stage != CORE1_STAGE_IDLE && ageMs >= CORE1_STALL_WARN_MS) {
      unsigned long nowMs = millis();
      if (!core1StallReported ||
          nowMs - core1LastStallReportMillis >= CORE1_STAGE_WARN_INTERVAL_MS) {
        if (!core1StallReported) core1StallStartUs = lastUs;
        core1StallReported = true;
        core1LastStallReportMillis = nowMs;
        core1StallCount++;
        DBG_PRINTF("[CORE1 STALL] stage=%s(%u) age=%lums WiFi=%s Blynk=%s "
                      "sensorHB=%lu heap=%u minHeap=%u\n",
                      core1StageText(stage), (unsigned)stage,
                      (unsigned long)ageMs,
                      core1WifiConnectedSnapshot ? "OK" : "OFF",
                      core1BlynkConnectedSnapshot ? "OK" : "OFF",
                      (unsigned long)sensorTaskHeartbeat,
                      ESP.getFreeHeap(), ESP.getMinFreeHeap());
      }
    } else if (stage == CORE1_STAGE_IDLE && core1StallReported) {
      uint32_t stallUs = micros() - core1StallStartUs;
      DBG_PRINTF("[CORE1 STALL] recovered — loop progress resumed after %lums\n",
                    (unsigned long)(stallUs / 1000UL));
      core1StallReported = false;
    }
  }
}

// ─── PERFORMANCE DIAGNOSTICS — internal counters/timers ─────────────────────
// These values run continuously but are published to Blynk only every 10s.
// They are diagnostic-only and never trigger a reset or alter normal control.
// ─── ADDITIONAL I2C DIAGNOSTICS — internal state ────────────────────────────
// These values run continuously. V45-V50 are published only by the existing
// 10-second diagnostic pathway, so the diagnostic channel remains low-overhead.
// Device IDs: 0=none, 1=ENS160, 2=AHT21, 3=BMI160.
// Operation IDs: 0=none, 1=read, 2=measurement/command, 3=configuration.
volatile uint32_t perfI2cErrorCount = 0;

static inline void perfI2cError()
{
  perfI2cErrorCount++;
}


// ─── PERSISTENT RTC CRASH CHECKPOINT ─────────────────────────────────────────
// Two alternating RTC-SRAM records are used so an interrupted write cannot
// destroy the last known-good checkpoint. RTC_DATA_ATTR survives ESP32 software
// resets and watchdog resets; it is NOT persistent across power loss.
#define RTC_CHECKPOINT_MAGIC       0x43504B54UL  // "CPKT"
#define RTC_CHECKPOINT_VERSION     2
#define RTC_CHECKPOINT_INTERVAL_MS 1000UL

// Keep this type definition below the forward declaration at the top; this
// avoids Arduino auto-prototype ordering errors during compilation.
struct RtcCheckpoint {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;
  uint32_t sequence;
  uint32_t uptimeMs;
  uint32_t ppsCount;
  uint32_t sensorHeartbeat;
  uint8_t  sensorState;
  uint8_t  loopState;
  uint8_t  loopAlive;
  uint8_t  ppsAlive;
  uint32_t ppsAgeMs;
  uint32_t lastI2cDevice;
  uint32_t lastI2cOperation;
  uint32_t i2cErrorCount;
  uint16_t loopStageId;
  uint16_t reserved2;
  uint32_t loopStageAgeMs;
  uint32_t crc;
  char firmwareVersion[16];  // v3.9.26: track firmware version in RTC checkpoint
};

// v3.9.6: use RTC_NOINIT_ATTR so the checkpoint records are left untouched by
// startup initialization. This is specifically intended for reset-persistent
// diagnostics. The existing two-slot + CRC scheme is retained unchanged.
RTC_NOINIT_ATTR RtcCheckpoint rtcCheckpointSlots[2];
uint8_t rtcCheckpointActiveSlot = 0;
uint32_t lastRtcCheckpointMillis = 0;

// Snapshot of the checkpoint belonging to the run BEFORE this boot.
// Kept separate from the live RTC slots so V51 continues to report the
// crashed/previous run after the current run starts writing new checkpoints.
RtcCheckpoint rtcPreviousRunCheckpoint = {};
bool rtcPreviousRunCheckpointValid = false;

static uint32_t rtcCheckpointCrc(const RtcCheckpoint& cp)
{
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&cp);
  size_t n = offsetof(RtcCheckpoint, crc);
  uint32_t crc = 0xFFFFFFFFUL;
  while (n--) {
    crc ^= *p++;
    for (uint8_t bit=0; bit<8; ++bit)
      crc = (crc >> 1) ^ (0xEDB88320UL & (-(int32_t)(crc & 1U)));
  }
  return ~crc;
}

static bool rtcCheckpointValid(const RtcCheckpoint& cp)
{
  return cp.magic == RTC_CHECKPOINT_MAGIC &&
         cp.version == RTC_CHECKPOINT_VERSION &&
         cp.crc == rtcCheckpointCrc(cp);
}

// v3.9.6: detailed RTC validation diagnostics. These are diagnostic-only and
// do not alter checkpoint selection or normal application logic.
static const char* rtcSlotStatus(const RtcCheckpoint& cp)
{
  bool magicOk = (cp.magic == RTC_CHECKPOINT_MAGIC);
  bool versionOk = (cp.version == RTC_CHECKPOINT_VERSION);
  bool crcOk = (cp.crc == rtcCheckpointCrc(cp));

  if (magicOk && versionOk && crcOk) return "VALID";
  if (!magicOk && !versionOk && cp.magic == 0 && cp.version == 0) return "EMPTY";
  if (!magicOk) return "BAD MAGIC";
  if (!versionOk) return "BAD VERSION";
  if (!crcOk) return "BAD CRC";
  return "INVALID";
}

static void rtcPrintSlotDiagnostics()
{
  DBG_PRINTF("[RTC] slot0: %s seq=%lu magic=0x%08lX version=%u crc=0x%08lX\n",
                rtcSlotStatus(rtcCheckpointSlots[0]),
                (unsigned long)rtcCheckpointSlots[0].sequence,
                (unsigned long)rtcCheckpointSlots[0].magic,
                (unsigned)rtcCheckpointSlots[0].version,
                (unsigned long)rtcCheckpointSlots[0].crc);
  DBG_PRINTF("[RTC] slot1: %s seq=%lu magic=0x%08lX version=%u crc=0x%08lX\n",
                rtcSlotStatus(rtcCheckpointSlots[1]),
                (unsigned long)rtcCheckpointSlots[1].sequence,
                (unsigned long)rtcCheckpointSlots[1].magic,
                (unsigned)rtcCheckpointSlots[1].version,
                (unsigned long)rtcCheckpointSlots[1].crc);
}

static bool rtcCheckpointNewer(const RtcCheckpoint& a, const RtcCheckpoint& b)
{
  return (int32_t)(a.sequence - b.sequence) > 0;
}

static bool rtcGetPreviousCheckpoint(RtcCheckpoint& out)
{
  bool a = rtcCheckpointValid(rtcCheckpointSlots[0]);
  bool b = rtcCheckpointValid(rtcCheckpointSlots[1]);
  if (!a && !b) return false;
  if (a && (!b || rtcCheckpointNewer(rtcCheckpointSlots[0], rtcCheckpointSlots[1]))) {
    out = rtcCheckpointSlots[0];
    rtcCheckpointActiveSlot = 0;
  } else {
    out = rtcCheckpointSlots[1];
    rtcCheckpointActiveSlot = 1;
  }
  return true;
}

static const char* rtcSensorStateText(uint8_t state)
{
  switch (state) {
    case SENSOR_STATE_RUN: return "RUN";
    case SENSOR_STATE_I2C: return "I2C";
    default: return "BOOT";
  }
}

static const char* rtcLoopStateText(uint8_t state)
{
  switch (state) {
    case LOOP_STATE_RUN: return "RUN";
    case LOOP_STATE_WIFI: return "WIFI";
    case LOOP_STATE_BLYNK: return "BLYNK";
    case LOOP_STATE_HEALTH: return "HEALTH";
    default: return "BOOT";
  }
}

static const char* rtcI2cDeviceText(uint32_t device)
{
  switch (device) {
    case 1: return "ENS160";
    case 2: return "AHT21";
    case 3: return "BMI160";
    default: return "NONE";
  }
}

static const char* rtcI2cOperationText(uint32_t operation)
{
  switch (operation) {
    case 1: return "READ";
    case 2: return "MEAS/CMD";
    case 3: return "CONFIG";
    default: return "NONE";
  }
}

static void rtcReportPreviousCheckpoint()
{
  RtcCheckpoint cp;
  if (!rtcGetPreviousCheckpoint(cp)) {
    rtcPreviousRunCheckpointValid = false;
    DBG_PRINTLN("[RTC] No valid previous-run checkpoint (first boot or power loss)");
    // v3.9.6: show exactly why the two RTC slots were rejected. This is
    // diagnostic-only and does not modify either RTC slot.
    rtcPrintSlotDiagnostics();
    return;
  }

  // v3.9.6: identify which slot supplied the previous-run checkpoint.
  DBG_PRINTF("[RTC] Previous checkpoint selected: slot%u\n",
                (unsigned)rtcCheckpointActiveSlot);
  rtcPrintSlotDiagnostics();

  // Preserve this exact pre-boot snapshot for remote diagnostics on V51.
  rtcPreviousRunCheckpoint = cp;
  rtcPreviousRunCheckpointValid = true;
  DBG_PRINTLN("[RTC] Previous run checkpoint:");
  Serial.printf("      uptime:        %lum %lus %lums\n",
                (unsigned long)(cp.uptimeMs/60000UL),
                (unsigned long)((cp.uptimeMs/1000UL)%60UL),
                (unsigned long)(cp.uptimeMs%1000UL));
  Serial.printf("      PPS count:     %lu\n", (unsigned long)cp.ppsCount);
  Serial.printf("      sensor HB:     %lu (%s)\n",
                (unsigned long)cp.sensorHeartbeat, rtcSensorStateText(cp.sensorState));
  Serial.printf("      last I2C:      %s / %s\n",
                rtcI2cDeviceText(cp.lastI2cDevice),
                rtcI2cOperationText(cp.lastI2cOperation));
  Serial.printf("      I2C errors:    %lu\n", (unsigned long)cp.i2cErrorCount);
  Serial.printf("      Core1 stage:  %s (%ums)\n", core1StageText(cp.loopStageId), (unsigned)cp.loopStageAgeMs);
  Serial.printf("      loop alive:    %s (%s)\n",
                cp.loopAlive ? "YES":"NO", rtcLoopStateText(cp.loopState));
  Serial.printf("      PPS alive:     %s (age %lums)\n",
                cp.ppsAlive ? "YES":"NO", (unsigned long)cp.ppsAgeMs);
}

static void rtcFormatPreviousRun(char* out, size_t outSize)
{
  if (!out || outSize == 0) return;

  if (!rtcPreviousRunCheckpointValid) {
    snprintf(out, outSize, "RTC: no valid previous checkpoint");
    return;
  }

  const RtcCheckpoint& cp = rtcPreviousRunCheckpoint;
  unsigned long minutes = (unsigned long)(cp.uptimeMs / 60000UL);
  unsigned long seconds = (unsigned long)((cp.uptimeMs / 1000UL) % 60UL);
  unsigned long millisPart = (unsigned long)(cp.uptimeMs % 1000UL);

  snprintf(out, outSize,
           "RTC: FW %s, uptime: %lum %lus %lums, PPS count: %lu, sensor HB: %lu (%s), "
           "sensor state: %s, last I2C: %s / %s, I2C errors: %lu, "
           "loop alive: %s, loop state: %s, PPS alive: %s, PPS age: %lums",
           cp.firmwareVersion,
           minutes, seconds, millisPart,
           (unsigned long)cp.ppsCount,
           (unsigned long)cp.sensorHeartbeat,
           rtcSensorStateText(cp.sensorState),
           rtcSensorStateText(cp.sensorState),
           rtcI2cDeviceText(cp.lastI2cDevice),
           rtcI2cOperationText(cp.lastI2cOperation),
           (unsigned long)cp.i2cErrorCount,
           cp.loopAlive ? "YES" : "NO",
           rtcLoopStateText(cp.loopState),
           cp.ppsAlive ? "YES" : "NO",
           (unsigned long)cp.ppsAgeMs);
}

static void rtcCheckpointWrite()
{
  RtcCheckpoint cp = {};
  RtcCheckpoint previous;
  bool havePrevious = rtcGetPreviousCheckpoint(previous);
  cp.magic = RTC_CHECKPOINT_MAGIC;
  cp.version = RTC_CHECKPOINT_VERSION;
  cp.sequence = havePrevious ? previous.sequence+1UL : 1UL;
  cp.uptimeMs = millis();
  cp.ppsCount = ppsPulseCount;
  cp.sensorHeartbeat = sensorTaskHeartbeat;
  cp.sensorState = sensorTaskState;
  cp.loopState = loopState;
  cp.loopAlive = 1;
  cp.ppsAgeMs = perfPpsAgeMs();
  cp.ppsAlive = (cp.ppsAgeMs <= 2000UL) ? 1 : 0;
  cp.lastI2cDevice = perfLastI2cDevice;
  cp.lastI2cOperation = perfLastI2cOperation;
  cp.i2cErrorCount = perfI2cErrorCount;
  cp.loopStageId = core1StageId;
  cp.loopStageAgeMs = (uint32_t)((micros() - core1StageStartUs) / 1000UL);
  strncpy(cp.firmwareVersion, FIRMWARE_VERSION, sizeof(cp.firmwareVersion) - 1);
  cp.firmwareVersion[sizeof(cp.firmwareVersion) - 1] = '\0';
  cp.crc = rtcCheckpointCrc(cp);

  uint8_t nextSlot = havePrevious ? (rtcCheckpointActiveSlot ^ 1U) : 0;
  rtcCheckpointSlots[nextSlot] = cp;
  rtcCheckpointActiveSlot = nextSlot;

  // v3.9.6: verify the just-written slot immediately. This is diagnostic-only;
  // the existing checkpoint selection and alternating-slot logic are retained.
  bool writeOk = rtcCheckpointValid(rtcCheckpointSlots[nextSlot]);

  // v3.9.7: keep writing/verifying the RTC checkpoint every second, but do not
  // flood the Serial terminal with a message every second. Print the first
  // checkpoint immediately, then print the write/verify diagnostic once every
  // 10 minutes. This does not change the checkpoint frequency or stored data.
  static uint32_t lastRtcDiagnosticPrintMillis = 0;
  static bool rtcDiagnosticPrinted = false;
  const uint32_t RTC_DIAGNOSTIC_PRINT_INTERVAL_MS = 600000UL; // 10 minutes
  uint32_t diagnosticNow = millis();

  if (!rtcDiagnosticPrinted ||
      diagnosticNow - lastRtcDiagnosticPrintMillis >= RTC_DIAGNOSTIC_PRINT_INTERVAL_MS) {
    lastRtcDiagnosticPrintMillis = diagnosticNow;
    rtcDiagnosticPrinted = true;

    DBG_PRINTF("[RTC] checkpoint write: slot%u seq=%lu uptime=%lums result=%s\n",
                  (unsigned)nextSlot,
                  (unsigned long)cp.sequence,
                  (unsigned long)cp.uptimeMs,
                  writeOk ? "OK" : "VERIFY FAILED");
  }
}

static void rtcCheckpointService()
{
  uint32_t now = millis();
  if (lastRtcCheckpointMillis == 0 ||
      now-lastRtcCheckpointMillis >= RTC_CHECKPOINT_INTERVAL_MS) {
    lastRtcCheckpointMillis = now;
    rtcCheckpointWrite();
  }
}



void perfReport()
{
  Serial.printf(
    "[PERF] PPS=%lu age=%lums loopMax=%lums sensorMax=%lums "
    "BlynkRunMax=%lums GPSmax=%lums I2Cmax=%lums FASTmax=%lums "
    "SLOWmax=%lums PPSledMax=%lums I2Cdev=%lu I2Cop=%lu "
    "I2Cerrors=%lu AHTmax=%lums ENSmax=%lums BMImax=%lums "
    "Core1Max=%lums Core1Stalls=%lu\n",
    (unsigned long)ppsPulseCount,
    (unsigned long)perfPpsAgeMs(),
    (unsigned long)perfMaxLoopGapMs,
    (unsigned long)perfMaxSensorCycleMs,
    (unsigned long)perfMaxBlynkRunMs,
    (unsigned long)perfMaxGpsFeedMs,
    (unsigned long)perfMaxI2cPathMs,
    (unsigned long)perfMaxFastSendMs,
    (unsigned long)perfMaxSlowSendMs,
    (unsigned long)perfMaxPpsLedResponseMs,
    (unsigned long)perfLastI2cDevice,
    (unsigned long)perfLastI2cOperation,
    (unsigned long)perfI2cErrorCount,
    (unsigned long)perfMaxAht21Ms,
    (unsigned long)perfMaxEns160Ms,
    (unsigned long)perfMaxBmi160Ms,
    (unsigned long)core1MaxStageMs,
    (unsigned long)core1StallCount
  );
}


#define SENSOR_TASK_HEALTH_TIMEOUT_MS  30000UL
#define HEALTH_REPORT_INTERVAL_MS      60000UL

// ─── INERTIAL NAV — EKF state (v2.3) ────────────────────────────────────────
float         inavX[4]    = {0,0,0,0};  // [E(m), N(m), v(m/s), heading(rad)]
float         inavP[4][4] = {{0}};      // covariance, initialised on first GPS fix
float         inavGyroBiasDps = 0.0f;   // gyro Z bias, calibrated via ZUPT
unsigned long zuptStartMillis = 0;
float         inavLastAlt = SENSOR_UNAVAILABLE;
bool          bmi160Ready = false;

// IMU variance-based stillness tracker (see INAV_IMU_* constants above).
// EMA state persists across calls; imuConfirmedStationary is the flag
// inertialNav() consults before trusting a nonzero GPS speed reading.
float         imuAccelMagEma         = 1.0f;   // EMA of accel magnitude (g)
float         imuAccelVarEma         = 0.0f;   // EMA of accel-magnitude variance (g^2)
float         imuGyroMagEma          = 0.0f;   // EMA of gyro magnitude (dps)
float         imuGyroVarEma          = 0.0f;   // EMA of gyro-magnitude variance (dps^2)
bool          imuVarEmaInited        = false;
unsigned long imuStillStartMillis    = 0;
bool          imuConfirmedStationary = false;

BlynkTimer blynkTimer;

// ============================================================================
// HELPERS
// ============================================================================

int averageAnalogRead(int pin)
{
  unsigned long sum = 0;
  for (byte i = 0; i < 9; i++) { sum += analogRead(pin); delayMicroseconds(100); }
  return (int)(sum / 9);
}

float adcToSensorVoltage(int counts)
{
  // Convert post-divider ADC counts to actual sensor voltage (multiplied by divider_scale)
  return counts * (3.3f / 4095.0f) * divider_scale;
}

// Convert raw ADC counts to actual voltage AT the ADC pin (no scale, just V)
float adcToVolts(int counts)
{
  return counts * (3.3f / 4095.0f);
}

uint8_t rssiToQuality(int32_t rssi)
{
  if (rssi >= -50)  return 100;
  if (rssi <= -100) return 0;
  return (uint8_t)(2 * (rssi + 100));
}

void engMsg(const char* msg)
{
  Serial.print("[ENG] "); Serial.println(msg);
  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    strncpy(sd.eng_msg, msg, sizeof(sd.eng_msg)-1);
    sd.eng_msg[sizeof(sd.eng_msg)-1] = '\0';
    xSemaphoreGive(dataMutex);
  }
}

void engMsgf(const char* fmt, ...)
{
  char buf[128];
  va_list args; va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  engMsg(buf);
}

const char* resetReasonToString(esp_reset_reason_t reason)
{
  switch (reason) {
    case ESP_RST_UNKNOWN:   return "UNKNOWN";
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXTERNAL";
    case ESP_RST_SW:        return "SOFTWARE";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "OTHER";
  }
}

void buzzerTone(uint16_t frequency, uint16_t durationMs)
{
  if (!frequency || !durationMs) return;
  // Non-blocking: only schedule the tone. buzzerService() performs the actual
  // LEDC stop later, so no sensor/Blynk task is held up by a beep.
  buzzerPatternRunning = false;
  buzzerPatternCount = 0;
  buzzerPatternIndex = 0;
  // v3.9.4: the buzzer is permanently attached to its own LEDC channel/group.
  // Do NOT attach/detach it for every tone: the previous implementation entered
  // ledcAttachChannel() immediately after WiFi came up and still reproduced the
  // CPU1 Interrupt-WDT. Changing only the buzzer's dedicated timer is much safer.
  if (!buzzerLEDCReady) return;
  ledcChangeFrequencySafe(buzzPin, frequency, 8);
  ledcWriteSafe(buzzPin, 128);
  buzzerActiveFrequency = frequency;
  buzzerActive = true;
  buzzerStopMillis = millis() + durationMs;
}

void buzzerPattern3(uint16_t frequency, uint16_t durationMs, uint16_t pauseMs)
{
  if (!frequency || !durationMs) return;
  buzzerPattern[0] = {frequency, durationMs, pauseMs};
  buzzerPattern[1] = {frequency, durationMs, pauseMs};
  buzzerPattern[2] = {frequency, durationMs, 0};
  buzzerPatternCount = 3;
  buzzerPatternIndex = 0;
  buzzerPatternRunning = true;
  buzzerActive = false;
  buzzerPatternNextMillis = millis();
}

void buzzerService()
{
  unsigned long now = millis();

  if (buzzerActive) {
    if ((long)(now - buzzerStopMillis) >= 0) {
      ledcWriteSafe(buzzPin, 0);
      // v3.9.4: keep the buzzer LEDC channel attached permanently. Detaching and
      // re-attaching it repeatedly is unnecessary and exercises the LEDC allocator
      // on Core 1 while the CO heater is active on Core 0.
      buzzerActive = false;
      if (buzzerPatternRunning) {
        buzzerPatternNextMillis = now + buzzerPattern[buzzerPatternIndex].pauseMs;
      }
    }
    return;
  }

  if (buzzerPatternRunning && (long)(now - buzzerPatternNextMillis) >= 0) {
    BuzzerPatternStep step = buzzerPattern[buzzerPatternIndex];
    // v3.9.4: use the buzzer's permanently attached, dedicated LEDC timer.
    if (!buzzerLEDCReady) {
      buzzerPatternRunning = false;
      return;
    }
    ledcChangeFrequencySafe(buzzPin, step.frequency, 8);
    ledcWriteSafe(buzzPin, 128);
    buzzerActiveFrequency = step.frequency;
    buzzerActive = true;
    buzzerStopMillis = now + step.durationMs;
    buzzerPatternIndex++;
    if (buzzerPatternIndex >= buzzerPatternCount) {
      buzzerPatternRunning = false;
    }
  }
}

// ─── NON-BLOCKING BLYNK TX QUEUE ──────────────────────────────────────────────
// Blynk v0.6.1 applies BLYNK_MSG_LIMIT inside sendCmd().  A burst of many
// virtualWrite() calls therefore makes sendCmd() call Blynk.run() in a loop
// while waiting for the next permitted message slot.  FAST + SLOW + the
// diagnostics callback can coincide and create multi-second loop stalls.
// Those stalls are visible in the log as FASTmax/loopMax spikes (up to ~11s)
// and can starve the Blynk heartbeat/recovery state machine.
//
// Fix: safeWrite*() now only updates a coalescing queue.  Core 1 transmits
// at most one queued virtual-write every BLYNK_TX_INTERVAL_MS.  If the same
// V-pin is queued again before transmission, its value is replaced rather than
// adding another stale packet.  Blynk.run() therefore gets a chance to run
// between every outgoing packet and telemetry bursts can never monopolise
// loop().
//
// This is intentionally additive: the existing V-pin list and update
// intervals remain unchanged.
#define BLYNK_TX_QUEUE_SIZE      64
#define BLYNK_TX_VALUE_LEN       256
// v3.9.43: slowed from 100ms (<=10 pkt/s) to 150ms (<=~6.7 pkt/s). Investigated
// alongside the Blynk server's own GC log: the server's occasional brief
// socket-read stalls correlate with G1 allocation/marking pressure, not with
// this device's total data volume (already ruled out — see the diagnostics-
// cadence change above, which cut volume 3x with no change in stall
// frequency). What IS still adjustable here is burstiness: a smoother,
// slightly slower packet cadence is less likely to land a write inside
// whatever brief window the server's socket-read loop is unavailable in,
// even though it cannot prevent that window from existing. This does not
// reduce total information sent — the coalescing queue (see block comment
// above) already collapses repeated same-pin updates, so a slightly longer
// interval mainly spreads out delivery, it does not drop data.
#define BLYNK_TX_INTERVAL_MS     150UL   // <=~6.7 virtual-write packets/sec

struct BlynkTxItem {
  bool pending;
  uint8_t vpin;
  char value[BLYNK_TX_VALUE_LEN];
};

BlynkTxItem blynkTxQueue[BLYNK_TX_QUEUE_SIZE] = {};
uint8_t blynkTxNext = 0;
unsigned long blynkTxLastSend = 0;
uint32_t blynkTxDropped = 0;

// v3.9.19: fine-grained diagnostics for the actual Blynk.virtualWrite() call.
// If a START line appears without a matching END line, the call itself is
// blocking; Blynk.run() and the queue scheduler are then ruled out.
volatile uint32_t blynkTxCallCount = 0;
volatile uint32_t blynkTxLastCallMs = 0;
volatile uint32_t blynkTxMaxCallMs = 0;
volatile int16_t  blynkTxLastVPin = -1;
volatile uint16_t blynkTxLastValueLen = 0;

// v3.9.20: instrument the Blynk transport itself. This is
// deliberately below Blynk.virtualWrite() so we can distinguish a stall in
// BlynkProtocol::sendCmd()/BLYNK_MSG_LIMIT from a stall in WiFiClient::write().
volatile uint32_t blynkTransportWriteCalls = 0;
volatile uint32_t blynkTransportWriteZero = 0;
volatile uint32_t blynkTransportWriteMaxMs = 0;
volatile uint32_t blynkTransportWriteLastMs = 0;
volatile uint32_t blynkTransportReadCalls = 0;
volatile uint32_t blynkTransportReadMaxMs = 0;
volatile uint32_t blynkTransportReadLastMs = 0;

// v3.9.22 deep network diagnostics. These counters survive for the entire boot
// and are included in the periodic diagnostic snapshot.
volatile uint32_t blynkTransportConnectCalls = 0;
volatile uint32_t blynkTransportConnectFailures = 0;
// v3.9.40: last time the raw transport actually received real bytes from the
// peer (see BoundedBlynkArduinoClient::read() below). This is the only true
// proof-of-life signal for the TCP session. Blynk.connected() and even our own
// connected() override can both keep reporting "connected" indefinitely on a
// half-open socket (peer process died/hung without sending FIN/RST — MSG_PEEK
// then just returns EAGAIN forever, see connected() comments). Without this,
// a stale session was only ever cleared by an unrelated WiFi-level disconnect
// event, which is why field failures took minutes to self-heal instead of
// recovering on their own shortly after the peer actually went silent.
volatile unsigned long blynkLastRxMillis = 0;
volatile uint32_t blynkTransportWriteEagain = 0;
volatile uint32_t blynkTransportWriteTimeouts = 0;
volatile uint32_t blynkTransportSocketErrors = 0;
volatile int32_t  blynkTransportLastErrno = 0;
volatile int32_t  blynkTransportLastSoError = 0;
volatile int32_t  blynkTransportLastSndBuf = 0;
volatile uint16_t blynkTransportLastLocalPort = 0;
volatile uint16_t blynkTransportLastRemotePort = 0;
volatile uint32_t blynkTransportConnectionAgeMs = 0;
volatile uint32_t blynkTransportLastFailureAgeMs = 0;
volatile bool     blynkTransportKeepaliveConfigured = false;

// Map has a different Blynk command shape (index, lat, lon, label), so keep
// one latest pending map packet alongside the normal V-pin queue.
bool blynkMapPending = false;
long blynkMapIndex = 0;
double blynkMapLat = 0.0;
double blynkMapLng = 0.0;

static bool blynkTxQueueValue(uint8_t vpin, const char* value)
{
  if (!value) value = "";

  // Coalesce an already queued V-pin.  This keeps the queue bounded and,
  // importantly, means a reconnect sends the newest sensor value.
  for (uint8_t i = 0; i < BLYNK_TX_QUEUE_SIZE; ++i) {
    if (blynkTxQueue[i].pending && blynkTxQueue[i].vpin == vpin) {
      strncpy(blynkTxQueue[i].value, value, BLYNK_TX_VALUE_LEN - 1);
      blynkTxQueue[i].value[BLYNK_TX_VALUE_LEN - 1] = '\\0';
      return true;
    }
  }

  for (uint8_t n = 0; n < BLYNK_TX_QUEUE_SIZE; ++n) {
    uint8_t i = (uint8_t)((blynkTxNext + n) % BLYNK_TX_QUEUE_SIZE);
    if (!blynkTxQueue[i].pending) {
      blynkTxQueue[i].pending = true;
      blynkTxQueue[i].vpin = vpin;
      strncpy(blynkTxQueue[i].value, value, BLYNK_TX_VALUE_LEN - 1);
      blynkTxQueue[i].value[BLYNK_TX_VALUE_LEN - 1] = '\\0';
      return true;
    }
  }

  // This should only happen if all 64 different V-pins are simultaneously
  // pending.  Dropping the oldest queued item is preferable to blocking the
  // main loop trying to make room.
  blynkTxQueue[blynkTxNext].pending = false;
  blynkTxDropped++;
  blynkTxQueue[blynkTxNext].pending = true;
  blynkTxQueue[blynkTxNext].vpin = vpin;
  strncpy(blynkTxQueue[blynkTxNext].value, value, BLYNK_TX_VALUE_LEN - 1);
  blynkTxQueue[blynkTxNext].value[BLYNK_TX_VALUE_LEN - 1] = '\\0';
  return true;
}

void safeWrite(int vpin, double val)
{
  char value[BLYNK_TX_VALUE_LEN];
  snprintf(value, sizeof(value), "%.6f", val);
  blynkTxQueueValue((uint8_t)vpin, value);
}

void safeWriteI(int vpin, int val)
{
  char value[24];
  snprintf(value, sizeof(value), "%d", val);
  blynkTxQueueValue((uint8_t)vpin, value);
}

void safeWriteS(int vpin, const char* val)
{
  blynkTxQueueValue((uint8_t)vpin, val);
}

// v3.9.23: TX health timestamps must be declared before blynkTxService().
// Arduino's auto-generated function prototypes can otherwise see the service
// function before the later global declarations.
unsigned long blynkLastTxAttemptMillis = 0;
unsigned long blynkLastTxSuccessMillis = 0;
// v3.9.43: brief pause on the TX (telemetry-sending) side only, right after a
// FRESH Blynk connection is established. Does not affect Blynk.run(),
// heartbeat pings, or the handshake itself — only blynkTxService() checks
// this. Rationale: a reconnect after an outage often has a backed-up queue
// (observed txPending=46 in a field log right after a write-timeout
// recovery); bursting through that backlog at full TX pace immediately after
// the server has just re-accepted the connection is the worst possible
// moment to hit it hard again if the underlying cause was brief server-side
// pressure. This grace period does not fix the server-side cause (see the
// companion G1GC tuning), it only avoids compounding it from this device's
// side, and it costs at most BLYNK_TX_POST_RECONNECT_GRACE_MS of telemetry
// latency once per reconnect — negligible next to the outage itself.
#define BLYNK_TX_POST_RECONNECT_GRACE_MS 2000UL
unsigned long blynkTxGraceUntil = 0;

static uint16_t blynkTxPendingCount()
{
  uint16_t count = 0;
  for (uint8_t i = 0; i < BLYNK_TX_QUEUE_SIZE; ++i) {
    if (blynkTxQueue[i].pending) ++count;
  }
  return count;
}

static void blynkTxService()
{
  if (!Blynk.connected()) return;
  if (millis() < blynkTxGraceUntil) return;

  const unsigned long now = millis();
  if (now - blynkTxLastSend < BLYNK_TX_INTERVAL_MS) return;

  for (uint8_t n = 0; n < BLYNK_TX_QUEUE_SIZE; ++n) {
    uint8_t i = (uint8_t)((blynkTxNext + n) % BLYNK_TX_QUEUE_SIZE);
    if (!blynkTxQueue[i].pending) continue;

    // Mark the slot consumed before sending.  If the connection drops while
    // sending, the next timer callback will queue a fresh/current value.
    blynkTxQueue[i].pending = false;
    blynkTxNext = (uint8_t)((i + 1) % BLYNK_TX_QUEUE_SIZE);
    blynkTxLastSend = now;

    const uint8_t txVPin = blynkTxQueue[i].vpin;
    const uint16_t txLen = (uint16_t)strlen(blynkTxQueue[i].value);
    const uint16_t pendingBefore = blynkTxPendingCount();
    const unsigned long txStart = millis();

    blynkTxCallCount++;
    blynkLastTxAttemptMillis = millis();
    blynkTxLastVPin = txVPin;
    blynkTxLastValueLen = txLen;

    core1StageBegin(CORE1_STAGE_BLYNK_TX_CALL);
    DBG_PRINTF("[Blynk TX] START V%d len=%u pending=%u slot=%u\n",
                  txVPin, (unsigned)txLen, (unsigned)pendingBefore, (unsigned)i);

    Blynk.virtualWrite(txVPin, blynkTxQueue[i].value);
    if (Blynk.connected()) blynkLastTxSuccessMillis = millis();

    const unsigned long txElapsed = millis() - txStart;
    blynkTxLastCallMs = txElapsed;
    if (txElapsed > blynkTxMaxCallMs) blynkTxMaxCallMs = txElapsed;
    DBG_PRINTF("[Blynk TX] END   V%d duration=%lums pendingAfter=%u max=%lums\n",
                  txVPin, txElapsed, (unsigned)blynkTxPendingCount(),
                  (unsigned long)blynkTxMaxCallMs);
    core1StageEnd();
    return;  // exactly one packet per service pass
  }

  if (blynkMapPending) {
    blynkMapPending = false;
    const unsigned long txStart = millis();
    blynkTxCallCount++;
    blynkLastTxAttemptMillis = millis();
    blynkTxLastVPin = V33;
    blynkTxLastValueLen = 0;

    core1StageBegin(CORE1_STAGE_BLYNK_MAP_TX_CALL);
    DBG_PRINTF("[Blynk TX MAP] START V33 pending=%u index=%ld\n",
                  (unsigned)blynkTxPendingCount(), blynkMapIndex);

    Blynk.virtualWrite(V33, blynkMapIndex, blynkMapLat, blynkMapLng, "AOQ-ESP32");
    if (Blynk.connected()) blynkLastTxSuccessMillis = millis();

    const unsigned long txElapsed = millis() - txStart;
    blynkTxLastCallMs = txElapsed;
    if (txElapsed > blynkTxMaxCallMs) blynkTxMaxCallMs = txElapsed;
    DBG_PRINTF("[Blynk TX MAP] END   V33 duration=%lums max=%lums\n",
                  txElapsed, (unsigned long)blynkTxMaxCallMs);
    core1StageEnd();
    return;
  }
}

// ============================================================================
// GPS — ATGM336H / AT6558 (NMEA + PCAS configuration)
// ============================================================================

void initGPS()
{
  // ATGM336H can output NMEA at various baud rates. Auto-detect to handle
  // modules configured for different rates. Common rates: 9600, 38400, 57600, 115200.
  //
  // v3.9.32: Wait for PPS signal (V26=1) before starting baud detection to ensure
  // GPS has initialized and is transmitting data. 30-second timeout with fallback.
  // After baud detection, configure GPS to 115200 baud and 10Hz update rate via PCAS commands.
  //
  // IMPORTANT for Arduino-ESP32 2.0.17: enlarge the UART1 RX ring BEFORE
  // begin().  The GPS can emit several NMEA sentences back-to-back while the
  // sensor task is busy with I2C/ADC work.  The old default buffer is small
  // enough that complete sentences can be dropped.  This is especially
  // important here because PPS is independent of the NMEA UART stream.
  // Explicitly establish the UART1 pin routing and standard UART polarity.
  // Arduino-ESP32 2.0.17 supports setPins() before/after begin(); begin()
  // below still receives the pins explicitly as the primary configuration.
  // Do NOT call pinMode() on these pins afterwards: that would be a GPIO
  // configuration layered on top of the UART pin-matrix routing.
  
  gps_serial.setRxBufferSize(4096);
  
  // Wait for PPS signal before starting baud detection (GPS needs time to initialize)
  Serial.println("[INIT] GPS waiting for PPS signal (V26=1) before baud detection...");
  unsigned long ppsWaitStart = millis();
  const unsigned long PPS_WAIT_TIMEOUT_MS = 3000; // 30 second timeout for PPS
  bool ppsDetected = false;
  
  while (millis() - ppsWaitStart < PPS_WAIT_TIMEOUT_MS) {
    if (ppsIsLocked()) {
      ppsDetected = true;
      Serial.printf("[INIT] PPS signal detected after %lums - starting baud detection\n", 
                   (unsigned long)(millis() - ppsWaitStart));
      break;
    }
    delay(100);
  }
  
  if (!ppsDetected) {
    Serial.println("[INIT] PPS timeout - proceeding with baud detection anyway");
  }
  
  // Try common GPS baud rates to find the correct one
  const unsigned long baudRates[] = {9600, 38400, 57600, 115200};
  const int numBaudRates = sizeof(baudRates) / sizeof(baudRates[0]);
  unsigned long detectedBaud = GPS_BAUD; // Default to configured rate
  
  Serial.println("[INIT] GPS auto-baud detection started...");
  
  for (int i = 0; i < numBaudRates; i++) {
    unsigned long baud = baudRates[i];
    Serial.printf("[INIT] Trying GPS baud rate: %lu... ", baud);
    
    // End any existing connection
    gps_serial.end();
    delay(50);
    
    // Try this baud rate
    gps_serial.begin(baud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    gps_serial.setPins(GPS_RX_PIN, GPS_TX_PIN);
    gps_serial.setRxInvert(false);
    gps_serial.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
    gps_serial.setTimeout(20);
    delay(100);
    
    // Read some data and check if it looks like valid NMEA
    bool validNMEA = false;
    unsigned long startTime = millis();
    while (millis() - startTime < 1000) { // 1 second to collect data (PPS already detected)
      while (gps_serial.available() > 0) {
        int c = gps_serial.read();
        if (c == '$') {
          // Found start of NMEA sentence, check next chars for ASCII
          int validChars = 0;
          for (int j = 0; j < 10 && gps_serial.available() > 0; j++) {
            int next = gps_serial.read();
            if ((next >= 32 && next <= 126) || next == '\r' || next == '\n') {
              validChars++;
            }
          }
          if (validChars >= 5) {
            validNMEA = true;
            break;
          }
        }
      }
      if (validNMEA) break;
      delay(10);
    }
    
    if (validNMEA) {
      detectedBaud = baud;
      Serial.printf("SUCCESS - valid NMEA detected\n");
      break;
    } else {
      Serial.printf("no valid NMEA\n");
    }
  }
  
  // Reinitialize with detected baud rate
  gps_serial.end();
  delay(50);
  gps_serial.begin(detectedBaud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  gps_serial.setPins(GPS_RX_PIN, GPS_TX_PIN);
  gps_serial.setRxInvert(false);
  gps_serial.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
  gps_serial.setTimeout(20);
  delay(100);
  
  Serial.printf("[INIT] GPS UART1 initially at: RX=GPIO%d TX=GPIO%d baud=%lu (auto-detected)\n",
                GPS_RX_PIN, GPS_TX_PIN, (unsigned long)gps_serial.baudRate());

  // v3.9.50 CORRECTION: the v3.9.48/v3.9.49 PMTK-based approach was not
  // the correct command family for this ATGM336H. The historical notes below
  // are retained, but the actual command sent here is the native PCAS03 command.
  // PCAS03 is the ATGM336H/AT6558 NMEA sentence-selection command.

  // v3.9.48 FIX: PMTK314 (limit NMEA output to RMC+GGA only) moved here —
  // sent immediately after auto-detection, at detectedBaud, BEFORE the baud-
  // switch ladder — instead of its previous position after the ladder
  // completed. This reverses the sequence used in v3.9.44-47, which followed
  // generic "change baud before rate/filter" guidance from other MTK-family
  // module reports. That guidance assumes a module that reliably receives
  // commands in the first place; it does not address a module whose DEFAULT
  // output (every sentence type, not just RMC+GGA) is heavy enough at 9600
  // baud to interfere with receiving new commands at all.
  // Field evidence for this: with the previous ordering, our attempt to read
  // the module's PMTK251 ACK response captured plain GGA/GSV fragments (e.g.
  // "$GNGGA,185249.000,,,,,0,...", "8,,25,63,270,,28,20,304,,0*67") instead
  // of an actual $PMTK001,251,x ACK sentence — meaning the module's transmit
  // buffer was so busy with its full default sentence set that our listen
  // window only ever caught regular traffic, on every attempt, at every
  // candidate baud rate, which explains why 115200 and 57600 failed
  // identically (a real baud-specific limit would not fail the same way at
  // two different rates). Sending PMTK314 first — while still at the
  // confirmed-working detectedBaud — cuts the module's own output load
  // before we ask it to also process a baud change, giving it much more
  // room to actually receive and act on PMTK251 afterward.
  // v3.9.51 OVERRIDE: configuration/persistence is now deliberately one-time.
  // Only an EXACT 9600-baud detection triggers GPS configuration. If the GPS is
  // already operating above 9600, we assume its stored configuration is already
  // in the desired higher-speed state and leave it completely untouched.
  // Therefore NO PCAS03, PCAS01, PCAS02, or PCAS00 command is sent on normal
  // boots where the receiver is already above 9600 baud.
  //
  // This prevents unnecessary flash writes and prevents the firmware from
  // needlessly changing an already-configured receiver on every ESP32 boot.
  unsigned long settledBaud = detectedBaud;
  bool verifiedAtTarget = false;

  if (detectedBaud > 9600UL) {
    Serial.printf("[INIT] GPS already above 9600 baud (%lu) — assuming configuration is already saved; skipping PCAS configuration and PCAS00 save\n",
                  detectedBaud);
    settledBaud = detectedBaud;
    verifiedAtTarget = true;
  } else if (detectedBaud == 9600UL) {
    // ONLY this path changes the GPS configuration and writes it to flash.
    // Migrate the receiver from the known 9600-baud state to 115200 + 10Hz.

    Serial.println("[INIT] GPS detected at 9600 baud — migrating to 115200 + 10Hz and saving configuration...");

    // Reduce NMEA output before changing baud. PCAS03 is the native
    // ATGM336H/AT6558 sentence-selection command.
    Serial.println("[INIT] Configuring ATGM336H NMEA output via PCAS03 (GGA+RMC only) BEFORE baud switch...");
    const char* nmeaCmd = "$PCAS03,1,0,0,0,1,0,0,0*02\r\n";
    gps_serial.print(nmeaCmd);
    gps_serial.flush();
    delay(200);

    const unsigned long targetBaud = 115200UL;
    const char* baudCmd = "$PCAS01,5*19\r\n";
    const int maxAttempts = 2;

    Serial.printf("[INIT] Configuring GPS baud rate to %lu via PCAS01...\n", targetBaud);

    for (int attempt = 1; attempt <= maxAttempts && !verifiedAtTarget; attempt++) {
      Serial.printf("[INIT] GPS baud %lu switch attempt %d/%d...\n",
                    targetBaud, attempt, maxAttempts);

      // Always send PCAS01 at the confirmed-working 9600 baud.
      if (gps_serial.baudRate() != detectedBaud) {
        gps_serial.end();
        delay(50);
        gps_serial.begin(detectedBaud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
        gps_serial.setPins(GPS_RX_PIN, GPS_TX_PIN);
        gps_serial.setRxInvert(false);
        gps_serial.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
        gps_serial.setTimeout(20);
        delay(50);
      }

      gps_serial.print(baudCmd);
      gps_serial.flush();
      delay(50);
      delay(250UL * attempt);

      // Switch the ESP32 UART to the requested GPS baud and verify real NMEA.
      gps_serial.end();
      delay(50);
      gps_serial.begin(targetBaud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
      gps_serial.setPins(GPS_RX_PIN, GPS_TX_PIN);
      gps_serial.setRxInvert(false);
      gps_serial.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
      gps_serial.setTimeout(20);
      delay(100);

      Serial.printf("[INIT] GPS UART1 reconfigured to baud=%lu (attempt %d)\n",
                    (unsigned long)gps_serial.baudRate(), attempt);

      unsigned long verifyStart = millis();
      while (millis() - verifyStart < 2500UL) {
        while (gps_serial.available() > 0) {
          int c = gps_serial.read();
          if (c == '$') {
            int validChars = 0;
            for (int j = 0; j < 10 && gps_serial.available() > 0; j++) {
              int next = gps_serial.read();
              if ((next >= 32 && next <= 126) || next == '\r' || next == '\n') validChars++;
            }
            if (validChars >= 5) {
              verifiedAtTarget = true;
              break;
            }
          }
        }
        if (verifiedAtTarget) break;
        delay(10);
      }

      if (verifiedAtTarget) {
        settledBaud = targetBaud;
        Serial.printf("[INIT] GPS baud switch VERIFIED at %lu\n", targetBaud);
      } else {
        Serial.printf("[INIT] GPS baud %lu switch attempt %d/%d NOT verified\n",
                      targetBaud, attempt, maxAttempts);

        // Return to the confirmed-working 9600 before retrying.
        gps_serial.end();
        delay(50);
        gps_serial.begin(detectedBaud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
        gps_serial.setPins(GPS_RX_PIN, GPS_TX_PIN);
        gps_serial.setRxInvert(false);
        gps_serial.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
        gps_serial.setTimeout(20);
        delay(100);
      }
    }

    if (!verifiedAtTarget) {
      // Do NOT save a partially-applied configuration. Keep the known-working
      // 9600 baud and leave flash unchanged.
      settledBaud = detectedBaud;
      Serial.println("[INIT] GPS 115200 migration failed — keeping 9600; NO PCAS02 and NO PCAS00 save");
    } else {
      // Only after 115200 is positively verified do we request 10Hz.
      Serial.println("[INIT] Configuring GPS update rate to 10Hz via PCAS02...");
      const char* rateCmd = "$PCAS02,100*1E\r\n";
      gps_serial.print(rateCmd);
      gps_serial.flush();
      delay(150);

      // PCAS00 is ONLY sent after the successful 9600 -> 115200 migration.
      Serial.println("[INIT] Saving ATGM336H configuration to flash via PCAS00 (one-time migration)...");
      const char* saveCmd = "$PCAS00*01\r\n";
      gps_serial.print(saveCmd);
      gps_serial.flush();
      delay(200);
    }
  } else {
    // Defensive fallback for an unexpected baud below 9600. Leave the receiver
    // untouched rather than issuing an unsolicited flash write.
    Serial.printf("[INIT] GPS detected at unexpected baud %lu — leaving configuration unchanged; NO PCAS00 save\n",
                  detectedBaud);
    settledBaud = detectedBaud;
    verifiedAtTarget = true;
  }

  const bool gpsUse10Hz = (settledBaud >= 19200UL);

  gpsUartBytesReceived = 0;
  gpsUartBytesThisBoot = 0;
  gpsLastByteMillis = millis();

  Serial.printf("[INIT] GPS UART1 final config: RX=GPIO%d TX=GPIO%d baud=%lu 8N1 invert=OFF flow=OFF\n",
                GPS_RX_PIN, GPS_TX_PIN, (unsigned long)gps_serial.baudRate());

  // v3.9.51: reports the actual live baud AND the expected configured update
  // rate. A receiver already above 9600 is not modified or flash-saved.
  engMsgf("GPS: ATGM336H UART1 RX13/TX23 configured to %lu baud + %s via PCAS — RX buffer 4096 — NMEA parser diagnostics enabled",
          (unsigned long)gps_serial.baudRate(), gpsUse10Hz ? "10Hz" : "5Hz");
}

void feedGPS()
{
  uint32_t perfGpsStartUs = micros();

  unsigned long t = millis();
  while (millis() - t < GPS_FEED_MS) {
    int availableNow = gps_serial.available();
    while (availableNow-- > 0) {
      int c = gps_serial.read();
      if (c < 0) break;
      gpsUartBytesReceived++;
      gpsUartBytesThisBoot++;
      gpsLastByteMillis = millis();
      if (c == '$') gpsDollarCount++;
      if (c == '\n') gpsCrlfCount++;
      gpsRawCaptureByteSafe((uint8_t)c);
      gps.encode((char)c);
    }
    taskYIELD();
  }

  // GPS DEBUG ONLY — no effect on GPS processing or normal operation.
  // v3.9.32: the concise UART status is printed even when DEBUGON is false,
  // because V12/V13/V14/V17 being all zero/99.9 while V26=1 proves that PPS
  // is alive but does not prove that the NMEA UART is reaching GPIO13.
  // This lets us distinguish: no UART bytes, wrong baud/garbage, or valid NMEA
  // that TinyGPS++ has not yet converted into a fix. Baud rate is now auto-detected.
  {
    if (GPS_DEBUG_PRINTOUT == true) {
      static unsigned long lastGPSUartStatus = 0;
      if (millis() - lastGPSUartStatus >= 5000) {
        lastGPSUartStatus = millis();
        Serial.printf("[GPS UART] baud=%lu RX13/TX23 bytes=%lu chars=%lu $=%lu LF=%lu pass=%lu fail=%lu fixSent=%lu sats=%lu hdop=%.2f loc=%s lastByteAge=%lums PPS=%d rawLines=%u\n",
                      (unsigned long)gps_serial.baudRate(),
                      (unsigned long)gpsUartBytesReceived,
                      gps.charsProcessed(),
                      (unsigned long)gpsDollarCount,
                      (unsigned long)gpsCrlfCount,
                      gps.passedChecksum(),
                      gps.failedChecksum(),
                      gps.sentencesWithFix(),
                      gps.satellites.value(),
                      gps.hdop.value()/100.0f,
                      gps.location.isValid() ? "VALID" : "INVALID",
                      gpsLastByteMillis ? (unsigned long)(millis() - gpsLastByteMillis) : 0UL,
                      ppsIsLocked() ? 1 : 0,
                      (unsigned)gpsRawLineCount);
        gpsPrintRawCapture();
      }
    }
  }

  if (DEBUGON) {
    static unsigned long lastGPSDebug = 0;
    if (millis() - lastGPSDebug >= 5000) {
      lastGPSDebug = millis();
      DBG_PRINTF("[GPS DEBUG] uartBytes=%lu chars=%lu sats=%lu hdop=%.2f location=%s age=%lu ms lastByte=%lums ago\n",
                    (unsigned long)gpsUartBytesReceived,
                    gps.charsProcessed(),
                    gps.satellites.value(),
                    gps.hdop.value()/100.0f,
                    gps.location.isValid() ? "VALID" : "INVALID",
                    gps.location.age(),
                    gpsLastByteMillis ? (unsigned long)(millis() - gpsLastByteMillis) : 0UL);
      DBG_PRINTF("[GPS DEBUG] lat=%.6f lng=%.6f fix=%s PPS=%d\n",
                    gps.location.isValid() ? gps.location.lat() : 0.0,
                    gps.location.isValid() ? gps.location.lng() : 0.0,
                    (gps.location.isValid() &&
                     gps.location.age() < GPS_TIMEOUT_MS &&
                     gps.satellites.value() >= 4) ? "VALID" : "INVALID",
                    ppsIsLocked() ? 1 : 0);
    }
  }

  perfRecordMax(perfMaxGpsFeedMs,
                (uint32_t)((micros() - perfGpsStartUs) / 1000UL));
}

// v2.5: Convert GPS UTC date+time (from NMEA RMC/GGA, already parsed by
// TinyGPS++) to a UNIX epoch timestamp — used as the point index for the
// Blynk Map widget on V33. Standard proleptic-Gregorian "days_from_civil"
// calendar math (Howard Hinnant's well-known constexpr algorithm); no RTC,
// no NTP, no external library needed — the GPS module is already an
// accurate UTC time source once it has a fix.
//
// IMPORTANT: this reads the global `gps` (TinyGPSPlus) object directly, so
// it must ONLY ever be called from sensorTask on Core 0 — the same core
// that owns and writes to `gps` via feedGPS(). Calling it from loop()/Core 1
// would be an unprotected cross-core access to a non-thread-safe object.
// The result is cached into sd.gps_unix_time (mutex-protected) so Core 1
// can read it safely without ever touching `gps` itself.
long gpsUnixTime()
{
  if (!gps.date.isValid() || !gps.time.isValid()) return 0;
  int y  = gps.date.year();
  int m  = gps.date.month();
  int d  = gps.date.day();
  int hh = gps.time.hour();
  int mm = gps.time.minute();
  int ss = gps.time.second();
  if (y < 2020 || y > 2100) return 0;   // sanity guard against a bad/uninitialised NMEA fix

  y -= (m <= 2) ? 1 : 0;
  long era = (y >= 0 ? y : y - 399) / 400;
  long yoe = y - era * 400;
  long doy = (153*(m + (m > 2 ? -3 : 9)) + 2)/5 + d - 1;
  long doe = yoe*365 + yoe/4 - yoe/100 + doy;
  long days = era*146097 + doe - 719468;
  return days*86400L + (long)hh*3600L + (long)mm*60L + (long)ss;
}

// ============================================================================
// ENS160 + AHT2x (I2C) — ScioSense_ENS160 library
// ============================================================================

bool initENS()
{
  // ScioSense API: ens160.begin() returns void; check ens160.available() after.
  ens160.begin();
  if (!ens160.available()) {
    engMsg("ENS160: not available (addr 0x53) — check wiring");
    return false;
  }
  // Set standard operating mode (continuous measurement)
  if (!ens160.setMode(ENS160_OPMODE_STD)) {
    engMsg("ENS160: setMode failed");
    return false;
  }
  // AHT2x init
  if (!aht.begin()) {
    engMsg("AHT2x: init failed — check wiring");
    return false;
  }
  engMsg("ENS160+AHT2x: OK");
  ens_i2c_fail_streak = 0;
  return true;
}

// v3.9.42 FIX: i2cLastSdaLevel/i2cLastSclLevel were previously declared much
// later in the file (after readENS(), which uses them in several DBG_PRINTF
// diagnostic lines). This compiled silently with DEBUGON=false because the
// no-op DBG_PRINTF macro discards its arguments entirely at the preprocessor
// stage, so the undeclared symbols were never actually reached by the
// compiler. Enabling DEBUGON=true for field diagnostics exposed the latent
// forward-reference bug. Moved the declarations here, before first use;
// the original declarations further down (with i2cLastWireError and the
// other I2C diagnostic counters, which are NOT used before their own
// declaration point) are left in place.
volatile uint8_t i2cLastSdaLevel = 1;
volatile uint8_t i2cLastSclLevel = 1;

// Read ENS160 + AHT2x. Returns true if valid data obtained.
// ENS160 needs temperature+humidity compensation for accuracy — we feed it
// from AHT2x which shares the same I2C bus on the same board.
// ScioSense API uses integer temp (°C) and humidity (%) for set_envdata().
bool readENS(float& tvoc, float& eco2, float& aqi_out, float& temp_out, float& hum_out)
{
  uint32_t perfEnsStartUs = micros();

  // Preflight both devices before entering their library transaction paths.
  // A mechanically intermittent connector should become a sensor fault, not
  // an extended I2C transaction that monopolises the sensor task.
  if (!i2cSensorPresent(0x53, "ENS160") || !i2cSensorPresent(0x38, "AHT2x")) {
    perfI2cError();
    perfRecordMax(perfMaxI2cPathMs,
                  (uint32_t)((micros() - perfEnsStartUs) / 1000UL));
    return false;
  }

  // Read AHT2x first — provides compensation values for ENS160
  sensors_event_t humEvent, tempEvent;
  uint32_t perfAht21StartUs = micros();
  perfI2cBegin(2, 1);
  bool perfAht21Ok = aht.getEvent(&humEvent, &tempEvent);
  uint32_t perfAht21ElapsedMs = (uint32_t)((micros() - perfAht21StartUs) / 1000UL);
  perfRecordMax(perfMaxAht21Ms, perfAht21ElapsedMs);
  if (perfAht21ElapsedMs >= I2C_DIAG_SLOW_MS) {
    DBG_PRINTF("[ENS160 DIAG] AHT2x getEvent time=%lums ok=%d SDA=%d SCL=%d\n",
               (unsigned long)perfAht21ElapsedMs, perfAht21Ok ? 1 : 0,
               i2cLastSdaLevel, i2cLastSclLevel);
  }
  if (!perfAht21Ok) {
    perfRecordMax(perfMaxI2cPathMs,
                  (uint32_t)((micros() - perfEnsStartUs) / 1000UL));
    return false;
  }
  temp_out = tempEvent.temperature;
  hum_out  = humEvent.relative_humidity;

  // Provide integer temp/humidity compensation to ENS160 for improved accuracy
  // ScioSense set_envdata() takes int (°C) and int (%) — cast from float
  uint32_t perfEns160OnlyStartUs = micros();
  perfI2cBegin(1, 3);
  uint32_t ensSetEnvStartUs = micros();
  ens160.set_envdata((int)temp_out, (int)hum_out);
  uint32_t ensSetEnvElapsedMs = (uint32_t)((micros() - ensSetEnvStartUs) / 1000UL);
  if (ensSetEnvElapsedMs >= I2C_DIAG_SLOW_MS) {
    DBG_PRINTF("[ENS160 DIAG] set_envdata time=%lums temp=%d hum=%d SDA=%d SCL=%d\n",
               (unsigned long)ensSetEnvElapsedMs, (int)temp_out, (int)hum_out,
               i2cLastSdaLevel, i2cLastSclLevel);
  }

  // Trigger measurement
  // v3.9.5 FIX: do NOT use measure(true)/measureRaw(true) here. The ScioSense
  // library implements those forms as an unbounded polling loop on DATA_STATUS.
  // If the ENS160 is electrically present but stops asserting NEWDAT/NEWGPR
  // (for example after a connector/wire disturbance), the sensorTask can stay
  // inside read8()/Wire indefinitely until the task-WDT fires. Instead, poll
  // with the library's non-waiting form and impose our own finite deadline.
  // Each individual Wire transaction remains bounded by Wire.setTimeOut(50),
  // while the outer deadline prevents the library's measurement wait from ever
  // becoming an unbounded sensor-task stall. Standard operating mode is
  // continuous, so a short wait here is enough; the next sensorTask cycle will
  // retry if fresh data has not appeared yet.
  perfI2cBegin(1, 2);
  bool ensMeasureReady = false;
  unsigned long ensMeasureWaitStart = millis();
  uint32_t ensMeasureCalls = 0;
  uint32_t ensMeasureSlowestMs = 0;
  while (millis() - ensMeasureWaitStart < ENS_MEASURE_TIMEOUT_MS) {
    uint32_t oneMeasureStartUs = micros();
    ensMeasureReady = ens160.measure(false);
    uint32_t oneMeasureElapsedMs = (uint32_t)((micros() - oneMeasureStartUs) / 1000UL);
    ++ensMeasureCalls;
    if (oneMeasureElapsedMs > ensMeasureSlowestMs) ensMeasureSlowestMs = oneMeasureElapsedMs;
    if (oneMeasureElapsedMs >= I2C_DIAG_SLOW_MS) {
      DBG_PRINTF("[ENS160 DIAG] measure(false) call=%lu time=%lums ready=%d SDA=%d SCL=%d\n",
                 (unsigned long)ensMeasureCalls, (unsigned long)oneMeasureElapsedMs,
                 ensMeasureReady ? 1 : 0, i2cLastSdaLevel, i2cLastSclLevel);
    }
    if (ensMeasureReady) break;
    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  if (!ensMeasureReady) {
    DBG_PRINTF("[ENS160 DIAG] measure timeout calls=%lu slowest=%lums total=%lums SDA=%d SCL=%d\n",
               (unsigned long)ensMeasureCalls, (unsigned long)ensMeasureSlowestMs,
               (unsigned long)((millis() - ensMeasureWaitStart)),
               i2cLastSdaLevel, i2cLastSclLevel);
    perfI2cError();
    perfRecordMax(perfMaxEns160Ms,
                  (uint32_t)((micros() - perfEns160OnlyStartUs) / 1000UL));
    perfRecordMax(perfMaxI2cPathMs,
                  (uint32_t)((micros() - perfEnsStartUs) / 1000UL));
    return false;
  }

  // Raw hotplate data is not used by this sketch, but keep the existing raw
  // measurement call additive and non-blocking. It must never be allowed to
  // turn the bounded prediction measurement above back into an unbounded wait.
  perfI2cBegin(1, 2);
  uint32_t ensRawStartUs = micros();
  ens160.measureRaw(false);
  uint32_t ensRawElapsedMs = (uint32_t)((micros() - ensRawStartUs) / 1000UL);
  if (ensRawElapsedMs >= I2C_DIAG_SLOW_MS) {
    DBG_PRINTF("[ENS160 DIAG] measureRaw(false) time=%lums SDA=%d SCL=%d\n",
               (unsigned long)ensRawElapsedMs, i2cLastSdaLevel, i2cLastSclLevel);
  }

  // Read results — valid after the bounded prediction measurement above
  perfI2cBegin(1, 1);
  uint32_t ensGetStartUs = micros();
  tvoc    = (float)ens160.getTVOC();   // ppb
  eco2    = (float)ens160.geteCO2();   // ppm equivalent CO2
  aqi_out = (float)ens160.getAQI();    // 1–5 index
  uint32_t ensGetElapsedMs = (uint32_t)((micros() - ensGetStartUs) / 1000UL);
  if (ensGetElapsedMs >= I2C_DIAG_SLOW_MS) {
    DBG_PRINTF("[ENS160 DIAG] getTVOC/eCO2/AQI time=%lums SDA=%d SCL=%d\n",
               (unsigned long)ensGetElapsedMs, i2cLastSdaLevel, i2cLastSclLevel);
  }
  perfRecordMax(perfMaxEns160Ms,
                (uint32_t)((micros() - perfEns160OnlyStartUs) / 1000UL));

  perfRecordMax(perfMaxI2cPathMs,


                (uint32_t)((micros() - perfEnsStartUs) / 1000UL));


  return true;
}

// ============================================================================
// INMP441 I2S microphone — ESP-IDF 5.x standard driver/i2s_std.h
// The microphone now uses the ESP-IDF 5.x standard I2S driver. It is independent
// of the Arduino 3.x ADC driver, so there is no legacy-I2S/ADC ordering dependency.
// The older driver_ng conflict note is retained in the historical changelog above.
// ============================================================================

bool initINMP441()
{
  // Arduino-ESP32 3.x uses the ESP-IDF 5.x standard I2S driver.
  // Preserve the previous electrical configuration: master RX, 16kHz,
  // 32-bit stereo slots, GPIO25 BCLK, GPIO26 WS, GPIO33 data-in.
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_PORT, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = 8;
  chan_cfg.dma_frame_num = I2S_BUF_SAMPLES;

  esp_err_t err = i2s_new_channel(&chan_cfg, NULL, &inmp441RxHandle);
  if (err != ESP_OK) {
    inmp441RxHandle = NULL;
    engMsgf("INMP441: i2s_new_channel failed (%d)", (int)err);
    return false;
  }

  i2s_std_config_t std_cfg = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = (gpio_num_t)I2S_SCK_PIN,
      .ws = (gpio_num_t)I2S_WS_PIN,
      .dout = I2S_GPIO_UNUSED,
      .din = (gpio_num_t)I2S_SD_PIN,
      .invert_flags = {
        .mclk_inv = false,
        .bclk_inv = false,
        .ws_inv = false,
      },
    },
  };

  err = i2s_channel_init_std_mode(inmp441RxHandle, &std_cfg);
  if (err != ESP_OK) {
    i2s_del_channel(inmp441RxHandle);
    inmp441RxHandle = NULL;
    engMsgf("INMP441: i2s_channel_init_std_mode failed (%d)", (int)err);
    return false;
  }

  err = i2s_channel_enable(inmp441RxHandle);
  if (err != ESP_OK) {
    i2s_del_channel(inmp441RxHandle);
    inmp441RxHandle = NULL;
    engMsgf("INMP441: i2s_channel_enable failed (%d)", (int)err);
    return false;
  }

  inmp441Initialized = true;
  engMsg("INMP441: I2S mic OK (Arduino-ESP32 3.x / ESP-IDF 5.x standard driver, stereo-slot capture)");
  return true;
}

// Read one buffer from INMP441, return RMS level converted to approximate dBFS.
// INMP441 is 24-bit left-justified in a 32-bit slot — shift right 8 to get
// the signed 24-bit value.  In core 2.0.17 we capture both slots and use the
// slot with the greater signal, so a legacy left/right-slot discrepancy cannot
// turn a working microphone into SENSOR_UNAVAILABLE.
float readINMP441_dB()
{
  int32_t samples[I2S_BUF_SAMPLES * 2];
  size_t  bytes_read = 0;
  inmpLastReadHadData = false;
  if (!inmp441Initialized) return SENSOR_UNAVAILABLE;

  esp_err_t err = i2s_channel_read(inmp441RxHandle,
                                   samples, sizeof(samples), &bytes_read,
                                   pdMS_TO_TICKS(50));
  if (err != ESP_OK) return SENSOR_UNAVAILABLE;

  int total = bytes_read / sizeof(int32_t);
  if (total < 2) return SENSOR_UNAVAILABLE;
  inmpLastReadHadData = true;

  double sumLeft = 0.0;
  double sumRight = 0.0;
  int leftCount = 0;
  int rightCount = 0;

  for (int i = 0; i + 1 < total; i += 2) {
    int32_t left  = samples[i]     >> 8;
    int32_t right = samples[i + 1] >> 8;
    sumLeft  += (double)left  * (double)left;
    sumRight += (double)right * (double)right;
    leftCount++;
    rightCount++;
  }

  if (leftCount == 0 || rightCount == 0) return SENSOR_UNAVAILABLE;

  const double rmsLeft  = sqrt(sumLeft  / leftCount);
  const double rmsRight = sqrt(sumRight / rightCount);
  const double rms = (rmsLeft >= rmsRight) ? rmsLeft : rmsRight;

  // Do not reject a valid very quiet microphone reading merely because the
  // RMS happens to be below one raw count.  Return a finite floor instead.
  if (rms <= 0.0) return SENSOR_UNAVAILABLE;

  float db = 20.0f * log10f((float)(rms / 8388608.0));
  if (!isfinite(db)) return SENSOR_UNAVAILABLE;
  if (db < -120.0f) db = -120.0f;
  return db;
}

// ============================================================================
// CO SENSOR — CLOSED LOOP heater control using A1 feedback
// ============================================================================

void setHeatDuty(byte duty)
{
  co_duty = duty;
  // v3.9.3: CO heater PWM shares the LEDC driver with the Core-1 buzzer.
  ledcWriteSafe(CO_PWM_PIN, duty);
}

void startMeasurementPhase()
{
  co_phase = 0; co_phase_start = millis();
  // Start at initial duty guess for 1.4V; closed loop in tickCO() will refine
  setHeatDuty(64);  // ~25% duty ≈ reasonable starting point for 1.4V target
  engMsg("CO: measure phase — closed-loop targeting 1.4V heater");
}

void startHeatingPhase()
{
  co_phase = 1; co_phase_start = millis();
  setHeatDuty(255);  // Full duty = full 5V heater
  engMsg("CO: heat phase (duty=255 → 5V heater)");
}

bool coSensorPresent()
{
  // GPIO36 (VP) floats near 0 when nothing is connected.
  // With MQ-7 divider circuit, it reads well above noise floor.
  long sum = 0;
  for (int i = 0; i < 20; i++) { sum += analogRead(CO_ADC_PIN); delay(5); }
  return ((sum / 20) > 50);
}

float raw_to_CO_ppm(float adc_ema)
{
  if (adc_ema < 1.0f) return SENSOR_UNAVAILABLE;
  float adc_eq   = constrain(adc_ema * divider_scale, 1.0f, 4095.0f);
  float clean_eq = constrain(sensor_reading_clean_air * divider_scale, 1.0f, 4095.0f);
  sensor_base_resistance_kOhm =
    reference_resistor_kOhm * 4095.0f / clean_eq - reference_resistor_kOhm;
  if (sensor_reading_100_ppm_CO > 0.0f) {
    float c = constrain(sensor_reading_100_ppm_CO * divider_scale, 1.0f, 4095.0f);
    sensor_100ppm_CO_resistance_kOhm =
      reference_resistor_kOhm * 4095.0f / c - reference_resistor_kOhm;
  } else {
    sensor_100ppm_CO_resistance_kOhm = sensor_base_resistance_kOhm * 0.5f;
  }
  if (sensor_base_resistance_kOhm <= 0.0f || sensor_100ppm_CO_resistance_kOhm <= 0.0f)
    return SENSOR_UNAVAILABLE;
  float sensor_R = reference_resistor_kOhm * 4095.0f / adc_eq - reference_resistor_kOhm;
  if (sensor_R <= 0.0f) return 0.0f;
  float ppm = 100.0f * (expf(sensor_100ppm_CO_resistance_kOhm / sensor_R) - 1.648f);
  return (ppm < 0.0f) ? 0.0f : ppm;
}

void tickCO()
{
  unsigned long elapsed = millis() - co_phase_start;

  // Read A1 heater feedback (via divider, so multiply by scale to get actual V)
  float a1_adc_v = adcToVolts(averageAnalogRead(CO_A1_PIN));  // voltage at ADC pin
  float heater_v = a1_adc_v * divider_scale;                  // actual heater voltage
  lastCoHeaterV = heater_v;

  // Closed-loop duty adjustment toward target
  // Target is in ADC-pin volts (after divider).
  // Simple proportional: ±1 duty step per tick when outside tolerance band.
  float target = (co_phase == 1) ? CO_HEAT_TARGET_V : CO_MEAS_TARGET_V;
  float error  = target - a1_adc_v;
  if (fabsf(error) > CO_CLOSED_LOOP_TOL) {
    int new_duty = (int)co_duty + (error > 0 ? 1 : -1);
    new_duty = constrain(new_duty, 0, 255);
    setHeatDuty((byte)new_duty);
  }

  // Watchdog — phase stuck beyond CO_PHASE_MAX_MS
  if (elapsed > CO_PHASE_MAX_MS) {
    engMsgf("CO WATCHDOG: phase %d stuck >%lus heater=%.2fV",
            co_phase, CO_PHASE_MAX_MS/1000, heater_v);
    (co_phase == 1) ? startMeasurementPhase() : startHeatingPhase();
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      sd.co_fault = true; sd.status_flags |= STATUS_CO_FAULT;
      xSemaphoreGive(dataMutex);
    }
    return;
  }

  // Phase transitions
  if (co_phase == 1 && elapsed > 60000UL) {
    startMeasurementPhase();
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      sd.co_fault = false; sd.status_flags &= ~STATUS_CO_FAULT;
      xSemaphoreGive(dataMutex);
    }
    return;
  }
  if (co_phase == 0 && elapsed > 90000UL) {
    float ppm = raw_to_CO_ppm(sens_val);
    if (ppm >= 0.0f) last_CO_ppm = ppm;
    sens_val_last = sens_val;
    engMsgf("CO: cycle done ppm=%.1f raw=%.0f heater=%.2fV duty=%d",
            last_CO_ppm, sens_val, heater_v, co_duty);
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      sd.co_ppm = last_CO_ppm; sd.co_raw = sens_val; sd.co_phase = co_phase;
      sd.co_heater_v = heater_v;
      sd.co_fault = (ppm == SENSOR_UNAVAILABLE);
      if (ppm == SENSOR_UNAVAILABLE) sd.status_flags |= STATUS_CO_FAULT;
      else                           sd.status_flags &= ~STATUS_CO_FAULT;
      xSemaphoreGive(dataMutex);
    }
    startHeatingPhase();
    return;
  }

  // Continuous CO sense ADC read + exponential moving average (α=0.3)
  float v = (float)analogRead(CO_ADC_PIN);
  float maxADC = 4095.0f * divider_ratio;
  if (v >= 10.0f && v <= maxADC * 1.05f)
    sens_val = 0.7f * sens_val + 0.3f * v;

  // Update shared struct — brief mutex hold
  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    sd.co_raw = sens_val; sd.co_phase = co_phase;
    sd.co_heater_v = heater_v;
    xSemaphoreGive(dataMutex);
  }

  if (DEBUGON)
    DBG_PRINTF("CO phase=%d t=%lus ema=%.0f ppm=%.1f a1_v=%.3f heater_v=%.3f duty=%d\n",
                  co_phase, elapsed/1000, sens_val, last_CO_ppm, a1_adc_v, heater_v, co_duty);
}

// ============================================================================
// ─── I2C FAILURE ISOLATION / BUS RECOVERY — v3.9.23 ─────────────────────────
// This layer existed in v3.7 but was accidentally lost while the v3.9.x
// network diagnostics were merged. A mechanically intermittent I2C device can
// leave SDA low or stop ACKing; entering the full sensor-library transaction
// in that state can turn a small sensor fault into a multi-second Core-0 stall.
// Preflight + bounded Wire timeout + conservative 9-clock recovery keep that
// fault isolated from the WiFi/Blynk side of the firmware.
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define I2C_TIMEOUT_MS 50
#define I2C_RECOVERY_MIN_INTERVAL_MS 2000UL
#define ENS_I2C_REINIT_FAILS 2
#define BMI_I2C_REINIT_FAILS 3
unsigned long lastI2CRecovery = 0;
unsigned long lastI2CFaultMsg = 0;
volatile uint32_t i2cProbeFailCount = 0;
volatile uint32_t i2cBusRecoveryCount = 0;
// i2cLastSdaLevel/i2cLastSclLevel moved earlier in the file (before readENS())
// — see the v3.9.42 comment there. Not redeclared here.

// v3.9.32 I2C/IMU diagnostics. These are deliberately lightweight and
// rate-limited: they record the exact I2C stage that was slow/failing without
// changing the normal sensor scheduling or adding another blocking path.
volatile uint8_t i2cLastWireError = 0;
volatile uint32_t i2cDiagnosticCount = 0;
unsigned long lastI2CDiagnosticMsg = 0;
// I2C_DIAG_SLOW_MS is defined near the top of the file for Arduino
// auto-generated prototype compatibility; do not redeclare it here.

static void i2cCaptureLineState()
{
  i2cLastSdaLevel = (uint8_t)digitalRead(I2C_SDA_PIN);
  i2cLastSclLevel = (uint8_t)digitalRead(I2C_SCL_PIN);
}

bool i2cDevicePresent(uint8_t address)
{
  i2cCaptureLineState();
  uint32_t startUs = micros();
  Wire.beginTransmission(address);
  uint8_t err = Wire.endTransmission();
  uint32_t elapsedUs = micros() - startUs;
  i2cLastWireError = err;
  i2cCaptureLineState();

  if (err != 0) {
    ++i2cProbeFailCount;
    if ((elapsedUs / 1000UL) >= I2C_DIAG_SLOW_MS &&
        millis() - lastI2CDiagnosticMsg >= 1000UL) {
      lastI2CDiagnosticMsg = millis();
      DBG_PRINTF("[I2C DIAG] probe 0x%02X took %lums err=%u SDA=%d SCL=%d\n",
                 address, (unsigned long)(elapsedUs / 1000UL), err,
                 i2cLastSdaLevel, i2cLastSclLevel);
    }
    return false;
  }
  return true;
}

void i2cBusRecover()
{
  unsigned long now = millis();
  if (now - lastI2CRecovery < I2C_RECOVERY_MIN_INTERVAL_MS) return;
  lastI2CRecovery = now;

  // First detach the Arduino TwoWire peripheral so a previously aborted
  // transaction cannot leave its internal state attached to the bus.
  Wire.end();
  delayMicroseconds(20);

  // Release SDA and manually generate up to 9 SCL clocks. This is the standard
  // I2C slave-unlock sequence for a device that was interrupted mid-byte.
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);

  for (uint8_t i = 0; i < 9; ++i) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }

  // Generate an explicit STOP while both lines are released.
  pinMode(I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(5);

  // Reattach TwoWire and restore the bounded transaction timeout.
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  delayMicroseconds(20);
  i2cCaptureLineState();
  ++i2cBusRecoveryCount;

  DBG_PRINTF("[I2C] bus recovery attempted SDA=%d SCL=%d count=%lu\n",
             i2cLastSdaLevel, i2cLastSclLevel,
             (unsigned long)i2cBusRecoveryCount);

  if (i2cLastSdaLevel == LOW || i2cLastSclLevel == LOW) {
    DBG_PRINTF("[I2C] BUS STILL HELD LOW after recovery — external power/device fault likely\n");
  }
}
bool i2cSensorPresent(uint8_t address, const char* name)
{
  if (i2cDevicePresent(address)) return true;
  DBG_PRINTF("[I2C] %s (0x%02X) not responding SDA=%d SCL=%d\n",
             name, address, i2cLastSdaLevel, i2cLastSclLevel);
  sensorHealthMsg(name, "I2C device not responding", lastI2CFaultMsg);
  i2cBusRecover();
  return false;
}

// GY-BMI160 6-DOF IMU — minimal I2C register-level driver
// [SUPERSEDED v2.4] JY-901 (UART, pre-fused Roll/Pitch/Yaw) has been removed
// entirely. BMI160 is now the ONLY IMU — its raw gyro/accel feed both
// inertialNav() (EKF dead-reckoning) AND, via a complementary filter inside
// inertialNav() itself, the Roll/Pitch/Yaw/temp values sent to V8-V11.
// feeding V8-V11 exactly as before.
// ============================================================================

bool bmi160WriteReg(uint8_t reg, uint8_t val)
{
  if (!i2cDevicePresent(bmi160ActiveAddr)) return false;
  uint32_t startUs = micros();
  Wire.beginTransmission(bmi160ActiveAddr);
  Wire.write(reg);
  Wire.write(val);
  uint8_t err = Wire.endTransmission();
  uint32_t elapsedUs = micros() - startUs;
  i2cLastWireError = err;
  if (err != 0) perfI2cError();

  if ((elapsedUs / 1000UL) >= I2C_DIAG_SLOW_MS &&
      millis() - lastI2CDiagnosticMsg >= 1000UL) {
    lastI2CDiagnosticMsg = millis();
    DBG_PRINTF("[BMI160 DIAG] WRITE reg=0x%02X val=0x%02X addr=0x%02X took=%lums err=%u SDA=%d SCL=%d\n",
               reg, val, bmi160ActiveAddr, (unsigned long)(elapsedUs / 1000UL),
               err, i2cLastSdaLevel, i2cLastSclLevel);
  }
  return (err == 0);
}

bool bmi160ReadRegs(uint8_t reg, uint8_t* buf, uint8_t len)
{
  if (!i2cDevicePresent(bmi160ActiveAddr)) return false;

  uint32_t startUs = micros();
  Wire.beginTransmission(bmi160ActiveAddr);
  Wire.write(reg);
  uint8_t err = Wire.endTransmission(false);   // repeated start
  i2cLastWireError = err;
  if (err != 0) {
    perfI2cError();
    i2cCaptureLineState();
    DBG_PRINTF("[BMI160 DIAG] ADDR/REG reg=0x%02X addr=0x%02X endTx err=%u SDA=%d SCL=%d\n",
               reg, bmi160ActiveAddr, err, i2cLastSdaLevel, i2cLastSclLevel);
    return false;
  }

  uint8_t got = Wire.requestFrom((int)bmi160ActiveAddr, (int)len);
  if (got != len) {
    i2cLastWireError = 0;
    perfI2cError();
    i2cCaptureLineState();
    DBG_PRINTF("[BMI160 DIAG] READ reg=0x%02X addr=0x%02X requested=%u got=%u SDA=%d SCL=%d\n",
               reg, bmi160ActiveAddr, len, got, i2cLastSdaLevel, i2cLastSclLevel);
    return false;
  }

  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();

  uint32_t elapsedUs = micros() - startUs;
  if ((elapsedUs / 1000UL) >= I2C_DIAG_SLOW_MS &&
      millis() - lastI2CDiagnosticMsg >= 1000UL) {
    lastI2CDiagnosticMsg = millis();
    DBG_PRINTF("[BMI160 DIAG] READ reg=0x%02X len=%u addr=0x%02X took=%lums SDA=%d SCL=%d\n",
               reg, len, bmi160ActiveAddr, (unsigned long)(elapsedUs / 1000UL),
               i2cLastSdaLevel, i2cLastSclLevel);
  }
  return true;
}

bool bmi160ProbeAndSelectAddress()
{
  // The previous firmware used 0x69 and the IMU worked before moving to
  // Arduino-ESP32 2.0.17. Keep 0x69 as the first choice, but explicitly test
  // 0x68 as well so an address/SA0 issue cannot be mistaken for an I2C hang.
  const uint8_t candidates[2] = {0x69, 0x68};

  for (uint8_t i = 0; i < 2; ++i) {
    uint8_t addr = candidates[i];
    uint32_t startUs = micros();
    bool present = i2cDevicePresent(addr);
    uint32_t elapsedMs = (micros() - startUs) / 1000UL;

    DBG_PRINTF("[BMI160 DIAG] probe addr=0x%02X present=%d time=%lums err=%u SDA=%d SCL=%d\n",
               addr, present ? 1 : 0, (unsigned long)elapsedMs,
               i2cLastWireError, i2cLastSdaLevel, i2cLastSclLevel);

    if (!present) continue;

    uint8_t chipId = 0;
    startUs = micros();
    bool ok = bmi160ReadRegs(BMI160_REG_CHIPID, &chipId, 1);
    elapsedMs = (micros() - startUs) / 1000UL;

    DBG_PRINTF("[BMI160 DIAG] chipID addr=0x%02X ok=%d value=0x%02X time=%lums err=%u SDA=%d SCL=%d\n",
               addr, ok ? 1 : 0, chipId, (unsigned long)elapsedMs,
               i2cLastWireError, i2cLastSdaLevel, i2cLastSclLevel);

    if (ok && chipId == BMI160_CHIPID_EXPECTED) {
      bmi160ActiveAddr = addr;
      DBG_PRINTF("[BMI160 DIAG] SELECTED address 0x%02X (chip ID 0x%02X)\n",
                 bmi160ActiveAddr, chipId);
      return true;
    }
  }

  DBG_PRINTF("[BMI160 DIAG] NO VALID BMI160 at 0x69 or 0x68 — expected chip ID 0x%02X\n",
             BMI160_CHIPID_EXPECTED);
  return false;
}

bool initBMI160()
{
  uint8_t chipId = 0;

  uint32_t initStartUs = micros();
  if (!bmi160ProbeAndSelectAddress()) {
    engMsgf("BMI160: no valid chip ID at 0x69/0x68 (expected 0x%02X)",
            BMI160_CHIPID_EXPECTED);
    return false;
  }

  if (!bmi160ReadRegs(BMI160_REG_CHIPID, &chipId, 1) ||
      chipId != BMI160_CHIPID_EXPECTED) {
    engMsgf("BMI160: chip ID 0x%02X (expected 0x%02X) — check wiring/address",
            chipId, BMI160_CHIPID_EXPECTED);
    return false;
  }

  DBG_PRINTF("[BMI160 DIAG] init preamble completed in %lums at addr=0x%02X\n",
             (unsigned long)((micros() - initStartUs) / 1000UL), bmi160ActiveAddr);

  bmi160WriteReg(BMI160_REG_CMD, BMI160_CMD_SOFTRESET);
  delay(50);
  // ODR=100Hz (0x08) | bandwidth=normal (0x02<<4=0x20) = 0x28, for both acc & gyro
  bmi160WriteReg(BMI160_REG_ACC_CONF, 0x28);
  bmi160WriteReg(BMI160_REG_ACC_RANGE, 0x05);   // ±4g
  bmi160WriteReg(BMI160_REG_GYR_CONF, 0x28);
  bmi160WriteReg(BMI160_REG_GYR_RANGE, 0x02);   // ±500 dps
  bmi160WriteReg(BMI160_REG_CMD, BMI160_CMD_ACC_NORMAL);
  delay(50);
  bmi160WriteReg(BMI160_REG_CMD, BMI160_CMD_GYR_NORMAL);
  delay(100);
  engMsgf("BMI160: init OK (±4g, ±500dps, 100Hz, I2C 0x%02X)", bmi160ActiveAddr);
  bmi_i2c_fail_streak = 0;
  return true;
}

// Returns physical units: gx/gy/gz in dps, ax/ay/az in g.
bool bmi160ReadRaw(float& gx, float& gy, float& gz, float& ax, float& ay, float& az)
{
  uint32_t perfBmi160RawStartUs = micros();
  perfI2cBegin(3, 1);
  uint8_t buf[12];
  if (!bmi160ReadRegs(BMI160_REG_DATA, buf, 12)) {
    perfI2cError();
    if (bmi_i2c_fail_streak < 255) bmi_i2c_fail_streak++;
    if (bmi_i2c_fail_streak >= BMI_I2C_REINIT_FAILS) {
      bmi160Ready = false;
      DBG_PRINTF("[I2C RECOVERY] BMI160 marked not-ready after %u consecutive failed raw reads — reinitializing\n",
                 (unsigned)bmi_i2c_fail_streak);
      i2cBusRecover();
    }
    perfRecordMax(perfMaxBmi160Ms,
                  (uint32_t)((micros() - perfBmi160RawStartUs) / 1000UL));
    return false;
  }
  bmi_i2c_fail_streak = 0;
  int16_t rgx = (int16_t)((buf[1]<<8)|buf[0]);
  int16_t rgy = (int16_t)((buf[3]<<8)|buf[2]);
  int16_t rgz = (int16_t)((buf[5]<<8)|buf[4]);
  int16_t rax = (int16_t)((buf[7]<<8)|buf[6]);
  int16_t ray = (int16_t)((buf[9]<<8)|buf[8]);
  int16_t raz = (int16_t)((buf[11]<<8)|buf[10]);
  gx = rgx / 32768.0f * BMI160_GYR_RANGE_DPS;
  gy = rgy / 32768.0f * BMI160_GYR_RANGE_DPS;
  gz = rgz / 32768.0f * BMI160_GYR_RANGE_DPS;
  ax = rax / 32768.0f * BMI160_ACC_RANGE_G;
  ay = ray / 32768.0f * BMI160_ACC_RANGE_G;
  az = raz / 32768.0f * BMI160_ACC_RANGE_G;

  if (DEBUGON) {
    static unsigned long lastGPSDebug = 0;
    if (millis() - lastGPSDebug >= 5000) {
      lastGPSDebug = millis();
      DBG_PRINTF("[IMU DEBUG] gx=%.1f gy=%.1f gz=%.1f | ax=%.1f ay=%.1f az=%.1f \n",
                      gx,
                      gy,
                      gz,
                      ax,
                      ay,
                      az);
    }
  }

  perfRecordMax(perfMaxBmi160Ms,
                (uint32_t)((micros() - perfBmi160RawStartUs) / 1000UL));
  return true;
}

// ============================================================================
// INERTIAL NAVIGATION — GPS + BMI160 4-state EKF (v2.3)
// See the v2.3 CHANGES header comment block at the top of this file for the
// full design rationale (why velocity isn't double-integrated from the
// accelerometer, why heading uses gyro dead-reckoning + GPS-course
// correction only above INAV_MIN_COURSE_SPEED_MPS, and why gyro bias is
// calibrated via ZUPT instead of being a filter state).
// ============================================================================

float inavWrapAngle(float a)
{
  while (a >  (float)M_PI) a -= 2.0f*(float)M_PI;
  while (a < -(float)M_PI) a += 2.0f*(float)M_PI;
  return a;
}

// General 4x4 matrix inverse via Gauss-Jordan with partial pivoting.
// Only used by the "full" GPS update (position+speed+heading, H=Identity),
// which fires at most a few times per second — cost is negligible.
bool mat4Inverse(const float M[4][4], float Inv[4][4])
{
  float A[4][8];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) A[i][j] = M[i][j];
    for (int j = 0; j < 4; j++) A[i][4+j] = (i==j) ? 1.0f : 0.0f;
  }
  for (int col = 0; col < 4; col++) {
    int piv = col;
    float maxAbs = fabsf(A[col][col]);
    for (int r = col+1; r < 4; r++) {
      if (fabsf(A[r][col]) > maxAbs) { maxAbs = fabsf(A[r][col]); piv = r; }
    }
    if (maxAbs < 1e-9f) return false;   // singular — caller should skip this update
    if (piv != col) {
      for (int k = 0; k < 8; k++) { float tmp=A[col][k]; A[col][k]=A[piv][k]; A[piv][k]=tmp; }
    }
    float d = A[col][col];
    for (int k = 0; k < 8; k++) A[col][k] /= d;
    for (int r = 0; r < 4; r++) {
      if (r == col) continue;
      float f = A[r][col];
      if (f == 0.0f) continue;
      for (int k = 0; k < 8; k++) A[r][k] -= f*A[col][k];
    }
  }
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      Inv[i][j] = A[i][4+j];
  return true;
}

// Prediction step — nonlinear unicycle model, linearised via Jacobian F.
// dt in seconds. gyroZ_dps is the RAW BMI160 gyro Z reading; bias is
// subtracted here using the ZUPT-calibrated inavGyroBiasDps.
void inavPredict(float dt, float gyroZ_dps)
{
  float yawRate = (gyroZ_dps - inavGyroBiasDps) * DEG_TO_RAD;  // rad/s
  float psi = inavX[3];
  float v   = inavX[2];
  float s = sinf(psi), c = cosf(psi);

  inavX[0] += v * s * dt;
  inavX[1] += v * c * dt;
  inavX[3]  = inavWrapAngle(psi + yawRate * dt);
  // v (inavX[2]) held constant here — corrected only by GPS or ZUPT.

  float F[4][4] = {
    {1, 0,  s*dt,   v*c*dt},
    {0, 1,  c*dt,  -v*s*dt},
    {0, 0,  1,      0     },
    {0, 0,  0,      1     }
  };

  float FP[4][4];
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) {
    float acc=0; for (int k=0;k<4;k++) acc += F[i][k]*inavP[k][j];
    FP[i][j]=acc;
  }
  float FPFt[4][4];
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) {
    float acc=0; for (int k=0;k<4;k++) acc += FP[i][k]*F[j][k];  // F^T[k][j]=F[j][k]
    FPFt[i][j]=acc;
  }
  static const float Q[4] = {INAV_Q_POS, INAV_Q_POS, INAV_Q_SPEED, INAV_Q_HEADING};
  for (int i=0;i<4;i++) for (int j=0;j<4;j++)
    inavP[i][j] = FPFt[i][j] + ((i==j) ? Q[i] : 0.0f);
}

// GPS update — position only (H = [[1,0,0,0],[0,1,0,0]]). Hand-expanded
// 2-row special case instead of a generic H matrix — cheaper and clearer.
void inavKalmanUpdatePos(float zE, float zN, float rPos)
{
  float yE = zE - inavX[0];
  float yN = zN - inavX[1];
  float S00 = inavP[0][0] + rPos, S01 = inavP[0][1];
  float S10 = inavP[1][0],        S11 = inavP[1][1] + rPos;
  float det = S00*S11 - S01*S10;
  if (fabsf(det) < 1e-9f) return;   // singular — skip this update
  float invDet = 1.0f/det;
  float Si00 =  S11*invDet, Si01 = -S01*invDet;
  float Si10 = -S10*invDet, Si11 =  S00*invDet;

  float K[4][2];
  for (int i=0;i<4;i++) {
    float PHt0 = inavP[i][0], PHt1 = inavP[i][1];
    K[i][0] = PHt0*Si00 + PHt1*Si10;
    K[i][1] = PHt0*Si01 + PHt1*Si11;
  }
  for (int i=0;i<4;i++) inavX[i] += K[i][0]*yE + K[i][1]*yN;
  inavX[3] = inavWrapAngle(inavX[3]);

  float HP0[4], HP1[4];
  for (int j=0;j<4;j++) { HP0[j]=inavP[0][j]; HP1[j]=inavP[1][j]; }
  for (int i=0;i<4;i++) for (int j=0;j<4;j++)
    inavP[i][j] -= K[i][0]*HP0[j] + K[i][1]*HP1[j];
}

// GPS update — full observation (H = Identity4), used only when GPS speed
// and course are both valid AND speed exceeds INAV_MIN_COURSE_SPEED_MPS.
void inavKalmanUpdateFull(float zE, float zN, float zSpeed, float zHeadingRad,
                           float rPos, float rSpeed, float rHeading)
{
  float y[4] = { zE - inavX[0], zN - inavX[1], zSpeed - inavX[2],
                 inavWrapAngle(zHeadingRad - inavX[3]) };
  float S[4][4];
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) S[i][j] = inavP[i][j];
  S[0][0]+=rPos; S[1][1]+=rPos; S[2][2]+=rSpeed; S[3][3]+=rHeading;

  float Sinv[4][4];
  if (!mat4Inverse(S, Sinv)) return;   // singular — skip this update

  float K[4][4];
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) {
    float acc=0; for (int k=0;k<4;k++) acc += inavP[i][k]*Sinv[k][j];
    K[i][j]=acc;
  }
  for (int i=0;i<4;i++) {
    float dx=0; for (int j=0;j<4;j++) dx += K[i][j]*y[j];
    inavX[i] += dx;
  }
  inavX[3] = inavWrapAngle(inavX[3]);

  float KP[4][4];
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) {
    float acc=0; for (int k=0;k<4;k++) acc += K[i][k]*inavP[k][j];
    KP[i][j]=acc;
  }
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) inavP[i][j] -= KP[i][j];
}

// Zero-velocity pseudo-measurement — 1-D Kalman update pulling state[2]
// (speed) toward zero. Factored out so both inavZUPT() (below) and the
// IMU-variance-confirmed-stationary path in inertialNav() can apply the same
// correction without duplicating the Kalman math.
void inavApplyZeroVelocity()
{
  float y = 0.0f - inavX[2];
  float S = inavP[2][2] + INAV_ZUPT_R_V;
  if (S <= 1e-9f) return;
  float K[4];
  for (int i=0;i<4;i++) K[i] = inavP[i][2]/S;
  for (int i=0;i<4;i++) inavX[i] += K[i]*y;
  float P2row[4]; for (int j=0;j<4;j++) P2row[j]=inavP[2][j];
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) inavP[i][j] -= K[i]*P2row[j];
}

// Zero-velocity update (ZUPT) — the standard robust technique for keeping a
// dead-reckoning filter from drifting while stationary, and for calibrating
// gyro bias without needing it to be a filter state (see header rationale).
// Reacts to a single instantaneous sample being close to "at rest".
void inavZUPT(float ax_g, float ay_g, float az_g, float gyroZ_dps)
{
  float accelMag = sqrtf(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
  bool stationary = (fabsf(accelMag - 1.0f) < INAV_ZUPT_ACCEL_TOL_G) &&
                     (fabsf(gyroZ_dps) < INAV_ZUPT_GYRO_TOL_DPS);
  unsigned long now = millis();
  if (!stationary) { zuptStartMillis = 0; return; }
  if (zuptStartMillis == 0) { zuptStartMillis = now; return; }
  if (now - zuptStartMillis < INAV_ZUPT_DURATION_MS) return;

  // Gyro bias: slow EMA toward the current (true-rate-is-zero) reading.
  inavGyroBiasDps = 0.98f*inavGyroBiasDps + 0.02f*gyroZ_dps;

  inavApplyZeroVelocity();
}

// Statistical (variance-based) stillness detector — complements ZUPT's
// instantaneous-threshold check above. A single accel/gyro sample near "at
// rest" can still coincide with genuine slow motion, and conversely a noisy
// single sample can look like motion while the device is actually still.
// Tracking the rolling VARIANCE of accel- and gyro-magnitude over a sustained
// window is a much more reliable "is this actually moving, or just sensor
// noise?" test than any one-shot threshold: real motion keeps the variance
// elevated, while noise around a fixed true value does not sustain it.
//
// This feeds imuConfirmedStationary, which inertialNav() uses to decide
// whether a small nonzero GPS-reported speed (commonly 0.3-1.0 m/s on cheap
// modules like the ATGM336H, from multipath/doppler jitter even at a full
// stop) should be trusted as real motion or treated as GPS speed noise.
void imuVarianceCheck(float ax_g, float ay_g, float az_g,
                       float gx_dps, float gy_dps, float gz_dps)
{
  float accelMag = sqrtf(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
  float gyroMag  = sqrtf(gx_dps*gx_dps + gy_dps*gy_dps + gz_dps*gz_dps);

  if (!imuVarEmaInited) {
    imuAccelMagEma = accelMag; imuGyroMagEma = gyroMag;
    imuAccelVarEma = 0.0f;     imuGyroVarEma  = 0.0f;
    imuVarEmaInited = true;
  } else {
    float da = accelMag - imuAccelMagEma;
    float dg = gyroMag  - imuGyroMagEma;
    imuAccelMagEma += INAV_IMU_VAR_ALPHA * da;
    imuGyroMagEma  += INAV_IMU_VAR_ALPHA * dg;
    // EMA of squared deviation from the EMA mean approximates rolling variance.
    imuAccelVarEma += INAV_IMU_VAR_ALPHA * (da*da - imuAccelVarEma);
    imuGyroVarEma  += INAV_IMU_VAR_ALPHA * (dg*dg - imuGyroVarEma);
  }

  bool lowVariance = (imuAccelVarEma < INAV_IMU_ACCEL_VAR_TOL_G2) &&
                      (imuGyroVarEma  < INAV_IMU_GYRO_VAR_TOL_DPS2);

  unsigned long now = millis();
  if (!lowVariance) {
    imuStillStartMillis = 0;
    imuConfirmedStationary = false;
    return;
  }
  if (imuStillStartMillis == 0) { imuStillStartMillis = now; imuConfirmedStationary = false; return; }
  imuConfirmedStationary = (now - imuStillStartMillis >= INAV_IMU_STILL_DURATION_MS);
}

// Master entry point — called once per sensorTask loop iteration. Internally
// rate-limits its own prediction step to inav_update_hz; GPS updates run
// whenever TinyGPS++ reports a fresh location this cycle (no rate limiting
// needed there — GPS naturally updates at its own, much lower, rate).
void inertialNav()
{
  uint32_t perfInavStartUs = micros();

  static bool          originSet            = false;
  static double        lat0 = 0, lon0 = 0;
  static float         cosLat0              = 1.0f;
  static int           lastInavState        = -1;
  static unsigned long lastGoodFixMillis    = 0;
  static unsigned long gpsFixIntervalMsLoc  = 1000;  // adaptive nominal GPS interval
  static unsigned long lastPredictMillis    = 0;
  static unsigned long lastBmiRetryMillis   = 0;
  static bool          firstBmiAttempt      = true;   // bypass the 10s gate on the very first call

  if (!bmi160Ready) {
    if (firstBmiAttempt || millis() - lastBmiRetryMillis > 10000) {
      firstBmiAttempt = false;
      lastBmiRetryMillis = millis();
      bmi160Ready = initBMI160();
    }
    if (!bmi160Ready) perfRecordMax(perfMaxI2cPathMs,
               (uint32_t)((micros() - perfInavStartUs) / 1000UL));
 return;   // device fully absent — nothing to do this cycle
  }

  float gx=0,gy=0,gz=0,ax=0,ay=0,az=0;
  bool bmiOk = bmi160ReadRaw(gx,gy,gz,ax,ay,az);
  if (bmiOk) lastBmiOkMillis = millis();
  // Unlike a hard I2C absence, a single failed read no longer aborts the whole
  // cycle — GPS/EKF processing below still runs (gz=0 is a safe one-cycle
  // fallback for the predict step). "Stuck" means sustained failure.
  bool imuStuck = (lastBmiOkMillis > 0 && millis() - lastBmiOkMillis > IMU_TIMEOUT_MS);
  // Don't let a stale "confirmed stationary" verdict (from before the IMU
  // stopped producing good reads) keep suppressing GPS speed corrections.
  if (imuStuck) imuConfirmedStationary = false;

  if (bmiOk) {
    inavZUPT(ax,ay,az,gz);
    imuVarianceCheck(ax,ay,az,gx,gy,gz);

    // ── Roll/Pitch complementary filter (v2.4, replaces JY-901 fusion) ──────
    // Gravity-vector accel angle blended with gyro-integrated angle at 98/2.
    // Gravity gives an absolute, non-drifting reference for these two axes,
    // so a simple complementary filter (not a full AHRS) is sufficient here.
    unsigned long nowFusion = millis();
    float dtFusion = (lastFusionMillis == 0) ? 0.0f
                    : constrain((nowFusion - lastFusionMillis) / 1000.0f, 0.0f, 0.5f);
    lastFusionMillis = nowFusion;

    float rollAcc  = atan2f(ay, az) * RAD_TO_DEG;
    float pitchAcc = atan2f(-ax, sqrtf(ay*ay + az*az)) * RAD_TO_DEG;
    const float ALPHA = 0.98f;
    angle[0] = ALPHA * (angle[0] + gx*dtFusion) + (1.0f-ALPHA) * rollAcc;   // Roll
    angle[1] = ALPHA * (angle[1] + gy*dtFusion) + (1.0f-ALPHA) * pitchAcc;  // Pitch
    // angle[2] (Yaw) is set further below, from the EKF heading state —
    // BMI160 has no magnetometer, so free-integrating yaw here would drift
    // unboundedly; the EKF heading is already GPS-corrected, so we reuse it.

    // BMI160 die temperature (registers 0x20/0x21) — informational, feeds V11
    uint8_t tbuf[2];
    if (bmi160ReadRegs(BMI160_REG_TEMP, tbuf, 2)) {
      int16_t rawT = (int16_t)((tbuf[1]<<8) | tbuf[0]);
      imuT = (rawT == (int16_t)0x8000) ? SENSOR_UNAVAILABLE : (23.0f + rawT/512.0f);
    }
  }

  // v3.5: feedGPS/raw-GPS processing may already have read lat()/lng(),
  // which clears TinyGPS++'s location.isUpdated() flag. Use the snapshot
  // captured immediately after feedGPS() so INAV never misses a fresh fix.
  bool newFix = gpsLocationUpdatedThisCycle;
  int state;

  if (newFix && gps.location.isValid()) {
    double glat = gps.location.lat();
    double glon = gps.location.lng();

    if (!originSet) {
      lat0 = glat; lon0 = glon; cosLat0 = cosf((float)lat0 * DEG_TO_RAD);
      inavX[0]=0; inavX[1]=0; inavX[2]=0; inavX[3]=0;
      memset(inavP, 0, sizeof(inavP));
      inavP[0][0]=inavP[1][1]=100.0f;      // ~10m initial position uncertainty
      inavP[2][2]=4.0f;                     // ~2 m/s initial speed uncertainty
      inavP[3][3]=(float)(M_PI*M_PI);       // heading fully unknown initially
      originSet = true;
      engMsg("INAV: origin set from first GPS fix");
    }

    if (lastGoodFixMillis > 0) {
      unsigned long dtFix = millis() - lastGoodFixMillis;
      if (dtFix > 50 && dtFix < 10000)
        gpsFixIntervalMsLoc = (unsigned long)(0.7f*gpsFixIntervalMsLoc + 0.3f*dtFix);
    }
    lastGoodFixMillis = millis();

    float zE = (float)((glon - lon0) * DEG_TO_RAD * cosLat0 * EARTH_RADIUS_M);
    float zN = (float)((glat - lat0) * DEG_TO_RAD * EARTH_RADIUS_M);

    bool haveSpeedCourse = gps.speed.isValid() && gps.course.isValid();
    float gpsSpeedMps = haveSpeedCourse ? (float)gps.speed.mps() : 0.0f;

    // imuConfirmedStationary distrusts a nonzero GPS speed/course reading
    // when the IMU's variance-based check confirms the device isn't actually
    // moving — a raised GPS speed here is then GPS noise, not real motion.
    if (haveSpeedCourse && gpsSpeedMps > INAV_MIN_COURSE_SPEED_MPS &&
        !imuConfirmedStationary) {
      float zHeading = (float)gps.course.deg() * DEG_TO_RAD;
      inavKalmanUpdateFull(zE, zN, gpsSpeedMps, zHeading,
                            INAV_R_POS, INAV_R_SPEED, INAV_R_HEADING);
    } else {
      inavKalmanUpdatePos(zE, zN, INAV_R_POS);
      // IMU statistically confirms stillness — actively correct the speed
      // state toward zero instead of leaving it pulled up by GPS noise.
      if (imuConfirmedStationary) inavApplyZeroVelocity();
    }
    state = INAV_STATE_GPS_FIX;
  }
  else if (!originSet) {
    state = INAV_STATE_NO_FIX_YET;
  }
  else {
    unsigned long sinceFix = millis() - lastGoodFixMillis;
    unsigned long missedEq = sinceFix / gpsFixIntervalMsLoc;
    unsigned long maxLossMs = (unsigned long)inav_max_loss_minutes * 60000UL;
    if      (sinceFix >= maxLossMs)                    state = INAV_STATE_LOST;
    else if ((int)missedEq >= inav_stale_after_misses) state = INAV_STATE_IMU_STALE;
    else                                                state = INAV_STATE_IMU_RECENT;
  }

  // Prediction — rate-limited to the user-configured inav_update_hz. Frozen
  // entirely once LOST, exactly as requested: no further advancement of the
  // dead-reckoned position after the max-loss timeout.
  if (originSet && state != INAV_STATE_LOST) {
    unsigned long now = millis();
    unsigned long periodMs = (unsigned long)(1000.0f / max(1.0f, inav_update_hz));
    if (lastPredictMillis == 0) lastPredictMillis = now;
    if (now - lastPredictMillis >= periodMs) {
      float dt = (now - lastPredictMillis) / 1000.0f;
      inavPredict(dt, gz);
      lastPredictMillis = now;
    }
  }

  if (state != lastInavState) {
    switch (state) {
      case INAV_STATE_NO_FIX_YET: engMsg("INAV: waiting for first GPS fix"); break;
      case INAV_STATE_GPS_FIX:    engMsg("INAV: position acquired by GPS"); break;
      case INAV_STATE_IMU_RECENT: engMsg("INAV: GPS gap — interpolating from recent GPS+IMU"); break;
      case INAV_STATE_IMU_STALE:  engMsgf("INAV: GPS lost >=%d fixes — interpolating (stale baseline)",
                                           inav_stale_after_misses); break;
      case INAV_STATE_LOST:       engMsgf("INAV: GPS lost >%d min — interpolation stopped, holding position",
                                           inav_max_loss_minutes); break;
    }
    lastInavState = state;
  }

  double outLat = lat0, outLon = lon0;
  float  outAlt = SENSOR_UNAVAILABLE, outSpeed = 0, outHeadingDeg = 0;
  if (originSet) {
    outLat = lat0 + (inavX[1] / EARTH_RADIUS_M) * RAD_TO_DEG;
    outLon = lon0 + (inavX[0] / (EARTH_RADIUS_M * cosLat0)) * RAD_TO_DEG;
    outSpeed = inavX[2];
    outHeadingDeg = inavX[3] * RAD_TO_DEG;
    if (outHeadingDeg < 0) outHeadingDeg += 360.0f;
    angle[2] = outHeadingDeg;   // Yaw for V10 mirrors the EKF heading — no separate drift source
    if (gps.altitude.isValid()) inavLastAlt = (float)gps.altitude.meters();
    outAlt = inavLastAlt;   // held from last valid GPS fix — no IMU altitude dead-reckoning
  }

  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    // sd.pps_locked is NOT written here anymore — it's updated unconditionally
    // in sensorTask's main mutex block, since PPS is independent of BMI160
    // and this function returns early whenever BMI160 isn't ready.
    sd.inav_state      = state;
    sd.inav_lat        = outLat;
    sd.inav_lng        = outLon;
    sd.inav_alt        = outAlt;
    sd.inav_speed_mps  = outSpeed;
    sd.inav_heading_deg= outHeadingDeg;
    // v2.4: BMI160 also feeds V8-V11 (Roll/Pitch/Yaw/temp), replacing JY-901.
    if (bmiOk && !imuStuck) {
      sd.angle[0] = angle[0]; sd.angle[1] = angle[1]; sd.angle[2] = angle[2];
      sd.imu_temp = imuT;
      sd.imu_ok = true;
      sd.status_flags |= STATUS_IMU_OK;
      sd.status_flags &= ~STATUS_IMU_STUCK;
    }
    if (imuStuck) {
      sd.angle[0]=sd.angle[1]=sd.angle[2]=sd.imu_temp=SENSOR_UNAVAILABLE;
      sd.imu_ok = false;
      sd.status_flags &= ~STATUS_IMU_OK;
      sd.status_flags |= STATUS_IMU_STUCK;
    }
    xSemaphoreGive(dataMutex);
  }
  if (imuStuck) engMsgf("IMU STUCK: BMI160 no good read for %lus", (millis()-lastBmiOkMillis)/1000);
  perfRecordMax(perfMaxI2cPathMs,
                (uint32_t)((micros() - perfInavStartUs) / 1000UL));
}

// ============================================================================
// SENSOR TASK — Core 0 (pro_cpu)
// All blocking sensor I/O lives here, away from Blynk on Core 1.
// Uses vTaskDelay for all waits so FreeRTOS tick ISR is never starved.
// NOTE: ADC is NOT reconfigured here — it was already configured globally
// in setup() BEFORE I2S init. Reconfiguring ADC after I2S install causes
// the "ADC: CONFLICT driver_ng" error.
// v2.2: this ordering constraint applied to the legacy I2S driver. Since
// INMP441 now uses <driver/i2s_std.h> (see initINMP441()), the constraint
// no longer applies — analogRead() calls in this task cannot collide with
// I2S regardless of when initINMP441() was called in setup(). The original
// ordering is kept anyway as good practice, not because it's still required.
// ============================================================================

void sensorTask(void* pvParam)
{
  while (!setupDone) vTaskDelay(pdMS_TO_TICKS(10));

  // Subscribe the sensor task to the ESP task watchdog. The task feeds it only
  // after a complete sensor cycle, so a genuinely stuck sensor/I2C operation
  // can no longer leave the station silently wedged for an unlimited time.
  // The subscription/feed API itself is unchanged in ESP-IDF 5.x.
  esp_err_t wdtResult = esp_task_wdt_add(NULL);
  if (wdtResult != ESP_OK && wdtResult != ESP_ERR_INVALID_STATE) {
    Serial.printf("[WATCHDOG] sensorTask registration failed: %d\n", (int)wdtResult);
  }

  // ADC config already done in setup() — do NOT call analogReadResolution()
  // or analogSetAttenuation() here. That would trigger the driver conflict.

  while (true)
  {
    sensorTaskState = SENSOR_STATE_RUN;
    uint32_t perfSensorCycleStartUs = micros();

    buzzerService();
    unsigned long loopStart = millis();

    // ── GPS PPS LED — keep the ESP-32 board D2 LED on for exactly 250ms ───────
    // Historical implementation note retained from v2.6:
    // The PPS ISR turns the LED on immediately; this task turns it off after
    // the requested 0.25 second pulse. PPS timing itself remains ISR-driven.
    // In v2.7 the ISR no longer drives the LED directly; it only records the
    // event, and this task performs both the ON and OFF operations.
    // The PPS ISR only records the event. This task performs the actual LED
    // operation, so the LED now also proves that the normal sensor application
    // is running rather than merely proving that the interrupt still fires.
    // A counter is used instead of a boolean so closely spaced/queued events
    // cannot be silently lost; normal GPS PPS is one event per second.
    // ── GPS PPS LED ───────────────────────────────────────────────────────────
    // v3.6: LED timing is no longer serviced by sensorTask. A dedicated PPS LED
    // task is woken by the GPIO5 PPS interrupt and generates the exact 250ms
    // pulse. This prevents slow sensor/I2C processing from stretching the pulse.
    // The LED is strictly event-driven: it is ON only for the fixed 250ms PPS
    // indication period, and is never held ON merely because PPS remains locked.
    // PPS lock state is deliberately NOT used here: every physical PPS event
    // produces one LED pulse, while loss of PPS naturally leaves the LED OFF.

    // ── UV (ML8511 3.3V ratiometric, direct — no divider) ───────────────────
    int uvRaw = averageAnalogRead(UV_OUT_PIN);
    int uvRef = averageAnalogRead(UV_REF_PIN);
    float uvi = SENSOR_UNAVAILABLE;
    if (uvRef > 50) {
      float outV = (3.3f / (float)uvRef) * (float)uvRaw;
      uvi = constrain(12.49f*(outV+0.03f)-12.49f+0.3f, 0.0f, 20.0f);
    }

    // ── Dust (GP2Y1010 5V, 10k+10k divider) ─────────────────────────────────
    // GPIO18 drives IR LED at 3.3V — safe direct connect to sensor ILED pin
    digitalWrite(dustLED, LOW);
    delayMicroseconds(280);
    int voMeas = analogRead(DUST_ADC_PIN);
    delayMicroseconds(40);
    digitalWrite(dustLED, HIGH);
    float dustDens = max(0.0f, 0.17f * adcToSensorVoltage(voMeas) - 0.1f);

    // ── Additive sensor-health diagnostics ────────────────────────────────────
    // Persistent rail/no-data conditions are reported, but the corresponding
    // sensor value remains SENSOR_UNAVAILABLE and all other sensors continue.
    // A single bad sample is deliberately ignored to avoid false alarms.
    if (!inmpLastReadHadData) {
      if (inmpFaultCount < SENSOR_HEALTH_FAIL_LIMIT) inmpFaultCount++;
    } else {
      if (inmpFaultReported) engMsg("INMP441: data recovered");
      inmpFaultCount = 0;
      inmpFaultReported = false;
    }
    if (inmpFaultCount >= SENSOR_HEALTH_FAIL_LIMIT) {
      inmpFaultReported = true;
      sensorHealthMsg("INMP441", "no I2S samples", lastInmpHealthMsg);
    }

    bool uvInvalid = (uvRef <= 50);
    if (uvInvalid) {
      if (uvFaultCount < SENSOR_HEALTH_FAIL_LIMIT) uvFaultCount++;
    } else {
      if (uvFaultReported) engMsg("UV: sensor data recovered");
      uvFaultCount = 0;
      uvFaultReported = false;
    }
    if (uvFaultCount >= SENSOR_HEALTH_FAIL_LIMIT) {
      uvFaultReported = true;
      sensorHealthMsg("UV", "invalid reference signal", lastUvHealthMsg);
    }

    bool dustRailFault = (voMeas <= 2 || voMeas >= 4093);
    if (dustRailFault) {
      if (dustFaultCount < SENSOR_HEALTH_FAIL_LIMIT) dustFaultCount++;
    } else {
      if (dustFaultReported) engMsg("Dust: ADC data recovered");
      dustFaultCount = 0;
      dustFaultReported = false;
    }
    if (dustFaultCount >= SENSOR_HEALTH_FAIL_LIMIT) {
      dustFaultReported = true;
      sensorHealthMsg("Dust", "ADC input at rail", lastDustHealthMsg);
      dustDens = SENSOR_UNAVAILABLE;
    }

    // ── ENS160 + AHT2x (I2C, ScioSense library) ─────────────────────────────
    float tvoc=SENSOR_UNAVAILABLE, eco2=SENSOR_UNAVAILABLE, aqi=SENSOR_UNAVAILABLE;
    float t=temp_prev, h=hum_prev;
    bool ensOK = false;
    bool ensFaulted = (ens_fail_count >= ENS_MAX_FAILS);
    if (!ensFaulted || (millis()-lastENSattempt > ENS_RETRY_MS)) {
      lastENSattempt = millis();
      if (!ensReady) {
        // Attempt (re)init — retried from sensorTask in case board was absent at boot
        ensReady = initENS();
      }
      if (ensReady) {
        ensOK = readENS(tvoc, eco2, aqi, t, h);
        if (ensOK) {
          temp_prev=t; hum_prev=h;
          ens_fail_count=0;
          ens_i2c_fail_streak=0;
        } else {
          ens_fail_count++;
          t=temp_prev; h=hum_prev;
          if (ens_i2c_fail_streak < 255) ens_i2c_fail_streak++;
          // A failed preflight/read means the physical device or I2C bus may
          // have disappeared. Do not keep a stale "ready" library state.
          if (ens_i2c_fail_streak >= ENS_I2C_REINIT_FAILS) {
            ensReady = false;
            DBG_PRINTF("[I2C RECOVERY] ENS160/AHT2x marked not-ready after %u consecutive failed cycles — reinitializing\n",
                       (unsigned)ens_i2c_fail_streak);
            i2cBusRecover();
          }
        }
      } else {
        ens_fail_count++;
      }
      if (ens_fail_count == ENS_MAX_FAILS)
        engMsgf("ENS FAULT: %d failures — retrying every %ds", ENS_MAX_FAILS, ENS_RETRY_MS/1000);
    }
    if (ensFaulted && !ensOK) { t=SENSOR_UNAVAILABLE; h=SENSOR_UNAVAILABLE; }

    // ── INMP441 I2S mic ───────────────────────────────────────────────────────
    float soundDb = INMPsensorThere ? readINMP441_dB() : SENSOR_UNAVAILABLE;

    // ── CO state machine ─────────────────────────────────────────────────────
    if (COsensorThere) tickCO();

    // ── GPS (ATGM336H NMEA, 9600 baud) ───────────────────────────────────────
    feedGPS();
    // v3.5: Snapshot this BEFORE gps.location.lat()/lng() are read below.
    // TinyGPS++ clears location.isUpdated() when lat()/lng() are accessed,
    // and INAV needs to know that this cycle contains a fresh GPS position.
    gpsLocationUpdatedThisCycle = gps.location.isUpdated();
    SatGPS = (float)gps.satellites.value();
    HDOP   = (SatGPS >= 1) ? gps.hdop.value()/100.0f : 99.9f;
    bool gpsFix = (gps.location.isValid() &&
                   gps.location.age() < GPS_TIMEOUT_MS && SatGPS >= 4);
    double lat=0, lng=0;
    if (gpsFix) {
      lat=gps.location.lat(); lng=gps.location.lng();
      lastGPSdata=millis(); prevZeroVal=false;
    } else {
      if (!prevZeroVal) {
        lat=gps.location.lat()+0.0001; lng=gps.location.lng()+0.0001;
        prevZeroVal=true;
        engMsgf("GPS: fix lost (sats=%.0f age=%lums)", SatGPS, gps.location.age());
      } else { lat=0; lng=0; }
      if (millis()-lastGPSbeep > BUZZER_GPS_INTERVAL) {
        lastGPSbeep=millis(); buzzerTone(12000, 90);
      }
    }
    if (lastGPSdata>0 && millis()-lastGPSdata>GPS_TIMEOUT_MS)
      engMsgf("GPS FAULT: no data >%ds", GPS_TIMEOUT_MS/1000);

    // v2.5: computed here (Core 0, sensorTask) where `gps` is safely owned —
    // never called from loop()/Core 1. Cached to sd.gps_unix_time below.
    long gpsUnixT = gpsUnixTime();

    // ── Inertial navigation — GPS + BMI160 EKF (v2.4) ────────────────────────
    // BMI160 is now the ONLY IMU. This one call handles everything: EKF
    // dead-reckoning, PPS/lat/lng/speed/heading, AND (via the complementary
    // filter inside inertialNav()) Roll/Pitch/Yaw/temp for sd.angle[]/
    // sd.imu_temp — the job JY-901's readIMU() used to do, now gone.
    if (BMI160sensorThere) inertialNav();
    else if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      sd.angle[0]=sd.angle[1]=sd.angle[2]=sd.imu_temp=SENSOR_UNAVAILABLE;
      xSemaphoreGive(dataMutex);
    }

    // ── LED control ──────────────────────────────────────────────────────────
    float cppm = last_CO_ppm;
    digitalWrite(ledPin11, (cppm>=0 && cppm<=10) ? HIGH : LOW);
    digitalWrite(ledPin12, (cppm>10 && cppm<=20) ? HIGH : LOW);
    digitalWrite(ledPin13, (cppm>20)             ? HIGH : LOW);

    // ── OLED ─────────────────────────────────────────────────────────────────
    if (DISPLAYON) {
      display.clearDisplay(); display.setCursor(0,0); display.setTextSize(1);
      display.printf("CO:%.1f UV:%.1f\n", cppm, uvi);
      display.printf("T:%.1fC H:%.0f%%\n", t, h);
      display.printf("TVOC:%.0fppb CO2:%.0f\n", tvoc, eco2);
      display.printf("%.6f\n%.6f\n", lat, lng);
      if (BMI160sensorThere && sd.imu_ok)
        display.printf("R/P/Y:%.0f/%.0f/%.0f\n", angle[0],angle[1],angle[2]);
      display.display();
    }

    // ── Single mutex-protected struct write ──────────────────────────────────
    // Mutex held only here — never during I/O operations above.
    uint32_t flags = 0;
    if (ensOK)                                               flags |= STATUS_ENS_OK;
    if (ens_fail_count>=ENS_MAX_FAILS)                       flags |= STATUS_ENS_FAULT;
    if (gpsFix)                                              flags |= STATUS_GPS_OK;
    if (lastGPSdata>0&&millis()-lastGPSdata>GPS_TIMEOUT_MS) flags |= STATUS_GPS_FAULT;

    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      sd.uvi=uvi; sd.dust_mg=dustDens;
      sd.tvoc_ppb=tvoc; sd.eco2_ppm=eco2; sd.aqi=aqi;
      sd.sound_db=soundDb;
      sd.temp=t; sd.hum=h; sd.ens_fault=(ens_fail_count>=ENS_MAX_FAILS);
      sd.lat=lat; sd.lng=lng; sd.hdop=HDOP; sd.sats=SatGPS; sd.gps_fix=gpsFix;
      sd.gps_unix_time = gpsUnixT;
      sd.rand_num=random(1,10);
      // BUGFIX: sd.pps_locked was previously only ever written inside
      // inertialNav(), which returns early (before reaching that line)
      // whenever BMI160 isn't ready. PPS hardware has nothing to do with
      // BMI160, so it must be updated here unconditionally instead.
      sd.pps_locked = ppsIsLocked();
      // Preserve WiFi/CO/IMU flags already set by their own functions; merge sensor flags
      sd.status_flags = (sd.status_flags &
        (STATUS_WIFI_OK|STATUS_IMU_OK|STATUS_IMU_STUCK|
         STATUS_CO_FAULT|STATUS_CO_NO_SNS)) | flags;
      xSemaphoreGive(dataMutex);
    }

    if (DEBUGON)
      DBG_PRINTF("[SENS] CO=%.1f ph=%d UV=%.2f Snd=%.1fdB "
                    "Dst=%.3f T=%.1f H=%.0f TVOC=%.0f eCO2=%.0f AQI=%.0f "
                    "GPS=%d sat=%.0f\n",
                    last_CO_ppm,co_phase,uvi,soundDb,dustDens,
                    t,h,tvoc,eco2,aqi,(int)gpsFix,SatGPS);

    // ── 10-min optional auto-reset ────────────────────────────────────────────
    countReset++;
    if (ten_mins_autoreset && countReset >= 600) {
      engMsg("AUTO-RESET: 10-min watchdog");
      vTaskDelay(pdMS_TO_TICKS(300));
      buzzerTone(1000, 200);
      countReset=0; ESP.restart();
    }

    // Sensor-task health heartbeat. Updated only after the complete cycle
    // finishes, so a blocked sensor operation cannot falsely report health.
    sensorTaskHeartbeat++;

    // Feed the ESP task watchdog after a successful full sensor cycle. If the
    // task becomes stuck in an I2C/sensor operation beyond the watchdog window,
    // the hardware/software watchdog infrastructure can recover the ESP32.
    esp_task_wdt_reset();

    unsigned long elapsed = millis()-loopStart;
    perfRecordMax(perfMaxSensorCycleMs,
                  (uint32_t)((micros() - perfSensorCycleStartUs) / 1000UL));
    vTaskDelay(pdMS_TO_TICKS(elapsed < SENSOR_TASK_PERIOD_MS
                              ? SENSOR_TASK_PERIOD_MS - elapsed : 1));
  }
}

// ============================================================================
// BLYNK SENDS — called from BlynkTimer in loop() (Core 1)
// ============================================================================

void blynkSendFast()
{
  core1StageBegin(CORE1_STAGE_BLYNK_TIMER);
  uint32_t perfFastStartUs = micros();

  // Critical / navigation data — sent every BLYNK_SEND_FAST_MS (5s)
  if (WiFi.status() != WL_CONNECTED) { core1StageEnd(); return; }
  int32_t rssi = WiFi.RSSI();
  uint8_t qual = rssiToQuality(rssi);
  SensorData snap;
  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    snap=sd; snap.rssi=rssi; snap.wifi_qual=qual;
    sd.rssi=rssi; sd.wifi_qual=qual;
    xSemaphoreGive(dataMutex);
  } else { engMsg("BLYNK FAST: mutex timeout"); core1StageEnd(); return; }

  safeWrite (V2,  snap.co_ppm);
  safeWriteI(V6,  snap.co_phase);
  safeWrite (V7,  snap.co_raw);
  safeWrite (V12, snap.lat);
  safeWrite (V13, snap.lng);
  safeWrite (V14, snap.sats);
  safeWrite (V17, snap.hdop);
  safeWrite (V15, snap.hum);
  safeWrite (V16, snap.temp);
  safeWriteS(V19, snap.eng_msg);
  safeWriteI(V20, (int)snap.status_flags);
  safeWriteI(V21, snap.rssi);
  safeWriteI(V22, (int)snap.wifi_qual);
  // v2.3: PPS lock + inertial-nav fused position/speed/heading
  safeWriteI(V26, snap.pps_locked ? 1 : 0);
  safeWriteI(V27, snap.inav_state);
  safeWrite (V28, snap.inav_lat);
  safeWrite (V29, snap.inav_lng);
  safeWrite (V30, snap.inav_alt);
  safeWrite (V31, snap.inav_speed_mps);
  safeWrite (V32, snap.inav_heading_deg);
  perfRecordMax(perfMaxFastSendMs,
                (uint32_t)((micros() - perfFastStartUs) / 1000UL));
  core1StageEnd();
}

void blynkSendV4()
{
  core1StageBegin(CORE1_STAGE_BLYNK_TIMER);
  uint32_t perfV4StartUs = micros();

  // V4 diagnostic — sent every 1 second directly (bypass TX queue for stable timing)
  if (WiFi.status() != WL_CONNECTED) { core1StageEnd(); return; }
  if (!Blynk.connected()) { core1StageEnd(); return; }
  SensorData snap;
  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    snap=sd; xSemaphoreGive(dataMutex);
  } else { engMsg("BLYNK V4: mutex timeout"); core1StageEnd(); return; }

  // Send directly to avoid TX queue rate limiting (100ms per packet)
  // This ensures stable 1-second timing regardless of other telemetry bursts
  Blynk.virtualWrite(V4, snap.rand_num);
  perfRecordMax(perfMaxSlowSendMs,
                (uint32_t)((micros() - perfV4StartUs) / 1000UL));
  core1StageEnd();
}

void blynkSendSlow()
{
  core1StageBegin(CORE1_STAGE_BLYNK_TIMER);
  uint32_t perfSlowStartUs = micros();

  // Environmental / sensor data — sent every BLYNK_SEND_SLOW_MS (10s)
  if (WiFi.status() != WL_CONNECTED) { core1StageEnd(); return; }
  SensorData snap;
  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    snap=sd; xSemaphoreGive(dataMutex);
  } else { engMsg("BLYNK SLOW: mutex timeout"); core1StageEnd(); return; }

  safeWrite (V1,  snap.sound_db);
  safeWrite (V3,  snap.uvi);
  // V4 moved to blynkSendV4() for 1-second update rate
  safeWrite (V5,  snap.tvoc_ppb);
  safeWrite (V8,  snap.angle[0]);
  safeWrite (V9,  snap.angle[1]);
  safeWrite (V10, snap.angle[2]);
  safeWrite (V11, snap.imu_temp);
  safeWrite (V18, snap.dust_mg);
  safeWrite (V23, snap.eco2_ppm);
  safeWrite (V24, snap.aqi);
  safeWrite (V25, snap.co_heater_v);
  perfRecordMax(perfMaxSlowSendMs,
                (uint32_t)((micros() - perfSlowStartUs) / 1000UL));
  core1StageEnd();
}

// ─── DIAGNOSTIC VIRTUAL PINS — every 10 seconds ──────────────────────────────
// Internal counters/timers continue constantly. Only their Blynk publication
// is rate-limited to one snapshot every 10 seconds. This prevents diagnostic
// traffic from being added to the 5-second FAST telemetry pathway.
//
// v3.8: V51 is intentionally LATCHED to the previous-run RTC checkpoint.
// rtcReportPreviousCheckpoint() copies the pre-boot RTC record into
// rtcPreviousRunCheckpoint before the new run starts writing checkpoints.
// rtcFormatPreviousRun() therefore always formats that same snapshot.
// Re-publishing V51 every 10 seconds does NOT change its contents.
// V51 remains unchanged for the entire current run and is replaced only after
// the next reboot/restart, when a new previous-run snapshot is captured.
// v3.9.43: cadence changed from 10s to BLYNK_SEND_DIAG_MS (30s) — see the
// constant's definition above for why. Field list/order unchanged.
void blynkSendDiagnostics()
{
  if (WiFi.status() != WL_CONNECTED) return;
  if (!Blynk.connected()) return;

  // Existing V34 diagnostic channel: ESP32 reset cause from boot.
  safeWriteS(V34, bootResetReasonText);

  // Performance diagnostics V35-V44. These are retained maxima since boot
  // except V35 (count) and V36 (current PPS age).
  safeWriteI(V35, (int)ppsPulseCount);
  safeWriteI(V36, (int)perfPpsAgeMs());
  safeWriteI(V37, (int)perfMaxLoopGapMs);
  safeWriteI(V38, (int)perfMaxSensorCycleMs);
  safeWriteI(V39, (int)perfMaxBlynkRunMs);
  safeWriteI(V40, (int)perfMaxGpsFeedMs);
  safeWriteI(V41, (int)perfMaxI2cPathMs);
  safeWriteI(V42, (int)perfMaxFastSendMs);
  safeWriteI(V43, (int)perfMaxSlowSendMs);
  safeWriteI(V44, (int)perfMaxPpsLedResponseMs);
  safeWriteI(V45, (int)perfLastI2cDevice);
  safeWriteI(V46, (int)perfLastI2cOperation);
  safeWriteI(V47, (int)perfI2cErrorCount);
  safeWriteI(V48, (int)perfMaxAht21Ms);
  safeWriteI(V49, (int)perfMaxEns160Ms);
  safeWriteI(V50, (int)perfMaxBmi160Ms);
  safeWriteS(V52, core1StageText(core1StageId));
  safeWriteI(V53, (int)core1MaxStageMs);
  safeWriteI(V54, (int)core1StallCount);
  safeWriteI(V56, (int)blynkTxLastVPin);
  safeWriteI(V57, (int)blynkTxLastCallMs);
  safeWriteI(V58, (int)blynkTxMaxCallMs);
  safeWriteI(V59, (int)blynkTxCallCount);
  safeWriteI(V60, (int)blynkTxLastValueLen);

  // v3.8: V51 carries the complete PREVIOUS-RUN RTC checkpoint as one
  // latched string. It is deliberately sourced only from
  // rtcPreviousRunCheckpoint, never from the live RTC checkpoint.
  char rtcText[512];
  rtcFormatPreviousRun(rtcText, sizeof(rtcText));
  safeWriteS(V51, rtcText);
}


// v2.5: Blynk Map widget on V33. The Map widget's virtualWrite convention
// is Blynk.virtualWrite(vPin, index, lat, lon, value):
//   • index — identifies/updates a marker; reusing the same index moves an
//     existing marker, a new index drops a new one. We use the GPS UNIX
//     timestamp (sd.gps_unix_time, computed on Core 0 from GPS UTC date/time
//     — see gpsUnixTime()) so every send is naturally a distinct, monotonic,
//     human-meaningful index, and the map accumulates a trail of points over
//     the deployment rather than a single marker that keeps moving. Kept as
//     the GPS timestamp regardless of which position source below is used —
//     it's the only reliable real-world clock in the system either way.
//   • lat/lon — v2.6: source is now selected automatically each send:
//       - If inertial-nav data EXISTS (BMI160 present and inav_state is one
//         of GPS_FIX / IMU_RECENT / IMU_STALE — i.e. an origin has been set
//         from a real GPS fix and the EKF hasn't been forced into LOST),
//         use the fused sd.inav_lat/sd.inav_lng. This keeps the trail going
//         through brief GPS dropouts via BMI160 dead-reckoning.
//       - Otherwise (no BMI160 wired, or inav_state is NO_FIX_YET/LOST —
//         i.e. inertial-nav data does NOT exist/isn't trustworthy right
//         now), fall back to raw GPS sd.lat/sd.lng, gated on sd.gps_fix,
//         exactly as before. This is also the behaviour with no IMU wired
//         at all, since inav_state then never leaves NO_FIX_YET.
//   • value — a fixed label string identifying this device on the map.
// Deliberately its own timer tier (MAP_SEND_INTERVAL_MS, default 30s) rather
// than piggybacking on FAST(5s)/SLOW(10s) — a marker every few seconds would
// flood the Map widget on any deployment longer than a few minutes.
void blynkSendMap()
{
  if (WiFi.status() != WL_CONNECTED) return;

  bool   gpsFixNow;
  double gpsLat, gpsLng;
  int    inavState;
  double inavLat, inavLng;
  long   unixT;
  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    gpsFixNow = sd.gps_fix;
    gpsLat    = sd.lat;
    gpsLng    = sd.lng;
    inavState = sd.inav_state;
    inavLat   = sd.inav_lat;
    inavLng   = sd.inav_lng;
    unixT     = sd.gps_unix_time;
    xSemaphoreGive(dataMutex);
  } else { engMsg("BLYNK MAP: mutex timeout"); return; }

  if (unixT <= 0) return;   // no valid GPS time yet — skip this cycle, try again later

  // Does inertial-nav data exist and can it be trusted right now? IMU_STALE
  // is deliberately EXCLUDED: it means several consecutive GPS fixes have
  // already been missed, so the EKF is dead-reckoning on pure gyro/velocity
  // integration with no fresh correction. Held velocity + drifting heading
  // (see inavPredict()) traces looping arcs on the map the longer this runs.
  // Only trust INAV while GPS is actively correcting it (GPS_FIX) or the gap
  // is still short (IMU_RECENT); fall back to raw GPS as soon as it goes
  // stale, well before the map-visible drift becomes large.
  bool inavExists = (inavState == INAV_STATE_GPS_FIX ||
                      inavState == INAV_STATE_IMU_RECENT);

  double lat, lng;
  const char* src;
  if (inavExists) {
    lat = inavLat; lng = inavLng; src = "INAV";
  } else if (gpsFixNow) {
    lat = gpsLat; lng = gpsLng; src = "GPS";
  } else {
    return;   // neither source is trustworthy this cycle — skip, try again later
  }

  // Queue the Map update too, so it cannot collide with the FAST/SLOW/
  // diagnostics burst.  Only the newest map point needs to be retained.
  blynkMapPending = true;
  blynkMapIndex = unixT;
  blynkMapLat = lat;
  blynkMapLng = lng;

  if (DEBUGON)
    DBG_PRINTF("[BLYNK MAP] idx=%ld lat=%.6f lng=%.6f src=%s\n", unixT, lat, lng, src);
}

// ─── LEDC cross-core protection ─────────────────────────────────────────────
// v3.9.4 FIX: LEDC is used by BOTH cores. Core 1 drives the non-blocking
// buzzer, while Core 0 drives the CO heater PWM. ESP32 Arduino core 3.x LEDC
// operations enter the ESP-IDF LEDC driver and may briefly hold its internal
// critical section with interrupts disabled. Calling LEDC APIs concurrently
// from the two cores can therefore make one core wait inside the driver long
// enough to trip the Interrupt-WDT. The V55 software-reset boot exposed this
// race immediately because WiFi connection success schedules a buzzer tone
// while the sensor task is already running. Serialize ALL sketch-level LEDC
// operations with a dedicated mutex so only one core can touch the LEDC driver
// at a time. No sensor, buzzer, or PWM logic is removed.
SemaphoreHandle_t ledcMutex = NULL;
bool ledcTakeLock(uint32_t timeoutMs = 100)
{
  if (ledcMutex == NULL) return false;
  return xSemaphoreTake(ledcMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

void ledcGiveLock()
{
  if (ledcMutex != NULL) xSemaphoreGive(ledcMutex);
}

// Arduino-ESP32 3.x LEDC wrappers.
// Keep the application-level pin-based wrapper names unchanged so the buzzer
// and CO state machines remain byte-for-byte equivalent at their call sites.
// Explicit channels 0 and 8 are retained: on the original ESP32 these are in
// different LEDC groups, preserving independent frequency changes.
bool ledcAttachSafe(uint8_t pin, uint32_t freq, uint8_t resolution)
{
  int channel = (pin == buzzPin) ? LEDC_CHANNEL_BUZZER : LEDC_CHANNEL_CO;
  return ledcAttachChannelSafe(pin, freq, resolution, channel);
}

bool ledcAttachChannelSafe(uint8_t pin, uint32_t freq, uint8_t resolution, int8_t channel)
{
  if (!ledcTakeLock()) return false;
  bool ok = ledcAttachChannel(pin, freq, resolution, channel);
  ledcGiveLock();
  return ok;
}

bool ledcChangeFrequencySafe(uint8_t pin, uint32_t freq, uint8_t resolution)
{
  if (!ledcTakeLock()) return false;
  uint32_t actual = ledcChangeFrequency(pin, freq, resolution);
  ledcGiveLock();
  return actual != 0;
}

bool ledcWriteSafe(uint8_t pin, uint32_t duty)
{
  if (!ledcTakeLock()) return false;
  bool ok = ledcWrite(pin, duty);
  ledcGiveLock();
  return ok;
}

bool ledcDetachSafe(uint8_t pin)
{
  if (!ledcTakeLock()) return false;
  bool ok = ledcDetach(pin);
  ledcGiveLock();
  return ok;
}

// v3.9.23 WiFi fault/event diagnostics and bounded recovery.
volatile uint32_t wifiEventCount = 0;
volatile uint32_t wifiGotIpEventCount = 0;
volatile uint8_t wifiLastDisconnectReason = 0;
volatile uint32_t wifiLastDisconnectEventMs = 0;
volatile uint32_t wifiLastGotIpEventMs = 0;
// v3.9.41: set by the WiFi event callback the instant a real
// ARDUINO_EVENT_WIFI_STA_DISCONNECTED fires. Previously wifiService() had no
// event-driven path at all — it only noticed a disconnect by polling
// WiFi.status() on a fixed WIFI_RECONNECT_MS (30s) timer, and WiFi's own
// built-in fast reconnect was deliberately disabled (WiFi.setAutoReconnect
// (false)) to avoid the two reconnect paths fighting each other. That
// combination meant every real disconnect sat idle for up to 30s before
// anything reacted at all, on top of the handshake time after that — this
// flag lets wifiService() react on the very next loop() pass instead.
volatile bool wifiDisconnectEventPending = false;
uint32_t wifiConnectAttempts = 0;
uint32_t wifiSuccessfulConnections = 0;
uint32_t wifiConsecutiveFailures = 0;
unsigned long wifiOfflineSince = 0;
unsigned long wifiLastGotIpMillis = 0;
#define WIFI_MAX_CONSECUTIVE_FAILURES 5U
#define WIFI_MAX_OFFLINE_MS 300000UL

void wifiEventCallback(WiFiEvent_t event, WiFiEventInfo_t info)
{
  // This callback runs in the WiFi event task, not Arduino loop(). Keep it
  // thread-safe: record only single-word state here; formatted reporting is
  // deferred to loop()/wifiService().
  ++wifiEventCount;
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    wifiLastDisconnectReason = info.wifi_sta_disconnected.reason;
    wifiLastDisconnectEventMs = millis();
    wifiDisconnectEventPending = true;
  } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
    ++wifiGotIpEventCount;
    wifiLastGotIpEventMs = millis();
  }
}

bool wifiConnectInProgress = false;
unsigned long wifiConnectStarted = 0;
unsigned long wifiFailureAlertAt = 0;
// v3.9.14 FIX: WiFi.disconnect() is asynchronous — the STA driver has not
// necessarily finished tearing down by the time it returns. Calling
// WiFi.begin() in the very same statement/loop-pass (as every reconnect path
// used to) can hit the driver mid-teardown and produce
// "wifi:sta is connecting, cannot set config", silently dropping that begin()
// attempt. The device then sits doing nothing until the NEXT scheduled retry,
// which is most of where "why does it take so long to reconnect" comes from.
// wifiDisconnectSettleUntil gives the driver a short, bounded, non-blocking
// window to finish disconnecting before wifiService() is allowed to call
// WiFi.begin() again.
unsigned long wifiDisconnectSettleUntil = 0;
#define WIFI_DISCONNECT_SETTLE_MS 250UL
// Set alongside wifiDisconnectSettleUntil whenever a disconnect was issued
// with the intent to reconnect once settled. Kept separate from
// lastWiFiCheck's periodic 30s gate so the settled reconnect fires on the
// very next loop pass instead of waiting for the next periodic window.
bool wifiReconnectPending = false;
// Blynk connection is deliberately managed separately from WiFi.
// Blynk.run() must NEVER be allowed to initiate an unbounded connection
// attempt on Core 1, because that can starve the ESP32 interrupt watchdog
// when the Blynk server is unreachable.  We therefore make a bounded TCP
// probe first, use the library-supported 3s Blynk I/O timeout, and service
// the same handshake incrementally until it completes.
bool blynkConfigured = false;
// v3.9.33: application-level Blynk protocol heartbeat scheduler.
// This is deliberately separate from BLYNK_HEARTBEAT so normal telemetry
// traffic cannot suppress the explicit connectivity probe.
unsigned long lastBlynkForcePing = 0;
uint32_t blynkForcePingCount = 0;
unsigned long lastBlynkConnectAttempt = 0;
unsigned long blynkLastConnectedMillis = 0;
// Initial Blynk handshake state.  Once the TCP probe succeeds, keep servicing
// Blynk.run() on every loop pass until the handshake completes instead of
// waiting for the next 10s connection-attempt interval.
bool blynkHandshakeActive = false;
unsigned long blynkHandshakeStarted = 0;
// v3.9.10: distinguish a Blynk protocol/login failure from a WiFi failure.
// A reachable TCP port does not guarantee that the Blynk login response is
// ready immediately. Keep the WiFi association alive through the first few
// handshake failures; only reset WiFi after repeated failures.
unsigned long blynkOfflineSince = 0;
#define BLYNK_OFFLINE_RECOVERY_MS 60000UL
// v3.9.43: reduced from 3/3 to 2/2 (see the v3.9.43 note above
// BLYNK_CONNECT_RETRY_MS for the full outage-time accounting). Two failures
// is still enough to distinguish "handshake was just briefly slow" from
// "this session/WiFi association is actually dead" — it is not a hair-
// trigger single-failure escalation, which would risk the v3.9.9 thrashing
// problem these counters were originally added to prevent.
#define BLYNK_HANDSHAKE_FAILS_BEFORE_WIFI_RESET 2U
#define BLYNK_WIFI_RECOVERY_FAILS_BEFORE_ESP_RESET 2U
static uint8_t blynkHandshakeFailCount = 0;
static uint8_t blynkWifiRecoveryFailCount = 0;
// v3.9.1: after a software reset, briefly delay the new Blynk handshake.
unsigned long blynkStartupHoldoffUntil = 0;
// v3.9.37: explicit one-shot flag for an immediate Blynk probe after WiFi association.
// Do not emulate an expired millis() interval near boot because unsigned wraparound
// can make the retry-age test appear shorter than BLYNK_CONNECT_RETRY_MS.
static bool blynkConnectImmediate = false;
static bool blynkForceReconnect = false;
// v3.9.42 DIAGNOSTIC ONLY — added to actually see what state the connection
// is in during a silent stall (no reconnect logged, no data flowing). Prints
// on a short fixed interval; takes no action and touches no connection state.
// This must stay purely observational: no thresholds here may ever set
// blynkForceReconnect or call disconnect() — see v3.9.40/41/42 history above
// for why an earlier watchdog that DID act on a similar signal caused
// self-inflicted disconnects. Placed here (after blynkHandshakeActive and
// blynkForceReconnect are declared) rather than near blynkTxService(),
// because both are needed and moving the variables would touch working code.
#define BLYNK_STATUS_LOG_MS 5000UL
static unsigned long lastBlynkStatusLog = 0;
static void blynkStatusLogPassive()
{
  const unsigned long now = millis();
  if (now - lastBlynkStatusLog < BLYNK_STATUS_LOG_MS) return;
  lastBlynkStatusLog = now;

  DBG_PRINTF("[Blynk STATUS] connected=%d wifiStatus=%d RSSI=%d rxAge=%lums txPending=%u lastTxAttemptAge=%lums lastTxSuccessAge=%lums handshakeActive=%d forceReconnect=%d\n",
                Blynk.connected() ? 1 : 0,
                (int)WiFi.status(),
                WiFi.RSSI(),
                (unsigned long)(blynkLastRxMillis ? now - blynkLastRxMillis : 0),
                (unsigned)blynkTxPendingCount(),
                (unsigned long)(blynkLastTxAttemptMillis ? now - blynkLastTxAttemptMillis : 0),
                (unsigned long)(blynkLastTxSuccessMillis ? now - blynkLastTxSuccessMillis : 0),
                blynkHandshakeActive ? 1 : 0,
                blynkForceReconnect ? 1 : 0);
}
// v3.9.42: the v3.9.40/v3.9.41 RX-staleness watchdog (BLYNK_RX_STALE_MS) was
// removed — see blynkHeartbeatService() for why. blynkForceReconnect is now
// set only by a genuine WiFi re-association (wifiMarkConnected()) or by the
// pre-existing probe/handshake failure-count escalation below, both of which
// reflect an actual connectivity problem rather than a heuristic guess.
// v3.9.39: true after a real WiFi re-association until a NEW Blynk protocol
// connection is confirmed.  This deliberately bypasses Blynk.connected() as a
// gate because a stale Blynk 0.6.1 protocol object can report connected after
// the underlying WiFi/TCP session has died.  In that state the old v3.9.38
// reconnect path could repeatedly print "handshake pending" but never enter
// the TCP probe because !Blynk.connected() was false.
#define BLYNK_SOFT_RESET_HOLDOFF_MS 15000UL
// v3.9.43 FIX: BLYNK_CONNECT_RETRY_MS/BLYNK_HANDSHAKE_TIMEOUT_MS/
// BLYNK_SERVER_PROBE_TIMEOUT_MS/BLYNK_HANDSHAKE_FAILS_BEFORE_WIFI_RESET/
// BLYNK_WIFI_RECOVERY_FAILS_BEFORE_ESP_RESET together determine total outage
// time after a genuine dead-socket stall (confirmed by field log: write
// timeout errno=11/EAGAIN after 121s connected, TX buffer stopped draining —
// this is a real peer-side stall, not a self-inflicted disconnect). The
// original values (10s retry + 10s handshake + 6s probe, x3 handshake fails,
// x3 WiFi-reset fails) added up to ~2m38s end-to-end before a software
// restart, confirmed against the same field log's timestamps. That is far
// too slow for a platform whose position/readings are moving in real time.
// The multi-tier structure itself (probe -> handshake-fail count -> WiFi
// reset -> ESP restart) is intentionally kept — see the v3.9.9/v3.9.10 notes
// below explaining why a single fast reconnect attempt is not enough on its
// own (a reachable TCP port does not guarantee an immediate Blynk login
// response). Only the per-stage durations and fail counts are tightened:
//   probe 6s -> 4s, handshake 10s -> 6s, retry gate 10s -> 4s,
//   handshake fails before WiFi reset 3 -> 2, WiFi-reset fails before
//   ESP restart 3 -> 2.
// New worst case: ~2 x (4s probe + 4s retry + 6s handshake) per tier x 2
// tiers =~ 55-60s to a software restart, versus ~2m38s before. Typical case
// (server responds within one probe/handshake cycle) recovers in well under
// 15s, matching the WiFi-layer speed already achieved in v3.9.41.
#define BLYNK_CONNECT_RETRY_MS 4000UL
#define BLYNK_CONNECT_TIMEOUT_S 5UL
#define BLYNK_HANDSHAKE_TIMEOUT_MS 6000UL
#define BLYNK_SERVER_PROBE_TIMEOUT_MS 4000UL
// v3.9.8: if the Blynk server becomes unreachable while WiFi still reports
// connected, do not remain trapped in repeated TCP-probe failures. After a
// small number of consecutive failures, explicitly tear down the Blynk socket
// and restart the WiFi association. This gives the network stack a clean
// recovery path without requiring a physical ESP32 reset.
// v3.9.24: raised from 3U to 6U so a couple of transient probe failures
// (e.g. one dropped ARP/TCP attempt) do not immediately force a full WiFi
// reassociation — only sustained unreachability does.
#define BLYNK_PROBE_FAILS_BEFORE_WIFI_RESET 6U
static uint8_t blynkProbeFailCount = 0;
// v3.9.24: true while a non-blocking TCP probe (blynkProbeStart/Poll) is
// in progress across one or more loop() passes.
static bool blynkProbeInFlight = false;
    // connection attempt right after WiFi associates, when ARP for the server's
    // IP has not yet been resolved. The probe remains hard-bounded by
    // select() rather than an uncertain WiFiClient timeout, there's no
    // watchdog risk in a longer bound — 1s comfortably covers ARP + local-LAN
    // TCP handshake while still being a small fraction of the 10s task-WDT
    // timeout and the 10s BLYNK_CONNECT_RETRY_MS retry interval.

void wifiStartConnect()
{
  ++wifiConnectAttempts;
  DBG_PRINTF("[WiFi] Connecting to %s... attempt=%lu consecutiveFailures=%lu\n",
             WIFI_SSID, (unsigned long)wifiConnectAttempts,
             (unsigned long)wifiConsecutiveFailures);
  WiFi.mode(WIFI_STA);
  // v3.9.41 FIX: was forced to max (WIFI_POWER_19_5dBm) on every reconnect.
  // Max TX power on a nearby/uncongested AP can itself cause instability —
  // an overly "loud" client can trigger AP-side retransmit storms or
  // outright association drops (WIFI_REASON_ASSOC_LEAVE and similar), which
  // looks identical to "the ESP32 keeps randomly disconnecting" from this
  // side. A stable ESP8266 on the same network typically runs at a much
  // lower default TX power, which is a plausible reason it doesn't show this
  // symptom. Backed off to a moderate default; raise it again only if RSSI
  // logs (already printed at every reconnect, see wifiService()) show the
  // link is actually marginal.
  WiFi.setTxPower(WIFI_POWER_15dBm);
  // v3.9.26: DISABLED. WiFi.setAutoReconnect(true) makes the underlying
  // ESP32 WiFi driver run its OWN independent reconnect logic on every
  // disconnect, entirely separate from and unaware of wifiService()'s
  // custom reconnect state machine below. Two reconnect mechanisms acting
  // on the same radio concurrently is a well-documented cause of repeated
  // WIFI_REASON_ASSOC_LEAVE (reason 8) churn: one path can tear down or
  // reassociate mid-way through what the other just established, which
  // matches the "eventCount=13 for only 3 real reconnect attempts" pattern
  // observed in production logs, correlated with Blynk handshake timeouts
  // (a TCP session invalidated mid-handshake by a silent reassociation
  // looks identical to a genuinely slow/hung server). wifiService()
  // already owns retry timing/backoff explicitly — let it be the only
  // thing that decides when to reconnect.
  WiFi.setAutoReconnect(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  // v3.9.15 FIX — actual root cause of the whole reconnect saga: ESP32 WiFi
  // defaults to modem-sleep (power-save) mode. The radio periodically powers
  // down between AP beacon intervals to save power, which on a self-hosted/
  // LAN server adds intermittent multi-second latency spikes and outright
  // missed packets — exactly matching everything observed across this
  // debugging session: a long, healthy connection that suddenly stalls,
  // TCP probes that fail 3x in a row even though WiFi.status() still claims
  // WL_CONNECTED (association survives modem sleep; low-latency reachability
  // does not), and one-off multi-second blocking spikes that showed up in
  // unrelated places (GPS serial reads, I2C, virtualWrite) because the radio
  // waking from sleep causes brief system-wide timing/current disturbances,
  // not because any one of those functions was itself the culprit. This is
  // the single most common, well-documented cause of "ESP32 WiFi randomly
  // disconnects/latency spikes after a few minutes" reports and is fixed by
  // keeping the radio fully powered instead of letting it cycle into sleep.
  wifiConnectStarted = millis();
  wifiConnectInProgress = true;
}

void wifiMarkConnected()
{
  // v3.9.38: distinguish the first WiFi association after boot from a true
  // WiFi recovery.  v3.9.35-3.9.37 called Blynk.disconnect() and tore down the
  // raw transport even on the very first association. That was intended to
  // clean stale sessions after a WiFi failure, but it also broke the clean
  // power-on path on this firmware/Blynk 0.6.1 combination. The first boot
  // must use the normal Blynk.config() path; only a real WiFi re-association
  // needs the aggressive stale-session teardown.
  const bool firstWifiAssociation = (wifiSuccessfulConnections == 0);

  // Clean power-on uses the normal Blynk startup path. Forced recovery is
  // enabled only for a later WiFi re-association.
  if (firstWifiAssociation) blynkForceReconnect = false;

  wifiConnectInProgress = false;
  wifiSuccessfulConnections++;
  wifiConsecutiveFailures = 0;
  wifiOfflineSince = 0;
  wifiLastGotIpMillis = millis();
  DBG_PRINTF("\n[WiFi] Connected — IP=%s RSSI=%ddBm channel=%d BSSID=%s MAC=%s disconnectReason=%u\n",
                WiFi.localIP().toString().c_str(), WiFi.RSSI(), WiFi.channel(),
                WiFi.BSSIDstr().c_str(), WiFi.macAddress().c_str(),
                (unsigned)wifiLastDisconnectReason);
  // v3.9.38: only force a Blynk/session teardown when this is a REAL WiFi
  // recovery. On a clean power boot there is no stale Blynk session to tear down,
  // and the v3.9.35-3.9.37 teardown could leave the Blynk protocol state in a
  // condition where the first bounded probe never started.
  if (!firstWifiAssociation) {
    // v3.9.39: force the next Blynk connection attempt to start even if the
    // Blynk protocol object still reports connected. This is the exact failure
    // seen after a WiFi loss/re-association: WiFi comes back, but the stale
    // Blynk session can otherwise block the probe gate.
    blynkForceReconnect = true;

    // WiFi can reconnect while the Blynk protocol object still believes it is
    // connected. Blynk.config() only changes the configured server; it does NOT
    // force the old protocol/session state to disconnected. Tear down the old
    // session and raw socket before rebuilding the Blynk connection.
    Blynk.disconnect();
#if CONNECTION_MODE == 0
    _boundedBlynkTransport.disconnect();
#endif
  }

  blynkProbeAbort();
  blynkProbeInFlight = false;
  blynkConfigured = false;
  blynkHandshakeActive = false;
  blynkHandshakeStarted = 0;
  blynkOfflineSince = 0;
  blynkLastConnectedMillis = 0;
  blynkLastRxMillis = millis();
  // v3.9.38: both first boot and WiFi recovery request an explicit immediate
  // bounded TCP probe. This avoids the old 10-second startup gap and avoids
  // unsigned-millis wraparound tricks near boot.
  blynkConnectImmediate = true;
  lastBlynkConnectAttempt = millis();

  // Blynk.config() sets server address only — does NOT block or spin.
  // IMPORTANT: do NOT rely on the first Blynk.run() to establish the server
  // connection. With Blynk v0.6.1, Blynk.run() can invoke the default connection
  // timeout when the server is not reachable. That can hold Core 1 long enough
  // to trigger the ESP32 Interrupt WDT. We explicitly probe the server first,
  // then allow Blynk.run() to advance the handshake in bounded increments.
  Blynk.config(BLYNK_AUTH, BLYNK_SERVER, BLYNK_PORT);
  blynkConfigured = true;
  blynkHandshakeActive = false;
  blynkHandshakeStarted = 0;
  // v3.9.36: the raw Blynk transport was explicitly closed above, so do not
  // add a 15-second startup holdoff here. A software reset must recover Blynk
  // immediately just like a power-on. If the old TCP FIN is still being
  // processed by the server, the new bounded TCP probe/handshake will fail
  // cleanly and retry without blocking Core 1.
  blynkStartupHoldoffUntil = 0;
  if (xSemaphoreTake(dataMutex,pdMS_TO_TICKS(10))==pdTRUE) {
    sd.status_flags|=STATUS_WIFI_OK; xSemaphoreGive(dataMutex);
  }
  if (firstWifiAssociation) {
    engMsgf("WiFi OK — Blynk config set %s:%d (initial handshake pending)", BLYNK_SERVER, BLYNK_PORT);
  } else {
    engMsgf("WiFi OK — Blynk transport reset; config set %s:%d (handshake pending)", BLYNK_SERVER, BLYNK_PORT);
  }
  buzzerTone(5000, 100);
}

void wifiService()
{
  if (!WIFI) return;

  if (WiFi.status() == WL_CONNECTED) {
    if (wifiConnectInProgress) wifiMarkConnected();
    return;
  }

  if (xSemaphoreTake(dataMutex,pdMS_TO_TICKS(5))==pdTRUE) {
    sd.status_flags&=~STATUS_WIFI_OK; xSemaphoreGive(dataMutex);
  }

  unsigned long now = millis();
  if (wifiConnectInProgress) {
    // Do not block Core 1 while the WiFi driver performs its association.
    // If it takes too long, abandon this attempt and allow a later retry.
    if (now - wifiConnectStarted >= 20000UL) {
      wifiConnectInProgress = false;
      WiFi.disconnect();
      wifiDisconnectSettleUntil = now + WIFI_DISCONNECT_SETTLE_MS;
      if (wifiConsecutiveFailures < 0xFFFFFFFFUL) ++wifiConsecutiveFailures;
      if (wifiOfflineSince == 0) wifiOfflineSince = now;
      DBG_PRINTF("\n[WiFi] FAILED (20s timeout) consecutive=%lu reason=%u eventAge=%lums\n",
                 (unsigned long)wifiConsecutiveFailures,
                 (unsigned)wifiLastDisconnectReason,
                 (unsigned long)(now - wifiLastDisconnectEventMs));
      DBG_PRINTF("[WiFi DIAG] status=%d RSSI=%d channel=%d BSSID=%s IP=%s GW=%s\n",
                 (int)WiFi.status(), WiFi.RSSI(), WiFi.channel(),
                 WiFi.BSSIDstr().c_str(), WiFi.localIP().toString().c_str(),
                 WiFi.gatewayIP().toString().c_str());
      DBG_PRINTF("[WiFi DIAG] attempts=%lu successes=%lu consecutiveFailures=%lu offlineAge=%lums\n",
                 (unsigned long)wifiConnectAttempts,
                 (unsigned long)wifiSuccessfulConnections,
                 (unsigned long)wifiConsecutiveFailures,
                 (unsigned long)(wifiOfflineSince ? now - wifiOfflineSince : 0));
      DBG_PRINTF("[FAULT SNAPSHOT] reset=%s stage=%s core1Max=%lums core1Stalls=%lu heap=%u minHeap=%u\n",
                 bootResetReasonText, core1StageText(core1StageId),
                 (unsigned long)core1MaxStageMs, (unsigned long)core1StallCount,
                 ESP.getFreeHeap(), ESP.getMinFreeHeap());
      DBG_PRINTF("[FAULT SNAPSHOT] I2C SDA=%d SCL=%d I2Cerrors=%lu probesFailed=%lu recoveries=%lu COphase=%u duty=%u heaterV=%.2f\n",
                 i2cLastSdaLevel, i2cLastSclLevel,
                 (unsigned long)perfI2cErrorCount,
                 (unsigned long)i2cProbeFailCount,
                 (unsigned long)i2cBusRecoveryCount,
                 (unsigned)co_phase, (unsigned)co_duty,
                 (double)lastCoHeaterV);
      engMsg("WiFi FAILED: offline");
      if (wifiConsecutiveFailures >= WIFI_MAX_CONSECUTIVE_FAILURES ||
          (wifiOfflineSince != 0 && now - wifiOfflineSince >= WIFI_MAX_OFFLINE_MS)) {
        DBG_PRINTF("[WiFi] Recovery limit reached — software restart after %lu failures / %lums offline\n",
                   (unsigned long)wifiConsecutiveFailures,
                   (unsigned long)(wifiOfflineSince ? now - wifiOfflineSince : 0));
        Serial.flush();
        delay(20);
        esp_restart();
      }
      // Preserve the original audible failure indication. It is emitted only
      // once per failed connection attempt; the connection process itself is
      // still non-blocking for the full 20-second association window.
      wifiFailureAlertAt = now;
      buzzerPattern3(1000, 600, 200);
    }
    return;
  }

  // v3.9.14 FIX: never call wifiStartConnect() (WiFi.begin()) in the same
  // pass as a WiFi.disconnect() — see wifiDisconnectSettleUntil above. Wait
  // out the short settle window first; this check is non-blocking, it simply
  // defers the retry by at most WIFI_DISCONNECT_SETTLE_MS. Once settled, fire
  // the reconnect immediately if one was requested (wifiReconnectPending),
  // rather than waiting on the unrelated periodic lastWiFiCheck gate below.
  if (wifiDisconnectSettleUntil != 0) {
    if (now < wifiDisconnectSettleUntil) return;
    wifiDisconnectSettleUntil = 0;
    if (wifiReconnectPending) {
      wifiReconnectPending = false;
      wifiStartConnect();
      return;
    }
  }

  if (now - lastWiFiCheck >= WIFI_RECONNECT_MS || wifiDisconnectEventPending) {
    // v3.9.41: react immediately to a real disconnect event instead of only
    // a 30s poll. wifiDisconnectEventPending is set from the WiFi event
    // callback the instant ARDUINO_EVENT_WIFI_STA_DISCONNECTED fires; the
    // WIFI_RECONNECT_MS timer remains only as a safety net in case an event
    // is ever missed. Log the reason/RSSI right here, at the moment we react,
    // since that is the only place that can tell us *why* — the 10s summary
    // elsewhere only shows the last known values by the time it prints.
    const bool eventTriggered = wifiDisconnectEventPending;
    wifiDisconnectEventPending = false;
    lastWiFiCheck = now;
    DBG_PRINTF("[WiFi] Reconnect triggered by %s — reason=%u eventAge=%lums lastRSSI=%d\n",
               eventTriggered ? "DISCONNECT EVENT" : "30s poll (no event seen)",
               (unsigned)wifiLastDisconnectReason,
               (unsigned long)(now - wifiLastDisconnectEventMs),
               WiFi.RSSI());
    engMsgf("WiFi: reconnect (reason=%u)", (unsigned)wifiLastDisconnectReason);
    Blynk.disconnect();
#if CONNECTION_MODE == 0
    _boundedBlynkTransport.disconnect();
#endif
    WiFi.disconnect();
    wifiDisconnectSettleUntil = now + WIFI_DISCONNECT_SETTLE_MS;
    wifiReconnectPending = true;
  }
}

// ============================================================================
// WiFi CONNECT
// ============================================================================

// Kept as the original blocking helper for compatibility with the existing
// firmware interface. Normal operation now uses wifiStartConnect()/wifiService()
// so Core 1 is never held in a 20-second connection loop.
bool wifiConnect()
{
  DBG_PRINTF("[WiFi] Connecting to %s...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t = millis();
  while (WiFi.status()!=WL_CONNECTED && millis()-t<20000) { delay(500); Serial.print("."); }
  if (WiFi.status()!=WL_CONNECTED) {
    DBG_PRINTLN("\n[WiFi] FAILED");
    engMsg("WiFi FAILED: offline");
    buzzerPattern3(1000, 600, 200);
    if (xSemaphoreTake(dataMutex,pdMS_TO_TICKS(10))==pdTRUE) {
      sd.status_flags&=~STATUS_WIFI_OK; xSemaphoreGive(dataMutex);
    }
    return false;
  }
  DBG_PRINTF("\n[WiFi] Connected — IP=%s RSSI=%ddBm MAC=%s\n",
                WiFi.localIP().toString().c_str(), WiFi.RSSI(), WiFi.macAddress().c_str());
  // Blynk.config() sets server address only — does NOT block or spin.
  // Blynk.run() in loop() completes the handshake on first call.
  // DO NOT use Blynk.connect(timeout) — it spins internally for 5s and causes IWDT crash.
  Blynk.config(BLYNK_AUTH, BLYNK_SERVER, BLYNK_PORT);
  if (xSemaphoreTake(dataMutex,pdMS_TO_TICKS(10))==pdTRUE) {
    sd.status_flags|=STATUS_WIFI_OK; xSemaphoreGive(dataMutex);
  }
  engMsgf("WiFi OK — Blynk config set %s:%d (connected=%d)", BLYNK_SERVER, BLYNK_PORT, Blynk.connected() ? 1 : 0);
  buzzerTone(5000, 100);
  return true;
}

// ============================================================================
// SETUP — runs on Core 1 (Arduino default app_cpu)
// ============================================================================

// ─── V55 REMOTE HARD RESET ────────────────────────────────────────────────────
// Configure V55 in Blynk as a Button widget (Push is recommended).
// A HIGH/1 write requests a firmware-triggered ESP32 restart.
//
// The RTC checkpoint is written independently and survives this software
// restart, so V51 can report the previous run after the device comes back.
// v3.9.2 FIX: the V55 reset is performed directly from the Blynk callback.
// esp_restart() is allowed to run with interrupts enabled; noInterrupts() is
// deliberately NOT used because it can prevent the ESP32 restart machinery
// from completing and trigger the Interrupt-WDT.
// The short delay after Serial.flush() only gives the reset message time to
// leave the UART before esp_restart() starts the system restart.
//
// The RTC checkpoint is written independently and survives this software
// restart, so V51 can report the previous run after the device comes back.

// V55 — Blynk hard-reset button.
// Configure V55 in Blynk as a Button widget; send 1 when pressed.
BLYNK_WRITE(V55)
{
  if (param.asInt() == 1) {
    Serial.println("[V55] REMOTE HARD RESET requested");
    Serial.flush();
    delay(10);
    esp_restart();
  }
}


void setup()
{
  Serial.begin(115200);
  Serial.printf("[INIT] Blynk connection mode: %s\n",
                CONNECTION_MODE == 0 ? "BOUNDED (raw non-blocking)" : "SIMPLE (BlynkSimpleEsp32)");
  Serial.printf("[INIT] Blynk timeout: %lums, heartbeat: %us, forced-refresh: OFF\n",
                (unsigned long)BLYNK_TIMEOUT_MS, (unsigned)BLYNK_HEARTBEAT);
  Serial.printf("\n[INIT] Air Quality Station ESP32 v3.9.52 — Arduino core %s — GPS 115200 baud + 10Hz config\n", ESP_ARDUINO_VERSION_STR);
  Serial.printf("[INIT] ten_mins_autoreset = %s\n", ten_mins_autoreset ? "ON":"OFF");
  Serial.printf("[INIT] DEBUGON = %s\n", DEBUGON ? "ON" : "OFF");

  // ── ESP reset-cause diagnostic ───────────────────────────────────────────
  bootResetReason = esp_reset_reason();
  bootResetReasonText = resetReasonToString(bootResetReason);
  Serial.printf("[INIT] ESP reset reason: %s (%d)\n",
                bootResetReasonText, (int)bootResetReason);

  // Read the previous RTC-SRAM checkpoint before this run starts writing it.
  rtcReportPreviousCheckpoint();

  // ── Explicit ESP task-watchdog configuration ─────────────────────────────
  // Arduino-ESP32 3.x / ESP-IDF 5.x changed esp_task_wdt_init() to accept
  // esp_task_wdt_config_t. Preserve the previous 10-second + panic intent.
  esp_task_wdt_config_t wdtConfig = {
    .timeout_ms = 10000,
    .idle_core_mask = (1U << 0) | (1U << 1),
    .trigger_panic = true
  };
  esp_err_t wdtResult = esp_task_wdt_init(&wdtConfig);
  if (wdtResult == ESP_ERR_INVALID_STATE) {
    // Arduino may already have initialized the TWDT. Reconfigure it rather
    // than silently accepting a different default timeout.
    wdtResult = esp_task_wdt_reconfigure(&wdtConfig);
  }
  Serial.printf("[WATCHDOG] core-3.x task-WDT config: %s (%d), timeout=10s\n",
                wdtResult == ESP_OK ? "OK" : "ERROR", (int)wdtResult);

  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  Serial.printf("[INIT] WiFi MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);

  // v3.9.23: capture real WiFi disconnect reasons from the ESP32 event task.
  // The callback records only scalar state; detailed printing stays in loop().
  WiFi.onEvent(wifiEventCallback);
  Serial.println("[INIT] WiFi event diagnostics registered");

  // v3.9.25: Set WiFi power saving mode BEFORE any WiFi operations.
  // This must be called in setup() to avoid "wifi:sta is connecting, cannot set config"
  // error when calling WiFi.setSleep() during reconnection.
  // Call BEFORE WiFi.mode() to work around Arduino ESP32 library bug (Issue #12296).
  WiFi.setSleep(WIFI_SLEEP);
  Serial.printf("[INIT] WiFi power saving: %s\n", WIFI_SLEEP ? "ON" : "OFF");

  divider_ratio = R_DIVIDER_GND / (R_DIVIDER_SERIES + R_DIVIDER_GND);
  divider_scale = (R_DIVIDER_SERIES + R_DIVIDER_GND) / R_DIVIDER_GND;
  Serial.printf("[INIT] Divider: %.0fkΩ+%.0fkΩ ratio=%.4f scale=%.4f Vout@5V=%.3fV\n",
                R_DIVIDER_SERIES,R_DIVIDER_GND,divider_ratio,divider_scale,5.0f*divider_ratio);

  dataMutex = xSemaphoreCreateMutex();

  // v3.9.3: create the LEDC mutex before either Core can use the LEDC driver.
  // The sensor task is launched before the CO PWM setup below, so this must
  // exist before xTaskCreatePinnedToCore(sensorTask, ...).
  ledcMutex = xSemaphoreCreateMutex();
  if (ledcMutex == NULL) {
    Serial.println("[WARN] LEDC mutex creation failed — buzzer/CO PWM protected calls disabled");
  } else {
    Serial.println("[INIT] LEDC cross-core mutex created");
  }

  memset(&sd, 0, sizeof(sd));
  strncpy(sd.eng_msg, "Booting...", sizeof(sd.eng_msg));
  // Keep the reset cause in the normal engineering-message path so it is
  // also visible on the existing Blynk V19 diagnostic channel.
  engMsgf("ESP reset reason: %s - Firmware %s", bootResetReasonText, FIRMWARE_VERSION);
  // Pre-fill all sensor fields with UNAVAILABLE until first valid reads
  sd.co_ppm=sd.co_raw=sd.co_heater_v=SENSOR_UNAVAILABLE;
  sd.gps_unix_time = 0;
  sd.tvoc_ppb=sd.eco2_ppm=sd.aqi=SENSOR_UNAVAILABLE;
  sd.uvi=sd.sound_db=sd.dust_mg=SENSOR_UNAVAILABLE;
  sd.temp=sd.hum=SENSOR_UNAVAILABLE;
  sd.angle[0]=sd.angle[1]=sd.angle[2]=sd.imu_temp=SENSOR_UNAVAILABLE;
  // v2.3: pre-fill inertial-nav fields until origin is set from first GPS fix
  sd.pps_locked = false;
  sd.inav_state = INAV_STATE_NO_FIX_YET;
  sd.inav_lat = sd.inav_lng = SENSOR_UNAVAILABLE;
  sd.inav_alt = sd.inav_speed_mps = sd.inav_heading_deg = SENSOR_UNAVAILABLE;

  // ── GPIO setup ───────────────────────────────────────────────────────────
  pinMode(ledPin11,OUTPUT); digitalWrite(ledPin11,LOW);
  pinMode(ledPin12,OUTPUT); digitalWrite(ledPin12,LOW);
  pinMode(ledPin13,OUTPUT); digitalWrite(ledPin13,LOW);
  pinMode(PPS_LED_PIN, OUTPUT); setPpsLed(false);
  pinMode(dustLED, OUTPUT); digitalWrite(dustLED, HIGH);
  pinMode(buzzPin, OUTPUT);
  // v3.9.4: attach the buzzer ONCE during single-threaded setup, before
  // sensorTask starts on Core 0. Use channel 8 (LEDC group 1), deliberately
  // separate from the CO heater's channel 0 (LEDC group 0).
  buzzerLEDCReady = ledcAttachChannelSafe(buzzPin, 5000, 8, LEDC_CHANNEL_BUZZER);
  if (buzzerLEDCReady) {
    ledcWriteSafe(buzzPin, 0);
    Serial.println("[INIT] Buzzer LEDC attached on channel 8 (group 1)");
  } else {
    Serial.println("[WARN] Buzzer LEDC attach failed — buzzer disabled");
  }
  pinMode(CO_ADC_PIN,   INPUT);
  pinMode(CO_A1_PIN,    INPUT);
  pinMode(UV_OUT_PIN,   INPUT);
  pinMode(UV_REF_PIN,   INPUT);
  pinMode(DUST_ADC_PIN, INPUT);

  // ── ADC configuration ─────────────────────────────────────────────────────
  // Keep the existing per-pin attenuation calls. They are the current Arduino
  // 3.x API and avoid the old global attenuation path that was problematic when
  // this project still used the legacy I2S driver.
  analogReadResolution(12);
  // Set 0–3.3V range (ADC_11db) individually on every ADC1 pin we use.
  // Do NOT call analogSetAttenuation() — it conflicts with I2S legacy driver.
  analogSetPinAttenuation(CO_ADC_PIN,   ADC_11db);
  analogSetPinAttenuation(CO_A1_PIN,    ADC_11db);
  analogSetPinAttenuation(UV_OUT_PIN,   ADC_11db);
  analogSetPinAttenuation(UV_REF_PIN,   ADC_11db);
  analogSetPinAttenuation(DUST_ADC_PIN, ADC_11db);
  Serial.println("[INIT] ADC configured (12-bit, per-pin 11dB)");

  // ── I2C for ENS160+AHT2x+BMI160 ──────────────────────────────────────────
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);  // SDA=GPIO21, SCL=GPIO22
  // v3.9.32: one-time bus scan. This is diagnostic only and does not replace
  // the normal per-sensor preflight checks.
  Serial.println("[I2C DIAG] Startup scan: 0x38(AHT2x), 0x53(ENS160), 0x68(BMI160), 0x69(BMI160)");
  for (uint8_t diagAddr = 0x08; diagAddr <= 0x77; ++diagAddr) {
    if (diagAddr == 0x38 || diagAddr == 0x53 || diagAddr == 0x68 || diagAddr == 0x69) {
      uint32_t diagStartUs = micros();
      bool present = i2cDevicePresent(diagAddr);
      DBG_PRINTF("[I2C DIAG] scan 0x%02X -> %s (%lums err=%u SDA=%d SCL=%d)\n",
                 diagAddr, present ? "ACK" : "NO ACK",
                 (unsigned long)((micros() - diagStartUs) / 1000UL),
                 i2cLastWireError, i2cLastSdaLevel, i2cLastSclLevel);
    }
  }
  // CRITICAL: without a bounded timeout, Wire.requestFrom()/endTransmission()
  // can block indefinitely if a device doesn't ACK (e.g. BMI160 not yet
  // wired, floating SDA/SCL, bad joint). 50ms bounds every Wire call for the
  // rest of the sketch — belt-and-suspenders alongside the fix below.
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  // ── ENS160+AHT2x / BMI160 init — DELIBERATELY NOT DONE HERE ──────────────
  // Earlier versions called initENS()/initBMI160() directly in setup(), which
  // runs entirely on Core 1 BEFORE wifiConnect() below. If either device
  // failed to ACK on the bus (not yet wired, floating SDA/SCL, bad joint),
  // the I2C call could block long enough for the ESP32's own system
  // watchdog (TG0WDT — separate from the app-level task/interrupt
  // watchdogs discussed elsewhere in this file) to fire, producing an
  // endless "rst:0x7 (TG0WDT_SYS_RESET)" boot loop that never reached WiFi.
  // The Wire.setTimeOut(50) above bounds that specific hang, but the more
  // fundamental fix is architectural: I2C sensor init now happens EXCLUSIVELY
  // inside sensorTask (Core 0) — see the ENS160 block in sensorTask and the
  // BMI160 lazy-init block at the top of inertialNav(), both of which already
  // attempt initialisation on their very first call and retry periodically
  // thereafter if the device is absent. This guarantees WiFi on Core 1 can
  // NEVER be blocked by I2C, no matter what is or isn't wired to the bus —
  // matching the same principle already used for the CO sensor: nothing that
  // can stall waiting on hardware runs before WiFi starts.

  // ── GPS 1PPS interrupt (v2.3) ─────────────────────────────────────────────
  if (PPSsensorThere) {
    pinMode(PPS_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(PPS_PIN), ppsISR, RISING);
    Serial.println("[INIT] GPS PPS interrupt attached (GPIO5)");
  }

  // ── CO LEDC PWM ──────────────────────────────────────────────────────────
  if (COsensorThere) {
    // v3.9.4: explicit channel 0 keeps the CO heater in LEDC group 0.
    ledcAttachChannelSafe(CO_PWM_PIN, LEDC_FREQ_CO, LEDC_RES_CO, LEDC_CHANNEL_CO);
    ledcWriteSafe(CO_PWM_PIN, 0);
  }

  // [SUPERSEDED v2.4] JY-901 UART2 init removed — GPIO16/17 are free. BMI160
  // (the only IMU now) is initialised in the ENS160/BMI160 block below.

  // ── GPS — ATGM336H NMEA only, 9600 baud ──────────────────────────────────
  initGPS();

  // ── OLED (optional, shares I2C) ──────────────────────────────────────────
  if (DISPLAYON) {
    if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C))
      Serial.println("[WARN] OLED init failed");
    else { display.setTextColor(WHITE); display.clearDisplay(); display.display(); }
  }

  randomSeed(analogRead(0));

  // ── INMP441 I2S ───────────────────────────────────────────────────────────
  // Arduino-ESP32 3.x uses the ESP-IDF 5.x standard I2S driver. It is independent
  // of the ADC driver, so the old legacy-I2S ordering restriction no longer applies.
  if (INMPsensorThere) initINMP441();

  // ── Launch PPS LED task ───────────────────────────────────────────────────
  // v3.6: Keep the PPS LED timing independent from sensorTask. The task is
  // woken directly by the GPIO5 PPS ISR and produces one fixed 250ms pulse.
  xTaskCreatePinnedToCore(ppsLedTask, "ppsLedTask", 2048, NULL, 2,
                          &ppsLedTaskHandle, 1);

  // ── Launch sensor task on Core 0 ─────────────────────────────────────────
  // WiFi is connected on Core 1 (this setup() function) before CO startup,
  // so the WiFi driver is running during any long CO initialisation.
  xTaskCreatePinnedToCore(sensorTask, "sensorTask", 8192, NULL, 1, NULL, 0);

  // v3.9.18: independent Core-1 monitor. This task only observes loop progress;
  // it never resets the ESP32 and therefore cannot mask the original failure.
  xTaskCreatePinnedToCore(core1StallMonitorTask, "core1Mon", 3072, NULL, 2, NULL, 1);

  // ── WiFi + Blynk config ──────────────────────────────────────────────────
  // Start WiFi asynchronously. The previous wifiConnect() helper remains
  // available, but normal operation uses the non-blocking state machine so
  // Core 1 remains responsive while the station associates with the AP.
  if (WIFI) {
    lastWiFiCheck = millis() - WIFI_RECONNECT_MS;
    wifiStartConnect();
  }

  // ── CO sensor startup ────────────────────────────────────────────────────
  if (COsensorThere) {
    sens_val = sensor_reading_clean_air;
    if (!coSensorPresent()) {
      Serial.println("[WARN] CO sensor not detected (GPIO36 floating)");
      engMsg("CO: sensor absent — check A0 wiring and divider");
      if (xSemaphoreTake(dataMutex,pdMS_TO_TICKS(20))==pdTRUE) {
        sd.co_no_sensor=true; sd.status_flags|=STATUS_CO_NO_SNS;
        sd.co_ppm=SENSOR_UNAVAILABLE; xSemaphoreGive(dataMutex);
      }
    } else {
      engMsg("CO: sensor detected — starting closed-loop heater control");
    }
    startMeasurementPhase();
  }

  // ── BlynkTimer intervals ──────────────────────────────────────────────────
  blynkTimer.setInterval(BLYNK_SEND_FAST_MS, blynkSendFast);
  blynkTimer.setInterval(BLYNK_SEND_SLOW_MS, blynkSendSlow);
  blynkTimer.setInterval(1000UL, blynkSendV4);  // V4 diagnostic every 1 second
  // v3.9.43: slowed from 10000UL to BLYNK_SEND_DIAG_MS (30s). blynkSendDiagnostics()
  // writes 22 fields (V34-V60) every cycle — the single largest contributor to
  // Blynk server write load among all TX groups (see the v3.9.43 note at
  // BLYNK_SEND_DIAG_MS below). These are retained maxima/counters, not live
  // sensor readings, so they do not need a 10s cadence; nothing meaningful is
  // lost by checking them 3x less often. This reduces steady-state server-side
  // write load without touching BLYNK_SEND_FAST_MS/BLYNK_SEND_SLOW_MS/V4,
  // which carry the actual time-sensitive sensor/position data.
  blynkTimer.setInterval(BLYNK_SEND_DIAG_MS, blynkSendDiagnostics);
  blynkTimer.setInterval(MAP_SEND_INTERVAL_MS, blynkSendMap);

  #if CONNECTION_MODE == 0
    engMsgf("Setup OK v%s — Blynk transport: BOUNDED raw nonblocking", FIRMWARE_VERSION);
  #else
    engMsgf("Setup OK v%s — Blynk transport: SIMPLE BlynkSimpleEsp32", FIRMWARE_VERSION);
  #endif
  setupDone = true;
}

// Strictly non-blocking TCP reachability probe, hard-bounded by select().
// WiFiClient::setTimeout() only reliably bounds READ operations on the
// ESP32 Arduino core — the connect() phase itself can still block far
// longer than requested when the host is unreachable or the handshake
// hangs. That unbounded connect() is exactly what can trip the CPU1
// Interrupt WDT (~300ms) even though BLYNK_SERVER_PROBE_TIMEOUT_MS is set.
//
// v3.9.24 REWRITE — NON-BLOCKING STATE MACHINE:
// The previous implementation called lwip_select() with a timeout of up to
// several seconds, and since this ran on Core 1 — the SAME core that must
// keep servicing the live Blynk TCP session via Blynk.run() — that select()
// call stalled the entire loop() for its full duration. Every millisecond
// spent blocked in select() was a millisecond during which any inbound
// Blynk server response (including PING replies) went unread. This was
// confirmed as the direct cause of "Heartbeat timeout" disconnects even
// while the underlying WiFi/TCP link was otherwise healthy: the probe was
// starving the very socket it was trying to help recover.
//
// This rewrite splits the probe into three non-blocking steps, each of
// which is polled once per loop() pass and returns immediately:
//   1. blynkProbeStart()  — create the socket, kick off connect(), return.
//   2. blynkProbePoll()   — check (non-blocking) whether connect() finished.
//   3. blynkProbeAbort()  — close the socket if the caller gives up early.
// No call in this file blocks for more than a socket() or connect() syscall,
// both of which are O(microseconds) on lwIP for a non-blocking socket.
struct BlynkProbeState {
  int sock = -1;
  unsigned long startedAt = 0;
  bool active = false;
};
static BlynkProbeState blynkProbe;

// Begin a new non-blocking TCP probe. Returns false immediately if the
// socket/connect could not even be started (treated as an instant failure
// by the caller); otherwise the probe is now "active" and must be polled
// via blynkProbePoll() on subsequent loop() passes.
bool blynkProbeStart(const char* host, uint16_t port)
{
  if (blynkProbe.active) return true;  // already running — nothing to do

  IPAddress ip;
  // BLYNK_SERVER is a literal dotted-decimal IP, so parsing is pure string
  // work and cannot block. See historical note below on why hostByName()
  // is avoided here.
  if (!ip.fromString(host)) {
    if (!WiFi.hostByName(host, ip)) return false;
  }

  int sock = lwip_socket(AF_INET, SOCK_STREAM, 0);
  if (sock < 0) return false;

  int flags = lwip_fcntl(sock, F_GETFL, 0);
  lwip_fcntl(sock, F_SETFL, flags | O_NONBLOCK);

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port   = htons(port);
  addr.sin_addr.s_addr = (uint32_t)ip;

  int res = lwip_connect(sock, (struct sockaddr*)&addr, sizeof(addr));
  if (res == 0) {
    // Connected immediately (rare, e.g. loopback) — still go through the
    // active/poll path so the caller's state machine only has one exit.
    blynkProbe.sock = sock;
    blynkProbe.startedAt = millis();
    blynkProbe.active = true;
    return true;
  }
  if (errno == EINPROGRESS) {
    blynkProbe.sock = sock;
    blynkProbe.startedAt = millis();
    blynkProbe.active = true;
    return true;
  }

  // connect() failed synchronously (e.g. immediate ECONNREFUSED/ENETUNREACH).
  lwip_close(sock);
  return false;
}

// Poll an in-progress probe. Call this once per loop() pass while
// blynkProbe.active is true. Uses select() with a ZERO timeout, so this
// call always returns within microseconds regardless of connect state —
// it never blocks Core 1.
//   done  = true once the probe has a final answer (success, failure, or
//           timeoutMs exceeded)
//   ok    = only meaningful when done == true; true if the TCP connect
//           actually succeeded
bool blynkProbePoll(uint32_t timeoutMs, bool* done)
{
  *done = false;
  if (!blynkProbe.active) { *done = true; return false; }

  fd_set wfds; FD_ZERO(&wfds); FD_SET(blynkProbe.sock, &wfds);
  struct timeval tv; tv.tv_sec = 0; tv.tv_usec = 0;  // zero timeout: poll only
  int sel = lwip_select(blynkProbe.sock + 1, NULL, &wfds, NULL, &tv);

  if (sel > 0) {
    int soErr = 0; socklen_t len = sizeof(soErr);
    lwip_getsockopt(blynkProbe.sock, SOL_SOCKET, SO_ERROR, &soErr, &len);
    lwip_close(blynkProbe.sock);
    blynkProbe.active = false;
    *done = true;
    return (soErr == 0);
  }

  if (millis() - blynkProbe.startedAt >= timeoutMs) {
    // Overall probe timeout exceeded across however many loop() passes it
    // took to get here — give up, but this never cost more than a few
    // microseconds of Core 1 time on any single pass.
    lwip_close(blynkProbe.sock);
    blynkProbe.active = false;
    *done = true;
    return false;
  }

  // Still waiting — not done, caller should poll again next loop() pass.
  return false;
}

// Abandon an in-progress probe (e.g. caller state machine is resetting for
// an unrelated reason). Safe to call even if no probe is active.
void blynkProbeAbort()
{
  if (blynkProbe.active) {
    lwip_close(blynkProbe.sock);
    blynkProbe.active = false;
  }
}

// v3.9.17: Explicit Blynk protocol heartbeat.
//
// Why this exists:
// Blynk v0.6.1 normally sends PING when either incoming OR outgoing activity
// has been quiet for BLYNK_HEARTBEAT seconds. Our telemetry queue keeps
// outgoing traffic active, while the failure we observed was specifically a
// lack of incoming traffic: after ~63s the library printed "Heartbeat timeout"
// even though WiFi still reported WL_CONNECTED. That means the TCP/WiFi path
// was associated but no Blynk response reached the protocol layer.
//
// Sending a small protocol PING every 20s gives the LAN/server path a frequent
// request/response opportunity. PING is explicitly exempt from BLYNK_MSG_LIMIT
// in v0.6.1, so this cannot recreate the telemetry-burst problem.
// v3.9.42 FIX: removed the RX-staleness watchdog added in v3.9.40. It set
// blynkForceReconnect=true purely from "no bytes read in N seconds", but that
// can trip on a perfectly healthy, already-connected session (server just had
// nothing new to send and a PONG lagged past the threshold). Once tripped, the
// handshake-service code below re-enters its handshake path on an ALREADY-
// CONNECTED session and, if that doesn't resolve within
// BLYNK_HANDSHAKE_TIMEOUT_MS, calls Blynk.disconnect() + WiFi.disconnect() —
// a fully self-inflicted disconnect. This is what produced the
// "WiFi: reconnect (reason=8)" (ASSOC_LEAVE) log lines roughly 3 minutes after
// every successful connect: reason 8 is what the driver reports for OUR OWN
// WiFi.disconnect() call, not an external kick or weak signal. The pre-
// existing blynkProbeFailCount / blynkHandshakeFailCount escalation logic
// already exists to detect and recover from a genuinely dead session; that is
// kept, and is now serviced faster via the event-driven WiFi reconnect
// (v3.9.41). No separate staleness heuristic is layered on top of it.
static void blynkHeartbeatService()
{
  if (!Blynk.connected()) return;

  const unsigned long now = millis();
  if (now - lastBlynkForcePing < BLYNK_FORCE_PING_MS) return;

  // sendCmd() is public in BlynkProtocol v0.6.1 and PING is one of the
  // commands explicitly allowed even when the protocol message limiter is
  // active. Do not use virtualWrite() as a heartbeat: it has no guaranteed
  // server response and would reintroduce traffic pressure.
  Blynk.sendCmd(BLYNK_CMD_PING);
  lastBlynkForcePing = now;
  blynkForcePingCount++;

  DBG_PRINTF("[Blynk] Heartbeat PING sent #%lu\n",
                (unsigned long)blynkForcePingCount);
}

// ============================================================================
// LOOP — Core 1: WiFi + Blynk only
// All sensor I/O is in sensorTask (Core 0).
// Blynk.run() in loop() is the critical design decision that prevents
// the IWDT crash seen in all v1.x versions (where Blynk ran in a FreeRTOS
// task and Blynk.connect(timeout) spun for 5s blocking interrupt handlers).
// ============================================================================

void loop()
{
  loopState = LOOP_STATE_RUN;
  static uint32_t perfLastLoopStartUs = 0;
  uint32_t perfLoopStartUs = micros();
  core1WifiConnectedSnapshot = (WiFi.status() == WL_CONNECTED);
  core1BlynkConnectedSnapshot = Blynk.connected();
  if (perfLastLoopStartUs != 0)
    perfRecordMax(perfMaxLoopGapMs,
                  (uint32_t)((perfLoopStartUs - perfLastLoopStartUs) / 1000UL));
  perfLastLoopStartUs = perfLoopStartUs;


  core1StageBegin(CORE1_STAGE_BUZZER);
  buzzerService();
  core1StageEnd();

  if (WIFI) {
    loopState = LOOP_STATE_WIFI;
    core1StageBegin(CORE1_STAGE_WIFI_SERVICE);
    wifiService();
    core1StageEnd();

    if (WiFi.status() == WL_CONNECTED) {
      // Blynk v0.6.1 may attempt a long server connection from inside
      // Blynk.run() when the configured server is not yet connected. Do not
      // call Blynk.run() while the server is completely unreachable. Once the
      // bounded TCP probe succeeds, however, keep calling Blynk.run() on every
      // loop pass until the existing handshake finishes. This is important: the
      // first Blynk.run() starts the handshake, but it may return before the
      // handshake is complete. The previous code waited for the next retry
      // interval, which is why your second handshake was always ~7-10 seconds
      // later. No second handshake is needed — the same Blynk session is simply
      // serviced again until it reaches Blynk.connected().
      unsigned long nowBlynk = millis();

#if CONNECTION_MODE == 0
      // v3.9.24: the probe is now a non-blocking state machine spread across
      // loop() passes (blynkProbeStart/blynkProbePoll) instead of a single
      // call that blocked Core 1 for up to BLYNK_SERVER_PROBE_TIMEOUT_MS.
      // blynkProbeInFlight tracks whether we are mid-probe; while true we
      // skip straight to polling it below instead of starting a new one.
      if (!blynkProbeInFlight &&
          blynkConfigured && !blynkHandshakeActive &&
          nowBlynk >= blynkStartupHoldoffUntil &&
          (blynkConnectImmediate ||
           nowBlynk - lastBlynkConnectAttempt >= BLYNK_CONNECT_RETRY_MS) &&
          (blynkForceReconnect || !Blynk.connected())) {
        // v3.9.37: consume the explicit immediate-connect request now that the
        // probe is actually being started. Subsequent attempts use the normal retry interval.
        blynkConnectImmediate = false;
        lastBlynkConnectAttempt = nowBlynk;

        if (blynkForceReconnect) {
          // Do this again immediately before the probe. The goal is not merely
          // to configure the server; it is to guarantee that a stale protocol
          // object/socket cannot suppress the new connection attempt.
          Blynk.disconnect();
#if CONNECTION_MODE == 0
          _boundedBlynkTransport.disconnect();
#endif
          DBG_PRINTF("[Blynk] FORCED recovery probe — stale connected=%d cleared\n",
                     Blynk.connected() ? 1 : 0);
          // v3.9.40: give the new session a fresh RX-staleness window so it
          // isn't immediately re-flagged as stale before the new handshake
          // has had any chance to receive traffic.
          blynkLastRxMillis = millis();
        }

        // IMPORTANT: Blynk v0.6.1 Blynk.connect(timeout) is a blocking loop.
        // Even a nominal 1-second timeout can monopolize Core 1 long enough
        // to trigger the ESP32 Interrupt WDT when the TCP connection is not
        // ready. Probe the local Blynk TCP port first with a non-blocking
        // connect (see blynkProbeStart()/blynkProbePoll() above). Only start
        // Blynk.run() once the server has actually accepted a TCP
        // connection. This avoids the failure mode where an
        // unavailable/half-open Blynk server causes the CPU1 IWDT — and,
        // as of v3.9.24, without ever stalling Core 1 while polling.
        if (blynkProbeStart(BLYNK_SERVER, BLYNK_PORT)) {
          blynkProbeInFlight = true;
          // v3.9.24: unlike the old blocking probe, this no longer wraps
          // the whole multi-pass wait in one core1StageBegin/End pair —
          // that would incorrectly hold CORE1_STAGE_TCP_PROBE "open" across
          // many loop() passes while other stages (Blynk.run(), sensor
          // mutex service, etc.) actually execute, confusing the stall
          // monitor and V52/V53 diagnostics. Instead each poll below is
          // individually bracketed, so the recorded stage duration reflects
          // only the true (microsecond-scale) time actually spent inside
          // blynkProbePoll() on any single pass.
        } else {
          // Could not even start the probe (socket()/connect() failed
          // synchronously) — treat exactly like an immediate probe failure.
          if (blynkProbeFailCount < 255U) blynkProbeFailCount++;
          DBG_PRINTF("[Blynk] Server TCP probe failed to start — retry later (%u/%u)\n",
                        (unsigned)blynkProbeFailCount,
                        (unsigned)BLYNK_PROBE_FAILS_BEFORE_WIFI_RESET);
          if (blynkProbeFailCount >= BLYNK_PROBE_FAILS_BEFORE_WIFI_RESET) {
            DBG_PRINTLN("[Blynk] Repeated TCP probe failure — resetting Blynk/WiFi connection state");
            blynkProbeFailCount = 0;
            blynkHandshakeActive = false;
            blynkConfigured = false;
            Blynk.disconnect();
            WiFi.disconnect();
            wifiConnectInProgress = false;
            lastWiFiCheck = millis() - WIFI_RECONNECT_MS;
          }
        }
      }

      // Poll any in-flight probe. This costs microseconds per loop() pass —
      // select() below is called with a zero timeout — so Blynk.run() and
      // everything else in loop() keeps running normally while a probe is
      // pending, unlike the old blocking implementation.
      if (blynkProbeInFlight) {
        core1StageBegin(CORE1_STAGE_TCP_PROBE);
        bool probeDone = false;
        bool serverReachable = blynkProbePoll(BLYNK_SERVER_PROBE_TIMEOUT_MS, &probeDone);
        core1StageEnd();

        if (probeDone) {
          blynkProbeInFlight = false;

          if (!serverReachable) {
            if (blynkProbeFailCount < 255U) blynkProbeFailCount++;
            DBG_PRINTF("[Blynk] Server TCP probe failed — retry later (%u/%u)\n",
                          (unsigned)blynkProbeFailCount,
                          (unsigned)BLYNK_PROBE_FAILS_BEFORE_WIFI_RESET);

            // v3.9.8: repeated probe failures while WiFi remains associated can
            // leave the TCP/network state unable to recover until a hardware
            // reset. Do one clean Blynk/socket teardown and restart the WiFi
            // association after three consecutive failures. This does NOT reset
            // the ESP32 and does not affect the RTC checkpoint.
            if (blynkProbeFailCount >= BLYNK_PROBE_FAILS_BEFORE_WIFI_RESET) {
              DBG_PRINTLN("[Blynk] Repeated TCP probe failure — resetting Blynk/WiFi connection state");
              blynkProbeFailCount = 0;
              blynkHandshakeActive = false;
              blynkConfigured = false;
              Blynk.disconnect();
              WiFi.disconnect();
              wifiConnectInProgress = false;
              lastWiFiCheck = millis() - WIFI_RECONNECT_MS;
            }
          } else {
            blynkProbeFailCount = 0;
            // IMPORTANT:
            // Do NOT call Blynk.connect(timeout) here. Blynk v0.6.1 implements
            // connect() as a blocking loop and it has proved unreliable with this
            // local server even when the TCP port is reachable.
            //
            // The original firmware successfully established the Blynk session
            // through Blynk.run(). We preserve that behavior, but only allow
            // Blynk.run() to start the initial handshake after the bounded TCP
            // probe above has confirmed that the server is accepting connections.
            //
            // Once started, the handshake is NOT restarted every 10 seconds.
            // Blynk.run() is serviced on each loop pass until Blynk.connected()
            // becomes true. This is the normal way to advance the same Blynk
            // protocol session after its initial connection attempt.
            blynkHandshakeActive = true;
            blynkHandshakeStarted = millis();
            DBG_PRINTLN("[Blynk] TCP port open — starting Blynk.run() handshake");
          }
        }
        // else: still waiting on this probe — Core 1 stays free to run
        // Blynk.run(), sensor mutex service, etc. below/above as normal.
      }

      if (blynkHandshakeActive && (blynkForceReconnect || !Blynk.connected())) {
        loopState = LOOP_STATE_BLYNK;
        // v3.3: Blynk v0.6.1 performs blocking socket reads inside Blynk.run().
        // BLYNK_TIMEOUT_MS is deliberately limited to 3s above, so one call
        // cannot monopolise Core 1 long enough to trip the ESP32 idle/interrupt
        // watchdog. If the server needs more time, the SAME Blynk session is
        // serviced again on the next loop pass — this is not a new handshake.
        // The short delay/yield below also gives the Arduino/ESP32 system tasks
        // a scheduling opportunity between successive protocol steps.
        {
          core1StageBegin(CORE1_STAGE_BLYNK_HANDSHAKE);
          uint32_t perfBlynkRunStartUs = micros();
          Blynk.run();
          perfRecordMax(perfMaxBlynkRunMs,
                        (uint32_t)((micros() - perfBlynkRunStartUs) / 1000UL));
          core1StageEnd();
        }
        yield();

        if (Blynk.connected()) {
        loopState = LOOP_STATE_BLYNK;
          blynkHandshakeActive = false;
          blynkForceReconnect = false;
          blynkLastConnectedMillis = millis();
          blynkHandshakeFailCount = 0;
          blynkWifiRecoveryFailCount = 0;
          lastBlynkForcePing = millis();
          blynkForcePingCount = 0;
          // v3.9.43: see BLYNK_TX_POST_RECONNECT_GRACE_MS comment above —
          // hold off telemetry sends briefly after a fresh connection so a
          // backed-up queue does not immediately burst at a freshly-
          // recovering server.
          blynkTxGraceUntil = millis() + BLYNK_TX_POST_RECONNECT_GRACE_MS;
          DBG_PRINTF("[Blynk] Connected - Firmware %s\n", FIRMWARE_VERSION);
          engMsgf("Blynk connected - FW %s", FIRMWARE_VERSION);
        } else if (millis() - blynkHandshakeStarted >= BLYNK_HANDSHAKE_TIMEOUT_MS) {
          // The TCP probe succeeded, but the Blynk protocol handshake did not
          // finish in a bounded period. Stop servicing the failed session and
          // return to the normal retry state. This prevents an indefinitely
          // stuck connection attempt while still giving the working server
          // enough time to complete its handshake.
          blynkHandshakeActive = false;
          Blynk.disconnect();

          // v3.9.10: a successful TCP probe only proves that YOUR_BLYNK_SERVER_IP:8084
          // accepts TCP. The Blynk protocol still has to authenticate the
          // device. Do NOT tear down WiFi after the first login/handshake
          // timeout; doing that created the endless WiFi/Blynk reconnect loop
          // seen in v3.9.9. First and second failures only restart the Blynk
          // transport. After three consecutive handshake failures, reset the
          // WiFi association once. If three such WiFi recoveries fail, use the
          // existing safe software-reset path as a last-resort recovery.
          if (blynkHandshakeFailCount < 255U) blynkHandshakeFailCount++;
          blynkConfigured = true;
          blynkProbeFailCount = 0;
          lastBlynkConnectAttempt = millis();
          DBG_PRINTF("[Blynk] Handshake timeout — Blynk retry only (%u/%u)\n",
                        (unsigned)blynkHandshakeFailCount,
                        (unsigned)BLYNK_HANDSHAKE_FAILS_BEFORE_WIFI_RESET);

          if (blynkHandshakeFailCount >= BLYNK_HANDSHAKE_FAILS_BEFORE_WIFI_RESET) {
            blynkHandshakeFailCount = 0;
            if (blynkWifiRecoveryFailCount < 255U) blynkWifiRecoveryFailCount++;
            DBG_PRINTF("[Blynk] Repeated handshake failure — resetting WiFi/Blynk (%u/%u)\n",
                          (unsigned)blynkWifiRecoveryFailCount,
                          (unsigned)BLYNK_WIFI_RECOVERY_FAILS_BEFORE_ESP_RESET);
            blynkConfigured = false;
            Blynk.disconnect();
            // v3.9.24: defensively close any in-flight non-blocking probe
            // socket before WiFi is torn down (see identical note above).
            blynkProbeAbort();
            blynkProbeInFlight = false;
            WiFi.disconnect();
            wifiConnectInProgress = false;
            lastWiFiCheck = millis() - WIFI_RECONNECT_MS;

            if (blynkWifiRecoveryFailCount >= BLYNK_WIFI_RECOVERY_FAILS_BEFORE_ESP_RESET) {
              DBG_PRINTLN("[Blynk] WiFi recovery limit reached — software restart");
              Serial.flush();
              delay(20);
              esp_restart();
            }
          }
        }
      }

      if (Blynk.connected()) {
        blynkOfflineSince = 0;
        blynkHandshakeFailCount = 0;
        blynkWifiRecoveryFailCount = 0;
        // Normal connected-state servicing. BLYNK_TIMEOUT_MS=3s also bounds
        // any waiting read if the server disappears between loop iterations.
        {
          core1StageBegin(CORE1_STAGE_BLYNK_RUN);
          uint32_t perfBlynkRunStartUs = micros();
          Blynk.run();
          perfRecordMax(perfMaxBlynkRunMs,
                        (uint32_t)((micros() - perfBlynkRunStartUs) / 1000UL));
          core1StageEnd();
        }
        yield();

        // v3.9.17: keep an explicit protocol-level heartbeat independent of
        // telemetry traffic. This is the key fix for the observed 63s
        // "Heartbeat timeout" while WiFi remained associated.
        core1StageBegin(CORE1_STAGE_BLYNK_HEARTBEAT);
        blynkHeartbeatService();
        core1StageEnd();

        core1StageBegin(CORE1_STAGE_BLYNK_TIMER);
        blynkTimer.run();
        core1StageEnd();

        // Transmit at most one queued telemetry packet per pass.  This is
        // deliberately after BlynkTimer so the timer callbacks only enqueue
        // data and never monopolise Core 1 with a large burst of writes.
        core1StageBegin(CORE1_STAGE_BLYNK_TX);
        blynkTxService();
        core1StageEnd();

        // v3.9.42 DIAGNOSTIC ONLY — see blynkStatusLogPassive() above. Purely
        // observational; does not affect connection state.
        blynkStatusLogPassive();

        // v3.9.9: Blynk can transition from connected to disconnected inside
        // Blynk.run(). Do not leave that condition waiting for the much longer
        // WiFi reconnect timer. Start a bounded recovery timer immediately.
        if (!Blynk.connected()) {
          if (blynkOfflineSince == 0) {
            blynkOfflineSince = millis();
            DBG_PRINTLN("[Blynk] Connection lost — starting recovery timer");

            // v3.9.11 FIX: this was the one recovery path in the whole state
            // machine that did NOT close the transport socket (the probe-fail,
            // handshake-timeout, and 60s-offline paths all call Blynk.disconnect()
            // + _boundedBlynkWifiClient.stop() before allowing a new handshake).
            // Left as-is, the top-level fast-retry block below sees
            // !Blynk.connected() && !blynkHandshakeActive within one loop pass
            // and immediately starts a brand-new handshake attempt on the SAME
            // WiFiClient object while it may still hold a half-closed/stale TCP
            // session from the connection that just died. That stale socket
            // cannot recover without a full teardown. The bounded recovery
            // timer below ensures the socket is closed and a brief settle period
            // elapses before a new handshake is attempted.
            Blynk.disconnect();
          }
        } else {
          // v3.9.33: Do not deliberately tear down a healthy Blynk connection
          // on a fixed 3-minute timer. A forced refresh hides the real failure
          // mechanism and creates an avoidable reconnect opportunity. Keep the
          // connection alive until Blynk reports an actual transition/failure.
          const unsigned long connectedAge = millis() - blynkLastConnectedMillis;
          if (connectedAge > 0 && (connectedAge % 60000UL) < 20UL) {
            DBG_PRINTF("[Blynk] Healthy connection age=%lums\n",
                       (unsigned long)connectedAge);
          }
        }
      }

#else  // CONNECTION_MODE == 1
      // SIMPLE mode deliberately uses the stock BlynkSimpleEsp32 transport,
      // just like TEST.ino.  Do not run the raw TCP probe/handshake state
      // machine here; Blynk.run() owns connection establishment/retry.
      loopState = LOOP_STATE_BLYNK;
      core1StageBegin(CORE1_STAGE_BLYNK_RUN);
      uint32_t perfBlynkRunStartUs = micros();
      Blynk.run();
      perfRecordMax(perfMaxBlynkRunMs,
                    (uint32_t)((micros() - perfBlynkRunStartUs) / 1000UL));
      core1StageEnd();
      yield();

      if (Blynk.connected()) {
        blynkOfflineSince = 0;
        blynkHandshakeActive = false;
        blynkHandshakeFailCount = 0;
        blynkWifiRecoveryFailCount = 0;
        if (blynkLastConnectedMillis == 0) {
          blynkLastConnectedMillis = millis();
          lastBlynkForcePing = millis();
          blynkForcePingCount = 0;
          DBG_PRINTF("[Blynk SIMPLE] Connected - Firmware %s\n", FIRMWARE_VERSION);
          engMsgf("Blynk SIMPLE connected - FW %s", FIRMWARE_VERSION);
        }

        core1StageBegin(CORE1_STAGE_BLYNK_HEARTBEAT);
        blynkHeartbeatService();
        core1StageEnd();

        core1StageBegin(CORE1_STAGE_BLYNK_TIMER);
        blynkTimer.run();
        core1StageEnd();

        core1StageBegin(CORE1_STAGE_BLYNK_TX);
        blynkTxService();
        core1StageEnd();

        if (!Blynk.connected()) {
          if (blynkOfflineSince == 0) {
            blynkOfflineSince = millis();
            DBG_PRINTLN("[Blynk SIMPLE] Connection lost");
          }
          // Do not immediately call Blynk.disconnect(). In SIMPLE mode the
          // stock Blynk transport owns connection establishment/retry.
        }
      } else {
        if (blynkOfflineSince == 0) blynkOfflineSince = millis();
      }
#endif  // CONNECTION_MODE

      if (xSemaphoreTake(dataMutex,pdMS_TO_TICKS(5))==pdTRUE) {
        sd.status_flags|=STATUS_WIFI_OK; xSemaphoreGive(dataMutex);
      }
    }
  }

  // v3.9.1 note retained: the previous implementation deferred V55 until
  // Blynk callback processing had returned to loop(). v3.9.2 performs the
  // restart directly in BLYNK_WRITE(V55), with interrupts left enabled.

  // ── Application health monitor ───────────────────────────────────────────
  loopState = LOOP_STATE_HEALTH;
  core1StageBegin(CORE1_STAGE_HEALTH);
  // This does not replace the task watchdog. It provides a second, visible
  // diagnostic path and catches a sensor task that is alive but no longer
  // completing its normal work cycle.
  uint32_t hb = sensorTaskHeartbeat;
  unsigned long now = millis();
  if (hb != lastHealthHeartbeat) {
    lastHealthHeartbeat = hb;
    lastHeartbeatChangeMillis = now;
  } else if (setupDone && lastHeartbeatChangeMillis != 0 &&
             now - lastHeartbeatChangeMillis >= SENSOR_TASK_HEALTH_TIMEOUT_MS) {
    // Only report/recover once per timeout window. The task watchdog is the
    // primary recovery mechanism; this is a belt-and-suspenders safeguard.
    DBG_PRINTLN("[HEALTH] sensorTask heartbeat stalled — requesting restart");
    engMsg("HEALTH FAULT: sensor task stalled");
    lastHeartbeatChangeMillis = now;
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP.restart();
  }

  if (now - lastHealthReport >= HEALTH_REPORT_INTERVAL_MS) {
    perfReport();

    lastHealthReport = now;
    DBG_PRINTF("[HEALTH] heap=%u minHeap=%u largest=%u sensorHB=%lu WiFi=%s Blynk=%s PPS=%d\n",
                  ESP.getFreeHeap(), ESP.getMinFreeHeap(),
                  heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                  (unsigned long)sensorTaskHeartbeat,
                  WiFi.status() == WL_CONNECTED ? "OK" : "OFF",
                  Blynk.connected() ? "OK" : "OFF",
                  ppsIsLocked() ? 1 : 0);
    DBG_PRINTF("[WiFi HEALTH] attempts=%lu success=%lu consecutiveFail=%lu offlineAge=%lums eventCount=%lu gotIP=%lu lastDiscReason=%u channel=%d RSSI=%d BSSID=%s\n",
                  (unsigned long)wifiConnectAttempts,
                  (unsigned long)wifiSuccessfulConnections,
                  (unsigned long)wifiConsecutiveFailures,
                  (unsigned long)(wifiOfflineSince ? now - wifiOfflineSince : 0),
                  (unsigned long)wifiEventCount,
                  (unsigned long)wifiGotIpEventCount,
                  (unsigned)wifiLastDisconnectReason,
                  WiFi.channel(), WiFi.RSSI(), WiFi.BSSIDstr().c_str());
    DBG_PRINTF("[I2C HEALTH] SDA=%d SCL=%d probesFailed=%lu recoveries=%lu errors=%lu COphase=%u duty=%u heaterV=%.2f\n",
                  i2cLastSdaLevel, i2cLastSclLevel,
                  (unsigned long)i2cProbeFailCount,
                  (unsigned long)i2cBusRecoveryCount,
                  (unsigned long)perfI2cErrorCount,
                  (unsigned)co_phase, (unsigned)co_duty,
                  (double)lastCoHeaterV);
    DBG_PRINTF("[CORE1] stage=%s max=%lums stalls=%lu\n",
                  core1StageText(core1StageId),
                  (unsigned long)core1MaxStageMs,
                  (unsigned long)core1StallCount);
    DBG_PRINTF("[Blynk HEALTH] connectedAge=%lums lastTxAttemptAge=%lums lastTxSuccessAge=%lums offlineAge=%lums lastRxAge=%lums\n",
                  (unsigned long)(blynkLastConnectedMillis ? now - blynkLastConnectedMillis : 0),
                  (unsigned long)(blynkLastTxAttemptMillis ? now - blynkLastTxAttemptMillis : 0),
                  (unsigned long)(blynkLastTxSuccessMillis ? now - blynkLastTxSuccessMillis : 0),
                  (unsigned long)(blynkOfflineSince ? now - blynkOfflineSince : 0),
                  (unsigned long)(blynkLastRxMillis ? now - blynkLastRxMillis : 0));
    DBG_PRINTF("[Blynk TX DIAG] calls=%lu lastV=V%d lastLen=%u last=%lums max=%lums\n",
                  (unsigned long)blynkTxCallCount, (int)blynkTxLastVPin,
                  (unsigned)blynkTxLastValueLen, (unsigned long)blynkTxLastCallMs,
                  (unsigned long)blynkTxMaxCallMs);
    DBG_PRINTF("[Blynk TRANSPORT DIAG] writeCalls=%lu writeLast=%lums writeMax=%lums writeZero=%lu readCalls=%lu readLast=%lums readMax=%lums\n",
                  (unsigned long)blynkTransportWriteCalls,
                  (unsigned long)blynkTransportWriteLastMs,
                  (unsigned long)blynkTransportWriteMaxMs,
                  (unsigned long)blynkTransportWriteZero,
                  (unsigned long)blynkTransportReadCalls,
                  (unsigned long)blynkTransportReadLastMs,
                  (unsigned long)blynkTransportReadMaxMs);
    DBG_PRINTF("[Blynk NET SUMMARY] connects=%lu failures=%lu EAGAIN=%lu writeTimeouts=%lu socketErrors=%lu lastErr=%d lastSOERR=%d sndbuf=%d localPort=%u remotePort=%u age=%lums keepalive=%s\n",
                  (unsigned long)blynkTransportConnectCalls,
                  (unsigned long)blynkTransportConnectFailures,
                  (unsigned long)blynkTransportWriteEagain,
                  (unsigned long)blynkTransportWriteTimeouts,
                  (unsigned long)blynkTransportSocketErrors,
                  (int)blynkTransportLastErrno, (int)blynkTransportLastSoError,
                  (int)blynkTransportLastSndBuf,
                  (unsigned)blynkTransportLastLocalPort, (unsigned)blynkTransportLastRemotePort,
                  (unsigned long)blynkTransportConnectionAgeMs,
                  blynkTransportKeepaliveConfigured ? "ON" : "OFF");
    DBG_PRINTF("[Blynk NET SUMMARY] lastFailureAge=%lums\n",
                  (unsigned long)blynkTransportLastFailureAgeMs);
    DBG_PRINTF("[Blynk] heartbeatPings=%lu nextIn=%lums WiFiSleep=%s txCalls=%lu txLastV=V%d txLastLen=%u txLast=%lums txMax=%lums writeLast=%lums writeMax=%lums readMax=%lums\n",
                  (unsigned long)blynkForcePingCount,
                  (unsigned long)(BLYNK_FORCE_PING_MS - (now - lastBlynkForcePing)),
                  WIFI_SLEEP ? "ON" : "OFF",
                  (unsigned long)blynkTxCallCount,
                  (int)blynkTxLastVPin,
                  (unsigned)blynkTxLastValueLen,
                  (unsigned long)blynkTxLastCallMs,
                  (unsigned long)blynkTxMaxCallMs,
                  (unsigned long)blynkTransportWriteLastMs,
                  (unsigned long)blynkTransportWriteMaxMs,
                  (unsigned long)blynkTransportReadMaxMs);
  }
  // Persistent crash checkpoint: RTC SRAM only, once per second.
  // If Core 1 stalls/crashes, this naturally stops advancing and the next boot
  // sees the last known-good checkpoint.
  core1StageEnd();
  core1StageBegin(CORE1_STAGE_RTC);
  rtcCheckpointService();
  core1StageEnd();

}
