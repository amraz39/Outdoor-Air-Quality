# Outdoor Air Quality Station — ESP32 Dashboard for Windows PC
# v2.21 — Red stale INAV map trail
#   - Plot IMU STALE positions in red and stop adding points on LOST.
#
# v2.20 — Coherent history, graph hover and CO health
#   - Graph V61/V62 history and live values, with hover details.
#   - Show a valid CO reading with no reported fault in green.
#
# v2.19 — Show the assumed-baseline CO signal index prominently
#   - The relative estimate is not calibrated CO concentration.
#
# v2.18 — Correct CO low-side feedback display
#   - Show calibrated A1 node and endpoints independently of heater estimate.
#
# v2.17 — Group CO readings and show divider-side heater feedback
#   - Place all CO readings together; display estimated A1 ADC-side voltage.
#
# v2.16 — Dust pulse comparison
#   - Display matched LED-on/off ADC readings from V61.
#
# v2.15 — Match coherent polling to firmware
#   - Poll V61/V62 at the firmware's five-second publication cadence.
#
# v2.14 — Coherent sensor display
#   - Render grouped sensors from a matched V61/V62 snapshot.
#   - Show UV and dust raw diagnostics from extended V61.
#
# v2.13 — Expanded health indicators
#   - Adds SYSTEM and individual sensor indicators based on available telemetry.
#   - SYSTEM checks V20 Wi-Fi and the V4 heartbeat; it is not a per-core test.
#
# v2.12 — Compact remote controls
#   - Moves the V4 live diagnostic card below the RTC checkpoint.
#
# v2.11 — Compact diagnostics layout
#   - Places system health beside the messages to reduce section height.
#
# v2.10 — Redesigned System Health Core
#   - Enlarges and centers the health display and integrates V20 status chips.
#   - Treats CO not detected as unavailable; a reported CO fault remains a fault.
#
# v2.9 — System Health Core
#   - Adds an overall health indicator and subsystem status chips to the
#     diagnostics card, using V20 and the existing live-connection checks.
#   - Shows unknown when live telemetry or V20 is unavailable; CO is labelled
#     as having no reported fault rather than a confirmed healthy state.
#
# v2.8 — Closer view of recorded locations
#   - Show All Points zooms closer for a single location and uses less
#     padding when fitting multiple points.
#
# v2.7 — Guard map bounds at projection limits
#   - Clamps trail bounds to the map projection and centers degenerate bounds
#     so Show All Points does not trigger an invalid bounding box callback.
#
# v2.6 — Map overview and point fitting
#   - Opens the map at a world overview before a live location is available.
#   - Show All Points centers a single location and fits repeated or aligned
#     points with padding so the map widget accepts their bounds.
#
# v2.5 — Fresh location on startup
#   - Starts with an empty map and suppresses cached GPS and INAV coordinates
#     until the location changes during this session and the device is live.
#   - Other dashboard data can still reload from the server.
#
# v2.4 — Map tile updates
#   - Uses an app-specific identity, visible OpenStreetMap attribution,
#     local tile caching, and no background tile prefetching.
#
# v2.3 — Opt-in RPi5 transport capture
#   - Adds a compact V66 control card for a server-side capture of Blynk/TCP
#     timing. The server keeps the authoritative CSV; V67 is the live mirror.
#   - OFF polling is deliberately sparse. RECORDING mode checks V66/V67 once
#     per second, displays the remaining 30-minute window and journals each new
#     server event in the dashboard's existing rolling 24-hour CSV.
#
# v2.2 — Lock-safe durable diagnostic journal
#
# v2.2 changes:
#   - A viewer such as Excel can lock the main CSV without terminating the
#     journal worker. Rows are durably spooled to aq_station_events.pending.csv
#     and merged, in order, when the main CSV becomes writable again.
#   - The GUI warns once when primary-CSV writing is blocked and confirms when
#     normal writing resumes and the pending backlog has been merged.
#   - Retry occurs during every event and maintenance cycle; closing the
#     dashboard leaves any unmerged sidecar intact for the next launch.
#
# v2.1 — Complete Blynk/server disruption timing
#
# v2.1 changes:
#   - Every diagnostic episode now carries explicit started_utc and ended_utc
#     fields; its END row contains the measured duration in seconds.
#   - Adds CONNECTION_DISRUPTION, matching the dashboard's strict connection
#     indication, while retaining separate server-status, Blynk-session,
#     V4-read, live-telemetry and coherent-stream episodes for root-cause work.
#   - Adds outage_cause and migrates the existing v2.0 CSV schema in place so
#     the current rolling 24-hour history is not discarded.
#
# v2.0 — Rolling 24-hour diagnostic event journal
#
# v2.0 changes:
#   - Creates diag/aq_station_events.csv beside the script/executable.
#   - Records transition episodes for server, Blynk-session, V4 telemetry,
#     coherent-record, ESP32 reset, status-flag, RSSI and reset-command events.
#   - Uses UTC timestamps, confidence labels and START/END episode IDs so a
#     telemetry pause is not mislabeled as a Blynk reconnect.
#   - Retains only the newest 24 hours through periodic atomic CSV pruning.
#
# v1.9 — Four-second V4 loss indication and clean connected text
#
# v1.9 changes:
#   - A reachable but non-advancing V4 is authoritative evidence of a stalled
#     stream; the slower V61/V62 path can no longer mask it for 12 seconds.
#   - V61/V62 is used only when the V4 HTTP read itself is unavailable.
#   - CONNECTED no longer displays the internal ``check: ...`` evidence text.
#
# v1.8 — Isolated one-second V4 diagnostic display
#
# v1.8 changes:
#   - The one-second health worker now sends V4 through its own GUI queue item.
#   - Only DIAG (App/Telem. RND# Alive) is redrawn from that one-second value.
#   - V4 is removed from the five-second full-data sweep, preventing duplicate
#     reads and preventing the general UI refresh from overwriting the widget.
#
# v1.7 — One-second V4 heartbeat with V61/V62 fallback
#
# v1.7 changes:
#   - A dedicated health worker polls deterministic V4 once per second.
#   - Three consecutive V4 arrivals are buffered; the first is a baseline and
#     the next two confirm that the stream continues to advance.
#   - An advancing V4 is the primary live-stream proof; a newly matched
#     V61/V62 record key is the fallback if V4 is delayed or unavailable.
#   - CONNECTED still requires isHardwareConnected=TRUE as an independent
#     condition. Cached values or either liveness signal alone are insufficient.
#
# v1.6 — Strict Blynk-link AND live-telemetry connection health
#
# v1.6 changes:
#   - CONNECTED now requires BOTH isHardwareConnected=TRUE from the Blynk
#     server AND a changing ESP32 datastream within its freshness window.
#   - Cached virtual-pin values and a server TRUE response alone can no longer
#     make a stalled device appear connected.
#   - The UI distinguishes an unavailable/offline Blynk link from a connected
#     Blynk session that is not delivering fresh ESP32 telemetry.
#   - Live graph samples are recorded only when the ESP32 stream advances.
#
# v1.5 — Safe edge-armed V55 reset sequence for ESP32 firmware v3.9.212
#
# v1.5 changes:
#   - Remote reset now sends 0 -> 1 -> 0. The leading LOW arms the firmware,
#     preventing a retained/replayed V55 HIGH from causing a reset loop.
#
# v1.4 — Live-graph and connection-health refactor
#
# v1.4 changes:
#   - Graphs merge server history with bounded live samples from this session.
#   - Connection state honors isHardwareConnected beyond startup and falls
#     back to actual telemetry changes when the endpoint is unavailable.
#   - Data, status, graph, and control workers use separate HTTP sessions.
#   - Tk variables are no longer read from background threads, and a graph
#     exception can no longer permanently suppress future refreshes.
#
# Connects to your local Blynk server and displays every virtual pin
# published by the ESP32 firmware:
#
#   - GPS / IMU / INAV navigation block
#   - Live environmental + air-quality sensor tiles
#   - Messages section (V61, V62) shown above Sensor History
#   - 2x2 history graphs for TVOC / eCO2 / CO / Dust with a shared
#     selectable time range (1h / 3h / 24h / 48h / 168h)
#   - Full engineering/diagnostic pin readout (V19, V20, V34, V35-V51),
#     with V19 (Engineering Message), V34 (Reset Reason), and V51 (RTC
#     Checkpoint) each shown as their own titled label + single value line
#   - Local-only CLEAR button + automatic on-startup clear: resets all
#     displayed numeric values to 0.0 and text values to "NaN" in this
#     application only (no Blynk/ESP32 traffic; next poll repopulates
#     real data as usual)
#   - Remote hard-reset button (V55: 0 -> 1 -> 0)
#   - Location panel (GPS + fused INAV position) with a simple trail plot
#     and an "Open in Google Maps" shortcut
#
# ============================================================
# REQUIRED FILES
# ============================================================
#
# Place next to this script a secrets.h containing at least:
#
#   #define WIFI_SSID           "yourssid"
#   #define WIFI_PASS           "yourpass"
#   #define BLYNK_AUTH          "yourtoken"
#   #define BLYNK_SERVER        "192.168.x.x"
#   #define BLYNK_PORT          8084
#
# secrets.h contains credentials, so add it to .gitignore before pushing
# this project to GitHub — only aq_dashboard.py and requirements.txt
# are meant to be public.
#
# ============================================================
# REQUIRED PYTHON PACKAGES
# ============================================================
#
#   pip install requests customtkinter matplotlib numpy
#
# ============================================================

import math
from coherent_telemetry import parse_pair, parse_graph_history, SENSOR_FIELDS, format_transport_indicator, parse_diagnostic_timings
from led_indicator import led_states
from graph_tools import darken_hex, gap_indexes, zoom_limits
from telemetry_capture import CsvCapture
import os
import re
import csv
import gzip
import io
import json
import queue
import sys
import threading
import time
import uuid
import webbrowser
from collections import deque
from datetime import datetime, timedelta, timezone
from pathlib import Path

import requests
import numpy as np
import customtkinter as ctk
from tkinter import messagebox, filedialog
import tkinter as tk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.backend_bases import MouseEvent
import matplotlib.dates as mdates
import tkintermapview
from PIL import Image, ImageTk
from email.utils import formatdate

# ============================================================
# SECRETS.H PARSING
# ============================================================


def _read_secrets_value(key, quoted=True):
    if not os.path.exists("secrets.h"):
        raise FileNotFoundError("secrets.h not found")
    with open("secrets.h", "r", encoding="utf-8") as f:
        content = f.read()
    if quoted:
        pattern = rf'{key}\s+"([^"]+)"'
    else:
        pattern = rf'{key}\s+"?([0-9]+)"?'
    match = re.search(pattern, content)
    if not match:
        raise ValueError(f"{key} not found in secrets.h")
    return match.group(1)


WIFI_SSID = _read_secrets_value("WIFI_SSID", quoted=True)
BLYNK_AUTH = _read_secrets_value("BLYNK_AUTH", quoted=True)
BLYNK_SERVER = _read_secrets_value("BLYNK_SERVER", quoted=True)
BLYNK_PORT = _read_secrets_value("BLYNK_PORT", quoted=False)
BLYNK_REMOTE_HOST = _read_secrets_value("BLYNK_REMOTE_HOST", quoted=True)
BLYNK_REMOTE_PORT = _read_secrets_value("BLYNK_REMOTE_PORT", quoted=False)

# ============================================================
# CONFIGURATION
# ============================================================

FAST_POLL_MS = 5000          # matches FAST telemetry tier on the ESP32
HEALTH_POLL_MS = 1000        # lightweight V4 + Blynk status check
GRAPH_REFRESH_MS = 60000     # how often server-side history is re-fetched
LIVE_GRAPH_DRAW_MS = 5000    # redraw cached history + current session samples
LIVE_GRAPH_SAMPLE_S = 30.0   # bound graph memory while preserving trends
HTTP_TIMEOUT_S = 4
HEALTH_HTTP_TIMEOUT_S = 1.0

# Rolling diagnostic journal. Event rows are retained for exactly 24 hours;
# continuous telemetry samples are intentionally not written here.
EVENT_RETENTION_HOURS = 24
EVENT_PRUNE_INTERVAL_S = 300.0
EVENT_STARTUP_GRACE_S = 5.0
EVENT_RSSI_WEAK_DBM = -72
EVENT_RSSI_RECOVER_DBM = -68
EVENT_PAIR_MISMATCH_POLLS = 2
JOURNAL_ALERT_QUEUE = queue.Queue()


def _application_directory():
    """Return a stable writable directory for script and packaged-EXE runs."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


DIAG_DIRECTORY = _application_directory() / "diag"
EVENT_CSV_PATH = DIAG_DIRECTORY / "aq_station_events.csv"

# V4 is a rolling diagnostic/telemetry counter sent by the ESP32.
# Firmware v3.9.214 publishes a deterministic V4 heartbeat once per second.
# The dashboard checks it once per second and allows normal LAN/poll jitter.
# The full data worker polls every five seconds, so matching V61/V62 keys use a
# wider fallback window. A successful GET or an initial cached value is never
# sufficient: the observed value/key must advance after its baseline.
LIVE_TELEM_PIN = 4
HEARTBEAT_TIMEOUT_S = 3.5
HEARTBEAT_CONFIRM_WINDOW_S = 4.0
PAIR_FALLBACK_TIMEOUT_S = 12.0

UNAVAILABLE_THRESHOLD = -998.0   # firmware uses -999.0f as SENSOR_UNAVAILABLE

# ============================================================
# VIRTUAL PIN MAP  (must match AirQualityOutdoor_ESP32_Blynk.ino)
# ============================================================

GPS_PINS = {"lat": 12, "lng": 13, "sats": 14, "hdop": 17, "pps": 26}
IMU_PINS = {"roll": 8, "pitch": 9, "yaw": 10, "temp": 11}
INAV_PINS = {"state": 27, "lat": 28, "lng": 29, "alt": 30, "speed": 31, "heading": 32}

SENSOR_PINS = {
    "co_ppm": 2, "co_phase": 6, "co_raw": 7, "co_heater_v": 25,
    "humidity": 15, "temperature": 16,
    "sound_db": 1, "uvi": 3, "tvoc": 5, "dust": 18, "eco2": 23, "aqi": 24,
    # RSSI/quality are useful only while the ESP32 connection is live.
    # Blynk may return their last cached values after disconnect.
    "rssi": 21, "wifi_qual": 22,
}

MISC_PINS = {"eng_msg": 19, "status_flags": 20, "msg_v61": 61, "msg_v62": 62}

# V4 is used by the app/telemetry layer as a rolling diagnostic counter.
# It is displayed in the diagnostic message card and is always replaced
# with the newest value rather than accumulated as history.
APP_TELEM_RND_PIN = LIVE_TELEM_PIN

DIAG_PINS = {
    "reset_reason": 34,
    "pps_count": 35, "pps_age_ms": 36, "loop_gap_max": 37, "sensor_cycle_max": 38,
    "blynk_run_max": 39, "gps_feed_max": 40, "i2c_path_max": 41,
    "fast_send_max": 42, "slow_send_max": 43, "pps_led_max": 44,
    "i2c_device": 45, "i2c_op": 46, "i2c_errors": 47,
    "aht21_max": 48, "ens160_max": 49, "bmi160_max": 50,
    "rtc_checkpoint": 51, "current_timings": 69,
}

# Graph keys match the same coherent values shown in the sensor panels.
# CO is the signal index, not calibrated CO ppm; never merge it with V2 ppm.
GRAPH_PINS = {
    "TVOC (ppb)": "tvoc",
    "eCO2 (ppm)": "eco2",
    "CO signal index": "co_relative_index",
    "Dust (mg/m³)": "dust",
}
GRAPH_VALUE_KEYS = {key: key for key in GRAPH_PINS.values()}

RESET_PIN = 55
TRANSPORT_CAPTURE_CONTROL_PIN = 66
TRANSPORT_CAPTURE_EVENT_PIN = 67
TRANSPORT_CAPTURE_MAX_S = 30 * 60
TRANSPORT_CAPTURE_ACTIVE_POLL_S = 1.0
TRANSPORT_CAPTURE_IDLE_POLL_S = 15.0

# Sensor pin maps above stay available to other clients and history graphs.
# Live sensor tiles are sourced exclusively from matched V61/V62 records.
ALL_READ_PINS = {}
ALL_READ_PINS.update(MISC_PINS)
ALL_READ_PINS.update(DIAG_PINS)

INAV_STATE_NAMES = {
    0: "GPS FIX", 1: "IMU RECENT", 2: "IMU STALE", 3: "LOST", 4: "NO FIX YET",
}
INAV_STATE_COLORS = {
    0: "#22c55e", 1: "#22d3ee", 2: "#f59e0b", 3: "#ef4444", 4: "#64748b",
}
I2C_DEVICE_NAMES = {0: "NONE", 1: "ENS160", 2: "AHT21", 3: "BMI160"}
I2C_OP_NAMES = {0: "NONE", 1: "READ", 2: "MEAS/CMD", 3: "CONFIG"}

STATUS_FLAGS = [
    (1 << 0, "WiFi OK"),
    (1 << 1, "GPS OK"),
    (1 << 2, "IMU OK"),
    (1 << 3, "ENS160 OK"),
    (1 << 4, "CO FAULT"),
    (1 << 5, "GPS FAULT"),
    (1 << 6, "IMU STUCK"),
    (1 << 7, "ENS160 FAULT"),
    (1 << 8, "CO NO SENSOR"),
]
# Flags where the bit being SET is a good/OK condition (green when set).
STATUS_GOOD_WHEN_SET = {1 << 0, 1 << 1, 1 << 2, 1 << 3}

# ============================================================
# ROLLING 24-HOUR DIAGNOSTIC EVENT JOURNAL
# ============================================================

EVENT_CSV_FIELDS = (
    "timestamp_utc", "episode_id", "event_phase", "event_type", "severity",
    "started_utc", "ended_utc", "duration_seconds", "outage_cause",
    "blynk_status", "v4_available", "v4_fresh", "v4_value",
    "pair_gps_unix", "pair_device_ms", "reset_reason", "status_flags",
    "rssi_dbm", "confidence", "details",
)


def _utc_now_text():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace(
        "+00:00", "Z")


def _parse_utc_text(value):
    try:
        return datetime.fromisoformat(str(value).replace("Z", "+00:00"))
    except (TypeError, ValueError):
        return None


class EventJournal:
    """Serialize diagnostic events and atomically enforce 24-hour retention."""

    def __init__(self, path, alert_queue=None):
        self.path = Path(path)
        self.pending_path = self.path.with_name(
            f"{self.path.stem}.pending{self.path.suffix}")
        self._main_blocked = False
        self._alert_queue = alert_queue
        self._queue = queue.Queue()
        self._accepting = True
        self._close_lock = threading.Lock()
        self._thread = threading.Thread(
            target=self._run, name="aq-event-journal", daemon=True)
        self._thread.start()

    def _notify(self, state, message):
        if self._alert_queue is not None:
            self._alert_queue.put((state, message))

    def log(self, event_type, event_phase="OBSERVED", severity="INFO",
            episode_id="", duration_seconds="", confidence="confirmed",
            **context):
        if not self._accepting:
            return
        row = {name: "" for name in EVENT_CSV_FIELDS}
        row.update({
            "timestamp_utc": _utc_now_text(),
            "episode_id": episode_id or uuid.uuid4().hex,
            "event_phase": event_phase,
            "event_type": event_type,
            "severity": severity,
            "duration_seconds": duration_seconds,
            "confidence": confidence,
        })
        for key in EVENT_CSV_FIELDS:
            if key in context and context[key] is not None:
                value = context[key]
                if isinstance(value, bool):
                    value = "true" if value else "false"
                row[key] = str(value).replace("\r", " ").replace("\n", " ")
        self._queue.put(row)

    def close(self):
        """Flush a final shutdown event without delaying normal GUI work."""
        with self._close_lock:
            if not self._accepting:
                return
            self.log("DASHBOARD_STOPPED", details="Normal GUI shutdown")
            self._accepting = False
            self._queue.put(None)
        self._thread.join(timeout=2.0)

    def _prepare_file(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists() and self.path.stat().st_size:
            try:
                with self.path.open("r", newline="", encoding="utf-8") as handle:
                    reader = csv.DictReader(handle)
                    header = reader.fieldnames or []
                    existing_rows = list(reader)
                if tuple(header) != EVENT_CSV_FIELDS:
                    # v2.1 is an additive schema. Preserve older journal rows
                    # in place when all their columns are still recognized.
                    if header and set(header).issubset(set(EVENT_CSV_FIELDS)):
                        temporary = self.path.with_suffix(self.path.suffix + ".tmp")
                        with temporary.open(
                                "w", newline="", encoding="utf-8") as handle:
                            writer = csv.DictWriter(
                                handle, fieldnames=EVENT_CSV_FIELDS)
                            writer.writeheader()
                            for old_row in existing_rows:
                                writer.writerow({
                                    key: old_row.get(key, "")
                                    for key in EVENT_CSV_FIELDS
                                })
                            handle.flush()
                            os.fsync(handle.fileno())
                        os.replace(temporary, self.path)
                    else:
                        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
                        self.path.replace(self.path.with_name(
                            f"{self.path.stem}.incompatible-{stamp}.csv"))
            except OSError:
                pass
        if not self.path.exists() or self.path.stat().st_size == 0:
            with self.path.open("w", newline="", encoding="utf-8") as handle:
                csv.DictWriter(handle, fieldnames=EVENT_CSV_FIELDS).writeheader()
        self._flush_pending()
        self._prune()

    def _append_main(self, rows):
        with self.path.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=EVENT_CSV_FIELDS)
            writer.writerows(rows)
            handle.flush()

    def _spool(self, row):
        """Durably retain a row when another application locks the main CSV."""
        needs_header = (
            not self.pending_path.exists() or
            self.pending_path.stat().st_size == 0)
        with self.pending_path.open(
                "a", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=EVENT_CSV_FIELDS)
            if needs_header:
                writer.writeheader()
            writer.writerow(row)
            handle.flush()
            os.fsync(handle.fileno())

    def _flush_pending(self):
        """Merge the durable sidecar once the primary CSV is writable."""
        if (not self.pending_path.exists() or
                self.pending_path.stat().st_size == 0):
            return True
        try:
            with self.pending_path.open(
                    "r", newline="", encoding="utf-8") as handle:
                rows = [
                    {key: row.get(key, "") for key in EVENT_CSV_FIELDS}
                    for row in csv.DictReader(handle)
                ]
            if rows:
                self._append_main(rows)
            self.pending_path.unlink(missing_ok=True)
            if self._main_blocked:
                message = "Diagnostic event journal resumed; pending rows merged."
                print(message, file=sys.stderr)
                self._notify("resumed", message)
            self._main_blocked = False
            return True
        except OSError as exc:
            if not self._main_blocked:
                message = (f"Diagnostic CSV cannot currently be written. "
                           f"Events remain safely retained in "
                           f"{self.pending_path.name} and will be merged "
                           f"automatically after the file is unlocked.\n\n{exc}")
                print(message, file=sys.stderr)
                self._notify("blocked", message)
            self._main_blocked = True
            return False

    def _append(self, row):
        # Preserve ordering: once a sidecar exists, append the new row there
        # before attempting to merge the complete backlog.
        if self.pending_path.exists():
            self._spool(row)
            self._flush_pending()
            return
        try:
            self._append_main([row])
            self._main_blocked = False
        except OSError as exc:
            self._spool(row)
            if not self._main_blocked:
                message = (f"Diagnostic CSV cannot currently be written. "
                           f"Events are safely retained in "
                           f"{self.pending_path.name} and will be merged "
                           f"automatically after the file is unlocked.\n\n{exc}")
                print(message, file=sys.stderr)
                self._notify("blocked", message)
            self._main_blocked = True

    def _prune(self):
        if not self.path.exists():
            return
        cutoff = datetime.now(timezone.utc) - timedelta(hours=EVENT_RETENTION_HOURS)
        retained = []
        try:
            with self.path.open("r", newline="", encoding="utf-8") as handle:
                for row in csv.DictReader(handle):
                    stamp = _parse_utc_text(row.get("timestamp_utc"))
                    if stamp is not None and stamp >= cutoff:
                        retained.append({key: row.get(key, "") for key in EVENT_CSV_FIELDS})
            temporary = self.path.with_suffix(self.path.suffix + ".tmp")
            with temporary.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=EVENT_CSV_FIELDS)
                writer.writeheader()
                writer.writerows(retained)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, self.path)
        except OSError as exc:
            print(f"Diagnostic event journal prune failed: {exc}", file=sys.stderr)

    def _run(self):
        try:
            self._prepare_file()
            next_prune = time.monotonic() + EVENT_PRUNE_INTERVAL_S
            while True:
                timeout = max(0.1, next_prune - time.monotonic())
                try:
                    row = self._queue.get(timeout=timeout)
                except queue.Empty:
                    row = "PRUNE"
                if row is None:
                    break
                if row == "PRUNE":
                    self._flush_pending()
                    self._prune()
                    next_prune = time.monotonic() + EVENT_PRUNE_INTERVAL_S
                    continue
                self._append(row)
                if time.monotonic() >= next_prune:
                    self._flush_pending()
                    self._prune()
                    next_prune = time.monotonic() + EVENT_PRUNE_INTERVAL_S
            self._flush_pending()
            self._prune()
        except Exception as exc:
            # Diagnostics must never take down the monitoring dashboard.
            print(f"Diagnostic event journal disabled: {exc}", file=sys.stderr)


class DiagnosticEventMonitor:
    """Convert polled values into clearly classified transition episodes."""

    def __init__(self, journal):
        self.journal = journal
        self.lock = threading.Lock()
        self.started_at = time.monotonic()
        self.health_enabled = False
        self.active = {}
        self.context = {
            "blynk_status": "unknown", "v4_available": "", "v4_fresh": "",
            "v4_value": "", "pair_gps_unix": "", "pair_device_ms": "",
            "reset_reason": "", "status_flags": "", "rssi_dbm": "",
        }
        self.last_device_ms = None
        self.last_reset_reason = None
        self.last_status_flags = None
        self.last_pair_key = None
        self.last_pair_change = None
        self.pair_mismatch_polls = 0
        self.last_engineering_event = None

    def _snapshot(self, details="", outage_cause=""):
        result = dict(self.context)
        result["details"] = details
        result["outage_cause"] = outage_cause
        return result

    def _episode(self, event_type, condition, severity, confidence, details,
                 outage_cause=""):
        current = self.active.get(event_type)
        if condition and current is None:
            episode_id = uuid.uuid4().hex
            started = time.monotonic()
            started_utc = _utc_now_text()
            self.active[event_type] = (
                episode_id, started, started_utc, outage_cause)
            self.journal.log(event_type, "START", severity, episode_id=episode_id,
                             started_utc=started_utc, confidence=confidence,
                             **self._snapshot(details, outage_cause))
        elif not condition and current is not None:
            episode_id, started, started_utc, started_cause = self.active.pop(
                event_type)
            ended_utc = _utc_now_text()
            duration = f"{max(0.0, time.monotonic() - started):.3f}"
            self.journal.log(event_type, "END", "INFO", episode_id=episode_id,
                             started_utc=started_utc, ended_utc=ended_utc,
                             duration_seconds=duration, confidence=confidence,
                             **self._snapshot(
                                 f"Recovered: {details}",
                                 started_cause or outage_cause))

    def close_all(self):
        """Close open episodes so the CSV remains easy to analyse."""
        with self.lock:
            for event_type, (episode_id, started, started_utc,
                             started_cause) in list(self.active.items()):
                ended_utc = _utc_now_text()
                duration = f"{max(0.0, time.monotonic() - started):.3f}"
                self.journal.log(
                    event_type, "END", "INFO", episode_id=episode_id,
                    started_utc=started_utc, ended_utc=ended_utc,
                    duration_seconds=duration, confidence="observed",
                    **self._snapshot(
                        "Dashboard stopped while episode was active",
                        started_cause))
            self.active.clear()

    def observe_health(self, blynk_state, heartbeat_available,
                       heartbeat_fresh, heartbeat_value, pair_fresh, source):
        with self.lock:
            self.context.update({
                "blynk_status": ("unknown" if blynk_state is None
                                  else "connected" if blynk_state else "offline"),
                "v4_available": heartbeat_available,
                "v4_fresh": heartbeat_fresh,
                "v4_value": heartbeat_value if heartbeat_value is not None else "",
            })
            if not self.health_enabled:
                if time.monotonic() - self.started_at < EVENT_STARTUP_GRACE_S:
                    return
                self.health_enabled = True

            data_fresh = heartbeat_fresh or (
                not heartbeat_available and pair_fresh)
            connection_ok = blynk_state is True and data_fresh
            if blynk_state is None:
                overall_cause = "server_status_unavailable"
            elif blynk_state is False:
                overall_cause = "blynk_session_offline"
            elif not data_fresh:
                overall_cause = "live_telemetry_stalled"
            else:
                overall_cause = ""
            self._episode(
                "CONNECTION_DISRUPTION", not connection_ok, "ERROR",
                "confirmed",
                f"Dashboard connection state unavailable; {source}",
                overall_cause)
            self._episode(
                "BLYNK_STATUS_UNAVAILABLE", blynk_state is None, "ERROR",
                "confirmed", f"Hardware-status endpoint unavailable; {source}",
                "server_status_unavailable")
            self._episode(
                "BLYNK_SESSION_OFFLINE", blynk_state is False, "ERROR",
                "confirmed", "Blynk isHardwareConnected reported false",
                "blynk_session_offline")
            self._episode(
                "V4_READ_UNAVAILABLE", not heartbeat_available, "WARNING",
                "confirmed", "V4 HTTP read unavailable",
                "v4_read_unavailable")
            self._episode(
                "TELEMETRY_STALL", blynk_state is True and not data_fresh,
                "WARNING", "confirmed",
                "Blynk session present but V4/V61-V62 liveness is stale",
                "live_telemetry_stalled")

    def observe_data(self, values, key61, key62, matched_pair_key):
        with self.lock:
            reset_reason = values.get("reset_reason")
            status_flags = values.get("status_flags")
            rssi = values.get("rssi")
            self.context.update({
                "reset_reason": reset_reason or "",
                "status_flags": status_flags or "",
                "rssi_dbm": rssi or "",
            })

            if reset_reason is not None:
                reset_text = str(reset_reason).strip()
                if (self.last_reset_reason is not None and reset_text and
                        reset_text != self.last_reset_reason):
                    self.journal.log(
                        "RESET_REASON_CHANGED", severity="WARNING",
                        confidence="confirmed",
                        **self._snapshot(
                            f"V34 changed {self.last_reset_reason!r} -> {reset_text!r}"))
                if reset_text:
                    self.last_reset_reason = reset_text

            if status_flags is not None:
                try:
                    flags = int(float(status_flags))
                except (TypeError, ValueError):
                    flags = None
                if flags is not None:
                    if self.last_status_flags is not None and flags != self.last_status_flags:
                        changed = self.last_status_flags ^ flags
                        self.journal.log(
                            "STATUS_FLAGS_CHANGED", severity="WARNING",
                            confidence="confirmed",
                            **self._snapshot(
                                f"V20 {self.last_status_flags} -> {flags}; changedMask=0x{changed:X}"))
                    self.last_status_flags = flags

            try:
                rssi_number = float(rssi) if rssi is not None else None
            except (TypeError, ValueError):
                rssi_number = None
            weak_active = "WEAK_WIFI_SIGNAL" in self.active
            weak_now = (rssi_number is not None and
                        (rssi_number <= EVENT_RSSI_WEAK_DBM or
                         (weak_active and rssi_number < EVENT_RSSI_RECOVER_DBM)))
            self._episode("WEAK_WIFI_SIGNAL", weak_now, "WARNING", "observed",
                          f"RSSI={rssi_number} dBm")

            pair_mismatch = key61 is not None and key62 is not None and key61 != key62
            self.pair_mismatch_polls = (
                self.pair_mismatch_polls + 1 if pair_mismatch else 0)
            self._episode(
                "V61_V62_MISMATCH",
                self.pair_mismatch_polls >= EVENT_PAIR_MISMATCH_POLLS,
                "WARNING", "observed",
                f"V61 key={key61}; V62 key={key62}")

            if matched_pair_key is not None:
                gps_unix, device_ms_text = matched_pair_key
                self.context["pair_gps_unix"] = gps_unix
                self.context["pair_device_ms"] = device_ms_text
                try:
                    device_ms = int(device_ms_text)
                except (TypeError, ValueError):
                    device_ms = None
                if device_ms is not None:
                    if (self.last_device_ms is not None and
                            device_ms + 5000 < self.last_device_ms):
                        rollover = (self.last_device_ms >= 0xF0000000 and
                                    device_ms <= 0x0FFFFFFF)
                        self.journal.log(
                            "DEVICE_MILLIS_ROLLOVER" if rollover else "ESP32_RESET",
                            severity="INFO" if rollover else "ERROR",
                            confidence="confirmed",
                            **self._snapshot(
                                f"deviceMs {self.last_device_ms} -> {device_ms}"))
                    self.last_device_ms = device_ms

                if matched_pair_key != self.last_pair_key:
                    self.last_pair_key = matched_pair_key
                    self.last_pair_change = time.monotonic()

            pair_stalled = (
                self.last_pair_change is not None and
                time.monotonic() - self.last_pair_change > PAIR_FALLBACK_TIMEOUT_S)
            self._episode(
                "COHERENT_STREAM_STALL", pair_stalled, "WARNING", "observed",
                "Matched V61/V62 record key did not advance")

            eng_msg = str(values.get("eng_msg") or "").strip()
            if eng_msg and eng_msg != self.last_engineering_event and re.search(
                    r"disconnect|timeout|reset|failed|recovery|connected", eng_msg,
                    flags=re.IGNORECASE):
                self.last_engineering_event = eng_msg
                self.journal.log(
                    "ENGINEERING_MESSAGE", severity="INFO", confidence="observed",
                    **self._snapshot(eng_msg))


_event_journal = EventJournal(EVENT_CSV_PATH, JOURNAL_ALERT_QUEUE)
_event_monitor = DiagnosticEventMonitor(_event_journal)
_event_journal.log(
    "DASHBOARD_STARTED", details=f"Dashboard v2.21; journal={EVENT_CSV_PATH.name}")

# ============================================================
# COLOR THEME
# ============================================================

BG = "#090d16"   # Very dark (mostly black) blue
CARD = "#0f1623"   # Very dark (mostly black) blue
BORDER = "#2a3a52"   #  Very dark desaturated blue
TXT_MAIN = "#f1f5f9"   # Light gray
TXT_SUB = "#94a3b8"   # Medium gray
TXT_DIM = "#475569"   # Dark gray
ACCENT = "#22d3ee"   # Cyan
GREEN = "#22c55e"   # Green
AMBER = "#f59e0b"   # Amber
RED = "#ef4444"   # Red

FONT_TITLE = ("Segoe UI", 22, "bold")
FONT_SECTION = ("Segoe UI", 15, "bold")
FONT_LABEL = ("Segoe UI", 11)
FONT_VALUE = ("Segoe UI", 18, "bold")
FONT_SMALL = ("Segoe UI", 10)

# ============================================================
# BLYNK HTTP API
# ============================================================
# IMPORTANT: Blynk virtual-pin GETs return the server's last known value.
# They are therefore NOT a valid hardware-online test. CONNECTED requires the
# logical AND of isHardwareConnected=TRUE and a recently changing ESP32
# datastream. The legacy endpoint is tried first; the external API form is also
# supported for Blynk installations that expose it.


_http_local = threading.local()


def _session():
    """Return one persistent HTTP session per worker thread.

    ``requests.Session`` is not guaranteed to be thread-safe. The dashboard
    has independent data, status, graph, and reset workers, so each gets its
    own connection pool.
    """
    session = getattr(_http_local, "session", None)
    if session is None:
        session = requests.Session()
        _http_local.session = session
    return session


def _read_base_url(pin):
    """Use authenticated TLS for coherent telemetry; other pins stay local."""
    if int(pin) in (61, 62, 69):
        return f"https://{BLYNK_REMOTE_HOST}:{BLYNK_REMOTE_PORT}"
    return f"http://{BLYNK_SERVER}:{BLYNK_PORT}"


def read_pin(pin, timeout=HTTP_TIMEOUT_S):
    url = f"{_read_base_url(pin)}/{BLYNK_AUTH}/get/V{pin}"
    try:
        r = _session().get(url, timeout=timeout)
        if r.status_code != 200:
            return None
        text = r.text.strip()
        try:
            decoded = json.loads(text)
            if isinstance(decoded, list):
                return str(decoded[0]) if decoded else None
            return str(decoded)
        except (ValueError, TypeError):
            # Compatibility with older/non-standard local-server responses.
            return text.replace('["', "").replace('"]', "")
    except Exception:
        return None


def write_pin(pin, value):
    url = f"http://{BLYNK_SERVER}:{BLYNK_PORT}/{BLYNK_AUTH}/update/V{pin}?value={value}"
    try:
        r = _session().get(url, timeout=HTTP_TIMEOUT_S)
        return r.status_code == 200
    except Exception:
        return False


def fetch_coherent_history(pin, hours):
    """Fetch graph history from the same V61/V62 records as the tiles."""
    url = f"{_read_base_url(pin)}/{BLYNK_AUTH}/data/V{pin}"
    try:
        response = _session().get(url, timeout=15)
        if response.status_code != 200:
            return {}, f"HTTP {response.status_code}"
        try:
            text = gzip.decompress(response.content).decode("utf-8", errors="replace")
        except (OSError, EOFError):
            text = response.text
        now = datetime.now()
        return parse_graph_history(text, pin, now - timedelta(hours=hours), now), None
    except Exception as exc:
        return {}, type(exc).__name__


# ============================================================
# HELPERS
# ============================================================


def fmt(value, unit="", decimals=1):
    if value is None:
        return "N/A"
    try:
        f = float(value)
    except Exception:
        return "N/A"
    if f <= UNAVAILABLE_THRESHOLD:
        return "N/A"
    return f"{f:.{decimals}f}{unit}"


def fmt_int(value, unit=""):
    if value is None:
        return "N/A"
    try:
        return f"{int(float(value))}{unit}"
    except Exception:
        return "N/A"


def rssi_to_quality(rssi_dbm):
    return max(0, min(100, 2 * (rssi_dbm + 100)))


def wifi_color_for(quality):
    if quality >= 75:
        return GREEN
    if quality >= 50:
        return ACCENT
    if quality >= 25:
        return AMBER
    return RED


# ============================================================
# APP WINDOW
# ============================================================

ctk.set_appearance_mode("dark")
ctk.set_default_color_theme("blue")

DASHBOARD_VERSION = "2.32"

app = ctk.CTk()
app.title(f"Outdoor Air Quality Station — ESP32 Dashboard v{DASHBOARD_VERSION}")
app.geometry("1500x980")
app.configure(fg_color=BG)

# ---- Header ----------------------------------------------------------

header = ctk.CTkFrame(app, fg_color="transparent")
header.pack(fill="x", padx=20, pady=(16, 6))

ctk.CTkLabel(header, text="🌤️  Outdoor Air Quality Station", font=FONT_TITLE,
             text_color=TXT_MAIN).pack(side="left")
ctk.CTkLabel(header, text=f"({WIFI_SSID})", font=FONT_LABEL,
             text_color=TXT_DIM).pack(side="left", padx=(10, 0))

status_area = ctk.CTkFrame(header, fg_color="transparent")
status_area.pack(side="right")
status_wrap = ctk.CTkFrame(status_area, fg_color="transparent")
status_wrap.pack(anchor="w")

led_wrap = ctk.CTkFrame(status_area, fg_color=CARD, corner_radius=8,
                        border_width=1, border_color=BORDER)
led_wrap.pack(anchor="w", pady=(4, 0))
label_led_availability = ctk.CTkLabel(led_wrap, text="Status —", font=FONT_LABEL, text_color=ACCENT)
label_led_availability.pack(side="left", padx=(9, 5), pady=3)
led_dot_red = ctk.CTkLabel(led_wrap, text="●", font=("Segoe UI", 20), width=20, text_color="#48232b")
led_dot_orange = ctk.CTkLabel(led_wrap, text="●", font=("Segoe UI", 20), width=20, text_color="#49351c")
led_dot_green = ctk.CTkLabel(led_wrap, text="●", font=("Segoe UI", 20), width=20, text_color="#193d2b")
for led_dot in (led_dot_red, led_dot_orange, led_dot_green):
    led_dot.pack(side="left", padx=(0, 2), pady=3)

label_status = ctk.CTkLabel(status_wrap, text="⬤  OFFLINE", font=FONT_SECTION,
                             text_color=RED)
label_status.pack(side="left", padx=(0, 8))
label_transport = ctk.CTkLabel(status_wrap, text="", font=FONT_LABEL, text_color=TXT_DIM)
label_transport.pack(side="left", padx=(0, 16))

label_wifi = ctk.CTkLabel(status_wrap, text="📶  WiFi: —", font=FONT_LABEL,
                           text_color=TXT_DIM)
label_wifi.pack(side="left", padx=(0, 16))

label_last_update = ctk.CTkLabel(status_wrap, text="Last live data: —",
                                  font=FONT_LABEL, text_color=TXT_DIM)
label_last_update.pack(side="left")

# ---- Scrollable body ---------------------------------------------------

body = ctk.CTkScrollableFrame(app, fg_color="transparent")
body.pack(fill="both", expand=True, padx=12, pady=(0, 12))


def section_title(parent, icon, text):
    ctk.CTkLabel(parent, text=f"{icon}  {text}", font=FONT_SECTION,
                 text_color=TXT_MAIN, anchor="w").pack(fill="x", padx=8, pady=(14, 6))


def make_card(parent, side=None, **pack_kwargs):
    card = ctk.CTkFrame(parent, fg_color=CARD, corner_radius=14,
                         border_width=1, border_color=BORDER)
    defaults = dict(padx=6, pady=6)
    defaults.update(pack_kwargs)
    if side:
        card.pack(side=side, **defaults)
    else:
        card.pack(**defaults)
    return card


def add_tile(parent, icon, title, initial="N/A"):
    """A compact titled value tile. Returns the value label."""
    tile = ctk.CTkFrame(parent, fg_color="#131b2b", corner_radius=7,
                         border_width=1, border_color=BORDER)
    tile.pack(side="left", fill="both", expand=True, padx=3, pady=2)
    ctk.CTkLabel(tile, text=f"{icon}  {title}", font=FONT_LABEL,
                 text_color=TXT_SUB, anchor="w", height=22).pack(fill="x", padx=7, pady=(3, 0))
    value_label = ctk.CTkLabel(tile, text=initial, font=("Segoe UI", 15, "bold"),
                                text_color=TXT_MAIN, anchor="w", height=23)
    value_label.pack(fill="x", padx=7, pady=(0, 3))
    return value_label


# ============================================================
# SECTION 1 — GPS / IMU / INAV
# ============================================================

section_title(body, "🛰️", "Navigation — GPS · IMU · INAV")
nav_row = ctk.CTkFrame(body, fg_color="transparent")
nav_row.pack(fill="x", padx=4)

gps_card = make_card(nav_row, side="left", fill="both", expand=True)
ctk.CTkLabel(gps_card, text="🛰️  GPS (raw)", font=FONT_SECTION,
             text_color=ACCENT).pack(anchor="w", padx=12, pady=(10, 4))
gps_tiles_frame = ctk.CTkFrame(gps_card, fg_color="transparent")
gps_tiles_frame.pack(fill="both", expand=True, padx=6, pady=(0, 10))
v_gps_lat = add_tile(gps_tiles_frame, "📍", "Latitude")
v_gps_lng = add_tile(gps_tiles_frame, "📍", "Longitude")
gps_row2 = ctk.CTkFrame(gps_card, fg_color="transparent")
gps_row2.pack(fill="both", expand=True, padx=6, pady=(0, 10))
v_gps_sats = add_tile(gps_row2, "🔢", "Satellites")
v_gps_hdop = add_tile(gps_row2, "🎚️", "HDOP")
v_gps_pps = add_tile(gps_row2, "⏱️", "PPS Lock")

imu_card = make_card(nav_row, side="left", fill="both", expand=True)
ctk.CTkLabel(imu_card, text="🧭  IMU (BMI160)", font=FONT_SECTION,
             text_color=ACCENT).pack(anchor="w", padx=12, pady=(10, 4))
imu_tiles_frame = ctk.CTkFrame(imu_card, fg_color="transparent")
imu_tiles_frame.pack(fill="both", expand=True, padx=6, pady=(0, 10))
v_imu_roll = add_tile(imu_tiles_frame, "↩️", "Roll (°)")
v_imu_pitch = add_tile(imu_tiles_frame, "↕️", "Pitch (°)")
imu_row2 = ctk.CTkFrame(imu_card, fg_color="transparent")
imu_row2.pack(fill="both", expand=True, padx=6, pady=(0, 10))
v_imu_yaw = add_tile(imu_row2, "🧭", "Yaw (°)")
v_imu_temp = add_tile(imu_row2, "🌡️", "IMU Temp (°C)")

inav_card = make_card(nav_row, side="left", fill="both", expand=True)
ctk.CTkLabel(inav_card, text="🎯  INAV (fused)", font=FONT_SECTION,
             text_color=ACCENT).pack(anchor="w", padx=12, pady=(10, 4))
inav_tiles_frame = ctk.CTkFrame(inav_card, fg_color="transparent")
inav_tiles_frame.pack(fill="both", expand=True, padx=6, pady=(0, 10))
v_inav_state = add_tile(inav_tiles_frame, "🚦", "State")
v_inav_speed = add_tile(inav_tiles_frame, "💨", "Speed (m/s)")
inav_row2 = ctk.CTkFrame(inav_card, fg_color="transparent")
inav_row2.pack(fill="both", expand=True, padx=6, pady=(0, 10))
v_inav_heading = add_tile(inav_row2, "🧭", "Heading (°)")
v_inav_alt = add_tile(inav_row2, "⛰️", "Altitude (m)")

# ============================================================
# SECTION 2 — SENSOR TILES
# ============================================================

section_title(body, "🫁", "Environment & Air Quality")
sensor_grid = ctk.CTkFrame(body, fg_color="transparent")
sensor_grid.pack(fill="x", padx=4)


def compact_sensor_group(parent, title, columns=2):
    """A compact, bordered group of label/value rows for one sensor."""
    card = ctk.CTkFrame(parent, fg_color=CARD, corner_radius=10,
                        border_width=1, border_color=BORDER)
    ctk.CTkLabel(card, text=title, font=FONT_SECTION, text_color=ACCENT,
                 anchor="w", height=25).pack(fill="x", padx=10, pady=(5, 1))
    fields = ctk.CTkFrame(card, fg_color="transparent")
    fields.pack(fill="both", expand=True, padx=8, pady=(0, 5))
    for col in range(columns):
        fields.grid_columnconfigure(col, weight=1, uniform="fields")
    fields._compact_columns = columns
    fields._compact_count = 0
    return card, fields


def compact_sensor_value(parent, title, initial="N/A", primary=False):
    index = parent._compact_count
    parent._compact_count += 1
    field = ctk.CTkFrame(parent, fg_color="#182b3d" if primary else "#131b2b", corner_radius=5, height=30)
    field.grid(row=index // parent._compact_columns, column=index % parent._compact_columns,
               sticky="ew", padx=2, pady=2)
    ctk.CTkLabel(field, text=title, font=FONT_LABEL, text_color=TXT_SUB,
                 anchor="w", height=24).pack(side="left", padx=(7, 5))
    value = ctk.CTkLabel(field, text=initial, font=("Segoe UI", 16 if primary else 13, "bold"),
                         text_color=TXT_MAIN, anchor="e", height=24)
    value.pack(side="right", padx=(2, 7))
    return value


co_card, co_fields = compact_sensor_group(sensor_grid, "☁️  CO sensor", 4)
co_card.pack(fill="x", padx=4, pady=3)
v_co = compact_sensor_value(co_fields, "CO (not calibrated)", primary=True)
co_primary_title = next(widget for widget in v_co.master.winfo_children() if widget is not v_co)
v_co_phase = compact_sensor_value(co_fields, "Phase")
v_heater = compact_sensor_value(co_fields, "Heater V (est.)")
v_co_pwm_duty = compact_sensor_value(co_fields, "PWM duty")
v_co_raw = compact_sensor_value(co_fields, "Raw ADC")
v_co_sense_mv = compact_sensor_value(co_fields, "A0 ADC mV")
v_co_sensor_v = compact_sensor_value(co_fields, "A0 voltage")
v_co_cal = compact_sensor_value(co_fields, "CO calibration")
v_co_heater_adc = compact_sensor_value(co_fields, "A1 GPIO39 V")
v_co_a1_node = compact_sensor_value(co_fields, "A1 node V")
v_co_a1_off = compact_sensor_value(co_fields, "A1 off V")
v_co_a1_on = compact_sensor_value(co_fields, "A1 full-on V")
v_co_trend = compact_sensor_value(co_fields, "Signal change")
v_co_baseline = compact_sensor_value(co_fields, "Baseline ADC")
v_co_reference = compact_sensor_value(co_fields, "Reference (assumed)")
co_reference_title = next(widget for widget in v_co_reference.master.winfo_children() if widget is not v_co_reference)
v_co_relative_index = compact_sensor_value(co_fields, "Signal index")

sensor_groups = ctk.CTkFrame(sensor_grid, fg_color="transparent")
sensor_groups.pack(fill="x", padx=2)
for column in range(3):
    sensor_groups.grid_columnconfigure(column, weight=1, uniform="sensor_groups")

climate_card, climate_fields = compact_sensor_group(sensor_groups, "🌡️  Temperature & humidity", 1)
climate_card.grid(row=0, column=0, sticky="nsew", padx=3, pady=3)
v_temp = compact_sensor_value(climate_fields, "Temperature", primary=True)
v_hum = compact_sensor_value(climate_fields, "Humidity", primary=True)

voc_card, voc_fields = compact_sensor_group(sensor_groups, "🧪  Air quality (ENS160)", 1)
voc_card.grid(row=0, column=1, sticky="nsew", padx=3, pady=3)
v_tvoc = compact_sensor_value(voc_fields, "TVOC", primary=True)
v_eco2 = compact_sensor_value(voc_fields, "eCO2", primary=True)
v_aqi = compact_sensor_value(voc_fields, "AQI (1–5)", primary=True)

sound_card, sound_fields = compact_sensor_group(sensor_groups, "🔊  Sound", 1)
sound_card.grid(row=0, column=2, sticky="nsew", padx=3, pady=3)
v_sound = compact_sensor_value(sound_fields, "Sound level", primary=True)

uv_card, uv_fields = compact_sensor_group(sensor_groups, "☀️  UV", 1)
uv_card.grid(row=1, column=0, sticky="nsew", padx=3, pady=3)
v_uvi = compact_sensor_value(uv_fields, "UV index", primary=True)
v_uv_raw_adc = compact_sensor_value(uv_fields, "Raw ADC")
v_uv_mv = compact_sensor_value(uv_fields, "Output mV")

dust_card, dust_fields = compact_sensor_group(sensor_groups, "🌫️  Dust", 1)
dust_card.grid(row=1, column=1, sticky="nsew", padx=3, pady=3)
v_dust = compact_sensor_value(dust_fields, "Dust", primary=True)
v_dust_raw_adc = compact_sensor_value(dust_fields, "Raw ADC")
v_dust_sensor_v = compact_sensor_value(dust_fields, "Output V (est.)")
v_dust_pulse_on = compact_sensor_value(dust_fields, "LED on ADC")
v_dust_pulse_off = compact_sensor_value(dust_fields, "LED off ADC")
v_dust_pulse_delta = compact_sensor_value(dust_fields, "On − off ADC")

# ============================================================
# SECTION 2b — V61 / V62 MESSAGES
# ============================================================

section_title(body, "💬", "Messages")

msgs_v61_v62_card = make_card(body, fill="x", padx=8, pady=(0, 6))
message_capture_bar = ctk.CTkFrame(msgs_v61_v62_card, fg_color="transparent")
message_capture_bar.pack(fill="x", padx=12, pady=(8, 0))
button_capture_csv = ctk.CTkButton(message_capture_bar, text="Save V61/V62 CSV",
                                   width=180, command=lambda: _toggle_telemetry_capture())
button_capture_csv.pack(side="right")
label_capture_csv = ctk.CTkLabel(message_capture_bar, text="CSV capture off",
                                  font=FONT_LABEL, text_color=TXT_SUB)
label_capture_csv.pack(side="right", padx=12)

ctk.CTkLabel(msgs_v61_v62_card, text="📨  Message (V61)", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(10, 2))
v_msg_v61 = ctk.CTkLabel(msgs_v61_v62_card, text="—", font=("Segoe UI", 13),
                          text_color=TXT_MAIN, anchor="w", wraplength=900,
                          justify="left")
v_msg_v61.pack(anchor="w", padx=12, pady=(0, 8))

ctk.CTkLabel(msgs_v61_v62_card, text="📨  Message (V62)", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(0, 2))
v_msg_v62 = ctk.CTkLabel(msgs_v61_v62_card, text="—", font=("Segoe UI", 13),
                          text_color=TXT_MAIN, anchor="w", wraplength=900,
                          justify="left")
v_msg_v62.pack(anchor="w", padx=12, pady=(0, 8))

ctk.CTkLabel(msgs_v61_v62_card, text="📨  Message (V69)", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(0, 2))
v_msg_v69 = ctk.CTkLabel(msgs_v61_v62_card, text="—", font=("Segoe UI", 13),
                          text_color=TXT_MAIN, anchor="w", wraplength=900,
                          justify="left")
v_msg_v69.pack(anchor="w", padx=12, pady=(0, 10))

# ============================================================
# SECTION 3 — HISTORY GRAPHS (2x2) WITH SHARED TIME RANGE
# ============================================================

section_title(body, "📊", "Sensor History")

graph_controls = ctk.CTkFrame(body, fg_color=CARD, corner_radius=12,
                               border_width=1, border_color=BORDER)
graph_controls.pack(fill="x", padx=8, pady=(0, 6))
ctk.CTkLabel(graph_controls, text="Time Range", font=FONT_LABEL,
             text_color=TXT_SUB).pack(side="left", padx=(14, 8), pady=10)

history_var = ctk.StringVar(value="24")
HISTORY_LABELS = {"1": "1h", "3": "3h", "24": "24h", "48": "48h", "168": "168h (7d)"}


def _on_history_change(_choice_label):
    hours = next(h for h, lbl in HISTORY_LABELS.items() if lbl == _choice_label)
    history_var.set(hours)
    _graph_zoom_views.clear()
    _graph_default_views.clear()
    _redraw_graph_from_cache()
    trigger_graph_refresh()


option_history = ctk.CTkOptionMenu(
    graph_controls, values=list(HISTORY_LABELS.values()),
    command=_on_history_change,
    fg_color="#1a2332", button_color="#1e3a5f", button_hover_color=ACCENT,
    dropdown_fg_color=CARD, text_color=TXT_MAIN, font=FONT_LABEL,
)
option_history.set(HISTORY_LABELS["24"])
option_history.pack(side="left", padx=8, pady=10)

label_graph_status = ctk.CTkLabel(graph_controls, text="", font=FONT_SMALL,
                                   text_color=TXT_DIM)
label_graph_status.pack(side="left", padx=14)

graph_card = ctk.CTkFrame(body, fg_color=CARD, corner_radius=14,
                           border_width=1, border_color=BORDER)
graph_card.pack(fill="both", expand=True, padx=8, pady=(0, 6))

fig = Figure(figsize=(13, 7), dpi=100)
fig.patch.set_facecolor(BG)
axes = fig.subplots(2, 2)
GRAPH_ORDER = list(GRAPH_PINS.items())
GRAPH_COLORS = ["#00bfff", "#a78bfa", "#f97316", "#34d399"]


def _style_axis(ax):
    ax.set_facecolor(CARD)
    ax.tick_params(colors=TXT_SUB, labelsize=8)
    ax.xaxis.label.set_color(TXT_SUB)
    ax.yaxis.label.set_color(TXT_SUB)
    ax.title.set_color(TXT_MAIN)
    ax.grid(True, color="#1a2332", linestyle="--", linewidth=0.6)
    for spine in ax.spines.values():
        spine.set_color(BORDER)


for ax in axes.flat:
    _style_axis(ax)
fig.tight_layout(pad=2.4)

graph_canvas = FigureCanvasTkAgg(fig, master=graph_card)
graph_canvas.get_tk_widget().pack(fill="both", expand=True, padx=10, pady=10)

# ============================================================
# SECTION 4 — REMOTE CONTROL + DIAGNOSTICS
# ============================================================

section_title(body, "🛠️", "Diagnostics & Remote control")

diag_top = ctk.CTkFrame(body, fg_color="transparent")
diag_top.pack(fill="x", padx=4)
diag_top.grid_columnconfigure(0, weight=3, uniform="diagnostics")
diag_top.grid_columnconfigure(1, weight=1, uniform="diagnostics")
diag_top.grid_rowconfigure(0, weight=1)

# Keep the engineering message as a single current-state message.
# Updating the label replaces the previous value; it never appends/stack messages.
msg_card = make_card(diag_top, side="left", fill="both", expand=True)
msg_card.pack_forget()
msg_card.grid(row=0, column=0, sticky="nsew", padx=6, pady=6)
msg_card.grid_columnconfigure(0, weight=1)
msg_card.grid_columnconfigure(1, weight=2)
msg_card.grid_rowconfigure(0, weight=1)
message_panel = ctk.CTkFrame(msg_card, fg_color="transparent")
message_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
ctk.CTkLabel(message_panel, text="📝  Engineering Message (V19)", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(10, 2))
v_eng_msg = ctk.CTkLabel(message_panel, text="—", font=("Segoe UI", 13),
                          text_color=TXT_MAIN, anchor="w", wraplength=320,
                          justify="left")
v_eng_msg.pack(anchor="w", padx=12, pady=(0, 6))

# V34 and V51 follow the same pattern as V19: a titled label line plus a
# single-value line below it. The value widget is updated with
# configure(text=...) only, so a new value replaces the previous one
# instead of stacking another label/message below it.
ctk.CTkLabel(message_panel, text="🔧  Reset Reason (V34)", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(6, 2))
v_reset_reason = ctk.CTkLabel(message_panel, text="—", font=("Segoe UI", 13),
                               text_color=TXT_MAIN, anchor="w", wraplength=320,
                               justify="left")
v_reset_reason.pack(anchor="w", padx=12, pady=(0, 6))

ctk.CTkLabel(message_panel, text="🕒  RTC Checkpoint (V51)", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(6, 2))
v_rtc_checkpoint = ctk.CTkLabel(message_panel, text="—", font=("Segoe UI", 13),
                                 text_color=TXT_MAIN, anchor="w", wraplength=320,
                                 justify="left")
v_rtc_checkpoint.pack(anchor="w", padx=12, pady=(0, 10))

# App / telemetry diagnostic card (V4)
diag_rnd_card = ctk.CTkFrame(message_panel, fg_color=CARD, corner_radius=14,
                             border_width=1, border_color=BORDER)
diag_rnd_card.pack(fill="x", padx=12, pady=(6, 10))

ctk.CTkLabel(diag_rnd_card, text="DIAG (App/Telem. RND# Alive)",
             font=("Segoe UI", 14, "bold"), text_color=TXT_MAIN,
             anchor="w", justify="left", wraplength=300).pack(
                 anchor="w", padx=12, pady=(12, 8))

v_app_telem_rnd = ctk.CTkLabel(
    diag_rnd_card, text="—", font=("Segoe UI", 18, "bold"),
    text_color=TXT_SUB, anchor="w"
)
v_app_telem_rnd.pack(anchor="w", padx=12, pady=(0, 14))

# A compact mission-control view fills the remaining diagnostic card space.
health_panel = ctk.CTkFrame(msg_card, fg_color="transparent")
health_panel.grid(row=0, column=1, sticky="n", padx=12, pady=(10, 12))
ctk.CTkLabel(health_panel, text="SYSTEM HEALTH", font=("Segoe UI", 11, "bold"),
             text_color=TXT_SUB).pack(pady=(0, 2))
health_canvas = tk.Canvas(health_panel, width=310, height=270, bg=CARD,
                          highlightthickness=0, bd=0)
health_canvas.pack(expand=True)
health_detail = ctk.CTkLabel(health_panel, text="Waiting for live data",
                             font=FONT_LABEL, text_color=TXT_SUB,
                             wraplength=480, justify="center")
health_detail.pack(pady=(2, 4))
health_chips = ctk.CTkFrame(health_panel, fg_color="transparent")
health_chips.pack(pady=(0, 4))
health_nodes = {}
for index, name in enumerate(("SYSTEM", "GPS", "IMU", "ENS160", "AHT2x",
                               "SOUND", "UV", "DUST", "CO", "NO₂")):
    label = ctk.CTkLabel(health_chips, text=name + "  —", font=FONT_SMALL,
                         fg_color=BORDER, text_color=TXT_SUB, corner_radius=8,
                         padx=7, pady=4)
    label.grid(row=index // 5, column=index % 5, padx=3, pady=3, sticky="ew")
    health_nodes[name] = label

# Right-side controls are kept in their own vertical column so the diagnostic
# transport capture stays at the top and the hard-reset control is below.
# No fixed height/propagation lock: the column sizes itself to its three
# stacked cards, and msg_card (fill="both") on the left matches that height
# dynamically, so the left card's bottom always lines up with Reset Station.
diag_right = ctk.CTkFrame(diag_top, fg_color="transparent", width=340)
diag_right.grid(row=0, column=1, sticky="nsew", padx=(6, 0), pady=6)

# Opt-in server transport capture. The RPi5 CSV is authoritative; this card is
# only the control and a compact live V67 view. It sits with the other remote
# controls and remains visually quiet while disabled.
transport_card = ctk.CTkFrame(diag_right, fg_color=CARD, corner_radius=14,
                              border_width=1, border_color=BORDER)
transport_card.pack(fill="x", pady=(5, 6))

ctk.CTkLabel(transport_card, text="Transport capture (V66)",
             font=FONT_LABEL, text_color=TXT_SUB).pack(
                 anchor="w", padx=12, pady=(10, 3))

transport_capture_status = ctk.CTkLabel(
    transport_card, text="OFF · no extra probe traffic", font=FONT_SMALL,
    text_color=TXT_DIM, anchor="w", justify="left", wraplength=300)
transport_capture_status.pack(anchor="w", padx=12, pady=(0, 5))

transport_capture_latest = ctk.CTkLabel(
    transport_card, text="Latest server event: —", font=("Segoe UI", 10),
    text_color=TXT_DIM, anchor="w", justify="left", wraplength=300)
transport_capture_latest.pack(anchor="w", padx=12, pady=(0, 7))


def toggle_transport_capture():
    global _transport_capture_command_pending
    with _transport_capture_lock:
        if _transport_capture_command_pending:
            return
        desired = not _transport_capture_active
        _transport_capture_command_pending = True

    button_transport_capture.configure(
        state="disabled", text="Starting…" if desired else "Stopping…")

    def _worker():
        delivered = write_pin(TRANSPORT_CAPTURE_CONTROL_PIN, 1 if desired else 0)
        _event_journal.log(
            "TRANSPORT_CAPTURE_COMMAND",
            severity="INFO" if delivered else "ERROR",
            confidence="confirmed" if delivered else "observed",
            details=(f"V66={'1' if desired else '0'} delivered={delivered}"))
        _result_queue.put(("transport_command", {
            "desired": desired, "delivered": delivered,
        }))

    threading.Thread(target=_worker, name="transport-capture-control",
                     daemon=True).start()


button_transport_capture = ctk.CTkButton(
    transport_card, text="Start 30 min capture", command=toggle_transport_capture,
    fg_color="#174b63", hover_color="#206783", font=FONT_LABEL,
    corner_radius=8, width=300)
button_transport_capture.pack(padx=12, pady=(0, 14))

# Clear card — resets all displayed values to their blank state, locally only.
# Placed above the hard-reset card, below transport capture.
clear_card = ctk.CTkFrame(diag_right, fg_color=CARD, corner_radius=14,
                          border_width=1, border_color=BORDER)
clear_card.pack(fill="x", pady=(5, 6), after=transport_card)

ctk.CTkLabel(clear_card, text="🧹  Clear Displayed Values", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(10, 6))

button_clear = ctk.CTkButton(clear_card, text="🧹  Clear", command=lambda: clear_dashboard(),
                              fg_color="#1e3a5f", hover_color="#2a4a75",
                              font=FONT_LABEL, corner_radius=8, width=300)
button_clear.pack(padx=12, pady=(0, 14))

# Remote hard reset is intentionally lower on the right side.
reset_card = ctk.CTkFrame(diag_right, fg_color=CARD, corner_radius=14,
                          border_width=1, border_color=BORDER)
reset_card.pack(fill="x", pady=(5, 6), after=clear_card)

ctk.CTkLabel(reset_card, text="🔁  Remote Hard Reset (V55)", font=FONT_LABEL,
             text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(10, 6))


def do_remote_reset():
    if not messagebox.askyesno("Confirm Reset",
                                "Send a hard-reset command to the ESP32?"):
        return

    def _worker():
        # v1.5 / firmware v3.9.212: explicitly arm the edge-triggered reset.
        # LOW-before-HIGH also clears a stale server-side HIGH left by an
        # interrupted earlier request. The trailing LOW prepares the next use.
        armed = write_pin(RESET_PIN, 0)
        time.sleep(0.2)
        triggered = False
        released = False
        try:
            triggered = write_pin(RESET_PIN, 1)
            time.sleep(0.5)
        finally:
            released = write_pin(RESET_PIN, 0)
        delivered = armed and triggered and released
        _event_journal.log(
            "REMOTE_RESET_COMMAND", severity="WARNING",
            confidence="confirmed" if delivered else "observed",
            details=("V55 LOW-HIGH-LOW delivered"
                     if delivered else
                     f"V55 delivery incomplete: arm={armed}, "
                     f"trigger={triggered}, release={released}"))

    threading.Thread(target=_worker, daemon=True).start()


button_reset = ctk.CTkButton(reset_card, text="⚠  Reset Station", command=do_remote_reset,
                              fg_color="#5f1e1e", hover_color="#7a2828",
                              font=FONT_LABEL, corner_radius=8, width=300)
button_reset.pack(padx=12, pady=(0, 14))

# Diagnostic pin table
diag_table_card = ctk.CTkFrame(body, fg_color=CARD, corner_radius=14,
                                border_width=1, border_color=BORDER)
diag_table_card.pack(fill="x", padx=8, pady=6)
ctk.CTkLabel(diag_table_card, text="📟  Performance / I²C Diagnostics (V35-V50)",
             font=FONT_LABEL, text_color=TXT_SUB).pack(anchor="w", padx=12, pady=(10, 6))

diag_grid = ctk.CTkFrame(diag_table_card, fg_color="transparent")
diag_grid.pack(fill="x", padx=8, pady=(0, 12))

DIAG_LABELS = [
    ("PPS count", "pps_count", ""),
    ("PPS age", "pps_age_ms", " ms"),
    ("Loop gap", "loop_gap_max", " ms"),
    ("Sensor cycle", "sensor_cycle_max", " ms"),
    ("Blynk.run()", "blynk_run_max", " ms"),
    ("GPS feed", "gps_feed_max", " ms"),
    ("I2C path", "i2c_path_max", " ms"),
    ("FAST send", "fast_send_max", " ms"),
    ("SLOW send", "slow_send_max", " ms"),
    ("PPS→LED", "pps_led_max", " ms"),
    ("Last I2C device", "i2c_device", ""),
    ("Last I2C op", "i2c_op", ""),
    ("I2C errors", "i2c_errors", ""),
    ("AHT21 read", "aht21_max", " ms"),
    ("ENS160 read", "ens160_max", " ms"),
    ("BMI160 read", "bmi160_max", " ms"),
]

diag_value_labels = {}
COLS = 4
for idx, (label, key, unit) in enumerate(DIAG_LABELS):
    r, c = divmod(idx, COLS)
    cell = ctk.CTkFrame(diag_grid, fg_color="#131b2b", corner_radius=8,
                         border_width=1, border_color=BORDER)
    cell.grid(row=r, column=c, padx=5, pady=5, sticky="nsew")
    diag_grid.grid_columnconfigure(c, weight=1)
    ctk.CTkLabel(cell, text=label, font=FONT_SMALL, text_color=TXT_SUB,
                 anchor="w").pack(fill="x", padx=8, pady=(6, 0))
    val = ctk.CTkLabel(cell, text="N/A", font=("Segoe UI", 13, "bold"),
                        text_color=TXT_MAIN, anchor="w")
    val.pack(fill="x", padx=8, pady=(0, 6))
    diag_value_labels[key] = (val, unit)

# ============================================================
# SECTION 5 — LOCATION / MAP
# ============================================================

section_title(body, "🗺️", "Location")

map_row = ctk.CTkFrame(body, fg_color="transparent")
map_row.pack(fill="both", expand=True, padx=4, pady=(0, 20))

map_info_card = make_card(map_row, side="left", fill="both")
ctk.CTkLabel(map_info_card, text="📍  Current Position", font=FONT_SECTION,
             text_color=ACCENT).pack(anchor="w", padx=14, pady=(12, 6))

v_map_source = ctk.CTkLabel(map_info_card, text="Source: —", font=FONT_LABEL,
                             text_color=TXT_SUB, anchor="w")
v_map_source.pack(anchor="w", padx=14, pady=2)

v_map_coords = ctk.CTkLabel(map_info_card, text="Lat: —\nLng: —", font=("Segoe UI", 16, "bold"),
                             text_color=TXT_MAIN, anchor="w", justify="left")
v_map_coords.pack(anchor="w", padx=14, pady=8)

v_map_extra = ctk.CTkLabel(map_info_card,
                            text="Sats: —   HDOP: —   Speed: —   Heading: —",
                            font=FONT_SMALL, text_color=TXT_DIM, anchor="w")
v_map_extra.pack(anchor="w", padx=14, pady=(0, 8))

_current_coords = {"lat": None, "lng": None}


def open_in_maps():
    lat, lng = _current_coords["lat"], _current_coords["lng"]
    if lat is None or lng is None:
        messagebox.showinfo("No fix", "No valid location available yet.")
        return
    webbrowser.open(f"https://www.google.com/maps?q={lat},{lng}")


ctk.CTkButton(map_info_card, text="🌐  Open in Google Maps", command=open_in_maps,
              fg_color="#1e3a5f", hover_color=ACCENT, font=FONT_LABEL,
              corner_radius=8).pack(anchor="w", padx=14, pady=(0, 14))

map_plot_card = ctk.CTkFrame(map_row, fg_color=CARD, corner_radius=14,
                              border_width=1, border_color=BORDER,
                              height=640)
map_plot_card.pack(side="left", fill="both", expand=True, padx=6, pady=6)
map_plot_card.pack_propagate(False)

map_toolbar = ctk.CTkFrame(map_plot_card, fg_color="transparent")
map_toolbar.pack(fill="x", padx=10, pady=(10, 0))


def show_all_points():
    if not _position_trail:
        messagebox.showinfo("No location", "No recorded fixes yet.")
        return
    if len(set(_position_trail)) == 1:
        map_widget.set_zoom(18)
        map_widget.set_position(*_position_trail[0])
        return
    lats = [max(-85.0, min(85.0, p[0])) for p in _position_trail]
    lngs = [p[1] for p in _position_trail]
    # The widget requires a strictly positive span on both axes. Padding also
    # keeps points away from the edges for short or axis-aligned trails.
    lat_pad = max((max(lats) - min(lats)) * 0.03, 0.0001)
    lng_pad = max((max(lngs) - min(lngs)) * 0.03, 0.0001)
    top_left = (min(85.0, max(lats) + lat_pad), max(-180.0, min(lngs) - lng_pad))
    bottom_right = (max(-85.0, min(lats) - lat_pad), min(180.0, max(lngs) + lng_pad))
    if top_left[0] <= bottom_right[0] or top_left[1] >= bottom_right[1]:
        map_widget.set_zoom(18)
        map_widget.set_position(lats[0], lngs[0])
    else:
        map_widget.fit_bounding_box(top_left, bottom_right)

ctk.CTkButton(map_toolbar, text="🔎  Show All Points", command=show_all_points,
              fg_color="#1e3a5f", hover_color=ACCENT, font=FONT_LABEL,
              corner_radius=8, width=170).pack(side="left")
ctk.CTkLabel(map_toolbar, text="Blue: GPS / recent IMU    Red: stale IMU estimate",
             font=FONT_SMALL, text_color=TXT_SUB).pack(side="left", padx=12)

# The stock map widget uses a generic User-Agent and prefetches tiles. Request
# only visible tiles with an app identity and retain them locally for 7 days.
class StationMapView(tkintermapview.TkinterMapView):
    def pre_cache(self):
        pass

    def request_image(self, zoom, x, y, db_cursor=None):
        if x < 0 or y < 0 or x >= 2 ** zoom or y >= 2 ** zoom:
            return self.empty_tile_image
        cache_file = Path(os.environ.get("LOCALAPPDATA", str(Path.home()))) / "AirQualityOutdoor" / "tiles" / str(zoom) / str(x) / (str(y) + ".png")
        try:
            cached = cache_file.read_bytes() if cache_file.exists() else None
            age = time.time() - cache_file.stat().st_mtime if cached else float("inf")
            if age >= 7 * 86400:
                headers = {"User-Agent": "AirQualityOutdoorDashboard/2.3"}
                if cached:
                    headers["If-Modified-Since"] = formatdate(cache_file.stat().st_mtime, usegmt=True)
                url = f"https://tile.openstreetmap.org/{zoom}/{x}/{y}.png"
                response = requests.get(url, headers=headers, timeout=10)
                if response.status_code == 304 and cached:
                    os.utime(cache_file, None)
                elif response.ok:
                    Image.open(io.BytesIO(response.content)).verify()
                    cached = response.content
                    cache_file.parent.mkdir(parents=True, exist_ok=True)
                    temp_file = cache_file.with_name(cache_file.name + "." + uuid.uuid4().hex + ".tmp")
                    temp_file.write_bytes(cached)
                    os.replace(temp_file, cache_file)
                elif not cached:
                    return self.empty_tile_image
            if not cached or not self.running:
                return self.empty_tile_image
            image = ImageTk.PhotoImage(Image.open(io.BytesIO(cached)))
            self.tile_image_cache[f"{zoom}{x}{y}"] = image
            return image
        except (OSError, requests.RequestException, ValueError):
            return self.empty_tile_image


ctk.CTkLabel(map_plot_card, text="© OpenStreetMap contributors",
             font=FONT_SMALL, text_color=TXT_SUB).pack(side="bottom", anchor="e", padx=12, pady=(0, 4))
map_widget = StationMapView(map_plot_card, corner_radius=10)
map_widget.pack(fill="both", expand=True, padx=10, pady=10)
map_widget.set_zoom(1)
map_widget.set_position(0, 0)

_position_trail = []      # in-memory trail of (lat, lng) collected this session
_position_styles = []     # True for stale IMU estimates, False for GPS/recent
_position_breaks = []     # do not connect across LOST or missing telemetry
MAX_TRAIL_POINTS = 500
_map_marker = None
_map_marker_stale = None
_map_paths = []           # (stale flag, map path) for contiguous trail segments
_map_break_before_next = False
_map_has_centered = False


# ============================================================
# GRAPH REFRESH (background thread, blocking HTTP calls)
# ============================================================

_graph_lock = threading.Lock()
_graph_busy = False
_graph_history_cache = {pin: [] for pin in GRAPH_PINS.values()}
_live_graph_lock = threading.Lock()
# 168 hours sampled every 30 seconds, plus margin for scheduler jitter.
_live_graph_points = {
    pin: deque(maxlen=22000) for pin in GRAPH_PINS.values()
}
_last_live_graph_sample = 0.0
_graph_source_note = "waiting for data"
_graph_hover_items = {}
_graph_last_pointer = None
# Keys are stable Matplotlib axes; preserve independent zoom across redraws.
_graph_zoom_views = {}
_graph_default_views = {}


def trigger_graph_refresh():
    global _graph_busy
    # Tk variables are main-thread objects. Pass this value into the worker.
    hours = int(history_var.get())
    with _graph_lock:
        if _graph_busy:
            return
        _graph_busy = True
    label_graph_status.configure(text="Refreshing…", text_color=TXT_DIM)
    threading.Thread(target=_graph_worker, args=(hours,), daemon=True).start()


def _combined_graph_points(pin, hours):
    """Merge archived server history with live samples from this app run."""
    cutoff = datetime.now() - timedelta(hours=hours)
    with _graph_lock:
        archived = list(_graph_history_cache.get(pin, ()))
    with _live_graph_lock:
        live = list(_live_graph_points.get(pin, ()))

    merged = {
        int(point_time.timestamp() * 1000): (point_time, value)
        for point_time, value in archived + live
        if point_time >= cutoff
    }
    return sorted(merged.values(), key=lambda point: point[0])


def _record_live_graph_samples(values, now_monotonic):
    """Store one bounded, in-memory graph sample while telemetry is live."""
    global _last_live_graph_sample
    if now_monotonic - _last_live_graph_sample < LIVE_GRAPH_SAMPLE_S:
        return

    sample_time = datetime.now()
    pending = []
    for pin, key in GRAPH_VALUE_KEYS.items():
        try:
            value = float(values.get(key))
        except (TypeError, ValueError):
            continue
        if not math.isfinite(value) or value < 0:
            continue
        if key == "co_relative_index" and _as_float(values, "co_trend_state") != 1:
            continue
        pending.append((pin, (sample_time, value)))

    if not pending:
        return
    with _live_graph_lock:
        for pin, point in pending:
            _live_graph_points[pin].append(point)
    _last_live_graph_sample = now_monotonic


def _graph_worker(hours):
    global _graph_busy, _graph_source_note
    fetched = {}
    errors = []
    try:
        for pin in (61, 62):
            values, error = fetch_coherent_history(pin, hours)
            if error:
                errors.append(f"V{pin}: {error}")
            else:
                fetched.update(values)
        # Preserve the last successful history for any unavailable endpoint.
        with _graph_lock:
            _graph_history_cache.update(fetched)
        results = [(name, _combined_graph_points(key, hours))
                   for name, key in GRAPH_ORDER]
        if errors:
            _graph_source_note = "partial history + live data"
        elif not any(fetched.values()):
            _graph_source_note = "live data; no recent V61/V62 history"
        else:
            _graph_source_note = "V61/V62 history + live data"
        _result_queue.put(("graph", (results, hours, _graph_source_note)))
    except Exception as exc:
        _graph_source_note = f"graph refresh failed: {type(exc).__name__}"
        _result_queue.put(("graph_error", _graph_source_note))
    finally:
        with _graph_lock:
            _graph_busy = False


def _redraw_graph_from_cache():
    """Fast UI-only redraw; no HTTP requests are made here."""
    hours = int(history_var.get())
    results = [
        (name, _combined_graph_points(pin, hours))
        for name, pin in GRAPH_ORDER
    ]
    _apply_graph_data(results, hours, _graph_source_note)


def _format_graph_time_axis(ax):
    span_seconds = abs(ax.get_xlim()[1] - ax.get_xlim()[0]) * 86400
    if span_seconds <= 600:
        fmt_str = "%H:%M:%S"
    elif span_seconds < 86400:
        fmt_str = "%H:%M"
    elif span_seconds < 31 * 86400:
        fmt_str = "%d %H:%M"
    else:
        fmt_str = "%d/%m"
    ax.xaxis.set_major_formatter(mdates.DateFormatter(fmt_str))
    for label in ax.get_xticklabels():
        label.set_rotation(25)


def _apply_graph_data(results, hours, source_note=""):
    # A slow response for a previous selection must not restore its time range.
    if int(history_var.get()) != hours:
        trigger_graph_refresh()
        return
    _graph_hover_items.clear()
    for idx, (name, points) in enumerate(results):
        ax = axes.flat[idx]
        ax.clear()
        _style_axis(ax)
        if points:
            xs = [p[0] for p in points]
            ys = np.asarray([p[1] for p in points], dtype=float)
            xnums = np.asarray(mdates.date2num(xs))
            gaps = set(gap_indexes(points))
            solid_x, solid_y, missing_x, missing_y = [], [], [], []
            for i, (x, y) in enumerate(zip(xnums, ys)):
                if i in gaps:
                    solid_x.append(float("nan")); solid_y.append(float("nan"))
                    missing_x.extend((xnums[i - 1], x, float("nan")))
                    missing_y.extend((ys[i - 1], y, float("nan")))
                solid_x.append(x); solid_y.append(y)
            color = GRAPH_COLORS[idx % len(GRAPH_COLORS)]
            ax.xaxis_date()
            ax.plot(solid_x, solid_y, color=color, linewidth=1.4,
                    marker="o", markersize=2)
            if missing_x:
                ax.plot(missing_x, missing_y, color=darken_hex(color),
                        linestyle=":", linewidth=1.4)
            ax.set_title(f"{name} — {hours}h", fontsize=11, fontweight="bold")
            # Record the current data's full auto view before applying any zoom.
            _graph_default_views[ax] = (ax.get_xlim(), ax.get_ylim())
            if ax in _graph_zoom_views:
                ax.set_xlim(_graph_zoom_views[ax][0])
                ax.set_ylim(_graph_zoom_views[ax][1])
            _format_graph_time_axis(ax)
            annotation = ax.annotate("", xy=(0, 0), xytext=(12, 12),
                textcoords="offset points", color=TXT_MAIN, fontsize=9,
                bbox=dict(boxstyle="round,pad=0.4", fc=CARD, ec=BORDER, alpha=0.97),
                arrowprops=dict(arrowstyle="->", color=TXT_SUB), zorder=10)
            annotation.set_visible(False)
            selected_marker = ax.scatter([], [], s=65, facecolors=color,
                edgecolors=TXT_MAIN, linewidths=1.2, zorder=11, visible=False)
            _graph_hover_items[ax] = (name, xs, xnums, ys, annotation, selected_marker)
        else:
            _graph_default_views.pop(ax, None)
            _graph_zoom_views.pop(ax, None)
            ax.set_title(f"{name} — no data", fontsize=11, fontweight="bold")
            ax.text(0.5, 0.5, "No history yet", ha="center", va="center",
                    color=TXT_DIM, transform=ax.transAxes)
    fig.tight_layout(pad=2.4)
    graph_canvas.draw()
    # The automatic graph refresh recreates artists. Restore the annotation
    # under the stationary pointer using the newly drawn axes geometry.
    if _graph_last_pointer is not None:
        _graph_hover(MouseEvent("motion_notify_event", graph_canvas, *_graph_last_pointer))
    suffix = f" — {source_note}" if source_note else ""
    label_graph_status.configure(
        text=f"Updated {datetime.now().strftime('%H:%M:%S')}{suffix}",
        text_color=TXT_DIM)


def _graph_scroll_zoom(event):
    ax = event.inaxes
    if ax not in _graph_default_views or event.xdata is None or event.ydata is None:
        return
    step = getattr(event, "step", 0) or (1 if event.button == "up" else -1)
    factor = 0.8 ** max(-8, min(8, step))
    full_x, full_y = _graph_default_views[ax]
    xlim = zoom_limits(ax.get_xlim(), event.xdata, factor, full_x, 1 / 86400)
    min_y_span = max(abs(full_y[1] - full_y[0]) * 1e-6, 1e-9)
    ylim = zoom_limits(ax.get_ylim(), event.ydata, factor, full_y, min_y_span)
    ax.set_xlim(xlim); ax.set_ylim(ylim)
    _graph_zoom_views[ax] = (xlim, ylim)
    _format_graph_time_axis(ax)
    graph_canvas.draw_idle()


def _graph_double_click(event):
    ax = event.inaxes
    if not event.dblclick or event.button != 1 or ax not in _graph_default_views:
        return
    _graph_zoom_views.pop(ax, None)
    ax.set_xlim(_graph_default_views[ax][0])
    ax.set_ylim(_graph_default_views[ax][1])
    _format_graph_time_axis(ax)
    graph_canvas.draw_idle()


def _stop_page_wheel_over_graph(event):
    # Matplotlib's earlier root binding processes the wheel first; stop the
    # scrollable page's bind_all handler from also moving the dashboard.
    if app.winfo_containing(event.x_root, event.y_root) is graph_canvas.get_tk_widget():
        return "break"


def _graph_hover(event):
    """Highlight the nearest visible sample in screen space, including spikes."""
    global _graph_last_pointer
    _graph_last_pointer = ((event.x, event.y) if event.inaxes in _graph_hover_items
                           and event.x is not None and event.y is not None else None)
    changed = False
    for ax, (name, times, xnums, values, annotation, selected_marker) in _graph_hover_items.items():
        index = None
        if event.inaxes is ax and event.x is not None and event.y is not None:
            pixels = ax.transData.transform(np.column_stack((xnums, values)))
            # Restrict selection to visible points; then compare both screen
            # coordinates so overlapping timestamps can select spike tips.
            visible = ((pixels[:, 0] >= ax.bbox.x0) & (pixels[:, 0] <= ax.bbox.x1) &
                       (pixels[:, 1] >= ax.bbox.y0) & (pixels[:, 1] <= ax.bbox.y1))
            indices = np.flatnonzero(visible)
            if len(indices):
                distance = np.hypot(pixels[indices, 0] - event.x,
                                    pixels[indices, 1] - event.y)
                index = int(indices[np.argmin(distance)])
        if index is None:
            if annotation.get_visible() or selected_marker.get_visible():
                annotation.set_visible(False)
                selected_marker.set_visible(False)
                changed = True
            continue
        value_text = f"{values[index]:.4f}".rstrip("0").rstrip(".")
        text = f"{name}\n{times[index]:%Y-%m-%d %H:%M:%S}\n{value_text}"
        if not annotation.get_visible() or annotation.get_text() != text or annotation.xy != (xnums[index], values[index]):
            annotation.xy = (xnums[index], values[index])
            point_x, point_y = ax.transData.transform(annotation.xy)
            right_edge = point_x > ax.bbox.x1 - 150
            top_edge = point_y > ax.bbox.y1 - 75
            annotation.set_position((-12 if right_edge else 12, -12 if top_edge else 12))
            annotation.set_horizontalalignment("right" if right_edge else "left")
            annotation.set_verticalalignment("top" if top_edge else "bottom")
            annotation.set_text(text)
            annotation.set_visible(True)
            selected_marker.set_offsets([[xnums[index], values[index]]])
            selected_marker.set_visible(True)
            changed = True
    if changed:
        graph_canvas.draw_idle()


graph_canvas.mpl_connect("motion_notify_event", _graph_hover)
graph_canvas.mpl_connect("scroll_event", _graph_scroll_zoom)
graph_canvas.mpl_connect("button_press_event", _graph_double_click)
app.bind("<MouseWheel>", _stop_page_wheel_over_graph, add="+")


# ============================================================
# FAST POLL (background thread, queue -> main thread)
# ============================================================

_result_queue = queue.Queue()
_telemetry_capture = CsvCapture()
_coherent_snapshot = {}
_coherent_snapshot_at = 0.0
_coherent_raw_values = {}
COHERENT_POLL_INTERVAL_S = 5.0
COHERENT_DISPLAY_TIMEOUT_S = 18.0

# Shared live-data watchdog.  This is deliberately separate from the GUI
# thread so the dashboard can keep rendering values even if a status endpoint
# is unavailable.
_activity_lock = threading.Lock()
_last_data_signature = None
_heartbeat_samples = deque(maxlen=3)
_last_heartbeat_activity = None
_last_pair_key = None
_last_pair_activity = None
_last_data_wallclock = None

# Opt-in transport-capture UI state. Access is shared by the Tk thread and one
# small polling worker, so updates are protected without blocking either path.
_transport_capture_lock = threading.Lock()
_transport_capture_active = False
_transport_capture_command_pending = False
_transport_capture_started_monotonic = None
_transport_last_event_value = None


def _poll_data_worker():
    """Read all dashboard datastreams exactly as before.

    This worker is deliberately independent of the connection-status check.
    A broken/unsupported Blynk connection-status endpoint must never prevent
    sensor values from reaching the dashboard.
    """
    global _last_data_signature, _last_pair_key, _last_pair_activity
    global _last_data_wallclock

    timing_key = None
    timing_at = 0.0
    while True:
        values = {}
        for name, pin in ALL_READ_PINS.items():
            values[name] = read_pin(pin)

        # Any changing datastream proves that fresh data is reaching the
        # dashboard. This is a fallback for firmware versions where the
        # dedicated heartbeat pins are not changing.
        signature = tuple(
            (name, values.get(name))
            for name in sorted(values)
            if values.get(name) is not None
        )
        now = time.monotonic()
        parsed_timings = parse_diagnostic_timings(values.get("current_timings"))
        if parsed_timings is not None:
            key, timings = parsed_timings
            if timing_key is None:
                timing_key = key
            elif key != timing_key:
                timing_key, timing_at = key, now
            if timing_at and now - timing_at <= 35.0:
                values.update(timings)
                values["current_timings_fresh"] = True
        key61 = _message_pair_key(values.get("msg_v61"))
        key62 = _message_pair_key(values.get("msg_v62"))
        matched_pair_key = key61 if key61 is not None and key61 == key62 else None

        changed = False
        with _activity_lock:
            if _last_data_signature is None:
                _last_data_signature = signature
            elif signature != _last_data_signature:
                _last_data_signature = signature
                changed = True

            # V61/V62 are fallback stream evidence only after both halves have
            # the same record key. A mixed pair must never refresh liveness.
            if matched_pair_key is not None:
                if _last_pair_key is None:
                    _last_pair_key = matched_pair_key
                elif matched_pair_key != _last_pair_key:
                    _last_pair_key = matched_pair_key
                    _last_pair_activity = now
                    _last_data_wallclock = datetime.now()

        _event_monitor.observe_data(values, key61, key62, matched_pair_key)

        # Record graph samples only when the stream advances. A server TRUE
        # response by itself is not data and must not duplicate cached values.
        if changed:
            _record_live_graph_samples(values, now)

        _result_queue.put(("data", values))
        threading.Event().wait(FAST_POLL_MS / 1000.0)


def _poll_coherent_worker():
    """Poll only the two coherent sensor records, each on its own request."""
    previous_key = None
    while True:
        started = time.monotonic()
        v61 = read_pin(61)
        v62 = read_pin(62)
        parsed = parse_pair(v61, v62)
        if parsed is not None:
            key, snapshot = parsed
            # A retained server value is a baseline, not evidence of live data.
            if previous_key is not None and key != previous_key:
                _record_live_graph_samples(snapshot, time.monotonic())
                try:
                    _telemetry_capture.append(key, snapshot, _utc_now_text())
                except OSError as exc:
                    _result_queue.put(("capture_error", str(exc)))
                _result_queue.put(("coherent", snapshot))
            previous_key = key
        threading.Event().wait(max(0.05, COHERENT_POLL_INTERVAL_S - (time.monotonic() - started)))


def _parse_blynk_bool(text):
    """Parse plain, quoted, or JSON-ish Blynk boolean responses."""
    if text is None:
        return None
    s = str(text).strip().strip('"').strip("'").strip()
    # Legacy servers may wrap the scalar in a one-item JSON array.
    if s.startswith("[") and s.endswith("]"):
        s = s[1:-1].strip().strip('"').strip("'").strip()
    s = s.lower()
    if s in ("true", "1", "yes", "online"):
        return True
    if s in ("false", "0", "no", "offline"):
        return False
    return None


def _status_endpoint():
    """Try the local Blynk hardware-status endpoint without blocking data."""
    urls = (
        f"http://{BLYNK_SERVER}:{BLYNK_PORT}/{BLYNK_AUTH}/isHardwareConnected",
        f"http://{BLYNK_SERVER}:{BLYNK_PORT}/external/api/isHardwareConnected"
        f"?token={BLYNK_AUTH}",
    )
    for url in urls:
        try:
            r = _session().get(url, timeout=HEALTH_HTTP_TIMEOUT_S)
            if r.status_code == 200:
                result = _parse_blynk_bool(r.text)
                if result is not None:
                    return result
        except Exception:
            pass
    return None


def _decide_connection(blynk_state, heartbeat_available,
                       heartbeat_fresh, pair_fresh):
    """Return ``(connected, evidence)`` using a strict two-factor test.

    Factor 1: Blynk says the ESP32 hardware session is connected.
    Factor 2: V4 advanced recently. A matched V61/V62 key is fallback only
    when V4 cannot be read at all; it must not mask a reachable, stale V4.

    Neither factor is sufficient alone: isHardwareConnected can outlive a
    stalled data plane briefly, while cached V-pin reads can remain available
    after the ESP32 session has disappeared.
    """
    if blynk_state is None:
        return False, "server status unavailable"
    if blynk_state is False:
        return False, "device not connected to Blynk"
    if heartbeat_fresh:
        return True, "Blynk + V4 heartbeat"
    if not heartbeat_available and pair_fresh:
        return True, "Blynk + V61/V62 fallback"
    return False, "Blynk connected; no live telemetry"


def _poll_health_worker():
    """Poll primary V4 liveness and Blynk status once per second.

    CONNECTED is deliberately strict: the server must report the ESP32 session
    connected AND V4 must have advanced. V61/V62 is fallback only if the V4
    GET itself is unavailable; a readable but unchanged V4 is stale evidence
    and becomes NO LIVE DATA after the short heartbeat freshness deadline.
    """
    global _last_heartbeat_activity
    global _last_data_wallclock

    while True:
        cycle_started = time.monotonic()
        # Read the smallest, fastest stream marker first. This call has a short
        # independent timeout so a health cycle cannot block the full data poll.
        heartbeat_value = read_pin(LIVE_TELEM_PIN, timeout=HEALTH_HTTP_TIMEOUT_S)
        heartbeat_available = heartbeat_value is not None
        blynk_state = _status_endpoint()
        now = time.monotonic()

        with _activity_lock:
            if heartbeat_value is None:
                # The next successful value must establish a new baseline;
                # do not join observations across a failed HTTP read.
                _heartbeat_samples.clear()
            else:
                heartbeat_value = str(heartbeat_value).strip()
                while (_heartbeat_samples and
                       now - _heartbeat_samples[0][1] > HEARTBEAT_CONFIRM_WINDOW_S):
                    _heartbeat_samples.popleft()
                if not _heartbeat_samples:
                    _heartbeat_samples.append((heartbeat_value, now))
                elif heartbeat_value != _heartbeat_samples[-1][0]:
                    _heartbeat_samples.append((heartbeat_value, now))
                    # Three arrivals (baseline + two subsequent transitions)
                    # must fit in one bounded window before V4 proves a
                    # continuing live stream.
                    if (len(_heartbeat_samples) == 3 and
                            now - _heartbeat_samples[0][1]
                            <= HEARTBEAT_CONFIRM_WINDOW_S):
                        _last_heartbeat_activity = now
                        _last_data_wallclock = datetime.now()

            heartbeat_fresh = (
                _last_heartbeat_activity is not None
                and (now - _last_heartbeat_activity) <= HEARTBEAT_TIMEOUT_S
            )
            pair_fresh = (
                _last_pair_activity is not None
                and (now - _last_pair_activity) <= PAIR_FALLBACK_TIMEOUT_S
            )
            last_live = _last_data_wallclock

        device_connected, source = _decide_connection(
            blynk_state, heartbeat_available, heartbeat_fresh, pair_fresh)

        _event_monitor.observe_health(
            blynk_state, heartbeat_available, heartbeat_fresh,
            heartbeat_value, pair_fresh, source)

        # This is the only one-second data-widget update. It is applied on the
        # Tk main thread by _poll_queue; no other dashboard value is included.
        if heartbeat_value is not None:
            _result_queue.put(("heartbeat", heartbeat_value))

        _result_queue.put(("status", {
            "connected": device_connected,
            "source": source,
            "last_live": last_live,
            "server_connected": blynk_state,
            "data_fresh": heartbeat_fresh or
                          (not heartbeat_available and pair_fresh),
            "heartbeat_available": heartbeat_available,
            "heartbeat_fresh": heartbeat_fresh,
            "pair_fresh": pair_fresh,
        }))

        elapsed = time.monotonic() - cycle_started
        threading.Event().wait(max(0.0, HEALTH_POLL_MS / 1000.0 - elapsed))


def _poll_transport_capture_worker():
    """Observe V66/V67 without adding continuous traffic while capture is OFF."""
    global _transport_last_event_value

    while True:
        cycle_started = time.monotonic()
        with _transport_capture_lock:
            active = _transport_capture_active
            pending = _transport_capture_command_pending

        raw_state = read_pin(
            TRANSPORT_CAPTURE_CONTROL_PIN, timeout=HEALTH_HTTP_TIMEOUT_S)
        server_active = _parse_blynk_bool(raw_state)
        latest_event = None
        if server_active is True or active or pending:
            latest_event = read_pin(
                TRANSPORT_CAPTURE_EVENT_PIN, timeout=HEALTH_HTTP_TIMEOUT_S)

        is_new_event = False
        if latest_event is not None:
            latest_event = str(latest_event).strip()
            with _transport_capture_lock:
                if (latest_event and
                        latest_event != _transport_last_event_value):
                    _transport_last_event_value = latest_event
                    is_new_event = True
            if is_new_event:
                _event_journal.log(
                    "SERVER_TRANSPORT_EVENT", severity="INFO",
                    confidence="confirmed", details=latest_event)

        _result_queue.put(("transport_state", {
            "server_active": server_active,
            "latest_event": latest_event if is_new_event else None,
        }))

        interval = (TRANSPORT_CAPTURE_ACTIVE_POLL_S
                    if server_active is True or active or pending
                    else TRANSPORT_CAPTURE_IDLE_POLL_S)
        elapsed = time.monotonic() - cycle_started
        threading.Event().wait(max(0.0, interval - elapsed))


def _poll_worker():
    """Start independent data, health, and opt-in capture workers."""
    threading.Thread(target=_poll_data_worker, daemon=True).start()
    threading.Thread(target=_poll_health_worker, daemon=True).start()
    threading.Thread(target=_poll_transport_capture_worker, daemon=True).start()


def _poll_queue():
    try:
        while True:
            state, message = JOURNAL_ALERT_QUEUE.get_nowait()
            if state == "blocked":
                messagebox.showwarning("Diagnostic CSV write warning", message)
            elif state == "resumed":
                messagebox.showinfo("Diagnostic CSV writing resumed", message)
    except queue.Empty:
        pass

    try:
        while True:
            kind, payload = _result_queue.get_nowait()
            if kind == "data":
                _apply_values(payload)
            elif kind == "coherent":
                _apply_coherent_snapshot(payload)
            elif kind == "capture_error":
                button_capture_csv.configure(text="Save V61/V62 CSV")
                label_capture_csv.configure(text="CSV capture stopped", text_color=RED)
                messagebox.showerror("CSV capture stopped", payload)
            elif kind == "heartbeat":
                _apply_heartbeat(payload)
            elif kind == "status":
                _apply_connection_status(payload)
            elif kind == "transport_command":
                _apply_transport_command(payload)
            elif kind == "transport_state":
                _apply_transport_state(payload)
            elif kind == "graph":
                results, hours, source_note = payload
                _apply_graph_data(results, hours, source_note)
            elif kind == "graph_error":
                label_graph_status.configure(text=payload, text_color=RED)
    except queue.Empty:
        pass
    app.after(200, _poll_queue)


def _as_float(values, key):
    v = values.get(key)
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


_device_connected = False
_last_transport_mode = None
_last_transport_at = 0.0
_server_link_state = None
_last_values = {}
_health_status = {}

def _refresh_health_core():
    """Summarize current V20 flags only while the telemetry path is live."""
    raw = _as_float(_last_values, "status_flags")
    try:
        flags = int(raw) if raw is not None and raw >= 0 and raw == int(raw) else None
    except (ValueError, OverflowError):
        flags = None
    usable = _device_connected and flags is not None
    faults, missing = [], []
    def show(name, state, color):
        health_nodes[name].configure(text=f"{name}  {state}", text_color=color)

    def reading_available(key):
        value = _as_float(_last_values, key)
        return value is not None and value > UNAVAILABLE_THRESHOLD and value < float("inf")

    if usable:
        heartbeat = _health_status.get("heartbeat_fresh", False)
        if flags & 1 and heartbeat:
            show("SYSTEM", "OK", GREEN)
        else:
            show("SYSTEM", "CHECK", AMBER)
            missing.append("Wi-Fi / V4 heartbeat")
        for name, good_bit, fault_bit in (("GPS", 2, 32), ("IMU", 4, 64),
                                          ("ENS160", 8, 128)):
            if flags & fault_bit:
                show(name, "FAULT", RED)
                faults.append(name)
            elif not flags & good_bit:
                show(name, "CHECK", AMBER)
                missing.append(name)
            else:
                show(name, "OK", GREEN)
        for name, keys in (("AHT2x", ("temperature", "humidity")),
                           ("SOUND", ("sound_db",)), ("UV", ("uvi",)),
                           ("DUST", ("dust",))):
            available = all(reading_available(key) for key in keys)
            show(name, "READING" if available else "UNAVAILABLE",
                 GREEN if available else TXT_SUB)
        if flags & 16:
            show("CO", "FAULT", RED)
            faults.append("CO")
        elif flags & 256:
            show("CO", "UNAVAILABLE", TXT_SUB)
        else:
            co_raw = _as_float(_last_values, "co_raw")
            co_reading = co_raw is not None and math.isfinite(co_raw) and 2 < co_raw < 4093
            show("CO", "NO FAULT" if co_reading else "NO DATA",
                 GREEN if co_reading else TXT_SUB)
        # The firmware no longer publishes a separate NO2 sensor status.
        show("NO₂", "NOT MONITORED", TXT_SUB)
    else:
        for name in health_nodes:
            show(name, "—", TXT_SUB)
    if not _device_connected:
        title, color = "UNKNOWN", TXT_SUB
        detail = "Waiting for live telemetry" if _server_link_state is not False else "Device offline · health data may be stale"
    elif flags is None:
        title, color, detail = "UNKNOWN", TXT_SUB, "System status (V20) unavailable"
    elif faults:
        title, color, detail = "FAULT", RED, "Reported fault: " + ", ".join(faults)
    elif missing:
        title, color, detail = "DEGRADED", AMBER, "Status not OK: " + ", ".join(missing)
    else:
        title, color, detail = "HEALTHY", GREEN, "Live telemetry · primary subsystems OK"
    health_detail.configure(text=detail, text_color=color)
    health_canvas.delete("all")
    # Concentric instrument rings and segmented arcs keep the status readable
    # while giving the health core a larger, centered visual presence.
    cx, cy = 155, 135
    for radius, outline, width in ((124, BORDER, 1), (113, BORDER, 2),
                                   (91, BORDER, 1), (76, "#1b3040", 1)):
        health_canvas.create_oval(cx-radius, cy-radius, cx+radius, cy+radius,
                                  outline=outline, width=width)
    for angle in range(0, 360, 30):
        health_canvas.create_arc(37, 17, 273, 253, start=angle+3, extent=23,
                                 style="arc", outline=color, width=3)
    for angle in (20, 200):
        health_canvas.create_arc(54, 34, 256, 236, start=angle, extent=140,
                                 style="arc", outline=color, width=7)
    health_canvas.create_text(cx, cy-24, text="SYSTEM HEALTH", fill=TXT_SUB,
                              font=("Segoe UI", 10, "bold"))
    health_canvas.create_text(cx, cy+4, text=title, fill=color,
                              font=("Segoe UI", 22, "bold"))
    health_canvas.create_text(cx, cy+33, text="●  LIVE" if usable else "●  NO LIVE STATUS",
                              fill=color if usable else TXT_SUB,
                              font=("Segoe UI", 9, "bold"))


# V61 and V62 are independent Blynk pins. A poll can read one before its
# update and the other after it. Cache both halves and change both labels only
# after the embedded gpsUnix/deviceMs record keys match.
_pending_message_pair = {"msg_v61": None, "msg_v62": None}
_displayed_message_pair_key = None


def _apply_heartbeat(value):
    """Update only the dedicated V4 Alive widget from the one-second worker."""
    v_app_telem_rnd.configure(text=str(value) if value is not None else "—")


def _refresh_transport_capture_ui():
    with _transport_capture_lock:
        active = _transport_capture_active
        pending = _transport_capture_command_pending
        started = _transport_capture_started_monotonic

    if pending:
        return
    if active:
        elapsed = max(0.0, time.monotonic() - started) if started else 0.0
        remaining = max(0, int(TRANSPORT_CAPTURE_MAX_S - elapsed))
        minutes, seconds = divmod(remaining, 60)
        transport_capture_status.configure(
            text=f"● RECORDING · RPi5 CSV · {minutes:02d}:{seconds:02d} left",
            text_color=RED)
        button_transport_capture.configure(
            state="normal", text="Stop capture", fg_color="#7a2828",
            hover_color="#963434")
    else:
        transport_capture_status.configure(
            text="OFF · no extra probe traffic", text_color=TXT_DIM)
        button_transport_capture.configure(
            state="normal", text="Start 30 min capture", fg_color="#174b63",
            hover_color="#206783")


def _apply_transport_command(payload):
    global _transport_capture_active, _transport_capture_command_pending
    global _transport_capture_started_monotonic

    desired = bool(payload.get("desired"))
    delivered = bool(payload.get("delivered"))
    with _transport_capture_lock:
        _transport_capture_command_pending = False
        if delivered:
            _transport_capture_active = desired
            _transport_capture_started_monotonic = (
                time.monotonic() if desired else None)
    _refresh_transport_capture_ui()
    if not delivered:
        messagebox.showerror(
            "Transport capture",
            "The V66 command could not be delivered to the Blynk server.")


def _apply_transport_state(payload):
    global _transport_capture_active, _transport_capture_started_monotonic

    server_active = payload.get("server_active")
    latest_event = payload.get("latest_event")
    transition = None
    with _transport_capture_lock:
        previous = _transport_capture_active
        if server_active is True:
            _transport_capture_active = True
            if _transport_capture_started_monotonic is None:
                _transport_capture_started_monotonic = time.monotonic()
        elif server_active is False:
            _transport_capture_active = False
            _transport_capture_started_monotonic = None
        if previous != _transport_capture_active:
            transition = _transport_capture_active

    if transition is not None:
        _event_journal.log(
            "TRANSPORT_CAPTURE_STARTED" if transition
            else "TRANSPORT_CAPTURE_STOPPED",
            severity="INFO", confidence="confirmed",
            details="Server-confirmed V66 state transition")
    if latest_event:
        transport_capture_latest.configure(
            text=f"Latest server event: {latest_event}", text_color=TXT_SUB)
    _refresh_transport_capture_ui()


def _transport_capture_clock_tick():
    _refresh_transport_capture_ui()
    app.after(1000, _transport_capture_clock_tick)


def _message_pair_key(value):
    """Return the canonical (gpsUnix, deviceMs) key from a telemetry CSV."""
    if value is None:
        return None
    fields = str(value).split(",", 2)
    if len(fields) < 2:
        return None
    try:
        return str(int(fields[0].strip())), str(int(fields[1].strip()))
    except (TypeError, ValueError):
        return None


def _apply_message_pair(values):
    """Display only a complete V61/V62 record; never show mixed cycles."""
    global _displayed_message_pair_key

    for name in ("msg_v61", "msg_v62"):
        value = values.get(name)
        if value:
            _pending_message_pair[name] = str(value)

    value61 = _pending_message_pair["msg_v61"]
    value62 = _pending_message_pair["msg_v62"]
    key61 = _message_pair_key(value61)
    key62 = _message_pair_key(value62)
    if key61 is None or key61 != key62:
        # One pin advanced first. Keep displaying the previous complete pair.
        return
    if key61 == _displayed_message_pair_key:
        return

    v_msg_v61.configure(text=value61)
    v_msg_v62.configure(text=value62)
    _displayed_message_pair_key = key61


def _refresh_transport_indicator():
    fresh = bool(_device_connected and _last_transport_at and
                 time.monotonic() - _last_transport_at <= COHERENT_DISPLAY_TIMEOUT_S)
    text = format_transport_indicator(_last_transport_mode, fresh)
    label_transport.configure(text=text, text_color=(ACCENT if fresh and _last_transport_mode == 1
                                                    else TXT_SUB if fresh else TXT_DIM))


def _apply_connection_status(status):
    """Update connection widgets without inventing a fresh-data timestamp."""
    global _device_connected, _server_link_state, _health_status
    _health_status = status if isinstance(status, dict) else {}
    if isinstance(status, dict):
        _device_connected = bool(status.get("connected"))
        source = status.get("source", "unknown")
        last_live = status.get("last_live")
        _server_link_state = status.get("server_connected")
    else:
        # Compatibility for any already-queued result during a code reload.
        _device_connected = bool(status)
        source = "unknown"
        last_live = None
        _server_link_state = None

    _refresh_health_core()
    _refresh_transport_indicator()
    if _device_connected:
        label_status.configure(text="⬤  CONNECTED", text_color=GREEN)
        if last_live is not None:
            live_text = last_live.strftime("%H:%M:%S")
            label_last_update.configure(
                text=f"Last telemetry change: {live_text}")
        else:
            label_last_update.configure(text="Live telemetry confirmed")
    else:
        if _server_link_state is True:
            label_status.configure(text="⬤  NO LIVE DATA", text_color=AMBER)
            label_wifi.configure(text="📶  WiFi: NO LIVE DATA", text_color=AMBER)
        elif _server_link_state is False:
            label_status.configure(text="⬤  DEVICE OFFLINE", text_color=RED)
            label_wifi.configure(text="📶  WiFi: OFFLINE", text_color=RED)
        else:
            label_status.configure(text="⬤  SERVER UNAVAILABLE", text_color=RED)
            label_wifi.configure(text="📶  WiFi: UNKNOWN", text_color=RED)
        if last_live is not None:
            label_last_update.configure(
                text=f"Last telemetry change: {last_live.strftime('%H:%M:%S')}"
                     f"  ·  check: {source}")
        else:
            label_last_update.configure(text=f"No live telemetry yet  ·  check: {source}")


# Treat the first valid coordinates from each source as a startup baseline.
# Blynk can retain old pin values, so wait for a change during this session
# and a live connection before displaying or mapping that source.
_location_baselines = {}
_location_fresh_sources = set()


def _fresh_location(values, source, lat_key, lng_key):
    lat = _as_float(values, lat_key)
    lng = _as_float(values, lng_key)
    if (lat is None or lng is None or not math.isfinite(lat) or
            not math.isfinite(lng) or not -90 <= lat <= 90 or
            not -180 <= lng <= 180 or (lat == 0 and lng == 0)):
        return None
    coords = (lat, lng)
    if source not in _location_baselines:
        _location_baselines[source] = coords
    elif _device_connected and coords != _location_baselines[source]:
        _location_fresh_sources.add(source)
    return coords if _device_connected and source in _location_fresh_sources else None


def _toggle_telemetry_capture():
    if _telemetry_capture.active:
        path = _telemetry_capture.stop()
        button_capture_csv.configure(text="Save V61/V62 CSV")
        label_capture_csv.configure(text="CSV saved", text_color=TXT_SUB)
        if path:
            messagebox.showinfo("CSV capture saved", f"Saved matched records to:\n{path}")
        return
    filename = filedialog.asksaveasfilename(
        title="Save V61/V62 stream", defaultextension=".csv",
        initialfile=f"airquality-v61-v62-{datetime.now():%Y%m%d-%H%M%S}.csv",
        filetypes=[("CSV files", "*.csv")])
    if not filename:
        return
    try:
        _telemetry_capture.start(filename)
    except (OSError, RuntimeError) as exc:
        messagebox.showerror("Could not start CSV capture", str(exc))
        return
    button_capture_csv.configure(text="Stop CSV capture")
    label_capture_csv.configure(text="● Recording matched V61/V62", text_color=RED)


def _expire_coherent_snapshot():
    global _coherent_snapshot, _coherent_snapshot_at, _displayed_message_pair_key
    if (_coherent_snapshot_at and
            time.monotonic() - _coherent_snapshot_at > COHERENT_DISPLAY_TIMEOUT_S):
        _coherent_snapshot, _coherent_snapshot_at = {}, 0.0
        _pending_message_pair["msg_v61"] = None
        _pending_message_pair["msg_v62"] = None
        _displayed_message_pair_key = None
        v_msg_v61.configure(text="—")
        v_msg_v62.configure(text="—")
        _apply_values(_coherent_raw_values)
    app.after(1000, _expire_coherent_snapshot)


def _apply_coherent_snapshot(snapshot):
    global _coherent_snapshot, _coherent_snapshot_at
    global _last_transport_mode, _last_transport_at
    _coherent_snapshot = dict(snapshot)
    _coherent_snapshot_at = time.monotonic()
    reported_transport = snapshot.get("transport_tls")
    if reported_transport in (0, 1):
        _last_transport_mode = int(reported_transport)
        _last_transport_at = _coherent_snapshot_at
    else:
        # Old firmware or unknown state must not refresh a previous label.
        _last_transport_at = 0.0
    _apply_values(_coherent_raw_values)


def _apply_values(values):
    global _last_values, _coherent_raw_values, _map_break_before_next
    _coherent_raw_values = dict(values)
    values = dict(values)
    # Never substitute individual pin values when the paired stream is stale.
    values.update({key: None for key in SENSOR_FIELDS})
    if _coherent_snapshot_at and time.monotonic() - _coherent_snapshot_at <= COHERENT_DISPLAY_TIMEOUT_S:
        values.update(_coherent_snapshot)
    else:
        values["msg_v61"] = values["msg_v62"] = None
    _last_values = values
    _refresh_health_core()
    _refresh_transport_indicator()

    # Connection state is maintained separately. Never infer it from cached
    # virtual-pin values.
    rssi = _as_float(values, "rssi")
    if _device_connected:
        if rssi is not None and rssi > UNAVAILABLE_THRESHOLD:
            quality = rssi_to_quality(int(rssi))
            label_wifi.configure(text=f"📶  {int(rssi)} dBm ({quality}%)",
                                  text_color=wifi_color_for(quality))
        else:
            label_wifi.configure(text="📶  WiFi: —", text_color=AMBER)
    elif _server_link_state is True:
        label_wifi.configure(text="📶  WiFi: NO LIVE DATA", text_color=AMBER)
    elif _server_link_state is None:
        label_wifi.configure(text="📶  WiFi: UNKNOWN", text_color=RED)
    else:
        label_wifi.configure(text="📶  WiFi: OFFLINE", text_color=RED)

    # ---- GPS ----
    gps_location = _fresh_location(values, "GPS", "lat", "lng")
    inav_location = _fresh_location(values, "INAV", "inav_lat", "inav_lng")
    v_gps_lat.configure(text=fmt(gps_location[0], decimals=6) if gps_location else "N/A")
    v_gps_lng.configure(text=fmt(gps_location[1], decimals=6) if gps_location else "N/A")
    v_gps_sats.configure(text=fmt_int(values.get("sats")))
    v_gps_hdop.configure(text=fmt(values.get("hdop"), decimals=2))
    pps = _as_float(values, "pps")
    v_gps_pps.configure(text=("LOCKED" if pps == 1 else "NO LOCK" if pps == 0 else "N/A"),
                         text_color=(GREEN if pps == 1 else RED if pps == 0 else TXT_MAIN))

    # ---- IMU ----
    v_imu_roll.configure(text=fmt(values.get("imu_roll")))
    v_imu_pitch.configure(text=fmt(values.get("imu_pitch")))
    v_imu_yaw.configure(text=fmt(values.get("imu_yaw")))
    v_imu_temp.configure(text=fmt(values.get("imu_temp")))

    # ---- INAV ----
    inav_state = _as_float(values, "inav_state")
    if inav_state is not None and int(inav_state) in INAV_STATE_NAMES:
        s = int(inav_state)
        v_inav_state.configure(text=INAV_STATE_NAMES[s], text_color=INAV_STATE_COLORS[s])
    else:
        v_inav_state.configure(text="N/A", text_color=TXT_MAIN)
    v_inav_speed.configure(text=fmt(values.get("inav_speed")))
    v_inav_heading.configure(text=fmt(values.get("inav_heading")))
    v_inav_alt.configure(text=fmt(values.get("inav_alt")))

    # ---- Sensors ----
    v_temp.configure(text=fmt(values.get("temperature"), " °C"))
    v_hum.configure(text=fmt(values.get("humidity"), " %"))
    trend_state = _as_float(values, "co_trend_state")
    co_reference = _as_float(values, "co_reference_ppm")
    is_default_reference = co_reference is None or co_reference <= UNAVAILABLE_THRESHOLD or co_reference == 2.0
    co_primary_title.configure(text="CO (not calibrated)" if is_default_reference else "CO")
    co_reference_title.configure(text="Reference (assumed)" if is_default_reference else "Reference")
    if trend_state == 0:
        co_text = "Warming"
    elif trend_state == 1:
        co_text = fmt(values.get("co_relative_index"), " rel." if is_default_reference else "", 2)
    else:
        co_text = "N/A"
    v_co.configure(text=co_text)
    v_uvi.configure(text=fmt(values.get("uvi")))
    v_tvoc.configure(text=fmt(values.get("tvoc"), " ppb", 0))
    v_eco2.configure(text=fmt(values.get("eco2"), " ppm", 0))
    v_aqi.configure(text=fmt(values.get("aqi"), "", 0))
    v_dust.configure(text=fmt(values.get("dust"), " mg/m³", 3))
    v_sound.configure(text=fmt(values.get("sound_db"), " dB"))
    v_heater.configure(text=fmt(values.get("co_heater_v"), " V", 2))
    a1_node_v = _as_float(values, "co_a1_node_v")
    a1_valid = a1_node_v is not None and a1_node_v > UNAVAILABLE_THRESHOLD
    v_co_heater_adc.configure(text=fmt(a1_node_v / 2.0 if a1_valid else None, " V", 3))
    v_co_a1_node.configure(text=fmt(a1_node_v, " V", 3))
    v_co_a1_off.configure(text=fmt(values.get("co_a1_off_v"), " V", 3))
    v_co_a1_on.configure(text=fmt(values.get("co_a1_on_v"), " V", 3))
    v_co_phase.configure(text=("HEAT" if _as_float(values, "co_phase") == 1
                                else "MEASURE" if _as_float(values, "co_phase") == 0
                                else "CALIBRATING" if _as_float(values, "co_phase") == 2
                                else "FAULT" if _as_float(values, "co_phase") == 3
                                else "N/A"))
    v_co_raw.configure(text=fmt(values.get("co_raw"), "", 0))
    v_uv_raw_adc.configure(text=fmt(values.get("uv_raw_adc"), "", 0))
    v_uv_mv.configure(text=fmt(values.get("uv_mv"), " mV", 0))
    v_dust_raw_adc.configure(text=fmt(values.get("dust_raw_adc"), "", 0))
    v_dust_sensor_v.configure(text=fmt(values.get("dust_sensor_v"), " V", 3))
    v_dust_pulse_on.configure(text=fmt(values.get("dust_pulse_on_adc"), "", 0))
    v_dust_pulse_off.configure(text=fmt(values.get("dust_pulse_off_adc"), "", 0))
    dust_delta = _as_float(values, "dust_pulse_delta")
    v_dust_pulse_delta.configure(text=f"{dust_delta:+.0f}" if dust_delta is not None else "N/A")
    v_co_sense_mv.configure(text=fmt(values.get("co_sense_mv"), " mV", 0))
    v_co_sensor_v.configure(text=fmt(values.get("co_sensor_v"), " V", 3))
    v_co_pwm_duty.configure(text=fmt(values.get("co_pwm_duty"), " / 255", 0))
    calibration = _as_float(values, "co_cal_configured")
    v_co_cal.configure(text="Configured" if calibration == 1 else
                        "Not calibrated" if calibration == 0 else "N/A")
    v_co_trend.configure(text="Warming" if trend_state == 0 else
                         fmt(values.get("co_trend_pct"), " %", 1))
    v_co_baseline.configure(text=fmt(values.get("co_baseline_raw"), "", 0))
    reference_text = (f"{co_reference:.7f}".rstrip("0").rstrip(".") + " ppm"
                      if co_reference is not None and co_reference > UNAVAILABLE_THRESHOLD else "N/A")
    v_co_reference.configure(text=reference_text)
    v_co_relative_index.configure(text="Warming" if trend_state == 0 else
                                  fmt(values.get("co_relative_index"), "", 2))

    # ---- Debug / diagnostics ----
    # Replace the current widgets in-place. Do not append new messages/labels.
    v_eng_msg.configure(text=values.get("eng_msg") or "—")
    _apply_message_pair(values)
    v_msg_v69.configure(text=str(values.get("current_timings"))
                        if values.get("current_timings_fresh") else "—")

    # V34 is a single current reset-reason value. If the server ever returns
    # a multiline value, keep only the newest non-empty line so old messages
    # cannot visually stack in the dashboard.
    reset_reason = values.get("reset_reason")
    if reset_reason is None:
        # Keep V34 visually empty until the first actual value is read.
        reset_reason_text = "—"
    else:
        reset_reason_lines = [line.strip() for line in str(reset_reason).splitlines()
                              if line.strip()]
        reset_reason_text = reset_reason_lines[-1] if reset_reason_lines else "—"
    v_reset_reason.configure(text=reset_reason_text)

    v_rtc_checkpoint.configure(text=values.get("rtc_checkpoint") or "—")

    current_timing_keys = {'loop_gap_max': 'current_loop_gap', 'sensor_cycle_max': 'current_sensor_cycle', 'blynk_run_max': 'current_blynk_run', 'gps_feed_max': 'current_gps_feed', 'i2c_path_max': 'current_i2c_path', 'fast_send_max': 'current_fast_send', 'slow_send_max': 'current_slow_send', 'pps_led_max': 'current_pps_led', 'aht21_max': 'current_aht21', 'ens160_max': 'current_ens160', 'bmi160_max': 'current_bmi160'}
    for key, (label_widget, unit) in diag_value_labels.items():
        if key in current_timing_keys:
            current = _as_float(values, current_timing_keys[key])
            maximum = _as_float(values, key)
            current_text = fmt_int(current, unit) if current is not None else "N/A"
            maximum_text = fmt_int(maximum, unit) if maximum is not None else "N/A"
            label_widget.configure(text=f"{current_text} (max {maximum_text})")
        elif key in ("i2c_device",):
            v = _as_float(values, key)
            label_widget.configure(text=I2C_DEVICE_NAMES.get(int(v), "N/A") if v is not None else "N/A")
        elif key in ("i2c_op",):
            v = _as_float(values, key)
            label_widget.configure(text=I2C_OP_NAMES.get(int(v), "N/A") if v is not None else "N/A")
        else:
            label_widget.configure(text=fmt_int(values.get(key), unit))

    # ---- Location / map ----
    # The firmware's state 2 covers the IMU STALE prediction window. State 3
    # is LOST: its coordinates are held, not a new position measurement.
    lat = lng = None
    source = "—"
    is_stale = False
    state = int(inav_state) if inav_state is not None and math.isfinite(inav_state) else None
    if state == 3:
        _map_break_before_next = True
        v_map_source.configure(text="Source: INAV LOST — last position held", text_color=RED)
        if _map_marker is not None:
            _map_marker.set_text("Station (position held)")
    elif inav_location and state in (0, 1, 2):
        lat, lng = inav_location
        is_stale = state == 2
        source = "INAV (IMU STALE estimate)" if is_stale else "INAV (fused)"
    elif gps_location:
        lat, lng = gps_location
        source = "GPS (raw)"
    else:
        _map_break_before_next = True
        v_map_source.configure(text="Source: no live position — last point held", text_color=TXT_SUB)

    if lat is not None and lng is not None:
        _current_coords["lat"], _current_coords["lng"] = lat, lng
        v_map_source.configure(text=f"Source: {source}", text_color=RED if is_stale else TXT_SUB)
        v_map_coords.configure(text=f"Lat: {lat:.6f}\nLng: {lng:.6f}")
        v_map_extra.configure(
            text=(f"Sats: {fmt_int(values.get('sats'))}   "
                  f"HDOP: {fmt(values.get('hdop'), decimals=2)}   "
                  f"Speed: {fmt(values.get('inav_speed'), ' m/s')}   "
                  f"Heading: {fmt(values.get('inav_heading'), '°', 0)}"))
        # Do not draw a false correction line from stale IMU to recovered GPS.
        if _position_styles and _position_styles[-1] and not is_stale:
            _map_break_before_next = True
        point = (lat, lng)
        if (not _position_trail or point != _position_trail[-1] or
                is_stale != _position_styles[-1] or _map_break_before_next):
            _position_trail.append(point)
            _position_styles.append(is_stale)
            _position_breaks.append(_map_break_before_next)
            if len(_position_trail) > MAX_TRAIL_POINTS:
                del _position_trail[0]
                del _position_styles[0]
                del _position_breaks[0]
            _map_break_before_next = False
            _update_map(lat, lng, is_stale)
        elif _map_marker is not None:
            _map_marker.set_text("Station (IMU stale)" if is_stale else "Station")


def _map_trail_segments():
    """Group contiguous positions by accuracy without bridging missing data."""
    segments = []
    for i, point in enumerate(_position_trail):
        stale = _position_styles[i]
        if i == 0 or _position_breaks[i]:
            segments.append((stale, [point]))
        elif stale != _position_styles[i - 1]:
            segments.append((stale, [_position_trail[i - 1], point]))
        else:
            segments[-1][1].append(point)
    return [(stale, points) for stale, points in segments if len(points) >= 2]


def _update_map(lat, lng, is_stale):
    """Move the marker and draw normal and stale sections in distinct colors."""
    global _map_marker, _map_marker_stale, _map_has_centered
    marker_color = RED if is_stale else "#3e69cb"
    marker_text = "Station (IMU stale)" if is_stale else "Station"
    if _map_marker is None or _map_marker_stale != is_stale:
        if _map_marker is not None:
            _map_marker.delete()
        _map_marker = map_widget.set_marker(lat, lng, text=marker_text,
                                           marker_color_circle=marker_color,
                                           marker_color_outside=marker_color)
        _map_marker_stale = is_stale
    else:
        _map_marker.set_position(lat, lng)
        _map_marker.set_text(marker_text)

    segments = _map_trail_segments()
    for index, (stale, points) in enumerate(segments):
        if index < len(_map_paths) and _map_paths[index][0] == stale:
            _map_paths[index][1].set_position_list(points)
        else:
            if index < len(_map_paths):
                _map_paths[index][1].delete()
                _map_paths[index] = (stale, map_widget.set_path(points, color=RED if stale else "#3e69cb", width=5))
            else:
                _map_paths.append((stale, map_widget.set_path(points, color=RED if stale else "#3e69cb", width=5)))
    while len(_map_paths) > len(segments):
        _map_paths.pop()[1].delete()

    if not _map_has_centered:
        map_widget.set_position(lat, lng)
        map_widget.set_zoom(16)
        _map_has_centered = True


# ============================================================
# CLEAR (LOCAL-ONLY RESET OF DISPLAYED VALUES)
# ============================================================
# Resets every value shown in the dashboard back to a blank state.
# This never talks to Blynk or the ESP32 — it only changes what is
# currently displayed in this running application. The next successful
# poll will immediately repopulate real values as usual.

NUM0 = "0.0"
TXT_NA = "NaN"

_NUMERIC_TILES = [
    v_gps_lat, v_gps_lng, v_gps_sats, v_gps_hdop,
    v_imu_roll, v_imu_pitch, v_imu_yaw, v_imu_temp,
    v_inav_speed, v_inav_heading, v_inav_alt,
    v_temp, v_hum, v_co, v_uvi, v_tvoc, v_eco2, v_aqi, v_dust,
    v_sound, v_heater, v_co_heater_adc, v_co_a1_node, v_co_a1_off, v_co_a1_on, v_co_raw,
    v_uv_raw_adc, v_uv_mv, v_dust_raw_adc, v_dust_sensor_v,
    v_dust_pulse_on, v_dust_pulse_off, v_dust_pulse_delta,
    v_co_sense_mv, v_co_sensor_v, v_co_pwm_duty, v_co_trend, v_co_baseline, v_co_reference, v_co_relative_index,
]

_TEXT_LABELS = [
    v_gps_pps, v_inav_state, v_co_phase, v_co_cal,
    v_eng_msg, v_msg_v61, v_msg_v62, v_msg_v69, v_app_telem_rnd,
    v_reset_reason, v_rtc_checkpoint,
]


def clear_dashboard():
    """Reset all displayed values to 0.0 (numeric) / NaN (text) locally."""
    global _displayed_message_pair_key, _last_values
    global _coherent_snapshot, _coherent_snapshot_at, _coherent_raw_values
    global _last_transport_at
    _coherent_snapshot, _coherent_snapshot_at, _coherent_raw_values = {}, 0.0, {}
    _last_transport_at = 0.0
    _last_values = {}
    _refresh_health_core()
    _refresh_transport_indicator()
    _pending_message_pair["msg_v61"] = None
    _pending_message_pair["msg_v62"] = None
    _displayed_message_pair_key = None
    for tile in _NUMERIC_TILES:
        tile.configure(text=NUM0, text_color=TXT_MAIN)

    for label in _TEXT_LABELS:
        label.configure(text=TXT_NA, text_color=TXT_MAIN)
    # CO has no valid measurement until a fresh coherent sensor record arrives.
    v_co.configure(text="N/A", text_color=TXT_MAIN)

    for key, (label_widget, unit) in diag_value_labels.items():
        if key in ("i2c_device", "i2c_op"):
            label_widget.configure(text=TXT_NA)
        else:
            label_widget.configure(text=NUM0)

    v_map_source.configure(text=f"Source: {TXT_NA}")
    v_map_coords.configure(text=f"Lat: {TXT_NA}\nLng: {TXT_NA}")
    v_map_extra.configure(
        text=f"Sats: {NUM0}   HDOP: {NUM0}   Speed: {NUM0}   Heading: {NUM0}")

    label_wifi.configure(text=f"📶  WiFi: {TXT_NA}", text_color=TXT_SUB)
    label_last_update.configure(text=f"Last live data: {TXT_NA}")


# ============================================================
# STARTUP
# ============================================================

def _refresh_led_dots():
    # Modes are sampled with V62. Never show a stale pattern as live.
    fresh = (_device_connected and _coherent_snapshot_at and
             time.monotonic() - _coherent_snapshot_at <= COHERENT_DISPLAY_TIMEOUT_S)
    mode = _coherent_snapshot.get("led_mode") if fresh else None
    states = led_states(mode, time.monotonic() * 1000)
    label_led_availability.configure(text="Status" if states is not None else "Status —")
    states = states if states is not None else (False, False, False)
    for dot, on, bright, dark in zip(
            (led_dot_red, led_dot_orange, led_dot_green), states,
            ("#ff4d4d", "#ff9d19", "#00e676"),
            ("#48232b", "#49351c", "#193d2b")):
        dot.configure(text_color=bright if on else dark)
    app.after(100, _refresh_led_dots)


clear_dashboard()
app.after(100, _refresh_led_dots)
threading.Thread(target=_poll_worker, daemon=True).start()
threading.Thread(target=_poll_coherent_worker, daemon=True).start()
app.after(1000, _expire_coherent_snapshot)
app.after(200, _poll_queue)
app.after(1000, _transport_capture_clock_tick)

app.after(500, trigger_graph_refresh)


def _schedule_live_graph_redraw():
    _redraw_graph_from_cache()
    app.after(LIVE_GRAPH_DRAW_MS, _schedule_live_graph_redraw)


def _schedule_graph_refresh():
    trigger_graph_refresh()
    app.after(GRAPH_REFRESH_MS, _schedule_graph_refresh)


app.after(LIVE_GRAPH_DRAW_MS, _schedule_live_graph_redraw)
app.after(GRAPH_REFRESH_MS, _schedule_graph_refresh)


def _on_dashboard_close():
    # app.mainloop()'s finally block performs the ordered journal flush.
    app.destroy()


app.protocol("WM_DELETE_WINDOW", _on_dashboard_close)
try:
    app.mainloop()
finally:
    _event_monitor.close_all()
    _event_journal.close()
