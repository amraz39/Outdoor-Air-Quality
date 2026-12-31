"""Decode the station's matched V61/V62 telemetry without mixing samples."""
import csv
import math
from datetime import datetime, timedelta

V61_FIELDS = (
    "gps_unix", "device_ms", "lat", "lng", "sats", "hdop", "gps_fix",
    "co_ppm", "co_raw", "co_heater_v", "co_phase", "co_fault", "co_no_sensor",
    "tvoc", "eco2", "aqi", "uvi", "sound_db", "dust",
)
V62_FIELDS = (
    "gps_unix", "device_ms", "temperature", "humidity", "ens_fault",
    "imu_roll", "imu_pitch", "imu_yaw", "imu_temp", "imu_ok", "pps",
    "inav_state", "inav_lat", "inav_lng", "inav_alt", "inav_speed",
    "inav_heading", "status_flags", "rssi", "wifi_qual",
)
EXTRA_FIELDS = ("uv_raw_adc", "uv_mv", "dust_raw_adc", "dust_sensor_v",
                "dust_pulse_on_adc", "dust_pulse_off_adc", "dust_pulse_ms", "transport_tls")
V62_EXTRA_FIELDS = ("co_sense_mv", "co_sensor_v", "co_pwm_duty", "co_cal_configured",
                    "co_trend_pct", "co_baseline_raw", "co_reference_ppm", "co_trend_state", "co_relative_index",
                    "co_a1_node_v", "co_a1_off_v", "co_a1_on_v", "led_mode")
SENSOR_FIELDS = tuple(dict.fromkeys(V61_FIELDS[2:] + V62_FIELDS[2:] + EXTRA_FIELDS + V62_EXTRA_FIELDS + ("dust_pulse_delta",)))


DIAGNOSTIC_TIMING_FIELDS = ('current_loop_gap', 'current_sensor_cycle', 'current_blynk_run', 'current_gps_feed', 'current_i2c_path', 'current_fast_send', 'current_slow_send', 'current_pps_led', 'current_aht21', 'current_ens160', 'current_bmi160')


def parse_diagnostic_timings(value):
    """Return device timestamp and latest timings; negative means unavailable."""
    try:
        fields = str(value).split(",")
        if len(fields) != len(DIAGNOSTIC_TIMING_FIELDS) + 1:
            return None
        timestamp = int(fields[0])
        if timestamp < 0:
            return None
        numbers = [int(field) for field in fields[1:]]
        return timestamp, {key: (number if number >= 0 else None)
                           for key, number in zip(DIAGNOSTIC_TIMING_FIELDS, numbers)}
    except (ValueError, TypeError, OverflowError):
        return None


def format_transport_indicator(value, fresh):
    """Display a reported device transport without inventing unknown values."""
    if value not in (0, 1):
        return ""
    label = "TLS" if value == 1 else "TCP"
    return label if fresh else f"{label} (last known)"


def parse_pair(v61, v62):
    """Return (key, numeric fields), or None for malformed/mixed records.

    Original 19/20-field payloads remain supported; extension fields are
    optional for compatibility with the earlier firmware.
    """
    if v61 is None or v62 is None:
        return None
    a, b = str(v61).split(","), str(v62).split(",")
    if len(a) < len(V61_FIELDS) or len(b) < len(V62_FIELDS):
        return None
    try:
        key_a = (int(a[0]), int(a[1]))
        key_b = (int(b[0]), int(b[1]))
        if key_a != key_b or key_a[1] < 0:
            return None
        result = {}
        for names, source in ((V61_FIELDS[2:], a[2:]), (V62_FIELDS[2:], b[2:])):
            for name, value in zip(names, source):
                number = float(value)
                if not math.isfinite(number):
                    return None
                result[name] = number
        for source, base, names in ((a, len(V61_FIELDS), EXTRA_FIELDS),
                                    (b, len(V62_FIELDS), V62_EXTRA_FIELDS)):
            for index, name in enumerate(names, start=base):
                if index < len(source):
                    number = float(source[index])
                    if not math.isfinite(number):
                        return None
                    result[name] = number
                else:
                    result[name] = None
        for name in ("dust_raw_adc", "co_sense_mv", "dust_pulse_on_adc", "dust_pulse_off_adc"):
            if result.get(name) is not None and result[name] < 0:
                result[name] = None
        if result.get("transport_tls") not in (0.0, 1.0):
            result["transport_tls"] = None
        on, off, at = (result.get("dust_pulse_on_adc"),
                        result.get("dust_pulse_off_adc"), result.get("dust_pulse_ms"))
        result["dust_pulse_delta"] = on - off if on is not None and off is not None and at else None
        if result["gps_fix"] != 1:
            result["lat"] = result["lng"] = None
        if result["imu_ok"] != 1:
            for name in ("imu_roll", "imu_pitch", "imu_yaw", "imu_temp"):
                result[name] = None
        result["msg_v61"] = str(v61)
        result["msg_v62"] = str(v62)
        return key_a, result
    except (ValueError, TypeError, OverflowError):
        return None


def parse_graph_history(text, pin, cutoff, now=None):
    """Decode Blynk history for graph fields from each stored V61/V62 record.

    Blynk appends the server timestamp after the variable-length CSV payload.
    Some exports quote the payload; both forms and legacy shorter records are
    accepted. Unavailable, non-finite, negative and future samples are skipped.
    """
    if pin == 61:
        names = V61_FIELDS + EXTRA_FIELDS
        fields = ("tvoc", "eco2", "dust")
        min_fields = len(V61_FIELDS)
    elif pin == 62:
        names = V62_FIELDS + V62_EXTRA_FIELDS
        fields = ("co_relative_index",)
        min_fields = len(V62_FIELDS)
    else:
        raise ValueError("unsupported coherent history pin")
    results = {field: [] for field in fields}
    upper = (now or datetime.now()) + timedelta(minutes=5)
    indexes = {field: names.index(field) for field in fields}
    for row in csv.reader(text.splitlines()):
        if len(row) == 2 and "," in row[0]:
            row = next(csv.reader([row[0]]), []) + [row[1]]
        if len(row) < min_fields + 1:
            continue
        try:
            timestamp = float(row[-1])
            if not math.isfinite(timestamp):
                continue
            magnitude = abs(timestamp)
            if magnitude >= 1e17:
                timestamp /= 1e9
            elif magnitude >= 1e14:
                timestamp /= 1e6
            elif magnitude >= 1e11:
                timestamp /= 1e3
            sample_time = datetime.fromtimestamp(timestamp)
            if sample_time < cutoff or sample_time > upper:
                continue
            # A CO index is meaningful only after the baseline is ready.
            if pin == 62:
                state_idx = names.index("co_trend_state")
                if state_idx >= len(row) - 1 or float(row[state_idx]) != 1:
                    continue
            for field, idx in indexes.items():
                if idx >= len(row) - 1:
                    continue
                value = float(row[idx])
                if math.isfinite(value) and value >= 0:
                    results[field].append((sample_time, value))
        except (ValueError, TypeError, OverflowError, OSError):
            continue
    for points in results.values():
        points.sort(key=lambda point: point[0])
    return results
