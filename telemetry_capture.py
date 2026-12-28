"""Capture matched telemetry records to a user-selected CSV file."""
import csv
import threading
from pathlib import Path
from coherent_telemetry import SENSOR_FIELDS

CSV_FIELDS = ('captured_utc', 'gps_unix', 'device_ms') + SENSOR_FIELDS + ('raw_v61', 'raw_v62')

class CsvCapture:
    def __init__(self):
        self._lock = threading.Lock()
        self._path = None

    @property
    def active(self):
        with self._lock:
            return self._path is not None

    def start(self, path):
        path = Path(path)
        with self._lock:
            if self._path is not None:
                raise RuntimeError('Capture is already active')
            # Never silently overwrite a previously recorded stream.
            with path.open('x', encoding='utf-8', newline='') as handle:
                csv.DictWriter(handle, fieldnames=CSV_FIELDS).writeheader()
            self._path = path

    def append(self, key, snapshot, captured_utc):
        with self._lock:
            if self._path is None:
                return False
            row = {name: snapshot.get(name) for name in SENSOR_FIELDS}
            row.update(captured_utc=captured_utc, gps_unix=key[0], device_ms=key[1],
                       raw_v61=snapshot.get('msg_v61'), raw_v62=snapshot.get('msg_v62'))
            try:
                with self._path.open('a', encoding='utf-8', newline='') as handle:
                    csv.DictWriter(handle, fieldnames=CSV_FIELDS).writerow(row)
            except OSError:
                self._path = None
                raise
            return True

    def stop(self):
        with self._lock:
            path, self._path = self._path, None
            return path
