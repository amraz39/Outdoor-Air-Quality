import csv
import tempfile
import unittest
from pathlib import Path
from telemetry_capture import CsvCapture
from coherent_telemetry import parse_pair

class CaptureTests(unittest.TestCase):
    def test_capture_writes_decoded_and_raw_matched_pair(self):
        a='0,123,50,14,7,1.1,1,3.5,1537,2.53,0,0,0,36,428,1,2,-37.4,.01,1234,1001,456,.735'
        b='0,123,24.25,49.73,0,-7,-2,11,23,1,1,0,50,14,290,.2,15,15,-63,74'
        key, snapshot=parse_pair(a,b)
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'data.csv'
            capture=CsvCapture()
            self.assertFalse(capture.append(key,snapshot,'ignored'))
            capture.start(path)
            self.assertTrue(capture.append(key,snapshot,'2026-01-01T00:00:00Z'))
            self.assertEqual(capture.stop(),path)
            self.assertFalse(capture.append(key,snapshot,'ignored'))
            with path.open(encoding='utf-8',newline='') as f: rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),1)
            self.assertEqual(rows[0]['raw_v61'],a)
            self.assertEqual(rows[0]['raw_v62'],b)
            self.assertEqual(rows[0]['dust_raw_adc'],'456.0')
            self.assertEqual(rows[0]['device_ms'],'123')
            with self.assertRaises(FileExistsError): capture.start(path)

if __name__ == '__main__': unittest.main()
