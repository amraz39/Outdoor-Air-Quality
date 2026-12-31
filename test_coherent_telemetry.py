import unittest
from datetime import datetime, timedelta
from coherent_telemetry import parse_pair, parse_graph_history, parse_diagnostic_timings

class CoherentTelemetryTests(unittest.TestCase):
    def setUp(self):
        self.v61='0,495522,50.1000000,14.4000000,7.0,1.10,1,3.50,1537.0,2.53,0,0,0,36.0,428,1.0,2.00,-37.4,0.010,1234,1001,456,0.735'
        self.v62='0,495522,24.25,49.73,0,-7.18,-2.17,11.54,23.59,1,1,0,50.1000000,14.4000000,290.0,0.2,15.0,15,-63,74,850,1.700,64,0,10.00,1200.0,2.0,1,2.200'

    def test_matched_pair_maps_fields_and_raw_diagnostics(self):
        key, values = parse_pair(self.v61, self.v62)
        self.assertEqual(key, (0, 495522))
        self.assertEqual((values['co_ppm'], values['co_raw'], values['co_heater_v'], values['co_phase']), (3.5, 1537.0, 2.53, 0.0))
        self.assertEqual((values['uv_raw_adc'],values['uv_mv'],values['dust_raw_adc'],values['dust_sensor_v']), (1234,1001,456,.735))
        self.assertEqual((values['temperature'], values['humidity'], values['pps']), (24.25,49.73,1))
        self.assertEqual((values['co_sense_mv'],values['co_sensor_v'],values['co_pwm_duty'],values['co_cal_configured']), (850,1.7,64,0))
        self.assertEqual((values['co_trend_pct'],values['co_baseline_raw'],values['co_reference_ppm'],values['co_trend_state'],values['co_relative_index']), (10,1200,2,1,2.2))

    def test_co_a1_endpoints_are_optional_and_correctly_mapped(self):
        _, older = parse_pair(self.v61, self.v62)
        self.assertIsNone(older['co_a1_node_v'])
        _, values = parse_pair(self.v61, self.v62 + ',3.600,5.000,0.100')
        self.assertEqual((values['co_a1_node_v'], values['co_a1_off_v'], values['co_a1_on_v']), (3.6, 5.0, 0.1))

    def test_led_command_is_optional_and_decoded(self):
        _, old = parse_pair(self.v61, self.v62 + ',3.600,5.000,0.100')
        self.assertIsNone(old['led_mode'])
        for mode in range(12):
            _, new = parse_pair(self.v61, self.v62 + ',3.600,5.000,0.100,' + str(mode))
            self.assertEqual(new['led_mode'], mode)

    def test_graph_history_uses_published_dust_and_ready_co_index(self):
        now = datetime.now().replace(microsecond=0)
        stamp = str(int(now.timestamp() * 1000))
        old = str(int((now - timedelta(hours=25)).timestamp() * 1000))
        cutoff = now - timedelta(hours=24)
        valid61 = self.v61 + ',' + stamp
        unavailable61 = self.v61.replace(',0.010,', ',-999.000,') + ',' + stamp
        historic61 = self.v61 + ',' + old
        hist61 = parse_graph_history('\n'.join((valid61, unavailable61, historic61)), 61, cutoff, now)
        self.assertEqual([v for _, v in hist61['dust']], [0.010])
        self.assertEqual([v for _, v in hist61['tvoc']], [36.0, 36.0])
        self.assertEqual([v for _, v in hist61['eco2']], [428.0, 428.0])
        ready62 = self.v62 + ',' + stamp
        warming = self.v62.split(','); warming[27] = '0'
        quoted62 = '"' + self.v62 + '",' + stamp
        old62 = ','.join(self.v62.split(',')[:20]) + ',' + stamp
        hist62 = parse_graph_history('\n'.join((ready62, ','.join(warming) + ',' + stamp, old62, quoted62)), 62, cutoff, now)
        self.assertEqual([v for _, v in hist62['co_relative_index']], [2.2, 2.2])

    def test_paired_dust_pulse_and_backward_compatibility(self):
        _, older = parse_pair(self.v61, self.v62)
        self.assertIsNone(older['dust_pulse_on_adc'])
        self.assertIsNone(older['dust_pulse_delta'])
        _, new = parse_pair(self.v61 + ',311,120,495000', self.v62)
        self.assertEqual((new['dust_pulse_on_adc'], new['dust_pulse_off_adc'],
                          new['dust_pulse_delta'], new['dust_pulse_ms']),
                         (311, 120, 191, 495000))
        _, invalid = parse_pair(self.v61 + ',-1,-1,0', self.v62)
        self.assertIsNone(invalid['dust_pulse_delta'])

    def test_mixed_and_malformed_pairs_are_rejected(self):
        self.assertIsNone(parse_pair(self.v61,self.v62.replace('495522','495523',1)))
        self.assertIsNone(parse_pair(self.v61,'0,495522,3'))
        self.assertIsNone(parse_pair(self.v61.replace('3.50','nan',1),self.v62))

    def test_original_firmware_without_extension(self):
        original=','.join(self.v61.split(',')[:19])
        original62=','.join(self.v62.split(',')[:20])
        _, values=parse_pair(original,original62)
        self.assertIsNone(values['uv_mv'])
        self.assertIsNone(values['dust_raw_adc'])
        self.assertIsNone(values['co_trend_state'])

    def test_fix_and_imu_flags_hide_invalid_values(self):
        a=self.v61.split(','); a[6]='0'
        b=self.v62.split(','); b[9]='0'
        _, values=parse_pair(','.join(a),','.join(b))
        self.assertIsNone(values['lat'])
        self.assertIsNone(values['imu_yaw'])

    def test_diagnostic_timings_decode_and_reject_bad_payloads(self):
        timestamp, values = parse_diagnostic_timings("123,12,24,1,2,3,4,5,6,7,8,-1")
        self.assertEqual(timestamp, 123)
        self.assertEqual(values["current_loop_gap"], 12)
        self.assertEqual(values["current_sensor_cycle"], 24)
        self.assertEqual(values["current_ens160"], 8)
        self.assertIsNone(values["current_bmi160"])
        self.assertIsNone(parse_diagnostic_timings("123,1,2"))
        self.assertIsNone(parse_diagnostic_timings(None))

if __name__ == '__main__': unittest.main()
