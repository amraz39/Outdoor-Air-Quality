import unittest
from led_indicator import led_states


class LedIndicatorTests(unittest.TestCase):
    def test_steady_air_quality_levels(self):
        expected = {3: (0, 0, 1), 6: (0, 1, 1), 4: (0, 1, 0),
                    7: (1, 1, 0), 5: (1, 0, 0)}
        for mode, states in expected.items():
            self.assertEqual(led_states(mode, 0), states)
            self.assertEqual(led_states(mode, 750), states)

    def test_startup_and_fault_blink_patterns(self):
        self.assertEqual(led_states(12, 0), (0, 1, 0))
        self.assertEqual(led_states(12, 500), (0, 1, 0))
        self.assertEqual(led_states(8, 0), (1, 1, 0))
        self.assertEqual(led_states(8, 500), (0, 1, 0))
        self.assertEqual(led_states(9, 500), (1, 1, 0))
        self.assertEqual(led_states(11, 0), (1, 1, 1))
        self.assertEqual(led_states(11, 500), (0, 0, 0))
        self.assertEqual(led_states(1, 249), (0, 1, 0))
        self.assertEqual(led_states(1, 250), (0, 0, 0))
        self.assertEqual(led_states(2, 1000), (0, 0, 0))

    def test_missing_or_unknown_mode(self):
        self.assertIsNone(led_states(None, 0))
        self.assertIsNone(led_states(13, 0))


if __name__ == "__main__":
    unittest.main()
