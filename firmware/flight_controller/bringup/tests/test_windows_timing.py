import unittest
from unittest.mock import patch

from windows_timing import high_resolution_time


class HighResolutionClockTests(unittest.TestCase):
    @patch("windows_timing.time.perf_counter", return_value=123.456)
    def test_clock_uses_performance_counter(self, _perf_counter):
        self.assertEqual(high_resolution_time(), 123.456)


if __name__ == "__main__":
    unittest.main()
