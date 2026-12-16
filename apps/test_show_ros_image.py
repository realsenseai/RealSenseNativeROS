# Copyright 2026 RealSense
# SPDX-License-Identifier: Apache-2.0
"""Viewer regression tests. Run with ROS 2 sourced; no camera required."""
import unittest
from unittest.mock import patch

from show_ros_image import StreamState, _make_file_tag


class FileTagTest(unittest.TestCase):
    def test_compressed_alias_stays_in_one_filename(self):
        tag = _make_file_tag("555001", "Depth+color/compressed,IR1")
        self.assertTrue(tag.startswith("ros2-555001-Depth_color_compressed_IR1-image-"), tag)


def stream(times, minimum=29.5):
    state = StreamState(min_fps=minimum)
    with patch("show_ros_image.time.monotonic", side_effect=times):
        for _ in times:
            state.record_hw_frame()
    return state


class ImageRateTest(unittest.TestCase):
    def test_late_gaps_change_live_rate_but_not_run_score(self):
        for gaps in ((30, 31), (270, 271)):
            state = stream([i / 30 for i in range(301) if i not in gaps])
            self.assertEqual(state.status(10), "LIVE" if gaps[0] == 30 else "LOW_FPS")
            fps = state.image_result_fps(10)
            self.assertAlmostEqual(fps, 29.8)
            self.assertEqual(state.status(10, fps), "LIVE")

    def test_good_last_window_does_not_hide_low_rate(self):
        state = stream([i / 30 for i in range(301) if not 50 <= i < 60])
        self.assertEqual(state.status(10), "LIVE")
        self.assertEqual(state.status(10, state.image_result_fps(10)), "LOW_FPS")

    def test_ignore_discovery_but_count_end_silence(self):
        state = stream([5 + i / 15 for i in range(61)], minimum=15)
        self.assertEqual(state.status(9, state.image_result_fps(9)), "LIVE")
        self.assertEqual(state.status(10, state.image_result_fps(10)), "LOW_FPS")
        self.assertEqual(state.status(12, state.image_result_fps(12)), "STALE")

    def test_no_measurable_interval(self):
        for times in ([], [1], [1, 1]):
            self.assertEqual(stream(times).image_result_fps(1), 0.0)


if __name__ == "__main__":
    unittest.main()
