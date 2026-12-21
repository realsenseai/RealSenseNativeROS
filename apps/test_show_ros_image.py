# Copyright 2026 RealSense
# SPDX-License-Identifier: Apache-2.0
"""Viewer regression tests. Run with ROS 2 sourced; no camera required."""
import unittest
from unittest.mock import patch

import show_ros_image as viewer
from show_ros_image import CompressedImage, Image, StreamState, Viewer, _make_file_tag


class ViewerTest(unittest.TestCase):
    @patch("show_ros_image.Node.__init__", return_value=None)
    @patch.object(Viewer, "get_logger")
    @patch.object(Viewer, "create_subscription")
    def test_od_subscription_precedes_compressed_color(self, subscribe, *_):
        color = "/realsense/D555_555001_Color/compressed"
        od = "/realsense/D555_555001_ObjectDetection"
        Viewer(color, CompressedImage, "viewer", StreamState(), od_topic=od)
        self.assertEqual([call.args[1] for call in subscribe.call_args_list], [od, color])

    def test_only_defer_raw_color_for_the_same_camera_with_od(self):
        raw = ("/realsense/D555_1_Color", "Color", Image)
        jpeg = (raw[0] + "/compressed", "CompressedColor", CompressedImage)
        other = ("/realsense/D555_2_Color", "Color", Image)
        other_jpeg = (other[0] + "/compressed", "CompressedColor", CompressedImage)
        self.assertEqual(viewer._deferred_color_streams([raw, jpeg], False), {})
        self.assertEqual(viewer._deferred_color_streams([raw, other_jpeg], True), {})
        self.assertEqual(viewer._deferred_color_streams([jpeg], True), {})
        self.assertEqual(viewer._deferred_color_streams(
            [raw, other_jpeg, jpeg, other], True), {0: 2, 3: 1})

    @patch("show_ros_image.Node.__init__", return_value=None)
    @patch.object(Viewer, "get_logger")
    @patch.object(Viewer, "create_subscription")
    def test_deferred_color_keeps_od_and_opens_image_once(self, subscribe, *_):
        raw = "/realsense/D555_1_Color"
        od = "/realsense/D555_1_ObjectDetection"
        node = Viewer(raw, Image, "viewer", StreamState(), od_topic=od, defer_stream=True)
        self.assertEqual([call.args[1] for call in subscribe.call_args_list], [od])
        node.start_stream()
        node.start_stream()
        self.assertEqual([call.args[1] for call in subscribe.call_args_list], [od, raw])

    @patch("show_ros_image.Node.__init__", return_value=None)
    @patch.object(Viewer, "create_subscription")
    def test_cancel_before_compressed_frame(self, subscribe, *_):
        node = Viewer("/realsense/D555_1_Color", Image, "viewer", StreamState(),
                      defer_stream=True)
        node.unsubscribe()
        node.start_stream()
        subscribe.assert_not_called()


class FileTagTest(unittest.TestCase):
    def test_concurrent_runs_have_distinct_tags(self):
        with patch("show_ros_image.time.strftime", return_value="20261216_120000"):
            self.assertNotEqual(_make_file_tag("topic", "image"),
                                _make_file_tag("topic", "image"))

    def test_compressed_alias_stays_in_one_filename(self):
        tag = _make_file_tag("555001", "Depth+color/compressed,IR1")
        self.assertTrue(tag.startswith("ros2-555001-Depth_color_compressed_IR1-image-"), tag)


def stream(times, minimum=29.5):
    state = StreamState(min_fps=minimum)
    with patch("show_ros_image.time.monotonic", side_effect=times):
        for _ in times:
            state.record_hw_frame()
    return state


class StreamRateTest(unittest.TestCase):
    def test_slow_non_image_stream(self):
        state = stream([0, 4, 8], minimum=0.2)
        self.assertEqual(state.hw_fps, 0.25)
        self.assertGreaterEqual(state.hw_fps, state.min_fps)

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
