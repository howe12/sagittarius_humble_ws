import threading
import time
import unittest
from unittest import mock

from sagittarius_robot_control.gesture_player import GesturePlayer


class _Logger:
    def info(self, *args, **kwargs):
        pass

    def warn(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


class _GoalHandle:
    def __init__(self):
        self.cancel_calls = 0

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return "cancel-future"


class GesturePlayerStopTests(unittest.TestCase):
    def _new_player(self):
        player = object.__new__(GesturePlayer)
        player.is_playing = True
        player.current_gesture = "nod"
        player.active_goal_handle = _GoalHandle()
        player._goal_lock = threading.Lock()
        player.get_logger = lambda: _Logger()
        player.action_client = mock.MagicMock()
        player.play_single_pose = mock.MagicMock(
            side_effect=AssertionError("stop must not send a pose")
        )
        player.play_sequence = mock.MagicMock(
            side_effect=AssertionError("stop must not send a sequence")
        )
        player.play_loop = mock.MagicMock(
            side_effect=AssertionError("stop must not start a loop")
        )
        return player

    def test_stop_requests_cancel_and_never_sends_home_motion(self):
        player = self._new_player()
        handle = player.active_goal_handle
        player.stop_playing()
        self.assertFalse(player.is_playing)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertIsNone(player.active_goal_handle)
        player.action_client.send_goal_async.assert_not_called()
        player.play_single_pose.assert_not_called()
        player.play_sequence.assert_not_called()
        player.play_loop.assert_not_called()

    def test_stop_signal_uses_cancel_path(self):
        player = self._new_player()
        player.on_stop_signal(object())
        self.assertFalse(player.is_playing)
        self.assertEqual(player.active_goal_handle, None)
        player.action_client.send_goal_async.assert_not_called()

    def test_stop_without_active_goal_is_safe(self):
        player = self._new_player()
        player.active_goal_handle = None
        player.stop_playing()
        self.assertFalse(player.is_playing)
        player.action_client.send_goal_async.assert_not_called()

    def test_play_request_is_ignored_during_post_stop_cooldown(self):
        player = self._new_player()
        player.gestures = {}
        player._ignore_play_until = time.monotonic() + 10.0
        player.play_callback(type("Msg", (), {"data": "nod"})())
        player.action_client.send_goal_async.assert_not_called()
        player.play_single_pose.assert_not_called()
        player.play_sequence.assert_not_called()


if __name__ == "__main__":
    unittest.main()
