import unittest

from gesture_bridge.policy import GestureQueuePolicy


class GestureQueuePolicyTests(unittest.TestCase):
    def test_offline_requests_are_dropped_and_never_replayed(self) -> None:
        policy = GestureQueuePolicy(allow_queue=True, ttl_s=2.0)
        self.assertEqual(policy.on_request("nod", 1.0).action, "dropped")
        self.assertEqual(policy.on_request("nod", 1.1).action, "dropped")
        self.assertEqual(policy.pending_count, 0)
        policy.set_online(True, 1.2)
        self.assertIsNone(policy.next_playable(1.3))
        self.assertEqual(policy.pending_count, 0)

    def test_online_busy_queue_is_opt_in_and_ttl_bounded(self) -> None:
        policy = GestureQueuePolicy(allow_queue=False)
        policy.set_online(True, 0.0)
        self.assertEqual(policy.on_request("nod", 0.0).action, "play")
        self.assertEqual(policy.on_request("thinking", 0.1).action, "dropped")
        self.assertEqual(policy.pending_count, 0)

        policy = GestureQueuePolicy(allow_queue=True, ttl_s=1.0)
        policy.set_online(True, 0.0)
        self.assertEqual(policy.on_request("nod", 0.0).action, "play")
        self.assertEqual(policy.on_request("thinking", 0.1).action, "queued")
        policy.finish_play()
        self.assertIsNone(policy.next_playable(2.0))
        self.assertEqual(policy.pending_count, 0)

    def test_stop_clears_queue_and_reconnect_does_not_flush_backlog(self) -> None:
        policy = GestureQueuePolicy(allow_queue=True, ttl_s=10.0)
        policy.set_online(True, 0.0)
        policy.on_request("nod", 0.0)
        policy.on_request("thinking", 0.1)
        self.assertEqual(policy.on_request("nod", 0.2).action, "queued")
        self.assertEqual(policy.pending_count, 2)
        self.assertEqual(policy.on_stop(), 2)
        self.assertEqual(policy.pending_count, 0)
        self.assertIsNone(policy.next_playable(0.3))

        self.assertEqual(policy.on_request("nod", 0.4).action, "play")
        self.assertEqual(policy.on_request("thinking", 0.5).action, "queued")
        self.assertEqual(policy.pending_count, 1)
        policy.set_online(False, 0.6)
        self.assertEqual(policy.pending_count, 0)
        policy.set_online(True, 0.7)
        self.assertIsNone(policy.next_playable(0.8))

    def test_queue_bounds_and_dedup_keep_newest_request(self) -> None:
        policy = GestureQueuePolicy(max_size=2, ttl_s=10.0, allow_queue=True)
        policy.set_online(True, 0.0)
        policy.on_request("nod", 0.0)
        self.assertEqual(policy.on_request("thinking", 0.1).action, "queued")
        self.assertEqual(policy.on_request("shake_head", 0.2).action, "queued")
        self.assertEqual(policy.on_request("nod", 0.3).action, "dropped")
        policy.finish_play()
        self.assertEqual(policy.next_playable(0.4), "thinking")
        policy.finish_play()
        self.assertEqual(policy.next_playable(0.5), "shake_head")

    def test_invalid_policy_values_are_rejected(self) -> None:
        with self.assertRaises(ValueError):
            GestureQueuePolicy(max_size=0)
        with self.assertRaises(ValueError):
            GestureQueuePolicy(ttl_s=-1)


if __name__ == "__main__":
    unittest.main()
