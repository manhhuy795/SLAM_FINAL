import unittest

from app.services.navigation import NavigationState


class NavigationStateTests(unittest.TestCase):
    def test_goal_is_claimed_once_and_terminal_state_clears_path(self):
        state = NavigationState()

        created = state.create_goal(1.0, 2.0, 0.5)
        command = state.claim_pending()

        self.assertEqual(command["id"], created["command_id"])
        self.assertIsNone(state.claim_pending())

        state.set_status(command["id"], {"state": "NAVIGATING"})
        state.set_path(command["id"], {
            "frame_id": "map",
            "poses": [{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 2.0}],
        })
        state.set_status(command["id"], {"state": "SUCCEEDED"})

        self.assertEqual(state.get_status()["state"], "SUCCEEDED")
        self.assertIsNone(state.get_path())

    def test_goal_never_reported_on_is_offered_again(self):
        # The bridge claims a goal while still busy with the previous one and drops it.
        state = NavigationState()
        created = state.create_goal(1.0, 2.0, 0.5)
        self.assertEqual(state.claim_pending()["id"], created["command_id"])
        self.assertIsNone(state.claim_pending())
        state._pending["claimed_at"] -= 3.5
        again = state.claim_pending()
        self.assertEqual(again["id"], created["command_id"])
        # Once the bridge reports on it, it is not offered again.
        state.set_status(created["command_id"], {"state": "NAVIGATING"})
        state._pending["claimed_at"] -= 3.5
        self.assertIsNone(state.claim_pending())

    def test_location_metadata_is_kept_with_goal(self):
        state = NavigationState()
        status = state.create_goal(0.5, 0.0, 0.0, {
            "id": 4, "code": "RACK-TEST", "name": "Rack test Nav2",
        })
        self.assertEqual(status["goal"]["location"]["code"], "RACK-TEST")
        command = state.claim_pending()
        self.assertEqual(command["location"]["id"], 4)

    def test_task_metadata_is_kept_with_goal(self):
        state = NavigationState()
        status = state.create_goal(
            0.5,
            0.0,
            0.0,
            task={"id": 7, "code": "T-0007", "robot_id": 1},
        )
        self.assertEqual(status["goal"]["task"]["id"], 7)
        self.assertEqual(state.claim_pending()["task"]["code"], "T-0007")

    def test_cancel_targets_active_goal(self):
        state = NavigationState()
        state.set_nav2_online(True)
        goal = state.create_goal(1.0, 0.0, 0.0)
        state.claim_pending()
        state.set_status(goal["command_id"], {"state": "NAVIGATING"})

        cancel = state.create_cancel()
        self.assertEqual(cancel["command_id"], goal["command_id"])
        self.assertEqual(state.claim_pending()["command"], "CANCEL")

        state.set_status(goal["command_id"], {"state": "CANCELLED"})
        state.set_status(goal["command_id"], {"state": "FAILED"})
        self.assertEqual(state.get_status()["state"], "CANCELLED")

    def test_cancel_before_bridge_claim_never_dispatches_goal(self):
        state = NavigationState()
        state.create_goal(0.5, 0.0, 0.0)
        self.assertEqual(state.create_cancel()["state"], "CANCELLED")
        self.assertIsNone(state.claim_pending())
        # A new goal can be sent immediately; the old one never reached ROS.
        next_goal = state.create_goal(1.0, 0.0, 0.0)
        self.assertEqual(state.claim_pending()["id"], next_goal["command_id"])

    def test_cancel_when_nav2_offline_force_clears_active_goal(self):
        state = NavigationState()
        goal = state.create_goal(1.0, 0.0, 0.0)
        state.claim_pending()
        state.set_status(goal["command_id"], {"state": "NAVIGATING"})

        cancel = state.create_cancel()
        self.assertEqual(cancel["state"], "CANCELLED")
        self.assertFalse(cancel["cancel_requested"])
        self.assertIsNone(state.claim_pending())

    def test_rejected_cancel_keeps_goal_active_and_allows_retry(self):
        state = NavigationState()
        state.set_nav2_online(True)
        goal = state.create_goal(0.5, 0.0, 0.0)
        state.claim_pending()
        state.create_cancel()
        state.claim_pending()
        status = state.set_status(goal["command_id"], {
            "state": "NAVIGATING",
            "cancel_requested": False,
            "error_message": "Nav2 did not accept cancel",
        })
        self.assertFalse(status["cancel_requested"])
        with self.assertRaises(ValueError):
            state.create_goal(2.0, 0.0, 0.0)
        self.assertTrue(state.create_cancel()["cancel_requested"])

    def test_late_path_does_not_restore_finished_navigation(self):
        state = NavigationState()
        goal = state.create_goal(0.5, 0.0, 0.0)
        state.set_status(goal["command_id"], {"state": "SUCCEEDED"})
        with self.assertRaises(KeyError):
            state.set_path(goal["command_id"], {
                "frame_id": "map", "poses": [{"x": 0.5, "y": 0.0}],
            })
        self.assertIsNone(state.get_path())

    def test_create_cancel_non_force_clear_is_idempotent(self):
        state = NavigationState()
        state.set_nav2_online(True)
        goal = state.create_goal(0.5, 0.0, 0.0)
        state.claim_pending()
        state.set_status(goal["command_id"], {"state": "NAVIGATING"})
        st1 = state.create_cancel()
        self.assertEqual(st1["state"], "NAVIGATING")
        self.assertTrue(st1["cancel_requested"])
        # Default repeated create_cancel() MUST be idempotent and preserve the unclaimed CANCEL
        # command so web_bridge still receives it (P0-02 regression).
        st2 = state.create_cancel()
        self.assertEqual(st2["state"], "NAVIGATING")
        self.assertTrue(st2["cancel_requested"])
        pending = state.claim_pending()
        self.assertIsNotNone(pending)
        self.assertEqual(pending["command"], "CANCEL")
        self.assertEqual(pending["navigation_command_id"], goal["command_id"])

    def test_explicit_force_clear_cancels_when_bridge_stuck(self):
        state = NavigationState()
        state.set_nav2_online(True)
        goal = state.create_goal(0.5, 0.0, 0.0)
        state.claim_pending()
        state.set_status(goal["command_id"], {"state": "NAVIGATING"})
        state.create_cancel()
        forced = state.create_cancel(force_clear=True)
        self.assertEqual(forced["state"], "CANCELLED")
        self.assertFalse(forced["cancel_requested"])
        self.assertIsNone(state.claim_pending())

    def test_stale_cancel_on_dropped_sending_goal_expires(self):
        from app.services.navigation import CANCEL_STALE_SEC
        state = NavigationState()
        state.set_nav2_online(True)
        state.create_goal(0.5, 0.0, 0.0)
        state.claim_pending()  # busy bridge dropped this SENDING goal
        state.create_cancel(force_clear=False)
        state.claim_pending()  # bridge also dropped CANCEL because id didn't match
        state._pending["claimed_at"] -= CANCEL_STALE_SEC + 0.1
        reaped = state.reap_stale_cancel()
        self.assertIsNotNone(reaped)
        self.assertEqual(reaped["state"], "CANCELLED")
        self.assertFalse(reaped["cancel_requested"])
        # Backend can now dispatch the next goal cleanly
        next_goal = state.create_goal(1.0, 0.0, 0.0)
        self.assertEqual(state.claim_pending()["id"], next_goal["command_id"])


if __name__ == "__main__":
    unittest.main()
