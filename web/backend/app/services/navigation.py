from copy import deepcopy
from threading import Lock
from time import time


TERMINAL_STATES = {"SUCCEEDED", "FAILED", "CANCELLED", "REJECTED"}
# A goal the bridge claimed but never reported on is offered again after this long. The bridge
# drops a NAVIGATE_TO_POSE it claims while still busy with its previous goal (web_bridge_node.py
# `_handle_navigation_command`), which left the backend in SENDING forever (fleet test Bài 2, 16/12).
# Re-offering is harmless when the bridge did take it: it ignores a goal it is already running.
GOAL_REDELIVER_SEC = 3.0
# If the bridge claimed CANCEL for a SENDING goal it had dropped while busy, it stays silent
# forever; expire that stale cancel after this window so SENDING + cancel_requested cannot deadlock.
CANCEL_STALE_SEC = 5.0


class NavigationState:
    def __init__(self):
        self._lock = Lock()
        self._estop_checker = None
        self._next_command_id = 1
        self._pending = None
        self._commands = {}
        self._path = None
        self._status = {
            "state": "IDLE",
            "nav2_online": False,
            "command_id": None,
            "goal": None,
            "distance_remaining": None,
            "current_pose": None,
            "navigation_time": None,
            "number_of_recoveries": 0,
            "error_code": 0,
            "error_message": "",
            "cancel_requested": False,
            "arrival": None,
            "timestamp": None,
        }

    def set_estop_checker(self, checker) -> None:
        """Register an authoritative fleet E-STOP predicate checked on every new goal."""
        self._estop_checker = checker

    def create_goal(self, x, y, yaw, location=None, task=None, planning_point=None):
        from app.services.map_session import map_session
        with map_session.lock:
            context = map_session.guard()
            return self._create_goal(x, y, yaw, location, task, planning_point,
                                     context if context.get("enabled") else None)

    def _is_fleet_estop_active(self) -> bool:
        if self._estop_checker is not None:
            return bool(self._estop_checker())
        if self is navigation_state:
            from app.services.fleet_coordinator import fleet_coordinator
            return fleet_coordinator.is_estop_active()
        return False

    def _create_goal(self, x, y, yaw, location, task, planning_point, context):
        with self._lock:
            if self._is_fleet_estop_active():
                raise ValueError(
                    "Fleet E-STOP is latched; release fleet E-STOP via /api/fleet/estop/release before sending navigation goals"
                )
            if self._status["state"] in {"SENDING", "NAVIGATING"}:
                raise ValueError("Navigation is already active")

            command_id = self._next_command_id
            self._next_command_id += 1
            goal = {"frame_id": "map", "x": x, "y": y, "yaw": yaw}
            if context:
                goal["map_context"] = {k: context.get(k) for k in ("session_id", "map_id", "map_hash")}
            if planning_point:
                goal["planning_point"] = deepcopy(planning_point)
            if location is not None:
                goal["location"] = deepcopy(location)
            if task is not None:
                goal["task"] = deepcopy(task)
            command = {
                "id": command_id,
                "command": "NAVIGATE_TO_POSE",
                **goal,
            }
            self._commands[command_id] = command
            self._pending = command
            self._path = None
            self._status = {
                **self._status,
                "state": "SENDING",
                "command_id": command_id,
                "goal": goal,
                "distance_remaining": None,
                "current_pose": None,
                "navigation_time": None,
                "number_of_recoveries": 0,
                "error_code": 0,
                "error_message": "",
                "cancel_requested": False,
                "arrival": None,
                "timestamp": time(),
            }
            return deepcopy(self._status)

    def create_cancel(self, force_clear=False):
        with self._lock:
            if self._status["state"] not in {"SENDING", "NAVIGATING"}:
                raise ValueError("Navigation is not active")

            # Idempotent by default: if a CANCEL is already in flight while Nav2 is online,
            # keep the pending CANCEL command intact so web_bridge still receives it.
            # Only force-clear locally when the caller explicitly passes force_clear=True.
            if self._status.get("cancel_requested") and not force_clear and self._status.get("nav2_online"):
                return deepcopy(self._status)

            if (
                (self._status.get("cancel_requested") and force_clear)
                or not self._status.get("nav2_online")
                or (
                    self._pending is not None
                    and self._pending["command"] == "NAVIGATE_TO_POSE"
                    and not self._pending.get("claimed")
                )
            ):
                # Force-clear if explicitly requested on an already-cancelling goal,
                # Nav2 offline, or unclaimed pending goal that never reached ROS.
                self._pending = None
                self._path = None
                self._status["state"] = "CANCELLED"
                self._status["goal"] = None
                self._status["distance_remaining"] = None
                self._status["cancel_requested"] = False
                self._status["timestamp"] = time()
                return deepcopy(self._status)

            command_id = self._next_command_id
            self._next_command_id += 1
            command = {
                "id": command_id,
                "command": "CANCEL",
                "navigation_command_id": self._status["command_id"],
            }
            self._commands[command_id] = command
            self._pending = command
            self._status["cancel_requested"] = True
            self._status["timestamp"] = time()
            return deepcopy(self._status)

    def _expire_stale_cancel_locked(self):
        if (
            self._pending is not None
            and self._pending.get("command") == "CANCEL"
            and self._pending.get("claimed")
            and self._status["state"] == "SENDING"
            and self._status.get("cancel_requested")
            and time() - float(self._pending.get("claimed_at") or 0.0) >= CANCEL_STALE_SEC
        ):
            self._pending = None
            self._path = None
            self._status["state"] = "CANCELLED"
            self._status["cancel_requested"] = False
            self._status["error_message"] = "Cancelled dropped SENDING goal after bridge silence"
            self._status["timestamp"] = time()
            return True
        return False

    def reap_stale_cancel(self):
        with self._lock:
            if self._expire_stale_cancel_locked():
                return deepcopy(self._status)
            return None

    def claim_pending(self):
        with self._lock:
            self._expire_stale_cancel_locked()
            if self._pending is None:
                return None
            if self._pending.get("claimed"):
                stale_goal = (
                    self._pending["command"] == "NAVIGATE_TO_POSE"
                    and self._status["state"] == "SENDING"
                    and self._status["command_id"] == self._pending["id"]
                    and time() - float(self._pending.get("claimed_at") or 0.0) >= GOAL_REDELIVER_SEC
                )
                if not stale_goal:
                    return None
            self._pending["claimed"] = True
            self._pending["claimed_at"] = time()
            return deepcopy(self._pending)

    def set_status(self, command_id, data):
        with self._lock:
            command = self._commands.get(command_id)
            if command is None:
                raise KeyError("Navigation command not found")

            target_id = command.get("navigation_command_id", command_id)
            if target_id != self._status["command_id"]:
                raise KeyError("Navigation command is no longer active")
            if self._status["state"] in TERMINAL_STATES:
                return deepcopy(self._status)

            for key in (
                "state",
                "distance_remaining",
                "current_pose",
                "navigation_time",
                "number_of_recoveries",
                "error_code",
                "error_message",
                "cancel_requested",
                "arrival",
            ):
                if key in data:
                    self._status[key] = data[key]

            if data.get("state") in TERMINAL_STATES:
                self._status["cancel_requested"] = False
                self._path = None
                self._pending = None

            self._status["timestamp"] = time()
            return deepcopy(self._status)

    def set_path(self, command_id, data):
        with self._lock:
            if command_id != self._status["command_id"]:
                raise KeyError("Navigation command is no longer active")
            if self._status["state"] in TERMINAL_STATES:
                raise KeyError("Navigation command has already finished")
            self._path = {
                "frame_id": data["frame_id"],
                "poses": data["poses"],
            }
            return deepcopy(self._path)

    def set_nav2_online(self, value):
        with self._lock:
            self._status["nav2_online"] = bool(value)
            return deepcopy(self._status)

    def get_status(self):
        with self._lock:
            return deepcopy(self._status)

    def get_path(self):
        with self._lock:
            return deepcopy(self._path)


navigation_state = NavigationState()
