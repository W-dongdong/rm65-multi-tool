#!/usr/bin/env python3
"""Production force-grasp workflow helper for CTAG2F90-D.

1. Calls /tool_manager/control with target="gripper", action="grasp" (force control).
2. Verifies returned status (success, state_name, state.gripper_grasped).
3. If grasped empty (EMPTY_GRASP) or dropped during --monitor-seconds, calls
   /trajectory_replayer/replay_control with action="return_to_start_and_abort"
   and terminates the program with exit code 2.
"""

import argparse
import sys
import threading
import time
from typing import Optional

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from rm_screw_interfaces.msg import ToolSystemState
from rm_screw_interfaces.srv import ToolControl
from rm_task_orchestrator.srv import TrajectoryReplayControl


class ForceGraspTaskNode(Node):
    def __init__(self) -> None:
        super().__init__("gripper_force_grasp_task_node")
        self.cli_tool = self.create_client(ToolControl, "/tool_manager/control")
        self.cli_replay = self.create_client(
            TrajectoryReplayControl, "/trajectory_replayer/replay_control"
        )
        self._lock = threading.Lock()
        self.latest_state: Optional[ToolSystemState] = None
        self.create_subscription(ToolSystemState, "/tool_manager/state", self._on_state, 10)

    def _on_state(self, msg: ToolSystemState) -> None:
        with self._lock:
            self.latest_state = msg

    def call_grasp(self, force_pct: float, speed_pct: float, timeout_s: float = 8.0):
        if not self.cli_tool.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("Service /tool_manager/control not available")
        req = ToolControl.Request()
        req.target = "gripper"
        req.action = "grasp"
        req.value = float(force_pct)
        req.aux_value = float(speed_pct)
        req.limit_value = float(force_pct)
        req.wait_done = True
        fut = self.cli_tool.call_async(req)
        deadline = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            raise TimeoutError("Timed out calling /tool_manager/control grasp")
        return fut.result()

    def trigger_return_and_abort(self, timeout_s: float = 5.0) -> str:
        if not self.cli_replay.wait_for_service(timeout_sec=2.0):
            return "orchestrator replay_control service unavailable (only local exit)"
        req = TrajectoryReplayControl.Request()
        req.action = "return_to_start_and_abort"
        fut = self.cli_replay.call_async(req)
        deadline = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return "timed out calling return_to_start_and_abort"
        resp = fut.result()
        return f"success={resp.success} msg={resp.message}"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--force", type=float, default=40.0, help="Grip force %% (1..100)")
    parser.add_argument("--speed", type=float, default=40.0, help="Close speed %% (1..100)")
    parser.add_argument(
        "--monitor-seconds",
        type=float,
        default=0.0,
        help="Optional post-grasp watch duration (s) for drop detection",
    )
    parser.add_argument("--debounce", type=int, default=3)
    args = parser.parse_args()

    rclpy.init()
    node = ForceGraspTaskNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()

    try:
        print(f"[GRASP] force={args.force:.0f}% speed={args.speed:.0f}%")
        resp = node.call_grasp(args.force, args.speed)
        print(
            f"[RESULT] success={resp.success} state={resp.state_name} "
            f"err={resp.error_code} pos={resp.state.gripper_position:.2f}mm "
            f"grasped={resp.state.gripper_grasped} msg={resp.message}"
        )
        if (not resp.success) or (resp.state_name == "EMPTY_GRASP") or (not resp.state.gripper_grasped):
            ab = node.trigger_return_and_abort()
            print(f"[ABORT] Empty/failed grasp -> return_to_start_and_abort: {ab}")
            return 2

        if args.monitor_seconds > 0.0:
            deadline = time.monotonic() + args.monitor_seconds
            streak = 0
            while time.monotonic() < deadline:
                time.sleep(0.12)
                with node._lock:
                    st = node.latest_state
                if st is None or not st.state_valid or st.active_tool_id != "gripper_90d":
                    continue
                if not st.gripper_grasped:
                    streak += 1
                    if streak >= max(1, args.debounce):
                        ab = node.trigger_return_and_abort()
                        print(f"[ABORT] Drop detected ({st.gripper_position:.2f}mm) -> {ab}")
                        return 2
                else:
                    streak = 0
            print("[OK] Object held continuously throughout monitor window.")
        return 0
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
