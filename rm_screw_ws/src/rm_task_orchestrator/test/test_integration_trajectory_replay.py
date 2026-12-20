#!/usr/bin/env python3
"""End-to-end ROS 2 integration test for rm_task_orchestrator flat trajectory recording & S-curve replay."""

import os
import re
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from rm_ros_interfaces.msg import Jointpos
from rm_task_orchestrator.srv import TrajectoryRecordControl, TrajectoryReplayControl
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
import yaml


class MockArmAndClients(Node):
    def __init__(self) -> None:
        super().__init__("mock_arm_traj_integ")
        self.q = [0.0, 0.3, 1.2, 0.0, 1.64, 0.0]
        self.movej_cmds = []
        self.stop_cmds = 0
        self.pub_js = self.create_publisher(JointState, "/joint_states", 50)
        self.create_subscription(Jointpos, "/rm_driver/movej_canfd_cmd", self._on_movej, 50)
        self.create_subscription(Empty, "/rm_driver/move_stop_cmd", self._on_stop, 10)
        self.rec_cli = self.create_client(TrajectoryRecordControl, "/trajectory_recorder/record_control")
        self.rep_cli = self.create_client(TrajectoryReplayControl, "/trajectory_replayer/replay_control")

    def _on_movej(self, msg: Jointpos) -> None:
        self.movej_cmds.append(list(msg.joint[:6]))
        if len(msg.joint) >= 6:
            self.q = [float(x) for x in msg.joint[:6]]
            self.publish_js()

    def _on_stop(self, _msg: Empty) -> None:
        self.stop_cmds += 1

    def publish_js(self, q=None) -> None:
        if q is not None:
            self.q = list(q)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [f"joint{i}" for i in range(1, 7)]
        js.position = list(self.q)
        self.pub_js.publish(js)

    def call_srv(self, client, req, timeout=5.0):
        assert client.wait_for_service(timeout_sec=timeout)
        fut = client.call_async(req)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        assert fut.done() and fut.result() is not None, "Service call timed out"
        return fut.result()


def stop_proc(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


def print_tree(root_dir: str) -> None:
    print(f"=== TRAJECTORIES_RECORDING TREE: {root_dir} ===")
    for cur, dirs, files in os.walk(root_dir):
        dirs.sort()
        files.sort()
        rel = os.path.relpath(cur, root_dir)
        depth = 0 if rel == "." else rel.count(os.sep) + 1
        indent = "  " * depth
        if rel != ".":
            print(f"{indent}{os.path.basename(cur)}/")
            indent = "  " * (depth + 1)
        for f in files:
            print(f"{indent}{f}")


def main() -> int:
    rclpy.init()
    node = MockArmAndClients()
    exe_path = os.path.join(
        get_package_prefix("rm_task_orchestrator"),
        "lib",
        "rm_task_orchestrator",
        "trajectory_recorder_replayer_node",
    )

    try:
        with tempfile.TemporaryDirectory(prefix="rm_traj_integ_") as tmpdir:
            proc = subprocess.Popen(
                [
                    exe_path,
                    "--ros-args",
                    "-p", f"output_root_dir:={tmpdir}",
                    "-p", "control_rate_hz:=50.0",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                start_new_session=True,
            )
            try:
                assert node.rec_cli.wait_for_service(timeout_sec=5.0)
                assert node.rep_cli.wait_for_service(timeout_sec=5.0)
                for _ in range(5):
                    node.publish_js()
                    rclpy.spin_once(node, timeout_sec=0.02)

                # Session 1: 0 checkpoints (start -> end), pure timestamp name
                r = node.call_srv(node.rec_cli, TrajectoryRecordControl.Request(action="start", session_name=""))
                assert r.success
                node.publish_js([0.0, 0.3, 1.2, 0.0, 1.64, 0.0])
                rclpy.spin_once(node, timeout_sec=0.02)
                assert node.call_srv(node.rec_cli, TrajectoryRecordControl.Request(
                    action="add_waypoint", waypoint_name="p0", role="start", motion_type="joint_scurve", stop_at_point=True)).success
                node.publish_js([0.4, 0.1, 1.0, 0.2, 1.4, -0.3])
                rclpy.spin_once(node, timeout_sec=0.02)
                assert node.call_srv(node.rec_cli, TrajectoryRecordControl.Request(
                    action="add_waypoint", waypoint_name="p1", role="end", motion_type="joint_scurve", stop_at_point=True)).success
                fin1 = node.call_srv(node.rec_cli, TrajectoryRecordControl.Request(action="finish"))
                assert fin1.success and fin1.waypoint_count == 2
                rel1 = os.path.relpath(fin1.trajectory_dir, tmpdir)
                assert re.match(r"^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}(_\d{3})?$", rel1), f"Bad flat name: {rel1}"

                # Session 2: start -> checkpoint (fly-through) -> end, named screw_demo
                time.sleep(1.05)
                assert node.call_srv(node.rec_cli, TrajectoryRecordControl.Request(
                    action="start", session_name="screw_demo")).success
                q_start2 = [0.0, 0.2, 1.1, 0.0, 1.6, 0.0]
                q_cp2 = [0.25, 0.32, 1.0, 0.1, 1.45, -0.2]
                q_end2 = [0.5, 0.42, 0.9, 0.2, 1.35, -0.4]
                for wname, role, stop_pt, qv in [
                    ("approach", "start", True, q_start2),
                    ("via_mid", "checkpoint", False, q_cp2),
                    ("target_end", "end", True, q_end2),
                ]:
                    node.publish_js(qv)
                    rclpy.spin_once(node, timeout_sec=0.02)
                    resp = node.call_srv(node.rec_cli, TrajectoryRecordControl.Request(
                        action="add_waypoint", waypoint_name=wname, role=role,
                        motion_type="joint_scurve", stop_at_point=stop_pt))
                    assert resp.success

                fin2 = node.call_srv(node.rec_cli, TrajectoryRecordControl.Request(action="finish"))
                assert fin2.success and fin2.waypoint_count == 3
                rel2 = os.path.relpath(fin2.trajectory_dir, tmpdir)
                assert re.match(r"^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}_screw_demo$", rel2), f"Bad flat name: {rel2}"

                with open(os.path.join(fin2.trajectory_dir, "trajectory_meta.yaml"), "r", encoding="utf-8") as f:
                    meta2 = yaml.safe_load(f)
                assert meta2["all_axes_time_synced"] is True
                assert meta2["final_pos_err_rad"] < 1e-4

                # Replay Session 2 starting from an offset pose to test S-curve safe lead-in
                node.movej_cmds.clear()
                node.publish_js([0.1, 0.25, 1.15, 0.05, 1.55, -0.05])
                rclpy.spin_once(node, timeout_sec=0.02)

                rep = node.call_srv(node.rep_cli, TrajectoryReplayControl.Request(
                    action="play", trajectory_dir=fin2.trajectory_dir, speed_scale=1.0))
                assert rep.success, rep.message

                m_ticks = re.search(r"\((\d+) ticks\)", rep.message)
                expected_ticks = int(m_ticks.group(1)) if m_ticks else None
                deadline = time.monotonic() + 12.0
                last_len = -1
                idle_since = None
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if expected_ticks is not None:
                        if len(node.movej_cmds) >= expected_ticks:
                            break
                    else:
                        if len(node.movej_cmds) != last_len:
                            last_len = len(node.movej_cmds)
                            idle_since = time.monotonic()
                        elif last_len > 10 and idle_since is not None and (time.monotonic() - idle_since) > 0.6:
                            break
                time.sleep(0.05)
                rclpy.spin_once(node, timeout_sec=0.02)
                final_err = max(abs(node.q[j] - q_end2[j]) for j in range(6))
                assert final_err < 0.002, f"Replay final_err={final_err}"

                # Test graceful stop mid-replay (must NOT publish /rm_driver/move_stop_cmd)
                node.publish_js([0.0, 0.2, 1.1, 0.0, 1.6, 0.0])
                rclpy.spin_once(node, timeout_sec=0.02)
                rep2 = node.call_srv(node.rep_cli, TrajectoryReplayControl.Request(
                    action="play", trajectory_dir=fin2.trajectory_dir, speed_scale=0.5))
                assert rep2.success
                time.sleep(0.1)
                rclpy.spin_once(node, timeout_sec=0.02)
                stop_r = node.call_srv(node.rep_cli, TrajectoryReplayControl.Request(action="stop"))
                assert stop_r.success and node.stop_cmds == 0, (
                    f"Graceful stop unexpectedly sent move_stop_cmd: {node.stop_cmds}"
                )

                # Test explicit estop (MUST publish /rm_driver/move_stop_cmd)
                estop_r = node.call_srv(node.rep_cli, TrajectoryReplayControl.Request(action="estop"))
                time.sleep(0.05)
                rclpy.spin_once(node, timeout_sec=0.02)
                assert estop_r.success and node.stop_cmds >= 1, "estop failed to send move_stop_cmd"

                print(
                    f"TRAJECTORY INTEG PASS: s1_0cp={rel1} (2 wps), s2_1cp={rel2} "
                    f"(samples={meta2['num_samples']}, dur={meta2['duration_sec']:.2f}s, "
                    f"replay_cmds={len(node.movej_cmds)}, final_err={final_err:.6f}rad, stop_cmds={node.stop_cmds})"
                )
                print_tree(tmpdir)
            finally:
                stop_proc(proc)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
