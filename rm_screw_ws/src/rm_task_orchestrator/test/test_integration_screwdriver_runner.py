#!/usr/bin/env python3
"""Integration tests for fixed-sequence screw_hole runner, torque timeout safety, gripper params & Blockly IDs."""

import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rm_ros_interfaces.msg import Jointpos
from rm_screw_interfaces.msg import ToolSystemState
from rm_screw_interfaces.srv import ToolControl
from rm_task_orchestrator.srv import TrajectoryReplayControl
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class MockToolAndArm(Node):
    def __init__(self, auto_torque_delay_s=0.35, node_name="mock_screwdriver_runner_integ", torque_delays_per_rotate=None):
        super().__init__(node_name)
        self.auto_torque_delay_s = auto_torque_delay_s
        self.torque_delays_per_rotate = list(torque_delays_per_rotate) if torque_delays_per_rotate is not None else None
        self._rotate_idx = 0
        self.q = [-0.03, 0.22, 1.15, 0.03, 1.65, -3.14]
        self.movej_cmds = []
        self.movej_while_running = []
        self.rotate_poses = []
        self.tool_calls = []
        self.statuses = []
        self.active_tool_id = "screwdriver"
        self.quicklink_locked = True
        self.quicklink_power_on = True
        self.mount_mode = "ok"  # ok | retry_then_ok | fail_immediate
        self._mount_retry_due = None
        self._mount_retry_tool = "suction_evs01"
        self.screwdriver_phase = "WAIT_NEXT"
        self.screwdriver_running = False
        self.screwdriver_torque = False
        self.screwdriver_link_ok = True
        self.publish_joint_states = True
        self._torque_due = None
        self._lock = threading.Lock()

        self.pub_js = self.create_publisher(JointState, "/joint_states", 20)
        self.pub_ts = self.create_publisher(ToolSystemState, "/tool_manager/state", 20)
        self.create_subscription(Jointpos, "/rm_driver/movej_canfd_cmd", self._on_movej, 50)
        self.create_subscription(String, "/trajectory_replayer/status", self._on_status, 50)
        self.srv_tool = self.create_service(ToolControl, "/tool_manager/control", self._on_tool_srv)
        self.rep_cli = self.create_client(TrajectoryReplayControl, "/trajectory_replayer/replay_control")
        self.timer = self.create_timer(0.05, self._on_timer)

    def _build_state_msg(self):
        msg = ToolSystemState()
        msg.active_tool_id = self.active_tool_id
        msg.quicklink_locked = self.quicklink_locked
        msg.quicklink_power_on = self.quicklink_power_on
        msg.screwdriver_running = self.screwdriver_running
        msg.screwdriver_phase = self.screwdriver_phase
        msg.screwdriver_torque = self.screwdriver_torque
        msg.screwdriver_link_ok = self.screwdriver_link_ok
        msg.state_valid = True
        return msg

    def _on_timer(self):
        now = time.monotonic()
        with self._lock:
            if self._mount_retry_due is not None and now >= self._mount_retry_due:
                self._mount_retry_due = None
                self.active_tool_id = self._mount_retry_tool
                self.quicklink_locked = True
                self.quicklink_power_on = True
            if self._torque_due is not None and now >= self._torque_due:
                self._torque_due = None
                self.screwdriver_phase = "TORQUE_LATCHED"
                self.screwdriver_running = False
                self.screwdriver_torque = True
            ts = self._build_state_msg()
            q = list(self.q)
        if self.publish_joint_states:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = [f"joint{i}" for i in range(1, 7)]
            js.position = q
            self.pub_js.publish(js)
        self.pub_ts.publish(ts)

    def _on_movej(self, msg):
        if len(msg.joint) >= 6:
            q_new = [float(x) for x in msg.joint[:6]]
            with self._lock:
                self.movej_cmds.append(q_new)
                if self.screwdriver_running:
                    self.movej_while_running.append(q_new)
                self.q = q_new

    def _on_status(self, msg):
        try:
            self.statuses.append(json.loads(msg.data))
        except Exception:
            pass

    def _on_tool_srv(self, req, resp):
        with self._lock:
            self.tool_calls.append(
                (req.target, req.action, float(req.value), float(req.aux_value), float(req.limit_value))
            )
            if req.target == "quicklink" and req.action == "mount":
                if self.mount_mode == "retry_then_ok":
                    self.active_tool_id = "empty_quicklink"
                    self.quicklink_locked = True
                    self.quicklink_power_on = True
                    self._mount_retry_tool = req.tool_profile if req.tool_profile not in ("", "auto") else "suction_evs01"
                    self._mount_retry_due = time.monotonic() + 0.40
                    resp.success = False
                    resp.message = "Mount 1st init failed (busy); keeping 24V power ON and retrying in 5000 ms"
                elif self.mount_mode == "fail_immediate":
                    self.active_tool_id = "empty_quicklink"
                    self.quicklink_locked = True
                    self.quicklink_power_on = False
                    resp.success = False
                    resp.message = "No tool found"
                else:
                    self.active_tool_id = req.tool_profile if req.tool_profile not in ("", "auto") else "suction_evs01"
                    self.quicklink_locked = True
                    self.quicklink_power_on = True
                    resp.success = True
                    resp.message = f"Mounted {self.active_tool_id}"
            elif req.target == "screwdriver":
                if req.action == "feed":
                    if self.screwdriver_phase not in ("WAIT_NEXT", "TORQUE_LATCHED"):
                        resp.success = False
                        resp.message = f"E_BUSY: cannot feed in phase={self.screwdriver_phase}"
                    else:
                        self._torque_due = None
                        self.screwdriver_phase = "WAIT_ROTATE"
                        self.screwdriver_running = False
                        self.screwdriver_torque = False
                        resp.success = True
                        resp.message = "NEXT (feed) completed; waiting ROTATE"
                elif req.action == "rotate":
                    if self.screwdriver_phase != "WAIT_ROTATE":
                        resp.success = False
                        resp.message = f"E_STATE: ROTATE only allowed in WAIT_ROTATE (got {self.screwdriver_phase})"
                    else:
                        self.rotate_poses.append(list(self.q))
                        self.screwdriver_phase = "RUNNING"
                        self.screwdriver_running = True
                        self.screwdriver_torque = False
                        if self.torque_delays_per_rotate is not None and self._rotate_idx < len(self.torque_delays_per_rotate):
                            delay_s = self.torque_delays_per_rotate[self._rotate_idx]
                        else:
                            delay_s = self.auto_torque_delay_s
                        self._rotate_idx += 1
                        if delay_s is not None:
                            self._torque_due = time.monotonic() + delay_s
                        else:
                            self._torque_due = None
                        resp.success = True
                        resp.message = "ROTATE started"
                elif req.action == "next":
                    self.rotate_poses.append(list(self.q))
                    self.screwdriver_phase = "RUNNING"
                    self.screwdriver_running = True
                    self.screwdriver_torque = False
                    if self.auto_torque_delay_s is not None:
                        self._torque_due = time.monotonic() + self.auto_torque_delay_s
                    else:
                        self._torque_due = None
                    resp.success = True
                    resp.message = "NEXT + ROTATE completed"
                elif req.action == "stop":
                    self._torque_due = None
                    self.screwdriver_phase = "WAIT_NEXT"
                    self.screwdriver_running = False
                    self.screwdriver_torque = False
                    resp.success = True
                    resp.message = "STOP ok"
                else:
                    resp.success = True
                    resp.message = f"{req.action} ok"
            else:
                resp.success = True
                resp.message = f"{req.target}.{req.action} ok"
            resp.state_name = self.screwdriver_phase
            resp.state = self._build_state_msg()
        return resp


def stop_proc(proc):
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


def play_with_discovery_retry(mock, task_dir, timeout=6.0):
    deadline = time.monotonic() + timeout
    last_resp = None
    while time.monotonic() < deadline:
        last_resp = call_srv_wait(
            mock.rep_cli,
            TrajectoryReplayControl.Request(action="play", trajectory_dir=task_dir, speed_scale=1.0),
        )
        if last_resp.success or "missing or stale" not in (last_resp.message or ""):
            return last_resp
        time.sleep(0.15)
    return last_resp


def call_srv_wait(client, req, timeout=5.0):
    assert client.wait_for_service(timeout_sec=timeout), "replay_control service missing"
    fut = client.call_async(req)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not fut.done():
        time.sleep(0.02)
    assert fut.done() and fut.result() is not None, "service call timed out"
    return fut.result()


def start_runner(tmpdir):
    prefix = get_package_prefix("rm_task_orchestrator")
    exe = os.path.join(prefix, "lib", "rm_task_orchestrator", "trajectory_recorder_replayer_node")
    return subprocess.Popen(
        [
            exe,
            "--ros-args",
            "-p", f"output_root_dir:={tmpdir}",
            "-p", "control_rate_hz:=50.0",
            "-p", "tool_profile:=screwdriver",
            "-p", "tcp_offset_xyz:=[0.0, 0.0, 0.253]",
            "-p", "min_safe_z_m:=0.02",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        preexec_fn=os.setsid,
    )


def wait_for_terminal_state(mock, timeout=25.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if mock.statuses:
            st = mock.statuses[-1].get("state", "")
            if st in ("COMPLETED", "ERROR", "STOPPED"):
                return mock.statuses[-1]
        time.sleep(0.05)
    raise AssertionError(f"Runner did not terminate; last status={mock.statuses[-1] if mock.statuses else None}")


def run_case(steps, auto_torque_delay_s):
    with tempfile.TemporaryDirectory() as tmpdir:
        task_dir = os.path.join(tmpdir, "task")
        os.makedirs(task_dir, exist_ok=True)
        with open(os.path.join(task_dir, "taught_waypoints.json"), "w", encoding="utf-8") as fh:
            json.dump({"schema_version": 2, "steps": steps}, fh)

        mock = MockToolAndArm(auto_torque_delay_s=auto_torque_delay_s, node_name=f"mock_scr_case_{int(time.monotonic()*1000)}")
        ex = MultiThreadedExecutor(num_threads=2)
        ex.add_node(mock)
        spin_th = threading.Thread(target=ex.spin, daemon=True)
        spin_th.start()
        proc = start_runner(tmpdir)
        try:
            time.sleep(0.6)
            resp = play_with_discovery_retry(mock, task_dir)
            assert resp.success, f"play failed: {resp.message}"
            final = wait_for_terminal_state(mock, timeout=30.0)
            return final, list(mock.tool_calls), list(mock.statuses), list(mock.movej_while_running), list(mock.rotate_poses)
        finally:
            stop_proc(proc)
            ex.shutdown()
            spin_th.join(timeout=2.0)


def main():
    rclpy.init()
    try:
        q_hole1 = [-0.03, 0.22, 1.35, 0.03, 1.57, -3.14]
        q_hole2 = [0.12, 0.24, 1.33, 0.03, 1.57, -3.00]

        # Case 1: 2-hole fixed sequence (NO premature stop between holes, Blockly IDs preserved)
        steps_2hole = [
            {
                "id": "blk_hole_1",
                "name": "孔1",
                "kind": "screw_hole",
                "skill": "screw_hole",
                "role": "checkpoint",
                "has_pose": True,
                "joints_rad": q_hole1,
                "approach_offset_mm": 50.0,
                "tool": "screwdriver",
                "tool_action": "next",
                "tool_params": {"approach_offset_mm": 50.0, "torque_timeout_s": 5.0, "stop_after": False},
                "on_fail": "pause",
            },
            {
                "id": "blk_hole_2",
                "name": "孔2",
                "kind": "screw_hole",
                "skill": "screw_hole",
                "role": "checkpoint",
                "has_pose": True,
                "joints_rad": q_hole2,
                "approach_offset_mm": 50.0,
                "tool": "screwdriver",
                "tool_action": "next",
                "tool_params": {"approach_offset_mm": 50.0, "torque_timeout_s": 5.0, "stop_after": True},
                "on_fail": "pause",
            },
        ]
        final1, calls1, statuses1, moving_spin1, rotate_poses1 = run_case(steps_2hole, auto_torque_delay_s=0.4)
        assert final1["state"] == "COMPLETED", f"Case 1 failed: {final1}"
        seq1 = [(c[0], c[1]) for c in calls1]
        assert seq1 == [
            ("screwdriver", "feed"),
            ("screwdriver", "rotate"),
            ("screwdriver", "feed"),
            ("screwdriver", "rotate"),
            ("screwdriver", "stop"),
        ], f"Bad seq: {seq1}"
        assert len(moving_spin1) == 0, f"Arm moved while screwdriver was spinning! count={len(moving_spin1)}"
        assert len(rotate_poses1) == 2, f"Expected 2 rotate poses, got {len(rotate_poses1)}"
        err_h1 = max(abs(rotate_poses1[0][j] - q_hole1[j]) for j in range(6))
        err_h2 = max(abs(rotate_poses1[1][j] - q_hole2[j]) for j in range(6))
        assert err_h1 < 0.015, f"Rotate 1 not at hole1 bottom (err={err_h1:.4f} rad)"
        assert err_h2 < 0.015, f"Rotate 2 not at hole2 bottom (err={err_h2:.4f} rad)"
        seen_ids = {s.get("step_id") for s in statuses1}
        assert "blk_hole_1" in seen_ids and "blk_hole_2" in seen_ids, f"Missing Blockly IDs: {seen_ids}"
        print("CASE 1 PASS: 2-hole descend-before-rotate + Blockly IDs:", seq1, f"(err1={err_h1:.4f}, err2={err_h2:.4f})")

        # Case 2: Torque timeout on Hole 1 sends tracked safe STOP, retracts, and CONTINUES to Hole 2
        steps_timeout = [
            {
                "id": "blk_hole_to_1",
                "name": "超时孔1",
                "kind": "screw_hole",
                "skill": "screw_hole",
                "role": "checkpoint",
                "has_pose": True,
                "joints_rad": q_hole1,
                "approach_offset_mm": 40.0,
                "tool": "screwdriver",
                "tool_action": "next",
                "tool_params": {"approach_offset_mm": 40.0, "torque_timeout_s": 1.0, "stop_after": False},
                "on_fail": "pause",
            },
            {
                "id": "blk_hole_to_2",
                "name": "正常孔2",
                "kind": "screw_hole",
                "skill": "screw_hole",
                "role": "checkpoint",
                "has_pose": True,
                "joints_rad": q_hole2,
                "approach_offset_mm": 40.0,
                "tool": "screwdriver",
                "tool_action": "next",
                "tool_params": {"approach_offset_mm": 40.0, "torque_timeout_s": 5.0, "stop_after": True},
                "on_fail": "pause",
            },
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            task_dir = os.path.join(tmpdir, "task_to")
            os.makedirs(task_dir, exist_ok=True)
            with open(os.path.join(task_dir, "taught_waypoints.json"), "w", encoding="utf-8") as fh:
                json.dump({"schema_version": 2, "steps": steps_timeout}, fh)
            mock = MockToolAndArm(
                auto_torque_delay_s=None,
                torque_delays_per_rotate=[None, 0.35],
                node_name=f"mock_scr_to_{int(time.monotonic()*1000)}",
            )
            ex = MultiThreadedExecutor(num_threads=2)
            ex.add_node(mock)
            spin_th = threading.Thread(target=ex.spin, daemon=True)
            spin_th.start()
            proc = start_runner(tmpdir)
            try:
                time.sleep(0.6)
                resp = play_with_discovery_retry(mock, task_dir)
                assert resp.success, resp.message
                final2 = wait_for_terminal_state(mock, timeout=35.0)
                assert final2["state"] == "COMPLETED", f"Expected COMPLETED after Hole 1 timeout; got {final2}"
                seq2 = [(c[0], c[1]) for c in mock.tool_calls]
                assert seq2 == [
                    ("screwdriver", "feed"),
                    ("screwdriver", "rotate"),
                    ("screwdriver", "stop"),
                    ("screwdriver", "feed"),
                    ("screwdriver", "rotate"),
                    ("screwdriver", "stop"),
                ], f"Bad seq2: {seq2}"
                assert len(mock.movej_while_running) == 0, f"Arm moved while spinning in Case 2! count={len(mock.movej_while_running)}"
                assert len(mock.rotate_poses) == 2, f"Expected 2 rotate poses in Case 2, got {len(mock.rotate_poses)}"
                e2_1 = max(abs(mock.rotate_poses[0][j] - q_hole1[j]) for j in range(6))
                e2_2 = max(abs(mock.rotate_poses[1][j] - q_hole2[j]) for j in range(6))
                assert e2_1 < 0.015 and e2_2 < 0.015, f"Case 2 rotate pose error too large: e1={e2_1:.4f}, e2={e2_2:.4f}"
                print(f"CASE 2 PASS: Hole 1 torque timeout sent safe STOP & continued Hole 2 cleanly: {seq2} (e1={e2_1:.4f}, e2={e2_2:.4f})")
            finally:
                stop_proc(proc)
                ex.shutdown()
                spin_th.join(timeout=2.0)

        # Case 3: Gripper open/move/close pass speed_pct in aux_value & force_pct in limit_value
        steps_grip = [
            {
                "id": "blk_g_open",
                "name": "张开",
                "kind": "tool",
                "role": "action",
                "has_pose": False,
                "tool": "gripper_90d",
                "tool_action": "open",
                "tool_params": {"speed_pct": 65, "force_pct": 35, "wait_done": True},
                "on_fail": "pause",
            },
            {
                "id": "blk_g_move",
                "name": "移至42",
                "kind": "tool",
                "role": "action",
                "has_pose": False,
                "tool": "gripper_90d",
                "tool_action": "move",
                "tool_params": {"position_mm": 42, "speed_pct": 55, "force_pct": 45, "wait_done": True},
                "on_fail": "pause",
            },
        ]
        final3, calls3, _, _, _ = run_case(steps_grip, auto_torque_delay_s=None)
        assert final3["state"] == "COMPLETED", f"Case 3 failed: {final3}"
        assert calls3[0] == ("gripper", "open", 0.0, 65.0, 35.0), f"Bad open call: {calls3[0]}"
        assert calls3[1] == ("gripper", "move", 42.0, 55.0, 45.0), f"Bad move call: {calls3[1]}"
        print("CASE 3 PASS: gripper open/move parameter slots:", calls3)

        # Case 4: Real user 120mm @ 0.20x screw_hole descent MUST NOT starve /joint_states
        q_user_hole1 = [0.88112029, 0.39693515, 1.4312315, -0.39602774, 1.50010676, -1.13760042]
        q_user_cp2 = [0.88087599, 0.4162523, 0.82187753, -0.44624885, 2.0406728, -1.38036474]
        steps_120mm = [
            {
                "id": "st_c8b36cbd",
                "name": "孔1",
                "kind": "screw_hole",
                "skill": "screw_hole",
                "role": "checkpoint",
                "has_pose": True,
                "joints_rad": q_user_hole1,
                "approach_offset_mm": 120.0,
                "tool": "screwdriver",
                "tool_action": "next",
                "tool_params": {"approach_offset_mm": 120.0, "torque_timeout_s": 5.0, "stop_after": True},
                "on_fail": "return_start_abort",
            },
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            task_dir = os.path.join(tmpdir, "task_120mm")
            os.makedirs(task_dir, exist_ok=True)
            with open(os.path.join(task_dir, "taught_waypoints.json"), "w", encoding="utf-8") as fh:
                json.dump({"schema_version": 2, "steps": steps_120mm}, fh)
            mock = MockToolAndArm(auto_torque_delay_s=None, node_name=f"mock_scr_120_{int(time.monotonic()*1000)}")
            mock.q = list(q_user_cp2)
            ex = MultiThreadedExecutor(num_threads=2)
            ex.add_node(mock)
            spin_th = threading.Thread(target=ex.spin, daemon=True)
            spin_th.start()
            proc = start_runner(tmpdir)
            try:
                time.sleep(0.6)
                resp = None
                dl = time.monotonic() + 6.0
                while time.monotonic() < dl:
                    resp = call_srv_wait(
                        mock.rep_cli,
                        TrajectoryReplayControl.Request(action="play", trajectory_dir=task_dir, speed_scale=0.20),
                    )
                    if resp.success or "missing or stale" not in (resp.message or ""):
                        break
                    time.sleep(0.15)
                assert resp is not None and resp.success, f"Case 4 play failed: {resp}"
                # Trigger torque only once runner enters WAIT_TORQUE (proves full 120mm descent ran!).
                wt_dl = time.monotonic() + 30.0
                while time.monotonic() < wt_dl:
                    if mock.statuses and mock.statuses[-1].get("phase") == "WAIT_TORQUE":
                        with mock._lock:
                            mock.screwdriver_phase = "TORQUE_LATCHED"
                            mock.screwdriver_running = False
                            mock.screwdriver_torque = True
                        break
                    if mock.statuses and mock.statuses[-1].get("state") in ("ERROR", "STOPPED", "COMPLETED"):
                        break
                    time.sleep(0.05)
                final4 = wait_for_terminal_state(mock, timeout=45.0)
                assert final4["state"] == "COMPLETED", f"Case 4 failed: {final4}"
                seq4 = [(c[0], c[1]) for c in mock.tool_calls]
                assert seq4 == [("screwdriver", "feed"), ("screwdriver", "rotate"), ("screwdriver", "stop")], f"Bad seq4: {seq4}"
                assert len(mock.movej_while_running) == 0, f"Arm moved while spinning in Case 4! count={len(mock.movej_while_running)}"
                assert len(mock.rotate_poses) == 1, f"Expected 1 rotate pose in Case 4, got {len(mock.rotate_poses)}"
                rot_err4 = max(abs(mock.rotate_poses[0][j] - q_user_hole1[j]) for j in range(6))
                assert rot_err4 < 0.015, f"Case 4 ROTATE not at hole1 bottom (err={rot_err4:.4f} rad)"
                assert len(mock.movej_cmds) > 20, f"Expected real descent movej_cmds, got {len(mock.movej_cmds)}"
                min_err = min(max(abs(cmd[j] - q_user_hole1[j]) for j in range(6)) for cmd in mock.movej_cmds)
                assert min_err < 0.01, f"Arm never reached hole1 pose (min_err={min_err})"
                print(f"CASE 4 PASS: 120mm @ 0.20x descended stationary then rotated ({len(mock.movej_cmds)} movej cmds, min_err={min_err:.4f}, rot_err={rot_err4:.4f} rad)")
            finally:
                stop_proc(proc)
                ex.shutdown()
                spin_th.join(timeout=2.0)

        # Case 5: Stale /joint_states during WAIT_ROTATE descent fires safe STOP & stop clears ABORTED
        with tempfile.TemporaryDirectory() as tmpdir:
            task_dir = os.path.join(tmpdir, "task_stale_stop")
            os.makedirs(task_dir, exist_ok=True)
            with open(os.path.join(task_dir, "taught_waypoints.json"), "w", encoding="utf-8") as fh:
                json.dump({"schema_version": 2, "steps": steps_120mm}, fh)
            mock = MockToolAndArm(auto_torque_delay_s=None, node_name=f"mock_scr_stale_{int(time.monotonic()*1000)}")
            mock.q = list(q_user_cp2)
            ex = MultiThreadedExecutor(num_threads=2)
            ex.add_node(mock)
            spin_th = threading.Thread(target=ex.spin, daemon=True)
            spin_th.start()
            proc = start_runner(tmpdir)
            try:
                time.sleep(0.6)
                resp = None
                dl = time.monotonic() + 6.0
                while time.monotonic() < dl:
                    resp = call_srv_wait(
                        mock.rep_cli,
                        TrajectoryReplayControl.Request(action="play", trajectory_dir=task_dir, speed_scale=0.20),
                    )
                    if resp.success or "missing or stale" not in (resp.message or ""):
                        break
                    time.sleep(0.15)
                assert resp is not None and resp.success, f"Case 5 play failed: {resp}"

                # Wait until screwdriver has fed (WAIT_ROTATE), then stop publishing /joint_states during stationary descent
                dl2 = time.monotonic() + 10.0
                while time.monotonic() < dl2 and mock.screwdriver_phase != "WAIT_ROTATE":
                    time.sleep(0.02)
                assert mock.screwdriver_phase == "WAIT_ROTATE", f"Screwdriver never entered WAIT_ROTATE (phase={mock.screwdriver_phase})"
                mock.publish_joint_states = False

                dl3 = time.monotonic() + 5.0
                saw_error = False
                while time.monotonic() < dl3:
                    if mock.statuses and mock.statuses[-1].get("state") in ("ERROR", "PAUSED_ON_FAULT"):
                        saw_error = True
                        break
                    time.sleep(0.05)
                assert saw_error, f"Expected stale fault; last={mock.statuses[-1] if mock.statuses else None}"
                assert mock.statuses[-1].get("state") == "PAUSED_ON_FAULT", (
                    f"Expected PAUSED_ON_FAULT (no auto return-to-start); got {mock.statuses[-1]}"
                )
                assert all("Returned to start" not in (st.get("message") or "") for st in mock.statuses), (
                    "Unexpected auto return-to-start occurred!"
                )
                time.sleep(0.25)
                assert any(c[0] == "screwdriver" and c[1] == "stop" for c in mock.tool_calls), (
                    f"Expected safe screwdriver STOP on stale fault; calls={mock.tool_calls}"
                )

                # Verify graceful stop clears ABORTED latch
                stop_resp = call_srv_wait(mock.rep_cli, TrajectoryReplayControl.Request(action="stop"))
                assert stop_resp.success, stop_resp.message
                mock.publish_joint_states = True
                time.sleep(0.25)
                retry_resp = call_srv_wait(
                    mock.rep_cli,
                    TrajectoryReplayControl.Request(action="play", trajectory_dir=task_dir, speed_scale=0.20),
                )
                assert retry_resp.success, f"stop did not clear ABORTED: {retry_resp.message}"
                assert "ABORTED" not in (retry_resp.message or "")
                print("CASE 5 PASS: stale fault in WAIT_ROTATE fired safe screwdriver STOP & stop cleared ABORTED")
            finally:
                stop_proc(proc)
                ex.shutdown()
                spin_th.join(timeout=2.0)

        # Case 6: quicklink.mount 1st scan retry wait succeeds cleanly via 2nd scan
        steps_mount_retry = [
            {
                "id": "blk_mount_retry",
                "name": "切换工具·吸盘",
                "kind": "tool_change",
                "skill": "tool_change",
                "role": "action",
                "has_pose": False,
                "tool": "suction_evs01",
                "tool_action": "mount_auto",
                "tool_params": {"tool_profile": "suction_evs01"},
                "on_fail": "return_start_abort",
            },
            {
                "id": "blk_suc_after",
                "name": "吸盘·吸取",
                "kind": "tool",
                "skill": "suction_pick",
                "role": "action",
                "has_pose": False,
                "tool": "suction_evs01",
                "tool_action": "suck",
                "tool_params": {"target_vacuum_pct": 60, "min_vacuum_pct": 30, "timeout_s": 2.0, "wait_done": True},
                "on_fail": "return_start_abort",
            },
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            task_dir = os.path.join(tmpdir, "task_mount_retry")
            os.makedirs(task_dir, exist_ok=True)
            with open(os.path.join(task_dir, "taught_waypoints.json"), "w", encoding="utf-8") as fh:
                json.dump({"schema_version": 2, "steps": steps_mount_retry}, fh)
            mock = MockToolAndArm(auto_torque_delay_s=None, node_name=f"mock_mretry_{int(time.monotonic()*1000)}")
            mock.active_tool_id = "empty_quicklink"
            mock.mount_mode = "retry_then_ok"
            ex = MultiThreadedExecutor(num_threads=2)
            ex.add_node(mock)
            spin_th = threading.Thread(target=ex.spin, daemon=True)
            spin_th.start()
            proc = start_runner(tmpdir)
            try:
                time.sleep(0.6)
                resp = play_with_discovery_retry(mock, task_dir)
                assert resp.success, f"Case 6 play failed: {resp.message}"
                final6 = wait_for_terminal_state(mock, timeout=20.0)
                assert final6["state"] == "COMPLETED", f"Case 6 failed: {final6}"
                seq6 = [(c[0], c[1]) for c in mock.tool_calls]
                assert seq6 == [("quicklink", "mount"), ("suction", "suck")], f"Bad seq6: {seq6}"
                assert len(mock.movej_cmds) == 0, f"Unexpected motion in Case 6: {len(mock.movej_cmds)}"
                print("CASE 6 PASS: mount 1st scan retry waited cleanly for 2nd scan:", seq6)
            finally:
                stop_proc(proc)
                ex.shutdown()
                spin_th.join(timeout=2.0)

        # Case 7: mount failure with legacy on_fail="return_start_abort" MUST pause in place (ZERO return motion)
        steps_mount_fail = [
            {
                "id": "blk_cp1",
                "name": "CP1",
                "kind": "move",
                "skill": "transit",
                "role": "checkpoint",
                "has_pose": True,
                "joints_rad": q_hole1,
                "motion_type": "joint_scurve",
                "stop_at_point": True,
                "tool": "empty_quicklink",
                "tool_action": "none",
                "on_fail": "return_start_abort",
            },
            {
                "id": "blk_mount_fail",
                "name": "切换工具·吸盘",
                "kind": "tool_change",
                "skill": "tool_change",
                "role": "action",
                "has_pose": False,
                "tool": "suction_evs01",
                "tool_action": "mount_auto",
                "tool_params": {"tool_profile": "suction_evs01"},
                "on_fail": "return_start_abort",
            },
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            task_dir = os.path.join(tmpdir, "task_mount_fail")
            os.makedirs(task_dir, exist_ok=True)
            with open(os.path.join(task_dir, "taught_waypoints.json"), "w", encoding="utf-8") as fh:
                json.dump({"schema_version": 2, "steps": steps_mount_fail}, fh)
            mock = MockToolAndArm(auto_torque_delay_s=None, node_name=f"mock_mfail_{int(time.monotonic()*1000)}")
            mock.active_tool_id = "empty_quicklink"
            mock.mount_mode = "fail_immediate"
            ex = MultiThreadedExecutor(num_threads=2)
            ex.add_node(mock)
            spin_th = threading.Thread(target=ex.spin, daemon=True)
            spin_th.start()
            proc = start_runner(tmpdir)
            try:
                time.sleep(0.6)
                resp = play_with_discovery_retry(mock, task_dir)
                assert resp.success, f"Case 7 play failed: {resp.message}"
                dl7 = time.monotonic() + 15.0
                paused7 = False
                while time.monotonic() < dl7:
                    if mock.statuses and mock.statuses[-1].get("state") in ("PAUSED_ON_FAULT", "ERROR", "RETURNING"):
                        paused7 = True
                        break
                    time.sleep(0.05)
                assert paused7, f"Case 7 never faulted; last={mock.statuses[-1] if mock.statuses else None}"
                movej_at_fault = len(mock.movej_cmds)
                time.sleep(0.4)
                assert mock.statuses[-1].get("state") == "PAUSED_ON_FAULT", (
                    f"Expected PAUSED_ON_FAULT (no return-to-start); got {mock.statuses[-1]}"
                )
                assert len(mock.movej_cmds) == movej_at_fault, (
                    f"Arm moved after fault! before={movej_at_fault}, after={len(mock.movej_cmds)}"
                )
                assert all(st.get("state") != "RETURNING" for st in mock.statuses), (
                    "Runner unexpectedly entered RETURNING state!"
                )
                print("CASE 7 PASS: legacy return_start_abort paused in place with ZERO return motion")
            finally:
                stop_proc(proc)
                ex.shutdown()
                spin_th.join(timeout=2.0)
    finally:
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
