#!/usr/bin/env python3
"""Multi-condition, multi-frequency Plan A verification suite for rm_data_recorder."""
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Pose
from rm_ros_interfaces.msg import (
    Armcurrentstatus,
    Jointcurrent,
    Jointenflag,
    Jointerrorcode,
    Jointspeed,
    Jointtemperature,
    Jointvoltage,
    Sixforce,
)
from rm_screw_interfaces.msg import RecorderStatus, SyncedRobotState
from rm_screw_interfaces.srv import SetToolProfile
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import UInt16
import yaml

from rm_data_recorder.exporters.base_exporter import load_session_metadata
from rm_data_recorder.gravity_calibrator import quat_xyzw_to_rot_matrix
from rm_data_recorder.recorder_client import DataRecorderClient


class MockDriverClientNode(Node):
    def __init__(self) -> None:
        super().__init__("mock_driver_client_node")
        self.pub_js = self.create_publisher(JointState, "/joint_states", 100)
        self.pub_spd = self.create_publisher(Jointspeed, "/rm_driver/udp_joint_speed", 100)
        self.pub_cur = self.create_publisher(Jointcurrent, "/rm_driver/udp_joint_current", 100)
        self.pub_vol = self.create_publisher(Jointvoltage, "/rm_driver/udp_joint_voltage", 100)
        self.pub_tmp = self.create_publisher(Jointtemperature, "/rm_driver/udp_joint_temperature", 100)
        self.pub_en = self.create_publisher(Jointenflag, "/rm_driver/udp_joint_en_flag", 100)
        self.pub_err = self.create_publisher(Jointerrorcode, "/rm_driver/udp_joint_error_code", 100)
        self.pub_pose = self.create_publisher(Pose, "/rm_driver/udp_arm_position", 100)
        self.pub_sf = self.create_publisher(Sixforce, "/rm_driver/udp_six_force", 100)
        self.pub_zf = self.create_publisher(Sixforce, "/rm_driver/udp_six_zero_force", 100)
        self.pub_coord = self.create_publisher(UInt16, "/rm_driver/udp_arm_coordinate", 100)
        self.pub_stat = self.create_publisher(Armcurrentstatus, "/rm_driver/udp_arm_current_status", 100)

        self.cam_pubs = {}
        for cam in ("cam_wrist", "cam_overhead"):
            self.cam_pubs[f"{cam}_rgb"] = self.create_publisher(
                Image, f"/{cam}/color/image_raw", qos_profile_sensor_data
            )
            self.cam_pubs[f"{cam}_rgb_info"] = self.create_publisher(
                CameraInfo, f"/{cam}/color/camera_info", qos_profile_sensor_data
            )
            self.cam_pubs[f"{cam}_depth"] = self.create_publisher(
                Image, f"/{cam}/aligned_depth_to_color/image_raw", qos_profile_sensor_data
            )
            self.cam_pubs[f"{cam}_depth_info"] = self.create_publisher(
                CameraInfo, f"/{cam}/aligned_depth_to_color/camera_info", qos_profile_sensor_data
            )

        self.create_subscription(SyncedRobotState, "/synced_robot_state", self._on_synced, 500)
        self.create_subscription(RecorderStatus, "/data_recorder/status", self._on_status, 20)
        self.tool_cli = self.create_client(SetToolProfile, "/robot_state_aggregator/set_tool_profile")

        self.lock = threading.Lock()
        self.synced_msgs = []
        self.status_msgs = []

        # Pre-compute constant messages for zero-GIL-overhead 200Hz pacing
        self.quat_xyzw = [0.4794255, 0.0, 0.0, 0.8775826]
        r_bs = quat_xyzw_to_rot_matrix(self.quat_xyzw)
        f0 = np.array([1.2, -0.8, 2.5])
        g_b = np.array([0.05, -0.02, -9.80665])
        com = np.array([0.01, -0.02, 0.08])
        m0 = np.array([0.03, -0.04, 0.02])
        f_g = r_bs.T @ g_b
        f_raw = f0 + f_g
        m_raw = m0 + np.cross(com, f_g)

        self._js = JointState()
        self._js.name = [f"joint{i}" for i in range(1, 7)]
        self._js.position = [0.1, 0.2, -0.3, 0.4, -0.5, 0.6]
        self._spd = Jointspeed(); self._spd.joint_speed = [90.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._cur = Jointcurrent(); self._cur.joint_current = [100.0, 110.0, 120.0, 130.0, 140.0, 150.0]
        self._vol = Jointvoltage(); self._vol.joint_voltage = [48.0] * 6
        self._tmp = Jointtemperature(); self._tmp.joint_temperature = [35.0] * 6
        self._en = Jointenflag(); self._en.joint_en_flag = [True] * 6
        self._err = Jointerrorcode(); self._err.joint_error = [0] * 6; self._err.dof = 6
        self._pose = Pose()
        self._pose.position.x, self._pose.position.y, self._pose.position.z = 0.35, -0.12, 0.42
        (
            self._pose.orientation.x,
            self._pose.orientation.y,
            self._pose.orientation.z,
            self._pose.orientation.w,
        ) = self.quat_xyzw
        self._sf = Sixforce()
        self._sf.force_fx, self._sf.force_fy, self._sf.force_fz = [float(x) for x in f_raw]
        self._sf.force_mx, self._sf.force_my, self._sf.force_mz = [float(x) for x in m_raw]
        self._zf = Sixforce(); self._zf.force_fz = 0.05
        self._coord = UInt16(); self._coord.data = 2
        self._stat = Armcurrentstatus(); self._stat.arm_current_status = 7

        self.publish_cams = False
        self.cam_timer = self.create_timer(1.0 / 30.0, self._publish_cameras)

    def _on_synced(self, msg: SyncedRobotState) -> None:
        with self.lock:
            self.synced_msgs.append(msg)

    def _on_status(self, msg: RecorderStatus) -> None:
        with self.lock:
            self.status_msgs.append(msg)

    def clear_received(self) -> None:
        with self.lock:
            self.synced_msgs.clear()

    def get_received(self):
        with self.lock:
            return list(self.synced_msgs)

    def publish_one_round(self, drop_force_status: bool = False, intra_delay_sec: float = 0.0) -> None:
        self.pub_js.publish(self._js)
        self.pub_spd.publish(self._spd)
        self.pub_cur.publish(self._cur)
        self.pub_vol.publish(self._vol)
        self.pub_tmp.publish(self._tmp)
        self.pub_en.publish(self._en)
        self.pub_err.publish(self._err)
        self.pub_pose.publish(self._pose)
        if not drop_force_status:
            self.pub_sf.publish(self._sf)
        self.pub_zf.publish(self._zf)
        self.pub_coord.publish(self._coord)
        if intra_delay_sec > 0.0:
            time.sleep(intra_delay_sec)
        if not drop_force_status:
            self.pub_stat.publish(self._stat)

    def send_paced_rounds(self, hz: float, duration_sec: float) -> int:
        count = int(round(hz * duration_sec))
        period = 1.0 / hz
        t0 = time.monotonic()
        for k in range(count):
            target = t0 + k * period
            rem = target - time.monotonic()
            if rem > 0.001:
                time.sleep(rem - 0.0008)
            while time.monotonic() < target:
                pass
            self.publish_one_round()
        return count

    def _publish_cameras(self) -> None:
        if not self.publish_cams:
            return
        stamp = self.get_clock().now().to_msg()
        for cam in ("cam_wrist", "cam_overhead"):
            rgb = Image()
            rgb.header.stamp = stamp
            rgb.header.frame_id = f"{cam}_color_optical_frame"
            rgb.height = 4; rgb.width = 4; rgb.encoding = "rgb8"; rgb.step = 12
            rgb.data = bytes([128] * 48)
            self.cam_pubs[f"{cam}_rgb"].publish(rgb)

            info = CameraInfo(); info.header = rgb.header; info.height = 4; info.width = 4
            self.cam_pubs[f"{cam}_rgb_info"].publish(info)

            depth = Image()
            depth.header.stamp = stamp
            depth.header.frame_id = f"{cam}_color_optical_frame"
            depth.height = 4; depth.width = 4; depth.encoding = "16UC1"; depth.step = 8
            depth.data = bytes([0] * 32)
            self.cam_pubs[f"{cam}_depth"].publish(depth)

            dinfo = CameraInfo(); dinfo.header = depth.header; dinfo.height = 4; dinfo.width = 4
            self.cam_pubs[f"{cam}_depth_info"].publish(dinfo)


def stop_proc(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=10)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=5)
        except Exception:
            pass


def launch_stack(
    grav_yaml: str,
    out_dir: str,
    udp_cycle_ms: int = 5,
    rate_hz: float = 0.0,
    mcap_preset: str = "fastwrite",
    max_bag_mb: int = 1024,
) -> subprocess.Popen:
    cmd = [
        "ros2", "launch", "rm_data_recorder", "data_recorder.launch.py",
        "recorder_mode:=mcap",
        "enable_driver:=false",
        "enable_cameras:=false",
        "record_cameras:=true",
        "enable_depth:=false",
        f"udp_cycle_ms:={udp_cycle_ms}",
        f"robot_record_rate_hz:={rate_hz}",
        f"mcap_preset_profile:={mcap_preset}",
        f"max_bag_size_mb:={max_bag_mb}",
        f"gravity_params_file:={grav_yaml}",
        f"output_root_dir:={out_dir}",
    ]
    return subprocess.Popen(
        cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True
    )


def run_bag_info(bag_dir: str) -> str:
    return subprocess.run(
        ["ros2", "bag", "info", bag_dir], capture_output=True, text=True, check=True
    ).stdout


def call_set_tool(node: MockDriverClientNode, profile: str, reload_yaml: bool = False):
    req = SetToolProfile.Request()
    req.tool_profile = profile
    req.reload_yaml = reload_yaml
    fut = node.tool_cli.call_async(req)
    deadline = time.monotonic() + 5.0
    while not fut.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    assert fut.done() and fut.result() is not None
    return fut.result()


def main() -> int:
    tmpdir = tempfile.mkdtemp(prefix="rm_test_recordings_")
    grav_yaml = os.path.join(tmpdir, "gravity.yaml")
    with open(grav_yaml, "w", encoding="utf-8") as f:
        yaml.safe_dump(
            {
                "profiles": {
                    "test_tool": {
                        "calibrated": True,
                        "force_bias": [1.2, -0.8, 2.5],
                        "gravity_base": [0.05, -0.02, -9.80665],
                        "com_sensor": [0.01, -0.02, 0.08],
                        "torque_bias": [0.03, -0.04, 0.02],
                        "residual_force_rms": 0.01,
                        "residual_torque_rms": 0.001,
                        "calibrated_at": "2026-12-08T00:00:00+08:00",
                    }
                }
            },
            f,
        )

    rclpy.init()
    node = MockDriverClientNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    procs = []
    try:
        # ==========================================================
        # Cond 1, 6, 7, 8, 9, 10: 200Hz (udp_cycle_ms=5, pass-through)
        # ==========================================================
        p200 = launch_stack(grav_yaml, tmpdir, udp_cycle_ms=5, rate_hz=0.0, mcap_preset="fastwrite")
        procs.append(p200)
        client = DataRecorderClient(node)
        assert client.wait_for_service(timeout_sec=10.0)
        assert node.tool_cli.wait_for_service(timeout_sec=10.0)
        time.sleep(0.4)

        # Cond 1: Exact 200Hz x 2.0s = 400 rounds -> 0 drops!
        node.clear_received()
        sent200 = node.send_paced_rounds(200.0, 2.0)
        time.sleep(0.15)
        rx200 = node.get_received()
        over200 = sum(1 for m in rx200 if m.timing_over_threshold)
        max_span200 = max(m.frame_span_ms for m in rx200)
        print(f"[Cond 1: 200Hz pass-through] sent={sent200}, rx={len(rx200)}, over_threshold={over200}, max_span_ms={max_span200:.3f}")
        assert len(rx200) == sent200, f"Expected 0 drops at 200Hz: sent={sent200}, rx={len(rx200)}"
        stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in rx200]
        assert all(stamps[i] < stamps[i + 1] for i in range(len(stamps) - 1))
        assert rx200[-1].arm_current_status == 7
        assert abs(rx200[-1].joint_velocities[0] - (math.pi / 2.0)) < 1e-4
        assert not rx200[-1].gravity_comp_valid and all(math.isnan(x) for x in rx200[-1].compensated_six_force)
        assert over200 <= 12, f"Too many timing warnings at 200Hz: {over200}/{len(rx200)}"

        # Cond 6: Fault injection 鈥?intra-frame span 3.5ms > 2.0ms -> kept & tagged
        node.clear_received()
        node.publish_one_round(intra_delay_sec=0.0035)
        time.sleep(0.08)
        span_msgs = node.get_received()
        assert len(span_msgs) == 1
        print(f"[Cond 6: Fault intra-frame span] frame_span_ms={span_msgs[0].frame_span_ms:.3f}, over_threshold={span_msgs[0].timing_over_threshold}")
        assert span_msgs[0].frame_span_ms >= 3.0 and span_msgs[0].timing_over_threshold

        # Cond 7: Fault injection 鈥?period jitter spike (+9ms gap @ 200Hz) -> kept & tagged
        node.clear_received()
        node.publish_one_round()
        time.sleep(0.009)
        node.publish_one_round()
        time.sleep(0.08)
        jit_msgs = node.get_received()
        assert len(jit_msgs) == 2
        print(f"[Cond 7: Fault period jitter] period_jitter_ms={jit_msgs[1].period_jitter_ms:.3f}, over_threshold={jit_msgs[1].timing_over_threshold}")
        assert jit_msgs[1].period_jitter_ms >= 2.5 and jit_msgs[1].timing_over_threshold

        # Cond 8: Fault injection 鈥?dropped subtopics -> NaN + valid=False + over_threshold, then silence -> 0
        node.clear_received()
        node.publish_one_round(drop_force_status=True)
        time.sleep(0.08)
        p_msgs = node.get_received()
        assert len(p_msgs) == 1
        pm = p_msgs[0]
        assert pm.joint_positions_valid and not pm.raw_six_force_valid and not pm.arm_current_status_valid
        assert pm.arm_current_status == 65535 and all(math.isnan(x) for x in pm.raw_six_force)
        assert pm.timing_over_threshold
        node.clear_received()
        time.sleep(0.4)
        assert len(node.get_received()) == 0
        print("[Cond 8: Partial frame + silence] partial flagged NaN/False/over_threshold; silence emitted 0 frames")

        # Cond 9: Live gravity profile switch
        res_on = call_set_tool(node, "test_tool")
        assert res_on.success and res_on.gravity_comp_valid
        node.clear_received()
        node.publish_one_round()
        time.sleep(0.05)
        cm = node.get_received()[-1]
        assert cm.gravity_comp_valid and max(abs(x) for x in cm.compensated_six_force) < 1e-3
        res_off = call_set_tool(node, "uncalibrated")
        assert res_off.success and not res_off.gravity_comp_valid
        print("[Cond 9: Gravity profile switch] runtime switch accurate (<1e-3) and safe NaN fallback")

        # Cond 10a: CLI RecordControl (include_depth=False, fastwrite) + duplicate start rejection
        node.publish_cams = True
        bg_stop = threading.Event()
        def pump_bg():
            while not bg_stop.is_set():
                node.publish_one_round()
                time.sleep(0.005)
        pump = threading.Thread(target=pump_bg, daemon=True)
        pump.start()

        cli_start = subprocess.run(
            ["ros2", "service", "call", "/data_recorder/control", "rm_screw_interfaces/srv/RecordControl",
             "{start: true, session_name: 'cond10_fastwrite', include_depth: false}"],
            capture_output=True, text=True, check=True,
        )
        assert "success=True" in cli_start.stdout
        ok_dup, _, _ = client.start_recording("dup", include_depth=False)
        assert not ok_dup
        time.sleep(1.2)
        cli_stop = subprocess.run(
            ["ros2", "service", "call", "/data_recorder/control", "rm_screw_interfaces/srv/RecordControl",
             "{start: false, session_name: '', include_depth: false}"],
            capture_output=True, text=True, check=True,
        )
        assert "success=True" in cli_stop.stdout

        d1 = [d for d in sorted(os.listdir(tmpdir)) if "cond10_fastwrite" in d][0]
        bag1 = os.path.join(tmpdir, d1, "mcap_bag")
        info1 = run_bag_info(bag1)
        assert "/synced_robot_state" in info1 and "/cam_wrist/color/image_raw" in info1
        assert "aligned_depth_to_color" not in info1
        meta1 = load_session_metadata(bag1)
        assert meta1["mcap_preset_profile"] == "fastwrite" and meta1["total_robot_frames"] > 50
        assert "over_threshold_frames" in meta1

        # Cond 10b: DataRecorderClient exception-safe record_session with include_depth=True
        bag2_path = ""
        try:
            with client.record_session("cond10_depth", include_depth=True) as b2:
                bag2_path = b2
                time.sleep(2.0)
                raise RuntimeError("Simulated mid-task abort")
        except RuntimeError:
            pass
        info2 = run_bag_info(bag2_path)
        print("=== info2 ===\n" + info2)
        assert "/cam_wrist/aligned_depth_to_color/image_raw" in info2
        assert "/cam_overhead/aligned_depth_to_color/image_raw" in info2
        meta2 = load_session_metadata(bag2_path)
        assert meta2["include_depth"] is True and meta2["status"] == "stopped"

        bg_stop.set()
        node.publish_cams = False
        pump.join(timeout=2.0)
        stop_proc(p200)
        procs.remove(p200)
        print("[Cond 10a/10b: MCAP fastwrite + depth toggle + exception-safe client] PASSED")

        # ==========================================================
        # Cond 2: 100Hz pass-through (udp_cycle_ms=10)
        # ==========================================================
        p100 = launch_stack(grav_yaml, tmpdir, udp_cycle_ms=10, rate_hz=0.0, mcap_preset="zstd_fast")
        procs.append(p100)
        assert client.wait_for_service(timeout_sec=10.0)
        time.sleep(0.4)

        node.clear_received()
        sent100 = node.send_paced_rounds(100.0, 2.0)
        time.sleep(0.12)
        rx100 = node.get_received()
        over100 = sum(1 for m in rx100 if m.timing_over_threshold)
        print(f"[Cond 2: 100Hz pass-through] sent={sent100}, rx={len(rx100)}, over_threshold={over100}")
        assert len(rx100) == sent100 and over100 <= 6

        # Also verify zstd_fast MCAP preset works cleanly
        with client.record_session("cond10_zstd", include_depth=False) as b_zstd:
            node.send_paced_rounds(100.0, 0.8)
        info_zstd = run_bag_info(b_zstd)
        assert "/synced_robot_state" in info_zstd
        meta_zstd = load_session_metadata(b_zstd)
        assert meta_zstd["mcap_preset_profile"] == "zstd_fast"
        stop_proc(p100)
        procs.remove(p100)
        print("[Cond 10c: MCAP zstd_fast preset] PASSED")

        # ==========================================================
        # Cond 3: 50Hz pass-through (udp_cycle_ms=20)
        # ==========================================================
        p50_native = launch_stack(grav_yaml, tmpdir, udp_cycle_ms=20, rate_hz=0.0)
        procs.append(p50_native)
        assert client.wait_for_service(timeout_sec=10.0)
        time.sleep(0.4)
        node.clear_received()
        sent50 = node.send_paced_rounds(50.0, 2.0)
        time.sleep(0.12)
        rx50 = node.get_received()
        over50 = sum(1 for m in rx50 if m.timing_over_threshold)
        print(f"[Cond 3: 50Hz native pass-through] sent={sent50}, rx={len(rx50)}, over_threshold={over50}")
        assert len(rx50) == sent50 and over50 <= 3
        stop_proc(p50_native)
        procs.remove(p50_native)

        # ==========================================================
        # Cond 4 & 5: Optional 200Hz->50Hz nearest-sample decimation + 20Hz no-upsampling
        # ==========================================================
        p_dec = launch_stack(grav_yaml, tmpdir, udp_cycle_ms=5, rate_hz=50.0)
        procs.append(p_dec)
        assert client.wait_for_service(timeout_sec=10.0)
        time.sleep(0.4)

        node.clear_received()
        sent_dec = node.send_paced_rounds(200.0, 2.0)
        time.sleep(0.12)
        rx_dec = node.get_received()
        print(f"[Cond 4: 200Hz->50Hz nearest-sample] sent={sent_dec}, rx={len(rx_dec)} (target ~100)")
        assert 97 <= len(rx_dec) <= 103, f"Expected ~100 frames at 50Hz decimation, got {len(rx_dec)}"

        node.clear_received()
        sent_low = node.send_paced_rounds(20.0, 1.5)
        time.sleep(0.12)
        rx_low = node.get_received()
        print(f"[Cond 5: 20Hz input under 50Hz limit] sent={sent_low}, rx={len(rx_low)} (no fake upsampling)")
        assert len(rx_low) == sent_low
        stop_proc(p_dec)
        procs.remove(p_dec)

        print("\nALL 10 MULTI-CONDITION & MULTI-FREQUENCY TESTS PASSED!")
        return 0
    finally:
        try:
            bg_stop.set()
        except NameError:
            pass
        for p in procs:
            stop_proc(p)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        shutil.rmtree(tmpdir, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
