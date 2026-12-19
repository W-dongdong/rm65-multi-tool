"""Automated unit + full-stack ROS 2 integration tests for rm_debug_ui."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

import yaml

from rm_debug_ui.process_manager import ManagedProcess, ProcessManager
from rm_debug_ui.ros_bridge import sanitize_json
from rm_debug_ui.web_server import create_http_server
from rm_debug_ui.yaml_store import YamlConfigStore


def _http_get(url: str, timeout: float = 5.0):
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return resp.status, resp.read().decode("utf-8")


def _http_post_json(url: str, payload: dict, timeout: float = 6.0):
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        url, data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))


def test_sanitize_json_replaces_nan_and_inf():
    import datetime
    cleaned = sanitize_json({"dt": datetime.datetime(2026, 12, 19, 17, 28, 49), "d": datetime.date(2026, 12, 19), "a": float("nan")})
    assert cleaned["dt"] == "2026-12-19T17:28:49"
    assert cleaned["d"] == "2026-12-19"
    assert cleaned["a"] is None
    raw = {"ok": True, "a": float("nan"), "b": float("inf"), "c": [1.0, float("-inf")]}
    clean = sanitize_json(raw)
    assert clean == {"ok": True, "a": None, "b": None, "c": [1.0, None]}
    encoded = json.dumps(clean, allow_nan=False)
    assert "null" in encoded


def test_yaml_store_atomic_roundtrip():
    with tempfile.TemporaryDirectory() as td:
        ws_src = Path(td) / "src"
        (ws_src / "rm_spacemouse_teleop" / "config").mkdir(parents=True)
        (ws_src / "rm_task_orchestrator" / "config").mkdir(parents=True)
        (ws_src / "rm_tool_manager" / "config").mkdir(parents=True)
        (ws_src / "rm_data_recorder" / "config").mkdir(parents=True)

        (ws_src / "rm_spacemouse_teleop" / "config" / "spacemouse_teleop.yaml").write_text(
            yaml.safe_dump({"spacemouse_teleop_node": {"ros__parameters": {"speed_scale": 1.0, "deadzone": 0.08}}}),
            encoding="utf-8",
        )
        (ws_src / "rm_task_orchestrator" / "config" / "trajectory_orchestrator.yaml").write_text(
            yaml.safe_dump({"trajectory_recorder_replayer_node": {"ros__parameters": {"min_safe_z_m": 0.02, "safe_arch_z_m": 0.24}}}),
            encoding="utf-8",
        )
        (ws_src / "rm_tool_manager" / "config" / "tools_modbus.yaml").write_text(
            yaml.safe_dump({"tcp_offsets_m": {"empty_quicklink": [0.0, 0.0, 0.071]}, "screwdriver": {"max_run_duration_s": 6.0}}),
            encoding="utf-8",
        )
        (ws_src / "rm_data_recorder" / "config" / "gravity_comp_params.yaml").write_text(
            yaml.safe_dump({"profiles": {"suction_evs01": {"calibrated": True, "residual_force_rms": 0.12}}}),
            encoding="utf-8",
        )

        traj_root = Path(td) / "trajectories_recording"
        (traj_root / "2026-12-19_demo").mkdir(parents=True)
        (traj_root / "2026-12-19_demo" / "waypoints.yaml").write_text(
            yaml.safe_dump({"waypoints": [{"name": "wp1"}, {"name": "wp2"}]}),
            encoding="utf-8",
        )

        store = YamlConfigStore(str(ws_src), str(traj_root), str(Path(td) / "data_recording"))
        assert store.save_params("spacemouse", {"speed_scale": 0.45, "deadzone": 0.12})["ok"]
        assert store.save_params("orchestrator", {"min_safe_z_m": 0.05, "safe_arch_z_m": 0.30})["ok"]
        assert store.save_params("tools", {"tcp_offsets_m": {"suction_evs01": [0.0, 0.0, 0.23]}})[ "ok"]

        defs = store.read_all_defaults()
        assert defs["spacemouse"]["speed_scale"] == 0.45
        assert defs["orchestrator"]["min_safe_z_m"] == 0.05
        assert defs["tools"]["tcp_offsets_m"]["suction_evs01"] == [0.0, 0.0, 0.23]

        grav = store.read_gravity_profiles()
        by_name = {g["name"]: g for g in grav}
        assert by_name["suction_evs01"]["calibrated"] is True
        assert by_name["empty_quicklink"]["calibrated"] is False

        trajs = store.list_trajectories()
        assert len(trajs) == 1
        assert trajs[0]["waypoint_count"] == 2


def test_managed_process_logs_and_clean_stop():
    mp = ManagedProcess(
        "dummy_sleeper",
        [sys.executable, "-c", "import time; print('HELLO_LOG', flush=True); time.sleep(30)"],
    )
    res = mp.start()
    assert res["ok"] is True
    time.sleep(0.3)
    assert mp.is_running() is True
    assert any("HELLO_LOG" in line for line in mp.get_logs())
    stop_res = mp.stop(sigint_timeout=1.5)
    assert stop_res["ok"] is True
    assert mp.is_running() is False


def test_full_stack_http_ros2_integration():
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rm_debug_ui.ros_bridge import DebugUiRosBridge

    rclpy.init()
    children = []
    pm = ProcessManager()
    ws_src = os.path.expanduser("~/Desktop/robot_arm_dev/rm_screw_ws/src")

    with tempfile.TemporaryDirectory() as td:
        store = YamlConfigStore(ws_src, str(Path(td) / "traj"), str(Path(td) / "rec"))
        bridge = DebugUiRosBridge(pm, store)
        exec_ros = MultiThreadedExecutor(num_threads=4)
        exec_ros.add_node(bridge)
        spin_thread = threading.Thread(target=exec_ros.spin, daemon=True)
        spin_thread.start()

        index_html = Path(ws_src) / "rm_debug_ui" / "rm_debug_ui" / "static" / "index.html"
        server = create_http_server("127.0.0.1", 0, bridge, pm, store, index_html)
        port = server.server_address[1]
        http_thread = threading.Thread(target=server.serve_forever, daemon=True)
        http_thread.start()
        base = f"http://127.0.0.1:{port}"

        try:
            # Launch real C++ nodes (mock tool_manager, orchestrator, spacemouse_teleop)
            cmds = [
                [
                    "ros2", "run", "rm_tool_manager", "tool_manager_node",
                    "--ros-args",
                    "-p", "transport_mode:=mock",
                    "-p", "power_on_boot_delay_ms:=20",
                    "-p", "heartbeat_hz:=10.0",
                ],
                [
                    "ros2", "run", "rm_task_orchestrator", "trajectory_recorder_replayer_node",
                ],
                [
                    "ros2", "run", "rm_spacemouse_teleop", "spacemouse_teleop_node",
                ],
            ]
            for cmd in cmds:
                p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)
                children.append(p)

            # Wait up to 8s for ROS 2 discovery
            deadline = time.time() + 8.0
            while time.time() < deadline:
                _, st_raw = _http_get(f"{base}/api/state")
                st = json.loads(st_raw)
                if st["online"]["tool_manager"] and st["online"]["orchestrator"] and st["online"]["spacemouse_node"]:
                    break
                time.sleep(0.25)

            assert st["online"]["tool_manager"], "tool_manager did not come online"
            assert st["online"]["orchestrator"], "orchestrator did not come online"
            assert st["online"]["spacemouse_node"], "spacemouse_node did not come online"

            # 1) GET / serves offline HTML
            code, html = _http_get(f"{base}/")
            assert code == 200
            assert "RM65-6F 多工具调试控制台" in html
            assert "http://" not in html and "https://" not in html

            # 2) GET /api/state returns strict JSON with null for NaN
            code, raw_state = _http_get(f"{base}/api/state")
            assert code == 200
            assert "NaN" not in raw_state
            parsed_state = json.loads(raw_state)
            assert parsed_state["tool_state"]["suction_vacuum_kpa"] is None

            # 3) Live parameter tuning: orchestrator
            _, set_o = _http_post_json(
                f"{base}/api/params/set",
                {"group": "orchestrator", "params": {"min_safe_z_m": 0.055, "safe_arch_z_m": 0.31}},
            )
            assert set_o["ok"], set_o
            _, get_o = _http_post_json(f"{base}/api/params/get", {"group": "orchestrator"})
            assert get_o["ok"] and get_o["live"] is True
            assert abs(get_o["params"]["min_safe_z_m"] - 0.055) < 1e-6
            assert abs(get_o["params"]["safe_arch_z_m"] - 0.31) < 1e-6

            # 4) Live parameter tuning: spacemouse sensitivity + validation reject
            _, set_sm = _http_post_json(
                f"{base}/api/params/set",
                {
                    "group": "spacemouse",
                    "params": {
                        "speed_scale": 0.35,
                        "deadzone": 0.14,
                        "curve_exponent": 2.2,
                        "alpha_up": 0.30,
                        "alpha_down": 0.80,
                        "min_z_m": 0.04,
                        "control_frame": "tool",
                        "axis_signs": [-1.0, 1.0, 1.0, 1.0, -1.0, 1.0],
                    },
                },
            )
            assert set_sm["ok"], set_sm
            _, get_sm = _http_post_json(f"{base}/api/params/get", {"group": "spacemouse"})
            assert get_sm["ok"] and get_sm["live"] is True
            assert abs(get_sm["params"]["speed_scale"] - 0.35) < 1e-6
            assert abs(get_sm["params"]["deadzone"] - 0.14) < 1e-6
            assert abs(get_sm["params"]["curve_exponent"] - 2.2) < 1e-6
            assert get_sm["params"]["control_frame"] == "tool"
            assert get_sm["params"]["axis_signs"] == [-1.0, 1.0, 1.0, 1.0, -1.0, 1.0]

            _, bad_sm = _http_post_json(
                f"{base}/api/params/set",
                {"group": "spacemouse", "params": {"speed_scale": 9.9}},
            )
            assert bad_sm["ok"] is False

            # 5) Unified tool control API (note: mock transport defaults physical_tool=NONE so status works and mount verifies protocol)
            _, ql_st = _http_post_json(f"{base}/api/tool/control", {"target": "quicklink", "action": "status"})
            assert ql_st["ok"], ql_st
            _, bad_suc = _http_post_json(f"{base}/api/tool/control", {"target": "suction", "action": "suck"})
            assert bad_suc["ok"] is False

            # 6) Emergency stop API
            _, estop = _http_post_json(f"{base}/api/estop", {})
            assert estop["ok"] is True

            # 7) SSE stream delivers valid JSON event
            with urllib.request.urlopen(f"{base}/api/stream", timeout=5.0) as sresp:
                assert "text/event-stream" in sresp.headers.get("Content-Type", "")
                line = sresp.readline().decode("utf-8").strip()
                assert line.startswith("data: ")
                ev_obj = json.loads(line[6:])
                assert "online" in ev_obj and "tool_state" in ev_obj
        finally:
            import signal
            for p in children:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                except ProcessLookupError:
                    pass
            for p in children:
                try:
                    p.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                    except ProcessLookupError:
                        pass
            server.shutdown()
            server.server_close()
            exec_ros.shutdown()
            bridge.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def test_ros_bridge_real_message_callbacks():
    """Regression test: verify callbacks accept real ROS 2 message schemas without rclpy.init()."""
    from types import SimpleNamespace
    from rm_ros_interfaces.msg import Sixforce
    from rm_screw_interfaces.msg import RecorderStatus, SyncedRobotState
    from rm_debug_ui.ros_bridge import DebugUiRosBridge

    stub = SimpleNamespace(
        _lock=threading.Lock(),
        _last_rx={},
        _recorder_status={},
        _force_raw=[None] * 6,
        _force_zero=[None] * 6,
        _force_comp=[None] * 6,
        _gravity_comp_valid=False,
        _active_gravity_profile="",
    )
    stub._mark = lambda key: stub._last_rx.__setitem__(key, time.monotonic())
    stub._track = lambda topic, summary="": None

    rs = RecorderStatus()
    rs.is_recording = True
    rs.session_name = "s1"
    rs.bag_path = "/tmp/s1"
    rs.duration_sec = 12.5
    rs.free_disk_gb = 170.0
    rs.include_depth = False
    rs.robot_state_online = True
    rs.robot_state_hz = 199.8
    rs.online_camera_topics = ["/cam_wrist/color/image_raw"]
    rs.warnings = []
    DebugUiRosBridge._on_recorder_status(stub, rs)
    assert stub._recorder_status["is_recording"] is True
    assert stub._recorder_status["bag_path"] == "/tmp/s1"
    assert stub._recorder_status["active_bag_path"] == "/tmp/s1"
    assert abs(stub._recorder_status["duration_sec"] - 12.5) < 1e-6
    assert abs(stub._recorder_status["robot_state_hz"] - 199.8) < 1e-6
    assert "RECORDING" in stub._recorder_status["status_text"]

    sf = Sixforce()
    sf.force_fx, sf.force_fy, sf.force_fz = 1.0, 2.0, 3.0
    sf.force_mx, sf.force_my, sf.force_mz = 0.1, 0.2, 0.3
    DebugUiRosBridge._on_six_force(stub, sf)
    DebugUiRosBridge._on_six_zero_force(stub, sf)
    assert stub._force_raw == [1.0, 2.0, 3.0, 0.1, 0.2, 0.3]
    assert stub._force_zero == [1.0, 2.0, 3.0, 0.1, 0.2, 0.3]

    ss = SyncedRobotState()
    ss.active_tool_profile = "uncalibrated"
    ss.gravity_comp_valid = False
    ss.raw_six_force_valid = True
    ss.raw_six_force = [4.0, -3.5, 5.8, -0.2, -0.1, 0.1]
    ss.zero_six_force_valid = True
    ss.zero_six_force = [0.4, 2.7, 4.8, -0.05, -0.04, 0.03]
    ss.compensated_six_force = [float("nan")] * 6
    DebugUiRosBridge._on_synced_state(stub, ss)
    assert stub._active_gravity_profile == "uncalibrated"
    assert stub._gravity_comp_valid is False
    assert sanitize_json(stub._force_comp) == [None] * 6
    assert abs(stub._force_raw[0] - 4.0) < 1e-6
    assert abs(stub._force_zero[1] - 2.7) < 1e-6


def test_topic_rate_tracker_and_motion_guards():
    from types import SimpleNamespace
    from rm_ros_interfaces.msg import Cartepos, Jointpos
    from rm_debug_ui.ros_bridge import DebugUiRosBridge, TopicRateTracker

    tr = TopicRateTracker(window_s=2.0)
    for i in range(11):
        tr.record("/joint_states", f"seq={i}", now_mono=10.0 + i * 0.005)
    st = tr.stats("/joint_states", now_mono=10.06)
    assert abs(st["hz"] - 200.0) < 1.0
    assert abs(st["age_ms"] - 10.0) < 0.5
    assert st["count"] == 11
    assert st["summary"] == "seq=10"

    # Passive motion-guard callbacks only track stats and mark motion_cmd
    stub = SimpleNamespace(_lock=threading.Lock(), _last_rx={}, _rate_tracker=TopicRateTracker(2.0))
    stub._mark = lambda key: stub._last_rx.__setitem__(key, time.monotonic())
    stub._track = lambda topic, summary="": stub._rate_tracker.record(topic, summary)

    jp = Jointpos()
    jp.joint = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0]
    DebugUiRosBridge._on_movej_canfd_guard(stub, jp)
    cp = Cartepos()
    cp.pose.position.x, cp.pose.position.y, cp.pose.position.z = 0.1, 0.2, 0.3
    DebugUiRosBridge._on_movep_canfd_guard(stub, cp)
    assert "motion_cmd" in stub._last_rx
    assert stub._rate_tracker.stats("/rm_driver/movej_canfd_cmd")["count"] == 1
    assert stub._rate_tracker.stats("/rm_driver/movep_canfd_cmd")["count"] == 1


def test_process_manager_rm_driver_and_conflict_guard():
    pm = ProcessManager(recordings_root="/tmp/custom_rec_root")
    drv_cmd = ProcessManager.build_launch_cmd("rm_driver", {"udp_cycle_ms": 10})
    assert "rm_driver" in drv_cmd
    assert "udp_cycle:=10" in drv_cmd

    dr_cmd = ProcessManager.build_launch_cmd(
        "data_recorder",
        {"enable_driver": False, "enable_aggregator": True, "recorder_mode": "folder"},
        recordings_root="/tmp/custom_rec_root",
    )
    assert "enable_driver:=false" in dr_cmd
    assert "enable_aggregator:=true" in dr_cmd
    assert "output_root_dir:=/tmp/custom_rec_root" in dr_cmd

    # Simulate running standalone rm_driver and verify duplicate driver start is rejected
    fake_mp = ManagedProcess("rm_driver", [sys.executable, "-c", "import time; time.sleep(10)"])
    assert fake_mp.start()["ok"] is True
    try:
        pm._procs["rm_driver"] = fake_mp
        res = pm.start("data_recorder", {"enable_driver": True})
        assert res["ok"] is False
        assert "rm_driver" in res["message"]
    finally:
        fake_mp.stop(sigint_timeout=1.0)


def test_index_html_is_offline():
    html_path = Path(__file__).resolve().parent.parent / "rm_debug_ui" / "static" / "index.html"
    html = html_path.read_text(encoding="utf-8")
    assert "http://" not in html and "https://" not in html
    assert "/api/ros/graph" in html
    assert "ROS 2 话题与节点实时监控" in html
    assert "arm-3d-canvas" in html
    assert "RM65_6FB_JOINTS" in html
    assert "/api/trajectory/preview" in html


def test_yaml_store_trajectory_preview_and_traversal_guard():
    with tempfile.TemporaryDirectory() as td:
        traj_root = Path(td) / "trajectories_recording"
        tdir = traj_root / "2026-12-19_demo_arch"
        tdir.mkdir(parents=True)
        rows = ["t_s,q1,q2,q3,q4,q5,q6,x,y,z"]
        for i in range(250):
            t = i * 0.02
            rows.append(f"{t:.3f},{0.1 + i*0.001:.5f},-0.5,1.2,-0.1,1.9,-1.5,-0.08,-0.02,{0.48 + i*0.0001:.5f}")
        (tdir / "planned_trajectory_data.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
        (tdir / "waypoints_data.csv").write_text(
            "name,role,q1,q2,q3,q4,q5,q6\nstart,start,0.1,-0.5,1.2,-0.1,1.9,-1.5\nend,end,0.3,-0.5,1.2,-0.1,1.9,-1.5\n",
            encoding="utf-8",
        )
        store = YamlConfigStore(str(Path(td) / "src"), str(traj_root), str(Path(td) / "rec"))
        listed = store.list_trajectories()
        assert len(listed) == 1
        assert listed[0]["has_planned"] is True
        assert listed[0]["waypoint_count"] == 2

        prev = store.read_trajectory_preview(str(tdir), max_frames=60)
        assert prev["ok"] is True
        assert prev["total_frames"] == 250
        assert len(prev["frames"]) == 60
        assert len(prev["waypoints"]) == 2
        assert abs(prev["frames"][0]["q"][0] - 0.1) < 1e-6
        assert abs(prev["frames"][-1]["q"][0] - (0.1 + 249 * 0.001)) < 1e-5

        bad = store.read_trajectory_preview(str(Path(td) / "outside"))
        assert bad["ok"] is False


def test_ghost_preview_state_and_cmd_tracking():
    import math
    from types import SimpleNamespace
    from rm_ros_interfaces.msg import Cartepos, Jointpos
    from rm_debug_ui.ros_bridge import DebugUiRosBridge, TopicRateTracker

    stub = SimpleNamespace(
        _lock=threading.Lock(),
        _last_rx={},
        _rate_tracker=TopicRateTracker(2.0),
        _target_joints_rad=[None] * 6,
        _target_joints_deg=[None] * 6,
        _target_pose={"x": None, "y": None, "z": None, "qx": None, "qy": None, "qz": None, "qw": None},
        _preview_ghost=None,
    )
    stub._mark = lambda key: stub._last_rx.__setitem__(key, time.monotonic())
    stub._track = lambda topic, summary="": stub._rate_tracker.record(topic, summary)

    r1 = DebugUiRosBridge.set_preview_ghost(stub, {"joints_deg": [0, -30, 60, 0, 90, -90], "label": "+Z 20mm"})
    assert r1["ok"] is True
    assert stub._preview_ghost["label"] == "+Z 20mm"
    assert abs(stub._preview_ghost["joints_deg"][1] - (-30.0)) < 1e-6

    r_bad = DebugUiRosBridge.set_preview_ghost(stub, {"joints_rad": [0.0, float("nan"), 0.0, 0.0, 0.0, 0.0]})
    assert r_bad["ok"] is False

    r_clr = DebugUiRosBridge.set_preview_ghost(stub, {"clear": True})
    assert r_clr["ok"] is True and stub._preview_ghost is None

    jp = Jointpos()
    jp.joint = [0.47, -0.54, 1.21, -0.09, 1.93, -1.58]
    DebugUiRosBridge._on_movej_canfd_guard(stub, jp)
    assert abs(stub._target_joints_rad[0] - 0.47) < 1e-5
    assert abs(stub._target_joints_deg[0] - math.degrees(0.47)) < 1e-3

    cp = Cartepos()
    cp.pose.position.x, cp.pose.position.y, cp.pose.position.z = -0.08, -0.02, 0.50
    cp.pose.orientation.w = 1.0
    DebugUiRosBridge._on_movep_canfd_guard(stub, cp)
    assert abs(stub._target_pose["z"] - 0.50) < 1e-5


def test_drag_controller_mock_transport():
    from rm_debug_ui.drag_controller import RealManDragController

    sent = []

    def fake_ok(cmd):
        sent.append(cmd)
        if cmd["command"] == "start_multi_drag_teach":
            return {"command": "start_multi_drag_teach", "set_state": True}
        if cmd["command"] == "start_drag_teach":
            return {"command": "start_drag_teach", "drag_teach": True}
        if cmd["command"] == "stop_drag_teach":
            return {"command": "stop_drag_teach", "drag_teach": True}
        if cmd["command"] == "get_drag_teach_sensitivity":
            return {"command": "get_drag_teach_sensitivity", "grade": 100}
        if cmd["command"] == "get_force_drag_mode":
            return {"command": "get_force_drag_mode", "mode": 1}
        return {}

    dc = RealManDragController(transport=fake_ok)
    r6 = dc.start_drag("multi_6d", singular_wall=True)
    assert r6["ok"] is True
    assert sent[-1]["free_axes"] == [1, 1, 1, 1, 1, 1]
    assert sent[-1]["singular_wall"] == 1

    rp = dc.start_drag("multi_pos", singular_wall=True)
    assert rp["ok"] is True
    assert sent[-1]["free_axes"] == [1, 1, 1, 0, 0, 0]

    rc = dc.start_drag("current_loop")
    assert rc["ok"] is True
    assert sent[-1]["command"] == "start_drag_teach"

    rb = dc.start_drag("invalid_mode")
    assert rb["ok"] is False

    rs = dc.stop_drag()
    assert rs["ok"] is True
    assert sent[-1]["command"] == "stop_drag_teach"

    info = dc.query_info()
    assert info["ok"] is True and info["sensitivity"] == 100 and info["force_drag_mode"] == 1


def test_drag_controller_filters_interleaved_modbus_tcp_replies():
    import socket
    from rm_debug_ui.drag_controller import RealManDragController

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    port = srv.getsockname()[1]
    srv.listen(4)
    stop_evt = threading.Event()

    def serve():
        srv.settimeout(0.2)
        while not stop_evt.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                data = conn.recv(4096).decode("utf-8", errors="replace")
                if not data:
                    continue
                req = json.loads(data.splitlines()[0])
                # Simulate Gen-3 port 8080 broadcasting unrelated Modbus frames first
                conn.sendall(b'{"command":"read_holding_registers","data":36}\r\n')
                conn.sendall(b'{"command":"read_multiple_input_registers","data":[0,241,0,0,102,60]}\r\n')
                if req["command"] == "start_multi_drag_teach":
                    conn.sendall(b'{"command":"start_multi_drag_teach","set_state":true}\r\n')
                elif req["command"] == "stop_drag_teach":
                    conn.sendall(b'{"command":"stop_drag_teach","drag_teach":true}\r\n')
            finally:
                conn.close()

    th = threading.Thread(target=serve, daemon=True)
    th.start()
    try:
        dc = RealManDragController(host="127.0.0.1", port=port, timeout_s=2.0)
        r_start = dc.start_drag("multi_6d", singular_wall=True)
        assert r_start["ok"] is True, r_start
        r_stop = dc.stop_drag()
        assert r_stop["ok"] is True, r_stop
    finally:
        stop_evt.set()
        srv.close()
        th.join(timeout=1.0)


def test_teach_control_lockout_modes_and_save():
    from types import SimpleNamespace
    from rm_debug_ui.ros_bridge import DebugUiRosBridge

    calls = []

    class FakeDrag:
        def __init__(self):
            self.fail_stop = False

        def start_drag(self, mode="multi_6d", singular_wall=True):
            calls.append(("start_drag", mode, singular_wall))
            return {"ok": True, "mode": mode, "message": "drag started"}

        def stop_drag(self):
            calls.append(("stop_drag",))
            if self.fail_stop:
                return {"ok": False, "message": "stop rejected"}
            return {"ok": True, "message": "drag stopped"}

    class FakePm:
        def __init__(self):
            self.running = {"spacemouse": False, "orchestrator": False}

        def statuses(self):
            return {k: {"running": v} for k, v in self.running.items()}

        def start(self, name, opts=None):
            calls.append(("pm_start", name))
            self.running[name] = True
            return {"ok": True, "message": f"{name} started"}

        def stop(self, name):
            calls.append(("pm_stop", name))
            self.running[name] = False
            return {"ok": True, "message": f"{name} stopped"}

    class FakePub:
        def __init__(self):
            self.count = 0

        def publish(self, _msg):
            self.count += 1

    with tempfile.TemporaryDirectory() as td:
        traj_root = Path(td) / "trajectories_recording"
        store = YamlConfigStore(str(Path(td) / "src"), str(traj_root), str(Path(td) / "rec"))
        drag = FakeDrag()
        pm = FakePm()
        pub = FakePub()

        stub = SimpleNamespace(
            _lock=threading.Lock(),
            _last_rx={},
            _events=[],
            _graph_cache={"stale": True},
            _graph_last_ts=123.0,
            _preview_ghost={"label": "stale"},
            _spacemouse_twist=[0.5] * 6,
            _spacemouse_buttons=[1, 0],
            _target_joints_rad=[0.1] * 6,
            _target_joints_deg=[5.7] * 6,
            _drag=drag,
            process_manager=pm,
            yaml_store=store,
            _pub_stop=pub,
            _cli_traj_rep=SimpleNamespace(service_is_ready=lambda: False),
            _cli_tool=SimpleNamespace(service_is_ready=lambda: False),
            _joints_rad=[0.47, -0.18, 1.04, -0.09, 1.93, -1.58],
            _tcp_pose={"x": -0.155, "y": -0.064, "z": 0.479, "qx": 0.53, "qy": 0.83, "qz": -0.13, "qw": -0.13},
            _joint_error_codes=[0] * 6,
            _teach={
                "active": False,
                "session_name": "",
                "control_mode": "idle",
                "drag_active": False,
                "drag_mode": "multi_6d",
                "singular_wall": True,
                "checkpoints": [],
                "endpoint": None,
                "endpoint_locked": False,
                "last_saved_dir": "",
                "spacemouse_started_by_teach": False,
            },
        )
        stub.log_event = lambda lvl, msg: stub._events.append((lvl, msg))
        stub._teach_snapshot_unlocked = lambda: DebugUiRosBridge._teach_snapshot_unlocked(stub)
        stub._capture_live_waypoint_unlocked = lambda *a, **kw: DebugUiRosBridge._capture_live_waypoint_unlocked(stub, *a, **kw)
        stub._renumber_default_checkpoints_unlocked = lambda: DebugUiRosBridge._renumber_default_checkpoints_unlocked(stub)
        stub._is_motion_cmd_online = lambda max_age_s=0.5: DebugUiRosBridge._is_motion_cmd_online(stub, max_age_s)
        stub._publish_stop_once = lambda: DebugUiRosBridge._publish_stop_once(stub)
        stub.cleanup_module_cache = lambda name: DebugUiRosBridge.cleanup_module_cache(stub, name)
        stub.teach_set_mode = lambda payload: DebugUiRosBridge.teach_set_mode(stub, payload)

        # Must start session before marking waypoints or switching mode
        assert DebugUiRosBridge.teach_control(stub, {"action": "add_checkpoint"})["ok"] is False
        assert DebugUiRosBridge.teach_set_mode(stub, {"mode": "hand_drag"})["ok"] is False

        r0 = DebugUiRosBridge.teach_control(stub, {"action": "start_session", "session_name": "unit_teach"})
        assert r0["ok"] is True and r0["teach"]["active"] is True

        # Sequential CP1, CP2
        c1 = DebugUiRosBridge.teach_control(stub, {"action": "add_checkpoint", "motion_type": "linear_scurve"})
        c2 = DebugUiRosBridge.teach_control(stub, {"action": "add_checkpoint"})
        assert c1["ok"] is True and c1["waypoint"]["name"] == "CP1"
        assert c2["ok"] is True and c2["waypoint"]["name"] == "CP2"

        # Deleting CP1 renumbers CP2 -> CP1
        d1 = DebugUiRosBridge.teach_control(stub, {"action": "delete_checkpoint", "index": 0})
        assert d1["ok"] is True and len(d1["teach"]["checkpoints"]) == 1
        assert d1["teach"]["checkpoints"][0]["name"] == "CP1"

        # Set endpoint (at slightly different joint pose so C++ planner creates a real segment)
        stub._joints_rad = [0.57, -0.10, 0.96, -0.05, 1.85, -1.50]
        e1 = DebugUiRosBridge.teach_control(stub, {"action": "set_endpoint"})
        assert e1["ok"] is True and e1["teach"]["endpoint_locked"] is True
        assert DebugUiRosBridge.teach_control(stub, {"action": "add_checkpoint"})["ok"] is False
        assert DebugUiRosBridge.teach_control(stub, {"action": "set_endpoint"})["ok"] is False

        # Save writes valid CSV & JSON (and auto-plans when plan_waypoints_cli is available)
        sv = DebugUiRosBridge.teach_control(stub, {"action": "save_waypoints"})
        assert sv["ok"] is True and sv["count"] == 2
        assert (Path(sv["dir"]) / "waypoints_data.csv").is_file()
        assert (Path(sv["dir"]) / "taught_waypoints.json").is_file()

        # Delete endpoint -> UNLOCKS marking
        de = DebugUiRosBridge.teach_control(stub, {"action": "delete_endpoint"})
        assert de["ok"] is True and de["teach"]["endpoint_locked"] is False
        c3 = DebugUiRosBridge.teach_control(stub, {"action": "add_checkpoint"})
        assert c3["ok"] is True and c3["waypoint"]["name"] == "CP2"

        # Mode mutual exclusion: refuse hand_drag on joint fault or orchestrator running
        stub._joint_error_codes = [0, 1, 0, 0, 0, 0]
        assert DebugUiRosBridge.teach_set_mode(stub, {"mode": "hand_drag"})["ok"] is False
        stub._joint_error_codes = [0] * 6
        pm.running["orchestrator"] = True
        assert DebugUiRosBridge.teach_set_mode(stub, {"mode": "hand_drag"})["ok"] is False
        pm.running["orchestrator"] = False

        # Enter hand_drag -> switch to spacemouse fails safely if stop_drag fails
        m1 = DebugUiRosBridge.teach_set_mode(stub, {"mode": "hand_drag", "drag_mode": "multi_pos"})
        assert m1["ok"] is True and m1["teach"]["drag_active"] is True
        drag.fail_stop = True
        m_fail = DebugUiRosBridge.teach_set_mode(stub, {"mode": "spacemouse"})
        assert m_fail["ok"] is False and pm.running["spacemouse"] is False
        drag.fail_stop = False

        # Successful switch hand_drag -> spacemouse -> hand_drag stops spacemouse first
        m2 = DebugUiRosBridge.teach_set_mode(stub, {"mode": "spacemouse"})
        assert m2["ok"] is True and m2["teach"]["drag_active"] is False and pm.running["spacemouse"] is True
        m3 = DebugUiRosBridge.teach_set_mode(stub, {"mode": "hand_drag"})
        assert m3["ok"] is True and pm.running["spacemouse"] is False and m3["teach"]["drag_active"] is True

        # Emergency stop exits drag mode and resets control_mode
        es = DebugUiRosBridge.call_emergency_stop(stub)
        assert es["ok"] is True and stub._teach["drag_active"] is False and stub._teach["control_mode"] == "idle"

        # stop_session stops spacemouse, clears preview ghost and ROS caches
        m4 = DebugUiRosBridge.teach_set_mode(stub, {"mode": "spacemouse"})
        assert m4["ok"] is True and pm.running["spacemouse"] is True
        stub._last_rx["spacemouse"] = time.monotonic()
        stub._graph_cache = {"stale": True}
        stub._preview_ghost = {"label": "old"}
        ss = DebugUiRosBridge.teach_control(stub, {"action": "stop_session"})
        assert ss["ok"] is True
        assert ss["teach"]["active"] is False
        assert pm.running["spacemouse"] is False
        assert stub._preview_ghost is None
        assert stub._graph_cache is None
        assert "spacemouse" not in stub._last_rx


def test_process_manager_stop_clears_cache():
    pm = ProcessManager()
    fake_mp = ManagedProcess(
        "cameras",
        [sys.executable, "-c", "import time; print('CAM_LOG', flush=True); time.sleep(15)"],
    )
    assert fake_mp.start()["ok"] is True
    time.sleep(0.25)
    pm._procs["cameras"] = fake_mp
    res = pm.stop("cameras")
    assert res["ok"] is True
    assert res.get("cache_cleared") is True
    assert "cameras" not in pm._procs
    assert pm.get_logs("cameras") == []
    st = pm.statuses()["cameras"]
    assert st["running"] is False and st["pid"] is None


def test_yaml_store_j_rad_preview_and_auto_plan():
    with tempfile.TemporaryDirectory() as td:
        traj_root = Path(td) / "trajectories_recording"
        store = YamlConfigStore(str(Path(td) / "src"), str(traj_root), str(Path(td) / "rec"))

        def fake_runner(cmd):
            out_dir = Path(cmd[2])
            (out_dir / "planned_trajectory_data.csv").write_text(
                "step,t_s,j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad,"
                "qd1_rad_s,qd2_rad_s,qd3_rad_s,qd4_rad_s,qd5_rad_s,qd6_rad_s,"
                "qdd1_rad_s2,qdd2_rad_s2,qdd3_rad_s2,qdd4_rad_s2,qdd5_rad_s2,qdd6_rad_s2,"
                "jerk1_rad_s3,jerk2_rad_s3,jerk3_rad_s3,jerk4_rad_s3,jerk5_rad_s3,jerk6_rad_s3,"
                "x_m,y_m,z_m,segment_idx,motion_type\n"
                "0,0.0,0.1,0.2,0.3,0.0,1.0,0.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.1,0.2,0.4,0,joint_scurve\n"
                "1,0.02,0.2,0.3,0.4,0.0,1.0,0.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.12,0.22,0.42,0,joint_scurve\n",
                encoding="utf-8",
            )
            return (0, '{"ok":true,"num_samples":2,"duration_sec":0.02,"min_z_m":0.40,"auto_arch_replans":0}\n', "")

        cps = [{"name": "CP1", "role": "checkpoint", "motion_type": "joint_scurve", "joints_rad": [0.1, 0.2, 0.3, 0.0, 1.0, 0.0], "tcp_mm": [100.0, 200.0, 400.0]}]
        ep = {"name": "终点", "role": "end", "motion_type": "joint_scurve", "joints_rad": [0.2, 0.3, 0.4, 0.0, 1.0, 0.0], "tcp_mm": [120.0, 220.0, 420.0]}
        res = store.save_taught_waypoints("my_session_01", cps, ep, auto_plan=True, planner_runner=fake_runner)
        assert res["ok"] is True and res["planned"] is True
        assert res["name"] == "my_session_01"
        assert (Path(res["dir"]) / "planned_trajectory_data.csv").is_file()

        prev = store.read_trajectory_preview(res["dir"])
        assert prev["ok"] is True and prev["has_planned"] is True
        assert prev["total_frames"] == 2
        assert abs(prev["frames"][0]["q"][0] - 0.1) < 1e-6
        assert abs(prev["frames"][1]["xyz"][2] - 0.42) < 1e-6
        assert prev["meta"]["plan_metrics"]["num_samples"] == 2

        listed = store.list_trajectories()
        assert len(listed) == 1 and listed[0]["name"] == "my_session_01"
        assert listed[0]["has_planned"] is True and listed[0]["num_samples"] == 2


def test_index_html_has_manual_teach_ui():
    html_path = Path(__file__).resolve().parent.parent / "rm_debug_ui" / "static" / "index.html"
    html = html_path.read_text(encoding="utf-8")
    assert "http://" not in html and "https://" not in html
    assert "/api/teach/control" in html
    assert "/api/teach/mode" in html
    assert "/api/trajectory/plan" in html
    assert "删除终点" in html
    assert "人手拖动机械臂" in html
    assert "SpaceMouse" in html
    assert "teach-loop-chk" in html
    assert "rebuildTeachGhostPlan" in html
    assert "teachDeleteCheckpoint" in html
    # File browser & double-click detail view assertions
    for tok in ("stab-files", "files-list-view", "files-detail-view", "openTrajectoryFile", "closeTrajectoryFile", "返回全部轨迹", "ondblclick"):
        assert tok in html, f"missing {tok}"
    # Regression guard: live-state toggle switches exist for teach & all modules
    for sid in (
        "sw-teach-session",
        "sw-teach-drag",
        "sw-teach-sm",
        "sw-proc-rm_driver",
        "sw-proc-data_recorder",
        "sw-proc-cameras",
        "sw-proc-tool_manager",
        "sw-proc-spacemouse",
        "sw-proc-orchestrator",
    ):
        assert f'id="{sid}"' in html, f"missing switch {sid}"
    # Regression guard: manual teaching panel must sit inside Panel 0 beside the 3D canvas
    assert html.index('id="teach-wp-tbody"') < html.index("Panel 1: Process Manager")
    # Ensure no duplicate teach-wp-tbody IDs
    assert html.count('id="teach-wp-tbody"') == 1
    assert html.count('id="teach-session"') == 1
    # Ensure proj(item.p3) receives a 3-array, not 3 scalar args
    assert "proj(item.p3[0]" not in html
    assert "proj(item.p3)" in html
    # SpaceMouse read-only connect button & switch assertions
    for tok in ("btn-connect-sm", "sw-proc-spacenav", "btn-sm-tab-connect", "toggleSpacenavConnect", "sm-conn-status"):
        assert tok in html, f"missing {tok}"
    # Lit-vs-extinguished visual feedback assertions
    for tok in ("btn-state-off", "btn-state-lit", "is-off", "is-lit", "pi-spacenav", "pi-rm_driver", "sm-conn-bar", "card-recorder", "setLitState"):
        assert tok in html, f"missing {tok}"
    # data_recorder row cleanup: no duplicate driver checkbox, renamed to 工具头补偿
    assert 'id="dr-drv"' not in html
    assert "含驱动" not in html
    assert "工具头补偿" in html


def test_spacenav_launch_cmd_and_dedup():
    pm = ProcessManager()
    sn_cmd = pm.build_launch_cmd("spacenav")
    assert sn_cmd == [
        "ros2", "launch", "rm_spacemouse_teleop", "spacemouse_teleop.launch.py",
        "enable_spacenavd:=true",
        "enable_spacenav:=true",
        "enable_teleop:=false",
    ]
    sm_reuse = pm.build_launch_cmd("spacemouse", {"enable_spacenav": False, "enable_spacenavd": False})
    assert "enable_spacenav:=false" in sm_reuse
    assert "enable_spacenavd:=false" in sm_reuse
    assert "enable_teleop:=true" in sm_reuse

    # Mock running spacenav + spacemouse to verify duplicate-node avoidance & stop guard
    class _FakeProc:
        def __init__(self, name, cmd, pid):
            self.name = name
            self.cmd = list(cmd)
            self.proc = type("P", (), {"pid": pid})()
            self._running = True
            self.logs = []
            self._lock = threading.Lock()
        def is_running(self):
            return self._running
        def stop(self):
            self._running = False
            return {"ok": True, "message": f"{self.name} stopped"}
        def status(self):
            return {"name": self.name, "running": self._running, "pid": self.proc.pid, "exit_code": None, "cmd": " ".join(self.cmd), "started_at": None, "log_count": 0}

    pm._procs["spacenav"] = _FakeProc("spacenav", sn_cmd, 1111)
    pm._procs["spacemouse"] = _FakeProc("spacemouse", sm_reuse, 2222)
    refused = pm.stop("spacenav")
    assert refused["ok"] is False
    assert "遥操作正在运行" in refused["message"]

    # If spacemouse starts while spacenav is running, build_launch_cmd must reuse spacenav
    pm2 = ProcessManager()
    pm2._procs["spacenav"] = _FakeProc("spacenav", sn_cmd, 3333)
    captured = {}
    def _fake_start(self_mp):
        captured["cmd"] = list(self_mp.cmd)
        return {"ok": True, "pid": 4444, "message": "started"}
    import rm_debug_ui.process_manager as pm_mod
    orig_start = pm_mod.ManagedProcess.start
    pm_mod.ManagedProcess.start = _fake_start
    try:
        res = pm2.start("spacemouse", {})
    finally:
        pm_mod.ManagedProcess.start = orig_start
    assert res["ok"] is True
    assert "enable_spacenav:=false" in captured["cmd"]
    assert "enable_spacenavd:=false" in captured["cmd"]
    assert "enable_teleop:=true" in captured["cmd"]


def test_yaml_store_screwdriver_config_roundtrip():
    with tempfile.TemporaryDirectory() as tmp:
        ws_src = Path(tmp) / "src"
        (ws_src / "rm_tool_manager" / "config").mkdir(parents=True)
        (ws_src / "rm_tool_manager" / "config" / "tools_modbus.yaml").write_text(
            "screwdriver:\n"
            "  backend: auto\n"
            "  serial_port: /dev/ttyUSB0\n"
            "  baudrate: 115200\n"
            "  feed_to_rotate_delay_s: 1.0\n"
            "  pulse_on_ms: 35\n"
            "  pulse_gap_ms: 100\n"
            "  command_timeout_ms: 300\n"
            "  command_retries: 2\n"
            "  link_timeout_ms: 500\n"
            "  heartbeat_hz: 8.0\n"
            "  supports_reverse: false\n",
            encoding="utf-8",
        )
        store = YamlConfigStore(str(ws_src))
        defs = store.read_all_defaults()["tools"]["screwdriver"]
        assert defs["backend"] == "auto"
        assert defs["feed_to_rotate_delay_s"] == 1.0

        bad = store.save_params("tools", {"screwdriver": {"backend": "bogus"}})
        assert not bad["ok"]

        ok = store.save_params(
            "tools",
            {
                "screwdriver": {
                    "backend": "esp32_serial",
                    "serial_port": "/dev/serial/by-id/usb-esp32-if00",
                    "feed_to_rotate_delay_s": 1.4,
                    "pulse_on_ms": 40,
                    "heartbeat_hz": 6.0,
                }
            },
        )
        assert ok["ok"], ok
        defs2 = store.read_all_defaults()["tools"]["screwdriver"]
        assert defs2["backend"] == "esp32_serial"
        assert defs2["serial_port"] == "/dev/serial/by-id/usb-esp32-if00"
        assert defs2["feed_to_rotate_delay_s"] == 1.4
        assert defs2["pulse_on_ms"] == 40
        assert defs2["heartbeat_hz"] == 6.0
        assert isinstance(store.list_serial_ports(), list)


def test_ros_bridge_tool_state_screwdriver_fields_and_cleanup():
    import rclpy
    from rm_debug_ui.ros_bridge import DebugUiRosBridge
    rclpy.init()
    try:
        from rm_screw_interfaces.msg import ToolSystemState

        with tempfile.TemporaryDirectory() as tmp:
            store = YamlConfigStore(tmp)
            pm = ProcessManager()
            bridge = DebugUiRosBridge(pm, store)
            msg = ToolSystemState()
            msg.active_tool_id = "screwdriver"
            msg.quicklink_locked = True
            msg.quicklink_power_on = True
            msg.screwdriver_running = False
            msg.screwdriver_phase = "TORQUE_LATCHED"
            msg.screwdriver_torque = True
            msg.screwdriver_link_ok = True
            msg.state_valid = True
            bridge._on_tool_state(msg)
            ts = bridge.snapshot()["tool_state"]
            assert ts["screwdriver_phase"] == "TORQUE_LATCHED"
            assert ts["screwdriver_torque"] is True
            assert ts["screwdriver_link_ok"] is True

            bridge.cleanup_module_cache("tool_manager")
            ts2 = bridge.snapshot()["tool_state"]
            assert ts2["screwdriver_phase"] == "OFFLINE"
            assert ts2["screwdriver_torque"] is False
            assert ts2["screwdriver_link_ok"] is False
            assert ts2["state_valid"] is False
            bridge.destroy_node()
    finally:
        rclpy.shutdown()


def test_index_html_has_screwdriver_debug_ui():
    import re
    html_path = Path(__file__).resolve().parent.parent / "rm_debug_ui" / "static" / "index.html"
    html = html_path.read_text(encoding="utf-8")
    assert "http://" not in html and "https://" not in html
    for dom_id in (
        "ttab-btn-overview",
        "ttab-btn-screwdriver",
        "ttab-overview",
        "ttab-screwdriver",
        "scr-dbg-link",
        "scr-dbg-phase",
        "scr-dbg-running",
        "scr-dbg-torque",
        "scr-step-WAIT_NEXT",
        "scr-step-WAIT_ROTATE",
        "scr-step-RUNNING",
        "scr-step-TORQUE_LATCHED",
        "btn-scr-next",
        "btn-scr-feed",
        "btn-scr-rotate",
        "btn-scr-stop",
        "btn-scr-status",
        "scr-cfg-backend",
        "scr-cfg-port",
        "scr-cfg-port-select",
        "scr-cfg-delay",
    ):
        assert f'id="{dom_id}"' in html, f"Missing DOM id {dom_id}"
    ids = re.findall(r'\bid="([^"]+)"', html)
    dups = sorted({i for i in ids if ids.count(i) > 1})
    assert not dups, f"Duplicate DOM IDs found: {dups}"


def test_temp_bench_bypass_ui_and_pulse_bounds():
    import re
    from rm_debug_ui.ros_bridge import PARAM_GROUP_SPECS
    assert "tool_manager" in PARAM_GROUP_SPECS
    assert "bench_bypass_interlocks" in PARAM_GROUP_SPECS["tool_manager"]["keys"]
    assert "screwdriver_bench_mode" in PARAM_GROUP_SPECS["tool_manager"]["keys"]

    html_path = Path(__file__).resolve().parent.parent / "rm_debug_ui" / "static" / "index.html"
    html = html_path.read_text(encoding="utf-8")
    assert "sw-bench-bypass" in html
    assert "sw-scr-bench-mode" in html
    assert "scr-dbg-bench-active" in html
    assert "http://" not in html and "https://" not in html
    ids = re.findall(r'\bid="([^"]+)"', html)
    dups = sorted({i for i in ids if ids.count(i) > 1})
    assert not dups, f"Duplicate DOM IDs: {dups}"

    with tempfile.TemporaryDirectory() as tmp:
        ws_src = Path(tmp) / "src"
        (ws_src / "rm_tool_manager" / "config").mkdir(parents=True)
        (ws_src / "rm_tool_manager" / "config" / "tools_modbus.yaml").write_text(
            "screwdriver:\n  pulse_on_ms: 35\n  pulse_gap_ms: 100\n", encoding="utf-8"
        )
        store = YamlConfigStore(str(ws_src))
        assert not store.save_params("tools", {"screwdriver": {"pulse_on_ms": 4}})["ok"]
        assert not store.save_params("tools", {"screwdriver": {"pulse_gap_ms": 5}})["ok"]
        ok = store.save_params("tools", {"screwdriver": {"pulse_on_ms": 50, "pulse_gap_ms": 3000}})
        assert ok["ok"], ok
        assert store.read_all_defaults()["tools"]["screwdriver"]["pulse_gap_ms"] == 3000


def test_yaml_store_suction_and_gripper_config_roundtrip():
    with tempfile.TemporaryDirectory() as tmp:
        ws_src = Path(tmp) / "src"
        (ws_src / "rm_tool_manager" / "config").mkdir(parents=True)
        (ws_src / "rm_tool_manager" / "config" / "tools_modbus.yaml").write_text(
            """suction_evs01:
  default_target_vacuum_pct: 60
  default_min_vacuum_pct: 30
  default_timeout_100ms: 30
  max_vacuum_pct: 70
gripper_90d:
  default_speed_pct: 40
  default_force_pct: 40
  empty_close_margin_mm: 2.0
""",
            encoding="utf-8",
        )
        store = YamlConfigStore(str(ws_src))
        # min > target must fail
        bad = store.save_params("tools", {"suction_evs01": {"default_target_vacuum_pct": 30, "default_min_vacuum_pct": 50}})
        assert not bad["ok"]
        # out-of-range timeout must fail
        assert not store.save_params("tools", {"suction_evs01": {"default_timeout_100ms": 300}})["ok"]
        # out-of-range vacuum > max must fail
        assert not store.save_params("tools", {"suction_evs01": {"default_target_vacuum_pct": 85}})["ok"]
        # valid suction update
        ok_s = store.save_params("tools", {"suction_evs01": {"default_target_vacuum_pct": 55, "default_min_vacuum_pct": 25, "default_timeout_100ms": 20}})
        assert ok_s["ok"], ok_s
        suc = store.read_all_defaults()["tools"]["suction_evs01"]
        assert suc["default_target_vacuum_pct"] == 55
        assert suc["default_min_vacuum_pct"] == 25
        assert suc["default_timeout_100ms"] == 20
        # invalid gripper margin
        assert not store.save_params("tools", {"gripper_90d": {"empty_close_margin_mm": 0.1}})["ok"]
        assert not store.save_params("tools", {"gripper_90d": {"default_force_pct": 120}})["ok"]
        # valid gripper update
        ok_g = store.save_params("tools", {"gripper_90d": {"default_speed_pct": 65, "default_force_pct": 55, "empty_close_margin_mm": 3.5}})
        assert ok_g["ok"], ok_g
        grp = store.read_all_defaults()["tools"]["gripper_90d"]
        assert grp["default_speed_pct"] == 65
        assert grp["default_force_pct"] == 55
        assert grp["empty_close_margin_mm"] == 3.5

    html_path = Path(__file__).resolve().parent.parent / "rm_debug_ui" / "static" / "index.html"
    html = html_path.read_text(encoding="utf-8")
    for dom_id in ("suc-min-pct", "suc-timeout-s", "suc-wait-done", "grp-empty-margin", "grp-wait-done"):
        assert f'id="{dom_id}"' in html
    assert "loadToolConfigs()" in html
    assert "action:'scan'" in html
    assert 'value="auto"' in html


def test_checkpoint_tool_state_linkage_and_persistence():
    import re
    from rm_debug_ui.yaml_store import normalize_checkpoint_tool_fields

    # 1) Normalization defaults, clamping & stop_at_point auto-enable
    n1 = normalize_checkpoint_tool_fields({"name": "CP1", "role": "checkpoint", "tool": "suction_evs01", "tool_action": "suck", "tool_params": {"target_vacuum_pct": 50, "min_vacuum_pct": 65, "timeout_s": 99.0}, "dwell_s": -2.0})
    assert n1["stop_at_point"] is True
    assert n1["tool_params"]["target_vacuum_pct"] == 50
    assert n1["tool_params"]["min_vacuum_pct"] == 50
    assert n1["tool_params"]["timeout_s"] == 25.5
    assert n1["dwell_s"] == 0.0
    assert n1["on_fail"] == "return_start_abort"

    # 2) Persist & edit round-trip in YamlConfigStore
    with tempfile.TemporaryDirectory() as tmp:
        ws_src = Path(tmp) / "src"
        traj_root = Path(tmp) / "trajs"
        store = YamlConfigStore(str(ws_src), trajectories_root=str(traj_root))
        cps = [
            {
                "name": "CP1",
                "role": "checkpoint",
                "motion_type": "joint_scurve",
                "joints_rad": [0.0, 0.2, 0.8, 0.0, 1.0, 0.0],
                "tcp_mm": [-250.0, 0.0, 400.0],
                "task": "pick",
                "tool": "suction_evs01",
                "tool_action": "suck",
                "tool_params": {"target_vacuum_pct": 55, "min_vacuum_pct": 25, "timeout_s": 2.5, "wait_done": True},
                "hold_monitor": "suction_attached",
                "on_fail": "return_start_abort",
                "dwell_s": 0.3,
            }
        ]
        ep = {
            "name": "终点",
            "role": "end",
            "motion_type": "joint_scurve",
            "joints_rad": [0.1, 0.2, 0.7, 0.0, 1.0, 0.0],
            "tcp_mm": [-240.0, 20.0, 420.0],
            "task": "place",
            "tool": "suction_evs01",
            "tool_action": "release",
        }
        saved = store.save_taught_waypoints("cp_tool_test", cps, ep, auto_plan=False)
        assert saved["ok"], saved
        prev = store.read_trajectory_preview(saved["dir"])
        assert prev["ok"] and len(prev["waypoints"]) == 2
        assert prev["waypoints"][0]["task"] == "pick"
        assert prev["waypoints"][0]["tool"] == "suction_evs01"
        assert prev["waypoints"][0]["tool_action"] == "suck"
        assert prev["waypoints"][0]["hold_monitor"] == "suction_attached"
        assert prev["waypoints"][0]["tool_params"]["target_vacuum_pct"] == 55
        assert prev["waypoints"][0]["dwell_s"] == 0.3

        upd = store.update_trajectory_waypoint(saved["dir"], 1, {
            "task": "screw",
            "tool": "screwdriver",
            "tool_action": "wait_torque",
            "dwell_s": 0.5,
        })
        assert upd["ok"], upd
        prev2 = store.read_trajectory_preview(saved["dir"])
        assert prev2["waypoints"][1]["tool"] == "screwdriver"
        assert prev2["waypoints"][1]["tool_action"] == "wait_torque"
        assert prev2["waypoints"][1]["dwell_s"] == 0.5

    # 3) Live RosBridge capture & update_checkpoint (using lightweight stub)
    from types import SimpleNamespace
    from rm_debug_ui.ros_bridge import DebugUiRosBridge
    with tempfile.TemporaryDirectory() as tmp:
        ws_src = Path(tmp) / "src"
        traj_root = Path(tmp) / "trajs"
        store = YamlConfigStore(str(ws_src), trajectories_root=str(traj_root))
        node = SimpleNamespace(
            _lock=threading.Lock(),
            _joints_rad=[0.0, 0.3, 0.9, 0.0, 1.2, 0.0],
            _tcp_pose={"x": -0.25, "y": 0.0, "z": 0.45, "qx": 1.0, "qy": 0.0, "qz": 0.0, "qw": 0.0},
            _tool_state={
                "active_tool_id": "suction_evs01",
                "quicklink_locked": True,
                "quicklink_power_on": True,
                "suction_vacuum_kpa": -58.0,
                "suction_attached": True,
                "gripper_position": None,
                "gripper_grasped": False,
                "screwdriver_running": False,
                "screwdriver_phase": "OFFLINE",
                "screwdriver_torque": False,
                "screwdriver_link_ok": False,
                "state_valid": True,
            },
            _teach={
                "active": False, "session_name": "", "control_mode": "idle",
                "drag_active": False, "drag_mode": "multi_6d", "singular_wall": True,
                "checkpoints": [], "endpoint": None, "endpoint_locked": False,
                "last_saved_dir": "", "spacemouse_started_by_teach": False,
            },
            yaml_store=store,
            log_event=lambda *_a, **_k: None,
        )
        for mname in ("_teach_snapshot_unlocked", "_infer_tool_fields_from_live_unlocked", "_capture_live_waypoint_unlocked", "_renumber_default_checkpoints_unlocked", "teach_control"):
            setattr(node, mname, getattr(DebugUiRosBridge, mname).__get__(node, SimpleNamespace))
        assert node.teach_control({"action": "start_session", "session_name": "s1"})["ok"]
        add_r = node.teach_control({"action": "add_checkpoint", "capture_live_tool": True})
        assert add_r["ok"], add_r
        wp = add_r["waypoint"]
        assert wp["tool"] == "suction_evs01"
        assert wp["task"] == "pick"
        assert wp["tool_action"] == "suck"
        assert wp["hold_monitor"] == "suction_attached"
        assert wp["tool_params"]["target_vacuum_pct"] == 58
        assert wp["tool_snapshot"]["suction_attached"] is True

        sync_r = node.teach_control({"action": "sync_live_tool_state"})
        assert sync_r["ok"] and sync_r["live_tool"]["tool"] == "suction_evs01"

        upd_r = node.teach_control({
            "action": "update_checkpoint",
            "kind": "cp",
            "index": 0,
            "task": "place",
            "tool_action": "release",
            "hold_monitor": "none",
            "dwell_s": 0.4,
        })
        assert upd_r["ok"], upd_r
        assert upd_r["waypoint"]["task"] == "place"
        assert upd_r["waypoint"]["tool_action"] == "release"
        assert upd_r["waypoint"]["dwell_s"] == 0.4

    # 4) UI DOM assertions
    html_path = Path(__file__).resolve().parent.parent / "rm_debug_ui" / "static" / "index.html"
    html = html_path.read_text(encoding="utf-8")
    for dom_id in ("teach-live-tool-bar", "cp-tool-editor", "teach-auto-capture-tool", "cpe-tool", "cpe-action", "cpe-hold", "cpe-on-fail"):
        assert f'id="{dom_id}"' in html, f"missing #{dom_id}"
    assert "http://" not in html and "https://" not in html
    ids = re.findall(r'\bid="([^"]+)"', html)
    dups = sorted({i for i in ids if ids.count(i) > 1})
    assert not dups, f"Duplicate DOM IDs: {dups}"
