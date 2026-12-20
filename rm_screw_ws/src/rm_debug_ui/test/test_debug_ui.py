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
            assert "RM65-6FB 多工具工作台" in html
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
    static_dir = Path(__file__).resolve().parent.parent / "rm_debug_ui" / "static"
    html = (static_dir / "index.html").read_text(encoding="utf-8")
    bjs = (static_dir / "blockly_workspace.js").read_text(encoding="utf-8")
    assert "http://" not in html and "https://" not in html
    assert "http://" not in bjs and "https://" not in bjs
    assert "/static/vendor/blockly/blockly_compressed.js" in html
    assert "/static/blockly_workspace.js" in html
    assert "/static/vendor/blockly/media/" in bjs
    assert "sounds: false" in bjs
    assert "/api/ros/graph" in html
    assert "底层工程诊断" in html
    assert "一键系统就绪" in html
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
        stub.invalidate_fs_cache = lambda: None
        stub.get_active_tool_tcp_offset = lambda prof=None: (prof or "", None)
        for mname in (
            "_teach_snapshot_unlocked",
            "_sync_teach_derived_unlocked",
            "_find_step_index_unlocked",
            "_is_robot_fresh_unlocked",
            "_capture_live_pose_unlocked",
            "_capture_live_waypoint_unlocked",
            "_renumber_default_checkpoints_unlocked",
            "_is_motion_cmd_online",
            "_wait_motion_cmd_quiet",
            "_publish_stop_once",
            "cleanup_module_cache",
            "_teach_set_mode_impl",
            "_teach_start_session_impl",
            "_teach_stop_session_impl",
            "teach_set_mode",
        ):
            setattr(stub, mname, getattr(DebugUiRosBridge, mname).__get__(stub, SimpleNamespace))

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
    for tok in (
        "/api/system/ready",
        "/api/teach/control",
        "/api/teach/mode",
        "/api/trajectory/plan",
        "/api/trajectory/save_steps",
        "blockly-div",
        "step-list-view",
        "task-lib-modal",
        "task-runner-banner",
        "diag-drawer",
        "btn-save-plan",
        "btn-exec-step",
        "btn-reteach-sel",
        "sw-teach-session",
        "sw-teach-drag",
        "sw-teach-sm",
        "sw-proc-rm_driver",
        "sw-proc-data_recorder",
        "sw-proc-cameras",
        "sw-proc-tool_manager",
        "sw-proc-spacemouse",
        "sw-proc-spacenav",
        "sw-proc-orchestrator",
        "sw-bench-bypass",
        "sw-scr-bench-mode",
        "scrDbgStop()",
    ):
        assert tok in html, f"missing {tok}"
    assert "proj(item.p3[0]" not in html
    assert 'id="dr-drv"' not in html
    assert "含驱动" not in html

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
    assert n1["on_fail"] == "pause"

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
            _last_rx={"robot": time.monotonic()},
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
        for mname in (
            "_teach_snapshot_unlocked",
            "_sync_teach_derived_unlocked",
            "_find_step_index_unlocked",
            "_is_robot_fresh_unlocked",
            "_capture_live_pose_unlocked",
            "_infer_tool_fields_from_live_unlocked",
            "_capture_live_waypoint_unlocked",
            "_renumber_default_checkpoints_unlocked",
            "_teach_start_session_impl",
            "_teach_stop_session_impl",
            "teach_control",
        ):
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
    for dom_id in ("blockly-div", "step-list-view", "btn-save-plan", "btn-exec-step", "task-runner-banner", "sw-teach-session", "sw-teach-drag", "sw-teach-sm"):
        assert f'id="{dom_id}"' in html, f"missing #{dom_id}"
    assert "http://" not in html and "https://" not in html
    ids = re.findall(r'\bid="([^"]+)"', html)
    dups = sorted({i for i in ids if ids.count(i) > 1})
    assert not dups, f"Duplicate DOM IDs: {dups}"


def test_save_params_unknown_group_and_float_coercion():
    with tempfile.TemporaryDirectory() as td:
        ws_root = Path(td)
        ws_src = ws_root / "src"
        (ws_src / "rm_spacemouse_teleop" / "config").mkdir(parents=True)
        (ws_src / "rm_task_orchestrator" / "config").mkdir(parents=True)
        (ws_root / "install" / "rm_spacemouse_teleop" / "share" / "rm_spacemouse_teleop" / "config").mkdir(parents=True)
        (ws_root / "install" / "rm_task_orchestrator" / "share" / "rm_task_orchestrator" / "config").mkdir(parents=True)

        (ws_src / "rm_spacemouse_teleop" / "config" / "spacemouse_teleop.yaml").write_text(
            yaml.safe_dump({"spacemouse_teleop_node": {"ros__parameters": {"speed_scale": 0.5}}}),
            encoding="utf-8",
        )
        (ws_src / "rm_task_orchestrator" / "config" / "trajectory_orchestrator.yaml").write_text(
            yaml.safe_dump({"trajectory_recorder_replayer_node": {"ros__parameters": {"min_safe_z_m": 0.02}}}),
            encoding="utf-8",
        )

        store = YamlConfigStore(str(ws_src))

        # Unknown group MUST return ok=False dict (never None!)
        unk = store.save_params("nonexistent_group", {"foo": 1})
        assert isinstance(unk, dict) and unk["ok"] is False

        # Integer values for ROS double / double[] keys must be coerced to float and synced to install/
        res_sm = store.save_params(
            "spacemouse",
            {
                "speed_scale": 1,
                "axis_signs": [-1, 1, 1, 1, -1, 1],
                "tcp_offset_xyz": [0, 0, 0.258],
            },
        )
        assert res_sm["ok"] is True and res_sm["synced_install"] is True
        saved_sm = yaml.safe_load(
            (ws_src / "rm_spacemouse_teleop" / "config" / "spacemouse_teleop.yaml").read_text(encoding="utf-8")
        )["spacemouse_teleop_node"]["ros__parameters"]
        assert type(saved_sm["speed_scale"]) is float
        assert all(type(x) is float for x in saved_sm["axis_signs"])
        assert all(type(x) is float for x in saved_sm["tcp_offset_xyz"])
        inst_sm = ws_root / "install" / "rm_spacemouse_teleop" / "share" / "rm_spacemouse_teleop" / "config" / "spacemouse_teleop.yaml"
        assert inst_sm.is_file()

        # Invalid numeric / NaN must return ok=False cleanly (no exception)
        assert store.save_params("spacemouse", {"speed_scale": "not_a_number"})["ok"] is False
        assert store.save_params("spacemouse", {"axis_signs": [1, 2]})["ok"] is False
        assert store.save_params("orchestrator", {"min_safe_z_m": float("nan")})["ok"] is False


def test_stop_at_point_enforced_when_tool_action_or_dwell():
    from rm_debug_ui.yaml_store import normalize_checkpoint_tool_fields

    # Even if caller explicitly passes stop_at_point=False, tool_action != "none" forces True
    c1 = normalize_checkpoint_tool_fields({
        "name": "CP1",
        "role": "checkpoint",
        "tool_action": "suck",
        "stop_at_point": False,
    })
    assert c1["stop_at_point"] is True

    # Even if tool_action == "none", dwell_s > 0 forces True
    c2 = normalize_checkpoint_tool_fields({
        "name": "CP2",
        "role": "checkpoint",
        "tool_action": "none",
        "dwell_s": 0.5,
        "stop_at_point": False,
    })
    assert c2["stop_at_point"] is True

    # Plain transit point with no action and zero dwell allows stop_at_point=False
    c3 = normalize_checkpoint_tool_fields({
        "name": "CP3",
        "role": "checkpoint",
        "tool_action": "none",
        "dwell_s": 0.0,
        "stop_at_point": False,
    })
    assert c3["stop_at_point"] is False


def test_v2_steps_save_load_move_reteach_replace_and_auto_arch_skip():
    from types import SimpleNamespace
    from rm_debug_ui.ros_bridge import DebugUiRosBridge

    with tempfile.TemporaryDirectory() as td:
        ws_src = Path(td) / "src"
        traj_root = Path(td) / "trajs"
        store = YamlConfigStore(str(ws_src), trajectories_root=str(traj_root))

        steps = [
            {
                "id": "st_pick1",
                "name": "吸取位",
                "skill": "suction_pick",
                "role": "checkpoint",
                "has_pose": True,
                "motion_type": "joint_scurve",
                "joints_rad": [0.1, 0.2, 0.3, 0.0, 1.0, 0.0],
                "tcp_mm": [100.0, 200.0, 400.0],
                "task": "pick",
                "tool": "suction_evs01",
                "tool_action": "suck",
                "tool_params": {"target_vacuum_pct": 60},
                "hold_monitor": "suction_attached",
                "approach_offset_mm": 40.0,
            },
            {
                "id": "st_wait1",
                "name": "稳压等待",
                "skill": "wait",
                "role": "checkpoint",
                "has_pose": False,
                "tool_action": "wait",
                "dwell_s": 1.2,
            },
            {
                "id": "st_end1",
                "name": "放置终点",
                "skill": "suction_place",
                "role": "end",
                "has_pose": True,
                "motion_type": "linear_scurve",
                "joints_rad": [0.3, 0.2, 0.4, 0.0, 1.0, 0.0],
                "tcp_mm": [150.0, 200.0, 380.0],
                "task": "place",
                "tool": "suction_evs01",
                "tool_action": "release",
            },
        ]
        captured_cmds = []

        def fake_planner(cmd):
            captured_cmds.append(list(cmd))
            out_dir = Path(cmd[2])
            (out_dir / "planned_trajectory_data.csv").write_text(
                "step,t_s,j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad,x_m,y_m,z_m\n"
                "0,0.0,0.1,0.2,0.3,0,1,0,0.1,0.2,0.4\n"
                "1,0.5,0.3,0.2,0.4,0,1,0,0.15,0.2,0.38\n",
                encoding="utf-8",
            )
            return (0, '{"ok":true,"num_samples":2,"duration_sec":0.5}\n', "")

        sv = store.save_taught_waypoints(
            "v2_blockly_demo",
            [],
            None,
            auto_plan=True,
            planner_runner=fake_planner,
            steps=steps,
            blockly_state={"blocks": {"languageVersion": 0}},
            tool_profile="suction_evs01",
        )
        assert sv["ok"] is True and sv["planned"] is True and sv["plan_stale"] is False
        assert "--tool-profile" in captured_cmds[0] and "suction_evs01" in captured_cmds[0]
        assert "--tcp-offset" in captured_cmds[0] and "0.000000,0.000000,0.258000" in captured_cmds[0]

        # Verify CSV has motion_type,stop_at_point,tool_action and inject an auto_arch row
        csv_path = Path(sv["dir"]) / "waypoints_data.csv"
        csv_txt = csv_path.read_text(encoding="utf-8")
        assert "motion_type,stop_at_point,tool_action" in csv_txt.splitlines()[0]
        lines = csv_txt.strip().splitlines()
        arch_row = "arch1,auto_arch,0.2,0.2,0.35,0.0,1.0,0.0,0.12,0.2,0.5,joint_scurve,0,none"
        lines.insert(2, arch_row)
        csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

        # read_trajectory_preview must skip auto_arch when merging with taught_waypoints.json
        prev = store.read_trajectory_preview(sv["dir"])
        assert prev["ok"] is True
        assert prev["schema_version"] == 2
        assert prev["plan_stale"] is False
        assert prev["blockly_state"] == {"blocks": {"languageVersion": 0}}
        assert len(prev["steps"]) == 3
        assert prev["steps"][1]["has_pose"] is False
        assert len(prev["waypoints"]) == 2
        assert prev["waypoints"][0]["id"] == "st_pick1"
        assert prev["waypoints"][1]["id"] == "st_end1"
        assert prev["waypoints"][1]["tool_action"] == "release"

        # save_trajectory_steps marks plan_stale=True when replan=False
        st_res = store.save_trajectory_steps(sv["dir"], steps[:1], replan=False)
        assert st_res["ok"] is True and st_res["plan_stale"] is True
        # <2 posed steps removes stale planned_trajectory_data.csv
        assert not (Path(sv["dir"]) / "planned_trajectory_data.csv").is_file()

        # Bridge step actions: add_step, move_step, reteach_pose, replace_steps, delete_step
        stub = SimpleNamespace(
            _lock=threading.Lock(),
            _mode_lock=threading.Lock(),
            _last_rx={"robot": time.monotonic()},
            _events=[],
            _joints_rad=[0.1, 0.2, 0.3, 0.0, 1.0, 0.0],
            _tcp_pose={"x": 0.1, "y": 0.2, "z": 0.4, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0},
            _tool_state={"state_valid": False, "active_tool_id": "unknown"},
            _teach={
                "active": True, "session_name": "s2", "control_mode": "idle",
                "drag_active": False, "drag_mode": "multi_6d", "singular_wall": True,
                "steps": [], "checkpoints": [], "endpoint": None, "endpoint_locked": False,
                "blockly_state": None, "last_saved_dir": "", "spacemouse_started_by_teach": False,
            },
            yaml_store=store,
            log_event=lambda *_a, **_k: None,
            invalidate_fs_cache=lambda: None,
        )
        for mname in (
            "_is_robot_fresh_unlocked", "_capture_live_pose_unlocked", "_sync_teach_derived_unlocked",
            "_teach_snapshot_unlocked", "_find_step_index_unlocked", "_renumber_default_checkpoints_unlocked",
            "teach_control",
        ):
            setattr(stub, mname, getattr(DebugUiRosBridge, mname).__get__(stub, SimpleNamespace))

        a1 = stub.teach_control({"action": "add_step", "id": "st_a", "name": "A", "skill": "suction_pick", "tool": "suction_evs01", "tool_action": "suck", "capture_pose": True})
        a2 = stub.teach_control({"action": "add_step", "id": "st_b", "name": "B", "skill": "wait", "capture_pose": False, "dwell_s": 0.8})
        assert a1["ok"] and a2["ok"] and len(a2["teach"]["steps"]) == 2
        mv = stub.teach_control({"action": "move_step", "step_id": "st_b", "direction": "up"})
        assert mv["ok"] and [s["id"] for s in mv["teach"]["steps"]] == ["st_b", "st_a"]

        # Reteach pose updates ONLY pose fields, preserves skill/tool/tool_action
        stub._joints_rad = [0.5, 0.4, 0.3, 0.1, 0.9, -0.2]
        stub._tcp_pose = {"x": 0.25, "y": 0.1, "z": 0.5, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}
        rt = stub.teach_control({"action": "reteach_pose", "step_id": "st_a"})
        assert rt["ok"]
        assert abs(rt["step"]["joints_rad"][0] - 0.5) < 1e-6
        assert rt["step"]["skill"] == "suction_pick"
        assert rt["step"]["tool_action"] == "suck"

        # replace_steps syncs full sequence + blockly_state
        rp = stub.teach_control({"action": "replace_steps", "steps": steps, "blockly_state": {"k": "v"}})
        assert rp["ok"] and rp["step_count"] == 3 and rp["teach"]["blockly_state"] == {"k": "v"}

        ds = stub.teach_control({"action": "delete_step", "step_id": "st_wait1"})
        assert ds["ok"] and len(ds["teach"]["steps"]) == 2


def test_http_static_serving_and_traversal_blocking():
    from types import SimpleNamespace
    import urllib.error

    with tempfile.TemporaryDirectory() as td:
        static_dir = Path(td) / "static"
        vendor_dir = static_dir / "vendor" / "blockly"
        vendor_dir.mkdir(parents=True)
        index_html = static_dir / "index.html"
        index_html.write_text("<html>ok</html>", encoding="utf-8")
        (vendor_dir / "demo.js").write_text("console.log('hi');", encoding="utf-8")
        (vendor_dir / "._hidden.js").write_text("junk", encoding="utf-8")
        secret_file = Path(td) / "secret.txt"
        secret_file.write_text("TOP_SECRET", encoding="utf-8")

        bridge = SimpleNamespace(snapshot=lambda: {"ok": True}, log_event=lambda *_a: None, invalidate_fs_cache=lambda: None)
        pm = SimpleNamespace(get_logs=lambda _n, _t: [])
        ys = YamlConfigStore(td)
        stop_evt = threading.Event()
        server = create_http_server("127.0.0.1", 0, bridge, pm, ys, index_html, shutdown_event=stop_evt)
        port = server.server_address[1]
        th = threading.Thread(target=server.serve_forever, daemon=True)
        th.start()
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/static/vendor/blockly/demo.js", timeout=3.0) as r:
                assert r.status == 200
                assert "javascript" in r.headers.get("Content-Type", "")
                assert "max-age=" in r.headers.get("Cache-Control", "")
                assert r.read().decode("utf-8") == "console.log('hi');"

            for bad_path in (
                "/static/../secret.txt",
                "/static/%2e%2e/secret.txt",
                "/static/vendor/blockly/._hidden.js",
            ):
                try:
                    urllib.request.urlopen(f"http://127.0.0.1:{port}{bad_path}", timeout=3.0)
                    assert False, f"Should have blocked {bad_path}"
                except urllib.error.HTTPError as exc:
                    assert exc.code in (403, 404)

            # Bad int param returns 400
            try:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/api/process/logs?name=rm_driver&tail=abc", timeout=3.0)
                assert False, "Should have returned 400"
            except urllib.error.HTTPError as exc:
                assert exc.code == 400
        finally:
            stop_evt.set()
            server.shutdown()
            server.server_close()


def test_motion_interlock_and_stop_drag_failure_preserves_flag():
    from types import SimpleNamespace
    from rm_debug_ui.ros_bridge import DebugUiRosBridge

    class FailingStopDrag:
        def start_drag(self, mode="multi_6d", singular_wall=True):
            return {"ok": True, "mode": mode, "message": "started"}

        def stop_drag(self):
            return {"ok": False, "message": "TCP timeout"}

    class MockPm:
        def __init__(self):
            self.running = {"spacemouse": False, "orchestrator": False}

        def statuses(self):
            return {k: {"running": v} for k, v in self.running.items()}

        def start(self, name, opts=None):
            self.running[name] = True
            return {"ok": True, "message": f"{name} started"}

        def stop(self, name):
            self.running[name] = False
            return {"ok": True, "message": f"{name} stopped"}

    pm = MockPm()
    stub = SimpleNamespace(
        _lock=threading.Lock(),
        _mode_lock=threading.Lock(),
        _graph_lock=threading.Lock(),
        _last_rx={"robot": time.monotonic()},
        _events=[],
        _drag=FailingStopDrag(),
        process_manager=pm,
        _cli_traj_rep=SimpleNamespace(service_is_ready=lambda: False),
        _cli_tool=SimpleNamespace(service_is_ready=lambda: False),
        _pub_stop=SimpleNamespace(publish=lambda _m: None),
        _joints_rad=[0.1, -0.2, 0.8, 0.0, 1.2, 0.0],
        _joint_error_codes=[0] * 6,
        _task_runner={"state": "IDLE"},
        _teach={
            "active": True, "session_name": "s1", "control_mode": "hand_drag",
            "drag_active": True, "drag_mode": "multi_6d", "singular_wall": True,
            "steps": [], "checkpoints": [], "endpoint": None, "endpoint_locked": False,
            "blockly_state": None, "last_saved_dir": "", "spacemouse_started_by_teach": False,
        },
        log_event=lambda *_a, **_k: None,
        count_publishers=lambda _t: 0,
    )
    for mname in (
        "_is_robot_fresh_unlocked", "_is_motion_cmd_online", "_wait_motion_cmd_quiet",
        "_teach_snapshot_unlocked", "_publish_stop_once", "cleanup_module_cache",
        "check_external_motion_publishers", "check_motion_owner_conflict",
        "_teach_set_mode_impl", "teach_set_mode", "call_emergency_stop",
        "_call_trajectory_replay_play", "call_trajectory_replay",
    ):
        setattr(stub, mname, getattr(DebugUiRosBridge, mname).__get__(stub, SimpleNamespace))

    # 1) Motion interlock blocks spacemouse and replay while drag_active=True
    assert stub.check_motion_owner_conflict("spacemouse") is not None
    rep_res = stub.call_trajectory_replay({"action": "play", "trajectory_dir": "/tmp/x", "speed_scale": 0.2})
    assert rep_res["ok"] is False

    # 2) stop_drag failure on idle exit MUST keep drag_active=True!
    idle_res = stub.teach_set_mode({"mode": "idle"})
    assert idle_res["ok"] is False
    assert idle_res["teach"]["drag_active"] is True

    # 3) stop_drag failure on estop MUST keep drag_active=True!
    stub.call_emergency_stop()
    assert stub._teach["drag_active"] is True


def test_drag_controller_skips_missing_command_frames():
    import socket
    from rm_debug_ui.drag_controller import RealManDragController

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    port = srv.getsockname()[1]
    srv.listen(2)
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
                conn.recv(4096)
                # Frame missing "command" key must be skipped!
                conn.sendall(b'{"set_state":false,"noise":123}\r\n')
                conn.sendall(b'{"command":"stop_drag_teach","drag_teach":true}\r\n')
            finally:
                conn.close()

    th = threading.Thread(target=serve, daemon=True)
    th.start()
    try:
        dc = RealManDragController(host="127.0.0.1", port=port, timeout_s=2.0)
        res = dc.stop_drag()
        assert res["ok"] is True, res
    finally:
        stop_evt.set()
        srv.close()
        th.join(timeout=1.0)


def test_screw_hole_normalization_and_blockly_upgrade():
    import json
    from rm_debug_ui.yaml_store import YamlConfigStore, normalize_step_fields

    st = normalize_step_fields(
        {
            "id": "blk_s1",
            "name": "孔1",
            "kind": "screw_hole",
            "has_pose": True,
            "joints_rad": [-0.03, 0.22, 1.35, 0.03, 1.57, -3.14],
            "tool": "screwdriver",
            "tool_action": "next",
            "approach_offset_mm": 65.0,
            "tool_params": {"torque_timeout_s": 12.5, "stop_after": True},
        }
    )
    assert st["skill"] == "screw_hole"
    assert st["approach_offset_mm"] == 65.0
    assert st["tool_params"]["approach_offset_mm"] == 65.0
    assert st["tool_params"]["torque_timeout_s"] == 12.5
    assert st["tool_params"]["stop_after"] is True
    assert st["stop_at_point"] is True

    st_stop = normalize_step_fields(
        {
            "id": "blk_stop",
            "name": "螺丝刀安全停止",
            "kind": "tool",
            "has_pose": False,
            "tool": "screwdriver",
            "tool_action": "stop",
        }
    )
    assert st_stop["skill"] == "screwdriver_stop"

    bw_js = (
        Path.home()
        / "Desktop/robot_arm_dev/rm_screw_ws/src/rm_debug_ui/rm_debug_ui/static/blockly_workspace.js"
    ).read_text(encoding="utf-8")
    assert "B.Blocks.rm_screw_hole" in bw_js
    assert "B.Blocks.rm_screwdriver_stop" in bw_js
    assert "'screw_hole'" in bw_js

    # Verify CLI expansion produces >= 3 waypoints (上方 -> 下探 -> 抬升) for a single screw_hole
    with tempfile.TemporaryDirectory() as tmpdir:
        store = YamlConfigStore(
            workspace_src_dir=str(Path.home() / "Desktop/robot_arm_dev/rm_screw_ws/src"),
            trajectories_root=tmpdir,
        )
        tdir = Path(tmpdir) / "one_hole_test"
        tdir.mkdir(parents=True, exist_ok=True)
        (tdir / "taught_waypoints.json").write_text(
            json.dumps({"schema_version": 2, "steps": [st]}),
            encoding="utf-8",
        )
        res = store.plan_trajectory_dir(str(tdir), tool_profile="screwdriver")
        if res.get("planned") is False and "未找到 plan_waypoints_cli" in str(res.get("message", "")):
            return
        assert res["ok"] is True, res
        pm = res.get("plan_metrics") or res.get("metrics") or res
        assert pm.get("waypoint_count", 0) >= 3, res


def test_blockly_events_disabled_during_load_and_single_hole_save_steps():
    from rm_debug_ui.yaml_store import YamlConfigStore

    bw_js = (
        Path.home()
        / "Desktop/robot_arm_dev/rm_screw_ws/src/rm_debug_ui/rm_debug_ui/static/blockly_workspace.js"
    ).read_text(encoding="utf-8")
    assert "function withEventsDisabled(fn)" in bw_js
    assert "B.Events.disable()" in bw_js
    assert "B.Events.enable()" in bw_js
    assert bw_js.count("withEventsDisabled(") >= 7
    assert "sameParent && sameInput" in bw_js
    assert "POSE_SUMMARY" in bw_js and "TASK_NAME" in bw_js

    with tempfile.TemporaryDirectory() as tmpdir:
        store = YamlConfigStore(
            workspace_src_dir=str(Path.home() / "Desktop/robot_arm_dev/rm_screw_ws/src"),
            trajectories_root=tmpdir,
        )
        tdir = Path(tmpdir) / "one_hole_save_steps"
        tdir.mkdir(parents=True, exist_ok=True)
        step = {
            "id": "blk_h1",
            "name": "孔1",
            "kind": "screw_hole",
            "skill": "screw_hole",
            "has_pose": True,
            "joints_rad": [-0.03, 0.22, 1.35, 0.03, 1.57, -3.14],
            "tool": "screwdriver",
            "tool_action": "next",
            "approach_offset_mm": 50.0,
            "tool_params": {"approach_offset_mm": 50.0, "torque_timeout_s": 8.0, "stop_after": False},
        }
        res = store.save_trajectory_steps(str(tdir), [step], replan=True, tool_profile="screwdriver")
        if res.get("planned") is False and "未找到 plan_waypoints_cli" in str(res.get("message", "")):
            return
        assert res["ok"] is True, res
        assert res["planned"] is True, res
        assert res["plan_stale"] is False, res
        assert (res.get("plan_metrics") or {}).get("waypoint_count", 0) >= 3, res


def test_tool_change_screwdriver_not_misclassified_as_screw_hole():
    from rm_debug_ui.yaml_store import normalize_step_fields

    for raw_skill in (None, "screw_hole"):
        payload = {
            "id": "st_tc_scr",
            "name": "切换工具·螺丝刀",
            "kind": "tool_change",
            "task": "change_tool",
            "tool": "screwdriver",
            "tool_action": "mount_auto",
            "has_pose": False,
        }
        if raw_skill is not None:
            payload["skill"] = raw_skill
        norm = normalize_step_fields(payload)
        assert norm["skill"] == "tool_change", norm
        assert "placeholder" not in norm
        assert "torque_timeout_s" not in norm.get("tool_params", {})


def test_emergency_stop_tool_gating_prevents_spurious_rs485_and_torque_feed():
    from types import SimpleNamespace
    from rm_debug_ui.ros_bridge import DebugUiRosBridge

    def run_case(tool_state):
        calls = []

        class _Cli:
            def service_is_ready(self):
                return True

        def _fake_call(_cli, req, timeout_s=0.8):
            calls.append((req.target, req.action))
            return SimpleNamespace(success=True, message="ok")

        stub = SimpleNamespace(
            _lock=threading.Lock(),
            _tool_state=tool_state,
            _teach={"drag_active": False, "control_mode": "idle"},
            _cli_traj_rep=SimpleNamespace(service_is_ready=lambda: False),
            _cli_tool=_Cli(),
            process_manager=SimpleNamespace(statuses=lambda: {}),
            _publish_stop_once=lambda: None,
            _call_service_sync=_fake_call,
            cleanup_module_cache=lambda _n: None,
            log_event=lambda *_a, **_k: None,
        )
        res = DebugUiRosBridge.call_emergency_stop(stub)
        return res, calls

    # Case 1: empty_quicklink idle -> ZERO /tool_manager/control calls
    res1, calls1 = run_case({
        "active_tool_id": "empty_quicklink",
        "state_valid": True,
        "screwdriver_running": False,
        "screwdriver_torque": False,
    })
    assert res1["ok"] is True and calls1 == [], (res1, calls1)

    # Case 2: screwdriver running with torque reached -> ZERO calls + guard message
    res2, calls2 = run_case({
        "active_tool_id": "screwdriver",
        "state_valid": True,
        "screwdriver_running": True,
        "screwdriver_torque": True,
    })
    assert res2["ok"] is True and calls2 == [] and "保持防误送钉" in res2["message"], (res2, calls2)

    # Case 3: screwdriver running without torque -> ONLY screwdriver.stop
    res3, calls3 = run_case({
        "active_tool_id": "screwdriver",
        "state_valid": True,
        "screwdriver_running": True,
        "screwdriver_torque": False,
    })
    assert res3["ok"] is True and calls3 == [("screwdriver", "stop")], (res3, calls3)

    # Case 4: suction mounted & valid -> ONLY suction.stop
    res4, calls4 = run_case({
        "active_tool_id": "suction_evs01",
        "state_valid": True,
        "screwdriver_running": False,
        "screwdriver_torque": False,
    })
    assert res4["ok"] is True and calls4 == [("suction", "stop")], (res4, calls4)


def test_call_service_sync_handles_destroyable_and_shutdown_gracefully():
    from types import SimpleNamespace
    from rm_debug_ui.ros_bridge import DebugUiRosBridge

    class _OkCli:
        def wait_for_service(self, timeout_sec=0.5):
            return True

        def call_async(self, _req):
            raise AssertionError("should not be called when shutting down")

    class _DestroyWaitCli:
        def wait_for_service(self, timeout_sec=0.5):
            raise RuntimeError("cannot use Destroyable because destruction was requested")

        def call_async(self, _req):
            return None

    class _DestroyCallCli:
        def wait_for_service(self, timeout_sec=0.5):
            return True

        def call_async(self, _req):
            raise RuntimeError("cannot use Destroyable because destruction was requested")

    shut_evt = threading.Event()
    shut_evt.set()
    stub_shut = SimpleNamespace(_shutting_down=shut_evt)
    assert DebugUiRosBridge._call_service_sync(stub_shut, _OkCli(), object(), timeout_s=0.5) is None

    live_stub = SimpleNamespace(_shutting_down=threading.Event())
    assert DebugUiRosBridge._call_service_sync(live_stub, _DestroyWaitCli(), object(), timeout_s=0.5) is None
    assert DebugUiRosBridge._call_service_sync(live_stub, _DestroyCallCli(), object(), timeout_s=0.5) is None
