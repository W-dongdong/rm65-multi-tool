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
