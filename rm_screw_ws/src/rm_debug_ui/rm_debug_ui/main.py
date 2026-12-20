"""Entry point for rm_debug_ui ROS 2 node + embedded HTTP/SSE server."""

import atexit
from pathlib import Path
import signal
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from rm_debug_ui.drag_controller import RealManDragController
from rm_debug_ui.process_manager import ProcessManager
from rm_debug_ui.ros_bridge import DebugUiRosBridge
from rm_debug_ui.web_server import create_http_server
from rm_debug_ui.yaml_store import YamlConfigStore, resolve_repo_root


def main(args=None) -> None:
    rclpy.init(args=args)

    # Declare parameters directly on the single rm_debug_ui_node (no separate bootstrap node)
    bridge = DebugUiRosBridge(None, None, declare_node_params=True)

    host = str(bridge.get_parameter("host").value)
    port = int(bridge.get_parameter("port").value)
    ws_src_param = str(bridge.get_parameter("workspace_src_dir").value or "").strip()
    traj_root_param = str(bridge.get_parameter("trajectories_root").value or "").strip()
    rec_root_param = str(bridge.get_parameter("recordings_root").value or "").strip()
    robot_ip = str(bridge.get_parameter("robot_ip").value or "192.168.1.18").strip()
    robot_port = int(bridge.get_parameter("robot_port").value or 8080)

    repo_root = resolve_repo_root(ws_src_hint=ws_src_param)
    ws_src = ws_src_param or str(repo_root / "rm_screw_ws" / "src")
    traj_root = traj_root_param or str(repo_root / "trajectories_recording")
    rec_root = rec_root_param or str(repo_root / "data_recording")

    pm = ProcessManager(
        recordings_root=rec_root,
        trajectories_root=traj_root,
        robot_ip=robot_ip,
        robot_port=robot_port,
        workspace_src_dir=ws_src,
    )
    atexit.register(pm.stop_all)

    yaml_store = YamlConfigStore(ws_src, traj_root, rec_root)
    bridge.process_manager = pm
    bridge.yaml_store = yaml_store
    bridge._drag = RealManDragController(host=robot_ip, port=robot_port)

    shutdown_event = threading.Event()
    index_html = Path(__file__).resolve().parent / "static" / "index.html"
    server = create_http_server(
        host,
        port,
        bridge,
        pm,
        yaml_store,
        index_html,
        shutdown_event=shutdown_event,
    )

    def _request_shutdown(_signum=None, _frame=None) -> None:
        if not shutdown_event.is_set():
            shutdown_event.set()
            threading.Thread(target=server.shutdown, daemon=True).start()

    try:
        signal.signal(signal.SIGTERM, _request_shutdown)
    except Exception:
        pass

    exec_ros = MultiThreadedExecutor(num_threads=4)
    exec_ros.add_node(bridge)
    ros_thread = threading.Thread(target=exec_ros.spin, daemon=True)
    ros_thread.start()

    bridge.get_logger().info(
        f"RM65-6F Debug UI running at http://{host}:{port} (repo={repo_root}, ws_src={ws_src})"
    )
    try:
        server.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        pass
    finally:
        shutdown_event.set()
        bridge.get_logger().info("Shutting down rm_debug_ui and managed subprocesses...")
        bridge.safe_shutdown()
        server.server_close()
        time.sleep(0.15)
        pm.stop_all()
        exec_ros.shutdown()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
