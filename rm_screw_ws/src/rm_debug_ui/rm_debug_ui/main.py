"""Entry point for rm_debug_ui ROS 2 node + embedded HTTP/SSE server."""

import atexit
import os
from pathlib import Path
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor

from rm_debug_ui.process_manager import ProcessManager
from rm_debug_ui.ros_bridge import DebugUiRosBridge
from rm_debug_ui.web_server import create_http_server
from rm_debug_ui.yaml_store import YamlConfigStore


def main(args=None) -> None:
    rclpy.init(args=args)

    # Lightweight parameter holder before creating full bridge
    cfg_node = rclpy.create_node("rm_debug_ui_bootstrap")
    cfg_node.declare_parameter("host", "0.0.0.0")
    cfg_node.declare_parameter("port", 8088)
    cfg_node.declare_parameter(
        "workspace_src_dir",
        os.path.expanduser("~/Desktop/robot_arm_dev/rm_screw_ws/src"),
    )
    cfg_node.declare_parameter(
        "trajectories_root",
        os.path.expanduser("~/Desktop/robot_arm/trajectories_recording"),
    )
    cfg_node.declare_parameter(
        "recordings_root",
        os.path.expanduser("~/Desktop/robot_arm/data_recording"),
    )
    cfg_node.declare_parameter("robot_ip", "192.168.1.18")
    cfg_node.declare_parameter("robot_port", 8080)

    host = str(cfg_node.get_parameter("host").value)
    port = int(cfg_node.get_parameter("port").value)
    ws_src = str(cfg_node.get_parameter("workspace_src_dir").value)
    traj_root = str(cfg_node.get_parameter("trajectories_root").value)
    rec_root = str(cfg_node.get_parameter("recordings_root").value)
    robot_ip = str(cfg_node.get_parameter("robot_ip").value)
    robot_port = int(cfg_node.get_parameter("robot_port").value)
    cfg_node.destroy_node()

    pm = ProcessManager(recordings_root=rec_root)
    atexit.register(pm.stop_all)

    yaml_store = YamlConfigStore(ws_src, traj_root, rec_root)
    bridge = DebugUiRosBridge(pm, yaml_store, robot_ip=robot_ip, robot_port=robot_port)

    index_html = Path(__file__).resolve().parent / "static" / "index.html"
    server = create_http_server(host, port, bridge, pm, yaml_store, index_html)

    exec_ros = MultiThreadedExecutor(num_threads=4)
    exec_ros.add_node(bridge)
    ros_thread = threading.Thread(target=exec_ros.spin, daemon=True)
    ros_thread.start()

    bridge.get_logger().info(
        f"RM65-6F Debug UI running at http://{host}:{port} (ws_src={ws_src})"
    )
    try:
        server.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.get_logger().info("Shutting down rm_debug_ui and managed subprocesses...")
        bridge.safe_shutdown()
        server.server_close()
        pm.stop_all()
        exec_ros.shutdown()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
