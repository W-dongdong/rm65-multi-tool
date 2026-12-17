from contextlib import contextmanager
import threading
import time
from typing import Iterator, Tuple

import rclpy
from rclpy.node import Node
from rm_screw_interfaces.srv import RecordControl


class DataRecorderClient:
    """Reusable Python client wrapper for /data_recorder/control service."""

    def __init__(self, node: Node, service_name: str = "/data_recorder/control") -> None:
        self._node = node
        self._service_name = service_name
        self._client = node.create_client(RecordControl, service_name)

    def wait_for_service(self, timeout_sec: float = 5.0) -> bool:
        return self._client.wait_for_service(timeout_sec=timeout_sec)

    def _call(self, request: RecordControl.Request, timeout_sec: float) -> Tuple[bool, str, str]:
        if not self._client.wait_for_service(timeout_sec=min(timeout_sec, 3.0)):
            return False, "", f"Service '{self._service_name}' not available"

        future = self._client.call_async(request)

        # If an external executor is spinning this node in another thread, wait via Event;
        # otherwise pump this node's callbacks locally until completion or timeout.
        executor = self._node.executor
        has_active_executor = executor is not None and (self._node in executor.get_nodes())
        if has_active_executor:
            done_event = threading.Event()
            future.add_done_callback(lambda _: done_event.set())
            if future.done():
                done_event.set()
            if not done_event.wait(timeout=timeout_sec):
                return False, "", f"Service call timed out after {timeout_sec:.1f}s"
        else:
            deadline = time.monotonic() + timeout_sec
            while rclpy.ok() and not future.done():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False, "", f"Service call timed out after {timeout_sec:.1f}s"
                rclpy.spin_once(self._node, timeout_sec=min(0.05, remaining))

        if not future.done() or future.result() is None:
            exc = future.exception()
            return False, "", f"Service call failed: {exc}"

        res = future.result()
        return bool(res.success), str(res.bag_path), str(res.message)

    def start_recording(
        self,
        session_name: str = "",
        include_depth: bool = False,
        timeout_sec: float = 5.0,
    ) -> Tuple[bool, str, str]:
        req = RecordControl.Request()
        req.start = True
        req.session_name = session_name
        req.include_depth = bool(include_depth)
        return self._call(req, timeout_sec=timeout_sec)

    def stop_recording(self, timeout_sec: float = 10.0) -> Tuple[bool, str, str]:
        req = RecordControl.Request()
        req.start = False
        req.session_name = ""
        req.include_depth = False
        return self._call(req, timeout_sec=timeout_sec)

    @contextmanager
    def record_session(
        self,
        session_name: str = "",
        include_depth: bool = False,
        timeout_sec: float = 5.0,
        stop_timeout_sec: float = 10.0,
    ) -> Iterator[str]:
        ok, bag_path, msg = self.start_recording(
            session_name=session_name,
            include_depth=include_depth,
            timeout_sec=timeout_sec,
        )
        if not ok:
            raise RuntimeError(f"Failed to start recording: {msg}")
        try:
            yield bag_path
        finally:
            stop_ok, _, stop_msg = self.stop_recording(timeout_sec=stop_timeout_sec)
            if not stop_ok:
                self._node.get_logger().error(
                    f"DataRecorderClient failed to stop recording cleanly: {stop_msg}"
                )
