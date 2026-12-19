#!/usr/bin/env python3
"""Single-shot QuickLink L2 (ID=83) unlock/lock timing & full register test.

Safety:
- Always verifies 0x0001 == 0 (tool power OFF) before sending 05H 0x0000 = 0 (unlock).
- At most ONE 05H write per transition (zero blind retry loops).
- Zero robot arm motion.
"""

import json
import sys
import threading
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_parameters

from rm_ros_interfaces.msg import (
    Modbusreaddata,
    Modbusrtureadparams,
    Modbusrtuwriteparams,
)
from std_msgs.msg import Bool


def decode_regs(raw: List[int], count: int) -> List[int]:
    if count == 1 and raw:
        return [int(raw[0]) & 0xFFFF]
    if len(raw) == count * 2:
        return [((int(raw[2 * i]) & 0xFF) << 8) | (int(raw[2 * i + 1]) & 0xFF) for i in range(count)]
    return []


def decode_bits(raw: List[int], count: int) -> List[int]:
    if not raw:
        return []
    if len(raw) >= count:
        return [1 if int(raw[i]) else 0 for i in range(count)]
    return [((int(raw[i // 8]) >> (i % 8)) & 0x01) for i in range(count)]


class QuickLinkTester(Node):
    def __init__(self, slave_id: int = 83, port_type: int = 1):
        super().__init__("quicklink_single_shot_tester")
        self.slave_id = slave_id
        self.port_type = port_type
        qos = qos_profile_parameters
        self._lock = threading.Lock()
        self._ev = threading.Event()
        self._expect: Optional[str] = None
        self._raw: Optional[List[int]] = None
        self._ok: bool = False

        self.p_rc = self.create_publisher(Modbusrtureadparams, "rm_driver/read_modbus_rtu_coils_cmd", qos)
        self.p_rd = self.create_publisher(Modbusrtureadparams, "rm_driver/read_modbus_rtu_input_status_cmd", qos)
        self.p_rh = self.create_publisher(Modbusrtureadparams, "rm_driver/read_modbus_rtu_holding_registers_cmd", qos)
        self.p_wc = self.create_publisher(Modbusrtuwriteparams, "rm_driver/write_modbus_rtu_coils_cmd", qos)

        self.create_subscription(Modbusreaddata, "rm_driver/read_modbus_rtu_coils_result", lambda m: self._on_r("01H", m), qos)
        self.create_subscription(Modbusreaddata, "rm_driver/read_modbus_rtu_input_status_result", lambda m: self._on_r("02H", m), qos)
        self.create_subscription(Modbusreaddata, "rm_driver/read_modbus_rtu_holding_registers_result", lambda m: self._on_r("03H", m), qos)
        self.create_subscription(Bool, "rm_driver/write_modbus_rtu_coils_result", lambda m: self._on_b("05H", m), qos)

    def _on_r(self, k: str, m: Modbusreaddata) -> None:
        with self._lock:
            if self._expect != k:
                return
            self._ok = bool(m.state)
            self._raw = list(m.read_data)
            self._expect = None
            self._ev.set()

    def _on_b(self, k: str, m: Bool) -> None:
        with self._lock:
            if self._expect != k:
                return
            self._ok = bool(m.data)
            self._expect = None
            self._ev.set()

    def wait_ready(self, timeout_s: float = 3.0) -> bool:
        dl = time.monotonic() + timeout_s
        while time.monotonic() < dl:
            if (
                self.p_rc.get_subscription_count() > 0
                and self.p_rd.get_subscription_count() > 0
                and self.p_rh.get_subscription_count() > 0
                and self.p_wc.get_subscription_count() > 0
            ):
                time.sleep(0.15)
                return True
            time.sleep(0.05)
        return False

    def read_bits(self, fc: str, addr: int, count: int, timeout_s: float = 1.2) -> Optional[List[int]]:
        time.sleep(0.08)
        with self._lock:
            self._ev.clear()
            self._expect = fc
            self._ok = False
            self._raw = None
        cmd = Modbusrtureadparams()
        cmd.device, cmd.type, cmd.address, cmd.num = self.slave_id, self.port_type, addr, count
        (self.p_rc if fc == "01H" else self.p_rd).publish(cmd)
        if not self._ev.wait(timeout_s):
            with self._lock:
                self._expect = None
            return None
        return decode_bits(self._raw or [], count) if self._ok else None

    def read_holding(self, addr: int, count: int, timeout_s: float = 1.2) -> Optional[List[int]]:
        time.sleep(0.08)
        with self._lock:
            self._ev.clear()
            self._expect = "03H"
            self._ok = False
            self._raw = None
        cmd = Modbusrtureadparams()
        cmd.device, cmd.type, cmd.address, cmd.num = self.slave_id, self.port_type, addr, count
        self.p_rh.publish(cmd)
        if not self._ev.wait(timeout_s):
            with self._lock:
                self._expect = None
            return None
        if not self._ok or not self._raw:
            return None
        out = decode_regs(self._raw, count)
        return out if len(out) == count else None

    def write_coil(self, addr: int, val: int, timeout_s: float = 4.0):
        time.sleep(0.10)
        with self._lock:
            self._ev.clear()
            self._expect = "05H"
            self._ok = False
        cmd = Modbusrtuwriteparams()
        cmd.device, cmd.type, cmd.address, cmd.num = self.slave_id, self.port_type, addr, 1
        cmd.data = [1 if val else 0]
        t0 = time.monotonic()
        self.p_wc.publish(cmd)
        done = self._ev.wait(timeout_s)
        dt_ms = (time.monotonic() - t0) * 1000.0
        if not done:
            with self._lock:
                self._expect = None
            return False, dt_ms, "TIMEOUT"
        return self._ok, dt_ms, ("OK" if self._ok else "STATE_FALSE")

    def dump_ql(self, label: str) -> Dict:
        coils = self.read_bits("01H", 0x0000, 2)
        inputs = self.read_bits("02H", 0x0000, 2)
        regs = self.read_holding(0x0000, 6)
        snap = {
            "label": label,
            "coils_01H_lock_pwr": coils,
            "inputs_02H_lock_pwr": inputs,
            "holding_03H_0000_0005": regs,
        }
        if regs:
            fw = regs[1]
            snap["decoded"] = {
                "temp_c": regs[0],
                "firmware_hex": f"0x{fw:04X}",
                "firmware_ver": f"V{(fw >> 8) & 0xFF}.{fw & 0xFF}",
                "slave_id": regs[2],
                "baud_code": regs[3],
                "error_code": regs[4],
                "lock_detail": regs[5],
            }
        print(f"[SNAP {label}] {json.dumps(snap, ensure_ascii=False)}")
        return snap


def main() -> int:
    rclpy.init()
    n = QuickLinkTester(83, 1)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    report = {"events": [], "snapshots": []}
    try:
        if not n.wait_ready(3.5):
            print("[ERR] rm_driver topics not ready")
            return 1
        s0 = n.dump_ql("Initial")
        report["snapshots"].append(s0)
        if s0["coils_01H_lock_pwr"] is None:
            print("[ERR] QuickLink ID=83 did not respond")
            return 2

        lock0, pwr0 = s0["coils_01H_lock_pwr"]
        if lock0 == 1:
            if pwr0 == 1:
                ok, ms, st = n.write_coil(0x0001, 0, timeout_s=2.0)
                print(f"[CMD power_off 0x0001=0] ok={ok} status={st} elapsed={ms:.1f}ms")
                report["events"].append({"cmd": "power_off", "ok": ok, "status": st, "elapsed_ms": round(ms, 1)})
                time.sleep(0.2)
                sp = n.dump_ql("After_PowerOff")
                report["snapshots"].append(sp)
                if not ok or not sp["coils_01H_lock_pwr"] or sp["coils_01H_lock_pwr"][1] != 0:
                    print("[ABORT] Tool power not confirmed OFF; refusing unlock!")
                    return 3

            ok, ms, st = n.write_coil(0x0000, 0, timeout_s=4.0)
            print(f"[CMD unlock 0x0000=0] ok={ok} status={st} elapsed={ms:.1f}ms")
            report["events"].append({"cmd": "unlock", "ok": ok, "status": st, "elapsed_ms": round(ms, 1)})
            time.sleep(0.5)
            su = n.dump_ql("After_Unlock")
            report["snapshots"].append(su)

            time.sleep(2.0)
            ok, ms, st = n.write_coil(0x0000, 1, timeout_s=4.0)
            print(f"[CMD lock 0x0000=1] ok={ok} status={st} elapsed={ms:.1f}ms")
            report["events"].append({"cmd": "lock", "ok": ok, "status": st, "elapsed_ms": round(ms, 1)})
            time.sleep(0.5)
            sl = n.dump_ql("After_Lock")
            report["snapshots"].append(sl)
        else:
            ok, ms, st = n.write_coil(0x0000, 1, timeout_s=4.0)
            print(f"[CMD lock 0x0000=1] ok={ok} status={st} elapsed={ms:.1f}ms")
            report["events"].append({"cmd": "lock", "ok": ok, "status": st, "elapsed_ms": round(ms, 1)})
            time.sleep(0.5)
            sl = n.dump_ql("After_Lock")
            report["snapshots"].append(sl)

        with open("/tmp/quicklink_unlock_lock_test.json", "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2, ensure_ascii=False)
        return 0
    finally:
        ex.shutdown()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
