#!/usr/bin/env python3
"""CTAG2F90-D (ID=1) live Modbus-RTU register discovery & motion diff probe.

Uses RM65-6FB Gen-3 rm_driver Modbus topics (ParametersQoS).
Strictly NEVER writes QuickLink (ID=83) coils and NEVER publishes arm motion commands.
"""

import argparse
import json
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_parameters

from rm_ros_interfaces.msg import (
    Modbusreaddata,
    Modbusrtureadparams,
    Modbusrtuwriteparams,
    RS485params,
)
from std_msgs.msg import Bool


def to_s16(u: int) -> int:
    u = int(u) & 0xFFFF
    return u - 0x10000 if (u & 0x8000) else u


def to_s32_be(hi: int, lo: int) -> int:
    u = ((int(hi) & 0xFFFF) << 16) | (int(lo) & 0xFFFF)
    return u - 0x100000000 if (u & 0x80000000) else u


def decode_regs(raw_data: List[int], expected_count: int) -> List[int]:
    if expected_count <= 0:
        return []
    if expected_count == 1:
        return [int(raw_data[0]) & 0xFFFF]
    if len(raw_data) == expected_count * 2:
        return [
            ((int(raw_data[2 * i]) & 0xFF) << 8) | (int(raw_data[2 * i + 1]) & 0xFF)
            for i in range(expected_count)
        ]
    # Gen-3 rm_driver clamps num > 12 to 12; reject mismatched lengths loudly.
    return []


def decode_coils(raw_data: List[int], expected_count: int) -> List[int]:
    if expected_count <= 0 or not raw_data:
        return []
    if len(raw_data) >= expected_count:
        return [1 if int(raw_data[i]) else 0 for i in range(expected_count)]
    out: List[int] = []
    for i in range(expected_count):
        b_idx = i // 8
        if b_idx < len(raw_data):
            out.append((int(raw_data[b_idx]) >> (i % 8)) & 0x01)
        else:
            out.append(0)
    return out


SCAN_RANGES: List[Tuple[int, int]] = [
    (0x0000, 0x003F),
    (0x0100, 0x013F),
    (0x0200, 0x023F),
    (0x0300, 0x033F),
    (0x0400, 0x043F),
    (0x0500, 0x053F),
    (0x0600, 0x063F),
    (0x0700, 0x073F),
    (0x0800, 0x081F),
    (0x1000, 0x101F),
    (0x2000, 0x201F),
]


class GripperProbeNode(Node):
    def __init__(self, port_type: int = 1, controller_type: int = 3, min_gap_s: float = 0.045):
        super().__init__("gripper_90d_probe_node")
        self.port_type = port_type
        self.controller_type = controller_type
        self.min_gap_s = min_gap_s
        self._last_tx = 0.0

        qos = qos_profile_parameters
        self._lock = threading.Lock()
        self._ev = threading.Event()
        self._expected_kind: Optional[str] = None
        self._read_raw: Optional[List[int]] = None
        self._read_ok: bool = False
        self._bool_ok: bool = False

        self.pub_set_rs485 = self.create_publisher(
            RS485params, "rm_driver/set_tool_rs485_mode_cmd", qos
        )
        self.pub_read_coils = self.create_publisher(
            Modbusrtureadparams, "rm_driver/read_modbus_rtu_coils_cmd", qos
        )
        self.pub_read_holding = self.create_publisher(
            Modbusrtureadparams, "rm_driver/read_modbus_rtu_holding_registers_cmd", qos
        )
        self.pub_read_input = self.create_publisher(
            Modbusrtureadparams, "rm_driver/read_modbus_rtu_input_registers_cmd", qos
        )
        self.pub_write_regs = self.create_publisher(
            Modbusrtuwriteparams, "rm_driver/write_modbus_rtu_registers_cmd", qos
        )

        self.create_subscription(
            Bool,
            "rm_driver/set_tool_rs485_mode_result",
            lambda msg: self._on_bool("set_rs485", msg),
            qos,
        )
        self.create_subscription(
            Modbusreaddata,
            "rm_driver/read_modbus_rtu_coils_result",
            lambda msg: self._on_read("coils", msg),
            qos,
        )
        self.create_subscription(
            Modbusreaddata,
            "rm_driver/read_modbus_rtu_holding_registers_result",
            lambda msg: self._on_read("holding", msg),
            qos,
        )
        self.create_subscription(
            Modbusreaddata,
            "rm_driver/read_modbus_rtu_input_registers_result",
            lambda msg: self._on_read("input", msg),
            qos,
        )
        self.create_subscription(
            Bool,
            "rm_driver/write_modbus_rtu_registers_result",
            lambda msg: self._on_bool("write_regs", msg),
            qos,
        )

    def _on_bool(self, kind: str, msg: Bool) -> None:
        with self._lock:
            if self._expected_kind != kind:
                return
            self._bool_ok = bool(msg.data)
            self._expected_kind = None
            self._ev.set()

    def _on_read(self, kind: str, msg: Modbusreaddata) -> None:
        with self._lock:
            if self._expected_kind != kind:
                return
            self._read_raw = list(msg.read_data)
            self._read_ok = bool(getattr(msg, "state", True))
            self._expected_kind = None
            self._ev.set()

    def wait_for_driver(self, timeout_s: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if (
                self.pub_read_holding.get_subscription_count() > 0
                and self.pub_read_coils.get_subscription_count() > 0
                and self.pub_write_regs.get_subscription_count() > 0
            ):
                time.sleep(0.15)
                return True
            time.sleep(0.05)
        return False

    def _wait_gap(self) -> None:
        now = time.monotonic()
        elapsed = now - self._last_tx
        if elapsed < self.min_gap_s:
            time.sleep(self.min_gap_s - elapsed)
        self._last_tx = time.monotonic()

    def set_tool_rs485_mode(self, baudrate: int = 115200, timeout_s: int = 2) -> bool:
        self._wait_gap()
        with self._lock:
            self._ev.clear()
            self._expected_kind = "set_rs485"
            self._bool_ok = False
        msg = RS485params()
        msg.mode = 1
        msg.baudrate = baudrate
        msg.timeout = timeout_s
        self.pub_set_rs485.publish(msg)
        if not self._ev.wait(1.5):
            with self._lock:
                self._expected_kind = None
            return False
        return self._bool_ok

    def read_coils(
        self, slave_id: int, addr: int, count: int, timeout_s: float = 0.5
    ) -> Optional[List[int]]:
        self._wait_gap()
        with self._lock:
            self._ev.clear()
            self._expected_kind = "coils"
            self._read_raw = None
            self._read_ok = False
        cmd = Modbusrtureadparams()
        cmd.address = addr
        cmd.device = slave_id
        cmd.type = self.port_type
        cmd.num = count
        self.pub_read_coils.publish(cmd)
        if not self._ev.wait(timeout_s):
            with self._lock:
                self._expected_kind = None
            return None
        if not self._read_ok or not self._read_raw:
            return None
        return decode_coils(self._read_raw, count)

    def read_regs(
        self,
        fc: str,
        slave_id: int,
        addr: int,
        count: int,
        timeout_s: float = 0.5,
    ) -> Optional[List[int]]:
        assert fc in ("03H", "04H")
        kind = "holding" if fc == "03H" else "input"
        pub = self.pub_read_holding if fc == "03H" else self.pub_read_input
        self._wait_gap()
        with self._lock:
            self._ev.clear()
            self._expected_kind = kind
            self._read_raw = None
            self._read_ok = False
        cmd = Modbusrtureadparams()
        cmd.address = addr
        cmd.device = slave_id
        cmd.type = self.port_type
        cmd.num = count
        pub.publish(cmd)
        if not self._ev.wait(timeout_s):
            with self._lock:
                self._expected_kind = None
            return None
        if not self._read_ok or self._read_raw is None or len(self._read_raw) == 0:
            return None
        decoded = decode_regs(self._read_raw, count)
        if len(decoded) != count:
            return None
        return decoded

    def write_reg(
        self, slave_id: int, addr: int, value: int, timeout_s: float = 0.6
    ) -> bool:
        self._wait_gap()
        with self._lock:
            self._ev.clear()
            self._expected_kind = "write_regs"
            self._bool_ok = False
        cmd = Modbusrtuwriteparams()
        cmd.address = addr
        cmd.device = slave_id
        cmd.type = self.port_type
        cmd.num = 1
        cmd.data = [int(value) & 0xFFFF]
        self.pub_write_regs.publish(cmd)
        if not self._ev.wait(timeout_s):
            with self._lock:
                self._expected_kind = None
            return False
        return self._bool_ok


def check_quicklink(node: GripperProbeNode, ql_id: int = 83, allow_mode_init: bool = True) -> Tuple[bool, Optional[List[int]]]:
    coils = node.read_coils(ql_id, 0x0000, 2, timeout_s=0.6)
    if coils is None and allow_mode_init:
        print(f"[INFO] QuickLink ID={ql_id} silent; calling set_tool_rs485_mode(115200)...")
        ok = node.set_tool_rs485_mode(115200, 2)
        print(f"[INFO] set_tool_rs485_mode -> {ok}")
        time.sleep(0.2)
        coils = node.read_coils(ql_id, 0x0000, 2, timeout_s=0.6)
    if coils is None:
        print(f"[ERR] QuickLink ID={ql_id} did not respond on 01H 0x0000 (2 coils)")
        return False, None
    locked, power_on = coils[0], coils[1]
    print(f"[QL] ID={ql_id} coils: locked={locked}, power_on={power_on}")
    if locked != 1 or power_on != 1:
        print(f"[ERR] QuickLink safety check failed (locked={locked}, power_on={power_on}); aborting.")
        return False, coils
    return True, coils


def group_contiguous(addrs: List[int]) -> List[Tuple[int, int]]:
    if not addrs:
        return []
    addrs = sorted(set(addrs))
    blocks = []
    start = prev = addrs[0]
    for a in addrs[1:]:
        if a == prev + 1:
            prev = a
        else:
            blocks.append((start, prev))
            start = prev = a
    blocks.append((start, prev))
    return blocks


def run_scan_readonly(node: GripperProbeNode, slave_id: int, out_path: str, include_04h: bool = False) -> int:
    ok, ql_coils = check_quicklink(node, 83, allow_mode_init=True)
    if not ok:
        return 2

    results: Dict[str, Dict[str, int]] = {"03H": {}, "04H": {}}
    responding_blocks: List[Dict] = []

    fcs = ("03H", "04H") if include_04h else ("03H",)
    for fc in fcs:
        print(f"\n=== Scanning {fc} on gripper ID={slave_id} ===")
        for start, end in SCAN_RANGES:
            addr = start
            while addr <= end:
                chunk = min(12, end - addr + 1)
                vals = node.read_regs(fc, slave_id, addr, chunk, timeout_s=1.2)
                if vals is not None:
                    for i, v in enumerate(vals):
                        results[fc][f"0x{addr + i:04X}"] = v
                    print(f"  [{fc}] 0x{addr:04X}..0x{addr + chunk - 1:04X} OK (chunk={chunk})")
                elif start <= 0x073F:
                    # Fall back to 4-reg chunks
                    for sub in range(addr, addr + chunk, 4):
                        sub_len = min(4, addr + chunk - sub)
                        svals = node.read_regs(fc, slave_id, sub, sub_len, timeout_s=1.0)
                        if svals is not None:
                            for i, v in enumerate(svals):
                                results[fc][f"0x{sub + i:04X}"] = v
                            print(f"  [{fc}] 0x{sub:04X}..0x{sub + sub_len - 1:04X} OK (chunk={sub_len})")
                        elif 0x0500 <= sub <= 0x071F:
                            for single in range(sub, sub + sub_len):
                                xval = node.read_regs(fc, slave_id, single, 1, timeout_s=1.0)
                                if xval is not None:
                                    results[fc][f"0x{single:04X}"] = xval[0]
                                    print(f"  [{fc}] 0x{single:04X} OK (single) = {xval[0]} (s16={to_s16(xval[0])})")
                addr += chunk

    print("\n=== SCAN SUMMARY ===")
    for fc in ("03H", "04H"):
        addrs = sorted(int(k, 16) for k in results[fc].keys())
        blocks = group_contiguous(addrs)
        print(f"\n[{fc}] Total responding registers: {len(addrs)}")
        for b0, b1 in blocks:
            print(f"  Block 0x{b0:04X}..0x{b1:04X} ({b1 - b0 + 1} regs)")
            responding_blocks.append({"fc": fc, "start": b0, "end": b1})
            nz = []
            for a in range(b0, b1 + 1):
                u = results[fc][f"0x{a:04X}"]
                if u != 0:
                    nz.append(f"0x{a:04X}={u}({to_s16(u)})")
            if nz:
                for i in range(0, len(nz), 6):
                    print("    " + ", ".join(nz[i : i + 6]))
            else:
                print("    (all zeros)")

    # Print key 32-bit BE pairs for 0x0100, 0x0600, 0x0700 if present
    print("\n=== KEY 32-BIT BE PAIRS (03H) ===")
    h = results["03H"]
    for a in (0x0102, 0x0600, 0x0602, 0x0606, 0x0608, 0x0609, 0x060A, 0x060D):
        k0, k1 = f"0x{a:04X}", f"0x{a + 1:04X}"
        if k0 in h and k1 in h:
            print(f"  0x{a:04X}~0x{a + 1:04X}: u16=[{h[k0]}, {h[k1]}] -> s32_be={to_s32_be(h[k0], h[k1])}")

    payload = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "slave_id": slave_id,
        "quicklink_coils": ql_coils,
        "responding_blocks": responding_blocks,
        "registers": results,
    }
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    print(f"\nSaved scan to {out_path}")
    return 0


def build_tracked_chunks(scan_path: str) -> List[Tuple[str, int, int]]:
    """Build compact list of (fc, start, count) chunks for fast motion snapshots."""
    chunks: List[Tuple[str, int, int]] = []
    priority_windows = [
        (0x0000, 0x001F),
        (0x0100, 0x011F),
        (0x0400, 0x043F),
        (0x0500, 0x053F),
        (0x0600, 0x063F),
        (0x0700, 0x073F),
    ]
    try:
        with open(scan_path, "r", encoding="utf-8") as f:
            scan = json.load(f)
    except Exception:
        scan = {"responding_blocks": []}

    blocks = scan.get("responding_blocks", [])
    seen = set()

    def add_range(fc: str, s: int, e: int) -> None:
        a = s
        while a <= e:
            c = min(12, e - a + 1)
            key = (fc, a, c)
            if key not in seen:
                seen.add(key)
                chunks.append(key)
            a += c

    # First: any responding 03H inside priority windows
    for b in blocks:
        if b["fc"] == "03H":
            for ws, we in priority_windows:
                s = max(b["start"], ws)
                e = min(b["end"], we)
                if s <= e:
                    add_range("03H", s, e)
    # Second: ALL responding 04H blocks (usually small or critical)
    for b in blocks:
        if b["fc"] == "04H":
            add_range("04H", b["start"], b["end"])
    # Also include 03H 0x0100..0x011F & 0x0600..0x061F if missing
    if not any(fc == "03H" and s == 0x0100 for fc, s, _ in chunks):
        add_range("03H", 0x0100, 0x011F)
    if not any(fc == "03H" and s == 0x0600 for fc, s, _ in chunks):
        add_range("03H", 0x0600, 0x061F)

    # Cap at 36 chunks max so snapshots stay fast
    return chunks[:36]


def take_snapshot(
    node: GripperProbeNode, slave_id: int, chunks: List[Tuple[str, int, int]], label: str
) -> Dict[str, int]:
    t0 = time.monotonic()
    snap: Dict[str, int] = {}
    for fc, start, count in chunks:
        vals = node.read_regs(fc, slave_id, start, count, timeout_s=1.0)
        if vals is not None:
            for i, v in enumerate(vals):
                snap[f"{fc}:0x{start + i:04X}"] = v
    dt = (time.monotonic() - t0) * 1000.0
    print(f"  [SNAP] {label}: {len(snap)} regs in {dt:.0f} ms")
    return snap


def move_gripper(
    node: GripperProbeNode, slave_id: int, target_units: int, speed: int = 30, force: int = 30
) -> Dict[str, bool]:
    res = {}
    res["0x0102_hi"] = node.write_reg(slave_id, 0x0102, (target_units >> 16) & 0xFFFF)
    res["0x0103_lo"] = node.write_reg(slave_id, 0x0103, target_units & 0xFFFF)
    res["0x0104_spd"] = node.write_reg(slave_id, 0x0104, speed)
    res["0x0105_frc"] = node.write_reg(slave_id, 0x0105, force)
    res["0x0108_trg"] = node.write_reg(slave_id, 0x0108, 1)
    print(f"  [MOVE] target={target_units} spd={speed} frc={force} -> {res}")
    return res


def run_test_motion(
    node: GripperProbeNode, slave_id: int, scan_path: str, out_path: str
) -> int:
    ok, ql_pre = check_quicklink(node, 83, allow_mode_init=True)
    if not ok:
        return 2

    chunks = build_tracked_chunks(scan_path)
    print(f"\nTracking {len(chunks)} chunks per snapshot:")
    for fc, s, c in chunks:
        print(f"  {fc} 0x{s:04X}..0x{s + c - 1:04X} ({c})")

    # 1. Ensure enabled
    en = node.read_regs("03H", slave_id, 0x0100, 1)
    print(f"\n[INIT] 0x0100 enable = {en}")
    if en is None:
        print("[ERR] Cannot read 0x0100 on gripper; aborting.")
        return 3
    if en[0] == 0:
        w = node.write_reg(slave_id, 0x0100, 1)
        print(f"[INIT] write 0x0100=1 -> {w}")
        time.sleep(0.3)

    snapshots: Dict[str, Dict[str, int]] = {}
    moves: Dict[str, Dict[str, bool]] = {}

    # 2. Snap0_idle
    snapshots["Snap0_idle"] = take_snapshot(node, slave_id, chunks, "Snap0_idle")

    # 3. Move to 4500 (45 mm mid-stroke)
    moves["move_4500"] = move_gripper(node, slave_id, 4500, speed=30, force=30)
    time.sleep(0.15)
    snapshots["Snap1A_moving_4500"] = take_snapshot(node, slave_id, chunks, "Snap1A_moving_4500")
    time.sleep(2.5)
    snapshots["Snap1B_settled_4500"] = take_snapshot(node, slave_id, chunks, "Snap1B_settled_4500")

    # 4. Move to 0 (0 mm end-stop, empty jaws)
    moves["move_0"] = move_gripper(node, slave_id, 0, speed=30, force=30)
    time.sleep(0.15)
    snapshots["Snap2A_moving_0"] = take_snapshot(node, slave_id, chunks, "Snap2A_moving_0")
    time.sleep(2.5)
    snapshots["Snap2B_settled_0"] = take_snapshot(node, slave_id, chunks, "Snap2B_settled_0")

    # 5. Move to 9000 (90 mm opposite end-stop)
    moves["move_9000"] = move_gripper(node, slave_id, 9000, speed=30, force=30)
    time.sleep(0.15)
    snapshots["Snap3A_moving_9000"] = take_snapshot(node, slave_id, chunks, "Snap3A_moving_9000")
    time.sleep(2.5)
    snapshots["Snap3B_settled_9000"] = take_snapshot(node, slave_id, chunks, "Snap3B_settled_9000")

    # 6. Force & speed register check (NO trigger)
    print("\n[CHECK] Force/speed register readback (no trigger):")
    w_spd = node.write_reg(slave_id, 0x0104, 40)
    w_frc = node.write_reg(slave_id, 0x0105, 25)
    ctrl_rb = []
    for a, c in ((0x0100, 12), (0x010C, 12), (0x0118, 8)):
        part = node.read_regs("03H", slave_id, a, c)
        if part:
            ctrl_rb.extend(part)
        else:
            ctrl_rb.extend([None] * c)
    print(f"  write 0x0104=40 -> {w_spd}, 0x0105=25 -> {w_frc}")
    if ctrl_rb:
        print(f"  0x0100..0x010F: {ctrl_rb[:16]}")
        print(f"  0x0110..0x011F: {ctrl_rb[16:]}")
    node.write_reg(slave_id, 0x0104, 50)
    node.write_reg(slave_id, 0x0105, 50)

    # 7. Alarm reset check (0x0110)
    print("\n[CHECK] Alarm reset 0x0110:")
    r_110_pre = node.read_regs("03H", slave_id, 0x0110, 1)
    w_110 = node.write_reg(slave_id, 0x0110, 1)
    time.sleep(0.2)
    r_110_post = node.read_regs("03H", slave_id, 0x0110, 1)
    r_100_post = node.read_regs("03H", slave_id, 0x0100, 1)
    print(f"  0x0110 pre={r_110_pre}, write=1->{w_110}, post={r_110_post}, 0x0100_post={r_100_post}")

    # 8. Post-check QuickLink
    ok_post, ql_post = check_quicklink(node, 83, allow_mode_init=False)

    # Print DIFF TABLE
    order = [
        "Snap0_idle",
        "Snap1A_moving_4500",
        "Snap1B_settled_4500",
        "Snap2A_moving_0",
        "Snap2B_settled_0",
        "Snap3A_moving_9000",
        "Snap3B_settled_9000",
    ]
    all_keys = sorted(set().union(*(snapshots[k].keys() for k in order)))
    changed = []
    for key in all_keys:
        vals = [snapshots[k].get(key) for k in order]
        uniq = {v for v in vals if v is not None}
        if len(uniq) > 1:
            changed.append((key, vals))

    print(f"\n=== DIFFERENTIAL REGISTER TABLE ({len(changed)} changing regs) ===")
    header = f"{'REG':<12} | " + " | ".join(f"{n[:6]:>6}" for n in order)
    print(header)
    print("-" * len(header))
    for key, vals in changed:
        row = " | ".join(f"{str(v) if v is not None else '-':>6}" for v in vals)
        s16_hint = ""
        if any(v is not None and v >= 32768 for v in vals):
            s16_hint = "  (s16: " + ",".join(str(to_s16(v)) if v is not None else "-" for v in vals) + ")"
        print(f"{key:<12} | {row}{s16_hint}")

    payload = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "slave_id": slave_id,
        "quicklink_pre": ql_pre,
        "quicklink_post": ql_post,
        "quicklink_post_ok": ok_post,
        "moves": moves,
        "ctrl_readback_40_25": ctrl_rb,
        "alarm_reset_check": {
            "pre_0110": r_110_pre,
            "write_ok": w_110,
            "post_0110": r_110_post,
            "post_0100": r_100_post,
        },
        "snapshots": snapshots,
        "changing_registers": [
            {"reg": k, "values": dict(zip(order, v))} for k, v in changed
        ],
    }
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    print(f"\nSaved motion diff to {out_path}")
    return 0 if ok_post else 4


def run_trace_motion(node: GripperProbeNode, slave_id: int, out_path: str) -> int:
    ok, ql_pre = check_quicklink(node, 83, allow_mode_init=True)
    if not ok:
        return 2

    def sample_phase(label: str, duration_s: float) -> List[Dict]:
        rows = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration_s:
            ts = round(time.monotonic() - t0, 3)
            b0 = node.read_regs("03H", slave_id, 0x0400, 8, timeout_s=0.8)
            b1 = node.read_regs("03H", slave_id, 0x0414, 12, timeout_s=0.8)
            if b0 and b1:
                row = {
                    "t": ts,
                    "phase": label,
                    "0400": b0[0],
                    "0401": b0[1],
                    "0402": b0[2],
                    "0403": b0[3],
                    "0405": b0[5],
                    "0406": b0[6],
                    "0407": b0[7],
                    "enc": to_s32_be(b1[0], b1[1]),
                    "err1": to_s32_be(b1[2], b1[3]),
                    "pos": to_s32_be(b1[4], b1[5]),
                    "cur": to_s32_be(b1[6], b1[7]),
                    "tgt": to_s32_be(b1[8], b1[9]),
                    "err2": to_s32_be(b1[10], b1[11]),
                }
                rows.append(row)
                print(
                    f"[{label:>7} t={ts:4.2f}s] 0401={row['0401']:>2}(0x{row['0401']:02X}) "
                    f"0403={row['0403']:>4}(0x{row['0403']:04X}) pos={row['pos']:>5} "
                    f"enc={row['enc']:>5} tgt={row['tgt']:>5} cur={row['cur']:>3} "
                    f"err1={row['err1']:>3} err2={row['err2']:>3} 0407={row['0407']}"
                )
        return rows

    all_rows: List[Dict] = []
    all_rows.extend(sample_phase("idle", 0.4))

    print("\n--- MOVE 9000 -> 0 (spd=25, frc=25) ---")
    move_gripper(node, slave_id, 0, speed=25, force=25)
    all_rows.extend(sample_phase("to_0", 2.6))

    print("\n--- MOVE 0 -> 9000 (spd=20, frc=20, empty close) ---")
    move_gripper(node, slave_id, 9000, speed=20, force=20)
    all_rows.extend(sample_phase("to_9000", 3.2))

    print("\n--- MOVE 9000 -> 0 (spd=40, frc=40, leave OPEN) ---")
    move_gripper(node, slave_id, 0, speed=40, force=40)
    all_rows.extend(sample_phase("reopen", 2.2))

    ok_post, ql_post = check_quicklink(node, 83, allow_mode_init=False)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(
            {
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "slave_id": slave_id,
                "quicklink_pre": ql_pre,
                "quicklink_post": ql_post,
                "rows": all_rows,
            },
            f,
            indent=2,
        )
    print(f"Saved trace ({len(all_rows)} rows) to {out_path}")
    return 0 if ok_post else 4


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--slave-id", type=int, default=1)
    parser.add_argument("--scan-readonly", action="store_true")
    parser.add_argument("--include-04h", action="store_true")
    parser.add_argument("--test-motion", action="store_true")
    parser.add_argument("--trace-motion", action="store_true")
    parser.add_argument("--scan-out", default="/tmp/gripper_90d_scan.json")
    parser.add_argument("--motion-out", default="/tmp/gripper_90d_motion.json")
    parser.add_argument("--trace-out", default="/tmp/gripper_90d_trace.json")
    args = parser.parse_args()

    if not args.scan_readonly and not args.test_motion and not args.trace_motion:
        parser.error("Specify --scan-readonly, --test-motion, and/or --trace-motion")

    rclpy.init()
    node = GripperProbeNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        if not node.wait_for_driver(3.5):
            print("[ERR] rm_driver Modbus topics not matched within 3.5s")
            return 1
        rc = 0
        if args.scan_readonly:
            rc = run_scan_readonly(node, args.slave_id, args.scan_out, include_04h=args.include_04h)
            if rc != 0:
                return rc
        if args.test_motion:
            rc = run_test_motion(node, args.slave_id, args.scan_out, args.motion_out)
            if rc != 0:
                return rc
        if args.trace_motion:
            rc = run_trace_motion(node, args.slave_id, args.trace_out)
        return rc
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
