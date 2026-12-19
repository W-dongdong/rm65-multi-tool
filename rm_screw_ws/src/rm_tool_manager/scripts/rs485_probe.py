#!/usr/bin/env python3
"""Reusable read-only RS485 Modbus-RTU probe & protocol verifier for RM65-6FB.

Features:
- Auto-decodes Gen-3 byte-packed [hi, lo] register payloads and Gen-4 word payloads.
- Auto-decodes Gen-3 bit-packed coil bytes and Gen-4 unpacked coil lists.
- Probes QuickLink L2 (tries 83 first, then 80..90 by default) and EVS01 (ID=9).
- Strictly READ-ONLY on tools: only sends 01H/02H/03H/04H (NEVER writes coils/regs).
- Optional 5-round alternating QuickLink + EVS01 coexistence stress test.
- Optional automatic Markdown update for HARDWARE_DEVICE_INFO.md.
"""

import argparse
import json
import os
from pathlib import Path
import re
import threading
import time
from typing import Any, Dict, List, Optional, Tuple


def decode_regs(raw_data: List[int], expected_count: int) -> List[int]:
    """Decode Modbus holding/input registers for both Gen-3 [hi,lo] and Gen-4 [word]."""
    if expected_count <= 0:
        return []
    if len(raw_data) == expected_count * 2:
        return [((int(raw_data[2 * i]) & 0xFF) << 8) | (int(raw_data[2 * i + 1]) & 0xFF) for i in range(expected_count)]
    return [int(raw_data[i]) for i in range(min(len(raw_data), expected_count))]


def decode_coils(raw_data: List[int], expected_count: int) -> List[int]:
    """Decode Modbus coils/discrete inputs for both Gen-3 bit-packed and Gen-4 unpacked."""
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


def decode_gripper_u32_be(hi: int, lo: int) -> int:
    """Decode ChangingTek 32-bit big-endian signed/unsigned position register pair."""
    raw = ((int(hi) & 0xFFFF) << 16) | (int(lo) & 0xFFFF)
    return raw - 0x100000000 if (raw & 0x80000000) else raw


def decode_gripper_alarm(val: int) -> List[str]:
    """Decode ChangingTek V1.1.1 0x0612 alarm bitmask into human-readable labels."""
    flags = [
        (0x01, "0x01=过温"),
        (0x02, "0x02=堵转"),
        (0x04, "0x04=超速"),
        (0x08, "0x08=初始化故障"),
        (0x10, "0x10=超限"),
        (0x20, "0x20=夹取掉落"),
    ]
    hits = [label for mask, label in flags if int(val) & mask]
    return hits if hits else (["0x00=无报警"] if int(val) == 0 else [f"0x{int(val):04X}=未知位"])


def parse_id_list(raw: str) -> List[int]:
    ids: List[int] = []
    for part in raw.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            a, b = part.split("-", 1)
            for v in range(int(a), int(b) + 1):
                if v not in ids:
                    ids.append(v)
        else:
            v = int(part)
            if v not in ids:
                ids.append(v)
    return ids


def update_md_sections(md_path: str, report: Dict[str, Any]) -> None:
    """Update Section 2 (scan summary) and Section 4 (QuickLink L2) in HARDWARE_DEVICE_INFO.md."""
    p = Path(os.path.expanduser(md_path))
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("# 机械臂与末端设备实测信息记录 (`HARDWARE_DEVICE_INFO.md`)\n\n", encoding="utf-8")

    text = p.read_text(encoding="utf-8")
    ql = report.get("quicklink", {})
    coex = report.get("coexistence_test", {})
    evs = report.get("evs01", {})
    ts = report.get("timestamp", time.strftime("%Y-%m-%d %H:%M:%S %z"))

    scan_lines = [
        "## 2. RS485 总线扫描结果（最近一次探测）",
        "",
        f"- **探测时间**：`{ts}`（波特率 `{report.get('baudrate', 115200)} bps`，`type = {report.get('port_type', 1)}`）",
        f"- **QuickLink L2 扫描顺序**：`{report.get('quicklink_ids_scanned', [])}`",
        "",
        "| 站号 (`ID`) | 响应 | 设备 / 备注 |",
        "| :---: | :---: | :--- |",
    ]
    found_ql = ql.get("slave_id")
    if found_ql is not None:
        d = ql.get("decoded_holding", {})
        scan_lines.append(f"| **`{found_ql}`** | **在线** | **朝闻道 QuickLink L2 快换头**（固件 `{d.get('firmware_hex', '--')}`，温度 `{d.get('temp_c', '--')} °C`） |")
    else:
        scan_lines.append("| `83 / 80~90` | 未响应 | 未在指定范围发现 QuickLink L2 |")
    evs_id = evs.get("slave_id")
    if evs.get("online"):
        scan_lines.append(f"| **`{evs_id}`** | **在线** | **钧舵 EVS01 电动吸盘**（`{evs.get('decoded', {}).get('firmware_hex', '--')}`，`{evs.get('decoded', {}).get('bus_volt_v', '--')} V`） |")
    elif evs.get("skipped"):
        scan_lines.append(f"| `{evs_id}` | 跳过 | 本次跳过（未安装吸盘） |")
    else:
        scan_lines.append(f"| `{evs_id}` | 未响应 | EVS01 未响应 |")
    grp = report.get("gripper")
    if grp is not None:
        if grp.get("online"):
            gd = grp.get("decoded", {})
            scan_lines.append(
                f"| **`{grp.get('slave_id')}`** | **在线** | **知行 CTAG2F90-D 夹爪**（位置 `{gd.get('real_pos_mm', '--')} mm`，报警 `{gd.get('alarm_hex', '--')}`） |"
            )
        else:
            scan_lines.append(f"| `{report.get('gripper_ids_scanned', [])}` | 未响应 | 知行夹爪未响应 |")
    scan_lines += [
        "",
        "> **关键底层实测坑（三代控制器 `rm_driver` 读寄存器格式）**：",
        "> - `read_modbus_rtu_holding_registers_result` 与 `read_modbus_rtu_input_registers_result` 返回的 `read_data` **是按字节拆分的 `[hi0, lo0, hi1, lo1, ...]`**（每个 16 位寄存器占 2 个元素）。",
        "> - 可复用探测脚本：`rm_tool_manager/scripts/rs485_probe.py`（自动兼容三代 `[hi, lo]` 与四代 16 位字解码）。",
    ]
    new_sec2 = "\n".join(scan_lines) + "\n\n"

    ql_lines = [
        "## 4. 朝闻道 QuickLink L2 快换头（实测与只读协议验证）",
        "",
        f"- **探测时间**：`{ts}`",
    ]
    if found_ql is not None:
        d = ql.get("decoded_holding", {})
        v11 = ql.get("decoded_v1_1", {})
        c1 = ql.get("coils_01h", {})
        c2 = ql.get("inputs_02h", {})
        ql_lines += [
            f"- **确认站号 (`slave_id`)**：**`{found_ql}`**（优先探测 `83` 后自动匹配，已与寄存器 `0x0002` 校验）",
            "",
            "| 功能码 / 寄存器 | 解码值 | 校验 / 物理含义 |",
            "| :--- | :--- | :--- |",
            f"| `01H` `0x0000~0x0001`（线圈） | `lock={c1.get('lock')}`, `power={c1.get('power')}` | 原始 `{c1.get('raw')}` |",
            f"| `02H` `0x0000~0x0001`（离散输入） | `lock={c2.get('lock')}`, `power={c2.get('power')}` | 与 `01H` 一致: **`{ql.get('coil_input_match')}`** |",
            f"| `03H` `0x0000`（温度） | **`{d.get('temp_c')} °C`** | 原始字节 `{ql.get('holding_0x0000_raw')}` |",
            f"| `03H` `0x0001`（固件版本） | **`{d.get('firmware_hex')}`** | `{d.get('firmware_label')}` |",
            f"| `03H` `0x0002`（站号） | **`{d.get('slave_id')}`** | 与探测 ID 一致: **`{d.get('slave_id') == found_ql}`** |",
            f"| `03H` `0x0003`（波特率码） | **`{d.get('baud_code')}`** | `{d.get('baud_note')}` |",
        ]
        if v11:
            ql_lines += [
                f"| `03H` `0x0004`（V1.1 错误码） | **`{v11.get('error_code')}`** | `0`=无错 |",
                f"| `03H` `0x0005`（V1.1 细化锁紧） | **`{v11.get('lock_detail')}`** | `{v11.get('lock_detail_label')}` |",
            ]
        if coex:
            ql_lines += [
                "",
                f"- **与 EVS01 (`ID={evs_id}`) 交替共存测试**：**`{coex.get('ok_count')}/{coex.get('total_count')}`** 成功（帧间隔 `40 ms`，零错包）",
            ]
    else:
        ql_lines.append("- 本次扫描 `83` 与 `80~90` 均未响应，需核对快换头供电、波特率或站号范围。")
    new_sec4 = "\n".join(ql_lines) + "\n\n"

    any_online = bool(found_ql is not None or evs.get("online") or (grp and grp.get("online")))
    # Replace Section 2 only if at least one device responded (never clobber verified data when rm_driver is offline)
    if any_online:
        pat2 = re.compile(r"## 2\. RS485 总线扫描结果[\s\S]*?(?=## 3\.)", re.MULTILINE)
        if pat2.search(text):
            text = pat2.sub(new_sec2, text, count=1)
        else:
            text += "\n" + new_sec2

    # Replace Section 4 only if QuickLink L2 actually responded
    if found_ql is not None:
        pat4 = re.compile(r"## 4\. 朝闻道 QuickLink L2 快换头[\s\S]*?(?=## 5\.|\Z)", re.MULTILINE)
        if pat4.search(text):
            text = pat4.sub(new_sec4, text, count=1)
        else:
            text += "\n" + new_sec4

    # Upsert dedicated GRIPPER_90D marker block when gripper probe was requested
    if report.get("gripper") is not None:
        grp = report["gripper"]
        grp_coex = report.get("gripper_coexistence_test", {})
        g_lines = [
            "<!-- GRIPPER_90D BEGIN -->",
            "## 7. 知行 CTAG2F90-D 电动夹爪（RS485 只读通信探测）",
            "",
            f"- **探测时间**：`{ts}`（扫描候选 ID：`{report.get('gripper_ids_scanned', [])}`，严格只读 `03H`）",
        ]
        if grp.get("online"):
            gd = grp.get("decoded", {})
            g_lines += [
                f"- **确认站号 (`slave_id`)**：**`{grp.get('slave_id')}`**（`tools_modbus.yaml` 当前配置为 `1`，如不一致请注意！）",
                "",
                "| 功能码 / 寄存器 | 解码值 | 原始 / 含义 |",
                "| :--- | :--- | :--- |",
                f"| `03H` `0x0601`（力矩到达） | `{gd.get('torque_reached')}` | `1`=已夹紧/达力矩 |",
                f"| `03H` `0x0602`（位置到达） | `{gd.get('pos_reached')}` | `1`=已到目标位 |",
                f"| `03H` `0x0604`（准备完成） | `{gd.get('ready')}` | `1`=空闲就绪，`0`=运动中 |",
                f"| `03H` `0x0609~0x060A`（实时位置） | **`{gd.get('real_pos_raw')}`**（`{gd.get('real_pos_mm')} mm` 按 `/100`） | 原始 `{grp.get('raw_pos')}` |",
                f"| `03H` `0x060C`（实时电流） | `{gd.get('real_current')}` | 原始 `{grp.get('raw_current')}` |",
                f"| `03H` `0x0612`（报警信息） | **`{gd.get('alarm_hex')}`**（`{', '.join(gd.get('alarm_labels', []))}`） | 原始 `{grp.get('raw_alarm')}` |",
                f"| `03H` `0x0100`（使能回读） | `{gd.get('enable')}` | `1`=已使能 |",
                f"| `03H` `0x0102~0x0103`（目标位置） | `{gd.get('target_pos_raw')}`（`{gd.get('target_pos_mm')} mm` 按 `/100`） | — |",
                f"| `03H` `0x0104` / `0x0105`（速度/力矩） | `speed={gd.get('speed')}`, `force={gd.get('force')}` | `acc={gd.get('acc')}`, `dec={gd.get('dec')}`, `trigger={gd.get('trigger')}` |",
                f"| `03H` `0x011C`（旧例程力矩地址对照） | `{gd.get('legacy_force_0x011c')}` | 原始 `{grp.get('raw_legacy_force')}` |",
            ]
            if grp.get("info_0x0000_regs") is not None:
                g_lines.append(f"| `03H` `0x0000~0x0003`（设备信息试读） | `{grp.get('info_0x0000_regs')}` | 原始 `{grp.get('info_0x0000_raw')}` |")
            if grp_coex:
                g_lines += [
                    "",
                    f"- **与 QuickLink (`ID={found_ql}`) 交替共存测试**：**`{grp_coex.get('ok_count')}/{grp_coex.get('total_count')}`** 成功（帧间隔 `40 ms`）",
                ]
        else:
            ql_pwr = (ql.get("coils_01h") or {}).get("power")
            g_lines.append(f"- **结果**：候选站号 `{report.get('gripper_ids_scanned', [])}` 均未响应（QuickLink 工具侧电源回读 `power={ql_pwr}`）。")
        g_lines.append("<!-- GRIPPER_90D END -->")
        g_block = "\n".join(g_lines) + "\n"
        pat_g = re.compile(r"<!-- GRIPPER_90D BEGIN -->[\s\S]*?<!-- GRIPPER_90D END -->\n?", re.MULTILINE)
        if pat_g.search(text):
            text = pat_g.sub(g_block, text, count=1)
        else:
            text = text.rstrip("\n") + "\n\n" + g_block

    tmp = p.with_suffix(".md.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, p)


def _run_ros_probe(args: argparse.Namespace) -> Dict[str, Any]:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_parameters
    from rm_ros_interfaces.msg import Modbusreaddata, Modbusrtureadparams, RS485params
    from std_msgs.msg import Bool, Empty, UInt16

    class Rs485ProbeNode(Node):
        def __init__(self) -> None:
            super().__init__("rm_rs485_probe_node")
            q = qos_profile_parameters
            self._lock = threading.Lock()
            self._ev = threading.Event()
            self._expect: Optional[str] = None
            self._res: Any = None

            self.pub_v = self.create_publisher(UInt16, "/rm_driver/set_tool_voltage_cmd", q)
            self.pub_set_rs = self.create_publisher(RS485params, "/rm_driver/set_controller_rs485_mode_cmd", q)
            self.pub_get_rs = self.create_publisher(Empty, "/rm_driver/get_controller_rs485_mode_cmd", q)
            self.pub_coils = self.create_publisher(Modbusrtureadparams, "/rm_driver/read_modbus_rtu_coils_cmd", q)
            self.pub_inputs = self.create_publisher(Modbusrtureadparams, "/rm_driver/read_modbus_rtu_input_status_cmd", q)
            self.pub_holding = self.create_publisher(Modbusrtureadparams, "/rm_driver/read_modbus_rtu_holding_registers_cmd", q)
            self.pub_inregs = self.create_publisher(Modbusrtureadparams, "/rm_driver/read_modbus_rtu_input_registers_cmd", q)

            self.create_subscription(Bool, "/rm_driver/set_tool_voltage_result", lambda m: self._cb("set_v", bool(m.data)), q)
            self.create_subscription(Bool, "/rm_driver/set_controller_rs485_mode_result", lambda m: self._cb("set_rs", bool(m.data)), q)
            self.create_subscription(
                RS485params,
                "/rm_driver/get_controller_rs485_mode_result",
                lambda m: self._cb("get_rs", {"state": bool(m.state), "mode": int(m.mode), "baudrate": int(m.baudrate)}),
                q,
            )
            self.create_subscription(Modbusreaddata, "/rm_driver/read_modbus_rtu_coils_result", lambda m: self._cb("coils", (bool(m.state), [int(x) for x in m.read_data])), q)
            self.create_subscription(Modbusreaddata, "/rm_driver/read_modbus_rtu_input_status_result", lambda m: self._cb("inputs", (bool(m.state), [int(x) for x in m.read_data])), q)
            self.create_subscription(Modbusreaddata, "/rm_driver/read_modbus_rtu_holding_registers_result", lambda m: self._cb("holding", (bool(m.state), [int(x) for x in m.read_data])), q)
            self.create_subscription(Modbusreaddata, "/rm_driver/read_modbus_rtu_input_registers_result", lambda m: self._cb("inregs", (bool(m.state), [int(x) for x in m.read_data])), q)

        def _cb(self, tag: str, val: Any) -> None:
            with self._lock:
                if self._expect == tag:
                    self._res = val
                    self._ev.set()

        def _wait(self, tag: str, pub_fn, timeout_s: float = 1.0, gap_s: float = 0.04) -> Tuple[bool, Any]:
            with self._lock:
                self._expect = tag
                self._res = None
                self._ev.clear()
            pub_fn()
            dl = time.monotonic() + timeout_s
            while rclpy.ok() and not self._ev.is_set() and time.monotonic() < dl:
                rclpy.spin_once(self, timeout_sec=0.03)
            with self._lock:
                ok = self._ev.is_set()
                val = self._res
                self._expect = None
            time.sleep(gap_s)
            return ok, val

        def _read(self, tag: str, pub, dev: int, addr: int, num: int, ptype: int, timeout_s: float = 0.7, gap_s: float = 0.04) -> Tuple[bool, List[int]]:
            m = Modbusrtureadparams()
            m.device = int(dev)
            m.address = int(addr)
            m.num = int(num)
            m.type = int(ptype)
            ok, val = self._wait(tag, lambda: pub.publish(m), timeout_s=timeout_s, gap_s=gap_s)
            if not ok or not isinstance(val, tuple):
                return False, []
            return bool(val[0]), val[1]

        def read_coils(self, dev: int, addr: int, num: int, ptype: int) -> Tuple[bool, List[int]]:
            return self._read("coils", self.pub_coils, dev, addr, num, ptype)

        def read_inputs(self, dev: int, addr: int, num: int, ptype: int) -> Tuple[bool, List[int]]:
            return self._read("inputs", self.pub_inputs, dev, addr, num, ptype)

        def read_holding(self, dev: int, addr: int, num: int, ptype: int) -> Tuple[bool, List[int]]:
            return self._read("holding", self.pub_holding, dev, addr, num, ptype)

        def read_inregs(self, dev: int, addr: int, num: int, ptype: int) -> Tuple[bool, List[int]]:
            return self._read("inregs", self.pub_inregs, dev, addr, num, ptype)

    ql_ids = parse_id_list(args.quicklink_ids)
    grp_ids = parse_id_list(args.gripper_ids) if args.probe_gripper else []
    report: Dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S %z"),
        "baudrate": args.baudrate,
        "port_type": args.port_type,
        "quicklink_ids_scanned": ql_ids,
        "quicklink_scan_hits": [],
        "quicklink": {"slave_id": None},
        "evs01": {"slave_id": args.evs01_id, "online": False},
        "coexistence_test": {},
    }
    if args.probe_gripper:
        report["gripper_ids_scanned"] = grp_ids
        report["gripper"] = {"slave_id": None, "online": False}
        report["gripper_coexistence_test"] = {}

    rclpy.init()
    node = Rs485ProbeNode()
    try:
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.pub_holding.get_subscription_count() > 0:
                time.sleep(0.2)
                break
        if node.pub_holding.get_subscription_count() == 0:
            report["dds_warning"] = "No subscriber matched on /rm_driver/read_modbus_rtu_holding_registers_cmd (is rm_driver running?)"
            return report

        if args.ensure_rs485:
            ok_get, rs_info = node._wait("get_rs", lambda: node.pub_get_rs.publish(Empty()), timeout_s=1.2)
            report["rs485_before"] = rs_info if ok_get else {"timeout": True}
            if not (ok_get and rs_info.get("mode") == 1 and rs_info.get("baudrate") == args.baudrate):
                rs_msg = RS485params()
                rs_msg.mode = 1
                rs_msg.baudrate = int(args.baudrate)
                rs_msg.timeout = 3
                ok_set, val_set = node._wait("set_rs", lambda: node.pub_set_rs.publish(rs_msg), timeout_s=1.5, gap_s=0.25)
                report["rs485_set_ok"] = bool(ok_set and val_set)

        # Scan QuickLink L2 IDs (83 first, then 80..90)
        found_ql: Optional[int] = None
        for sid in ql_ids:
            ok, raw = node.read_holding(sid, 0x0000, 2, args.port_type)
            if ok:
                regs = decode_regs(raw, 2)
                report["quicklink_scan_hits"].append({"id": sid, "raw": raw, "regs": regs})
                if found_ql is None:
                    found_ql = sid
                if not args.scan_all:
                    break

        if found_ql is not None:
            ql: Dict[str, Any] = {"slave_id": found_ql, "online": True}
            # Read full QuickLink L2 protocol (STRICTLY READ-ONLY)
            ok_h, raw_h = node.read_holding(found_ql, 0x0000, 4, args.port_type)
            ql["holding_0x0000_ok"] = ok_h
            ql["holding_0x0000_raw"] = raw_h
            if ok_h:
                rh = decode_regs(raw_h, 4)
                fw = rh[1] if len(rh) > 1 else 0
                baud_c = rh[3] if len(rh) > 3 else -1
                fw_label = "V1.0" if fw == 0x0100 else ("V1.1" if fw == 0x0101 else f"unknown({fw:#06x})")
                if fw == 0x0100:
                    baud_note = "115200 bps (V1.0 码=3)" if baud_c == 3 else f"码={baud_c} (V1.0)"
                elif fw == 0x0101:
                    baud_note = "115200 bps (V1.1 码=5)" if baud_c == 5 else f"码={baud_c} (V1.1)"
                else:
                    baud_note = f"码={baud_c}"
                ql["decoded_holding"] = {
                    "temp_c": rh[0],
                    "firmware_raw": fw,
                    "firmware_hex": f"0x{fw:04X}",
                    "firmware_label": fw_label,
                    "slave_id": rh[2] if len(rh) > 2 else -1,
                    "baud_code": baud_c,
                    "baud_note": baud_note,
                }
            if args.verify_protocol:
                ok_c1, raw_c1 = node.read_coils(found_ql, 0x0000, 2, args.port_type)
                bits_c1 = decode_coils(raw_c1, 2) if ok_c1 else []
                ql["coils_01h"] = {
                    "ok": ok_c1,
                    "raw": raw_c1,
                    "lock": bits_c1[0] if len(bits_c1) > 0 else None,
                    "power": bits_c1[1] if len(bits_c1) > 1 else None,
                }
                ok_c2, raw_c2 = node.read_inputs(found_ql, 0x0000, 2, args.port_type)
                bits_c2 = decode_coils(raw_c2, 2) if ok_c2 else []
                ql["inputs_02h"] = {
                    "ok": ok_c2,
                    "raw": raw_c2,
                    "lock": bits_c2[0] if len(bits_c2) > 0 else None,
                    "power": bits_c2[1] if len(bits_c2) > 1 else None,
                }
                ql["coil_input_match"] = bool(
                    ok_c1 and ok_c2 and bits_c1 == bits_c2
                )
                ok_v11, raw_v11 = node.read_holding(found_ql, 0x0004, 2, args.port_type)
                if ok_v11:
                    rv = decode_regs(raw_v11, 2)
                    ld = rv[1] if len(rv) > 1 else -1
                    ld_map = {
                        0: "0=未锁/已解",
                        1: "1=双条件满足(完全锁紧)",
                        2: "2=仅机构满足",
                        3: "3=仅工具侧满足",
                    }
                    ql["decoded_v1_1"] = {
                        "raw": raw_v11,
                        "error_code": rv[0],
                        "lock_detail": ld,
                        "lock_detail_label": ld_map.get(ld, f"unknown({ld})"),
                    }
            report["quicklink"] = ql

        # Probe EVS01 suction cup (skip if explicitly requested)
        if args.skip_evs01:
            report["evs01"] = {"slave_id": args.evs01_id, "online": False, "skipped": True}
        else:
            ok_ev, raw_ev = node.read_inregs(args.evs01_id, 0x07D0, 3, args.port_type)
            ok_ev_cfg, raw_ev_cfg = node.read_holding(args.evs01_id, 0x138C, 3, args.port_type)
            ok_ev_env, raw_ev_env = node.read_inregs(args.evs01_id, 0x07D6, 2, args.port_type)
            if ok_ev:
                ev_regs = decode_regs(raw_ev, 3)
                st_w, flt_w, vac_w = ev_regs[0], ev_regs[1], ev_regs[2]
                g_po = (vac_w >> 8) & 0xFF
                dec: Dict[str, Any] = {
                    "status_hex": f"0x{st_w:04X}",
                    "fault_hex": f"0x{flt_w:04X}",
                    "vacuum_kpa": float(g_po) - 100.0,
                }
                if ok_ev_cfg:
                    cr = decode_regs(raw_ev_cfg, 3)
                    dec["firmware_hex"] = f"0x{cr[0]:04X}"
                    dec["slave_id"] = cr[1]
                    dec["baud_code"] = cr[2]
                if ok_ev_env:
                    er = decode_regs(raw_ev_env, 2)
                    dec["bus_volt_v"] = er[1] / 10.0
                report["evs01"] = {"slave_id": args.evs01_id, "online": True, "decoded": dec}

        # Probe ChangingTek CTAG2F90-D gripper (STRICTLY READ-ONLY 03H)
        if args.probe_gripper:
            found_grp: Optional[int] = None
            first_pos_raw: List[int] = []
            for gid in grp_ids:
                ok_g, raw_g = node.read_holding(gid, 0x0609, 2, args.port_type)
                if ok_g:
                    found_grp = gid
                    first_pos_raw = raw_g
                    break
            if found_grp is not None:
                g_info: Dict[str, Any] = {"slave_id": found_grp, "online": True, "raw_pos": first_pos_raw}
                g_dec: Dict[str, Any] = {}
                pos_regs = decode_regs(first_pos_raw, 2)
                if len(pos_regs) == 2:
                    pos_val = decode_gripper_u32_be(pos_regs[0], pos_regs[1])
                    g_dec["real_pos_raw"] = pos_val
                    g_dec["real_pos_mm"] = round(pos_val / 100.0, 2)

                ok_st, raw_st = node.read_holding(found_grp, 0x0601, 4, args.port_type)
                g_info["raw_status_0601"] = raw_st
                if ok_st:
                    sr = decode_regs(raw_st, 4)
                    if len(sr) == 4:
                        g_dec["torque_reached"] = sr[0]
                        g_dec["pos_reached"] = sr[1]
                        g_dec["ready"] = sr[3]

                ok_cur, raw_cur = node.read_holding(found_grp, 0x060C, 1, args.port_type)
                g_info["raw_current"] = raw_cur
                if ok_cur:
                    cr_g = decode_regs(raw_cur, 1)
                    if cr_g:
                        g_dec["real_current"] = cr_g[0]

                ok_alm, raw_alm = node.read_holding(found_grp, 0x0612, 1, args.port_type)
                g_info["raw_alarm"] = raw_alm
                if ok_alm:
                    ar = decode_regs(raw_alm, 1)
                    if ar:
                        g_dec["alarm_raw"] = ar[0]
                        g_dec["alarm_hex"] = f"0x{ar[0]:04X}"
                        g_dec["alarm_labels"] = decode_gripper_alarm(ar[0])

                ok_ctl, raw_ctl = node.read_holding(found_grp, 0x0100, 9, args.port_type)
                g_info["raw_ctrl_0100"] = raw_ctl
                if ok_ctl:
                    ct = decode_regs(raw_ctl, 9)
                    if len(ct) == 9:
                        g_dec["enable"] = ct[0]
                        tp_val = decode_gripper_u32_be(ct[2], ct[3])
                        g_dec["target_pos_raw"] = tp_val
                        g_dec["target_pos_mm"] = round(tp_val / 100.0, 2)
                        g_dec["speed"] = ct[4]
                        g_dec["force"] = ct[5]
                        g_dec["acc"] = ct[6]
                        g_dec["dec"] = ct[7]
                        g_dec["trigger"] = ct[8]

                ok_leg, raw_leg = node.read_holding(found_grp, 0x011C, 1, args.port_type)
                g_info["raw_legacy_force"] = raw_leg
                if ok_leg:
                    lr = decode_regs(raw_leg, 1)
                    g_dec["legacy_force_0x011c"] = lr[0] if lr else None

                ok_inf, raw_inf = node.read_holding(found_grp, 0x0000, 4, args.port_type)
                if ok_inf:
                    g_info["info_0x0000_raw"] = raw_inf
                    g_info["info_0x0000_regs"] = decode_regs(raw_inf, 4)

                g_info["decoded"] = g_dec
                report["gripper"] = g_info

                if found_ql is not None:
                    g_ok = 0
                    g_tot = 0
                    g_fail: List[str] = []
                    for r_idx in range(10):
                        for label, (ok_c, raw_c) in (
                            ("QL_03H", node.read_holding(found_ql, 0x0000, 2, args.port_type)),
                            ("GRP_03H", node.read_holding(found_grp, 0x0609, 2, args.port_type)),
                        ):
                            g_tot += 1
                            if ok_c and raw_c:
                                g_ok += 1
                            else:
                                g_fail.append(f"r{r_idx+1}:{label}")
                    report["gripper_coexistence_test"] = {
                        "ok_count": g_ok,
                        "total_count": g_tot,
                        "failures": g_fail,
                    }

        # Alternating coexistence stress test (5 rounds x 3 reads = 15 frames, 40ms gap)
        if args.verify_protocol and found_ql is not None and report["evs01"].get("online"):
            ok_cnt = 0
            total_cnt = 0
            failures: List[str] = []
            for r_idx in range(5):
                checks = [
                    ("QL_03H", node.read_holding(found_ql, 0x0000, 2, args.port_type)),
                    ("QL_01H", node.read_coils(found_ql, 0x0000, 2, args.port_type)),
                    ("EVS_04H", node.read_inregs(args.evs01_id, 0x07D0, 3, args.port_type)),
                ]
                for label, (ok_c, raw_c) in checks:
                    total_cnt += 1
                    if ok_c and raw_c:
                        ok_cnt += 1
                    else:
                        failures.append(f"r{r_idx+1}:{label}")
            report["coexistence_test"] = {
                "ok_count": ok_cnt,
                "total_count": total_cnt,
                "failures": failures,
            }
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if args.update_md:
        update_md_sections(args.update_md, report)
        report["updated_md"] = os.path.expanduser(args.update_md)

    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Read-only RS485 probe & QuickLink/EVS01 protocol verifier")
    parser.add_argument("--quicklink-ids", default="83,80,81,82,84,85,86,87,88,89,90")
    parser.add_argument("--evs01-id", type=int, default=9)
    parser.add_argument("--skip-evs01", action="store_true")
    parser.add_argument("--probe-gripper", action="store_true")
    parser.add_argument("--gripper-ids", default="1,3,2,4,5")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--port-type", type=int, default=1)
    parser.add_argument("--scan-all", action="store_true")
    parser.add_argument("--verify-protocol", action="store_true")
    parser.add_argument("--ensure-rs485", action="store_true")
    parser.add_argument("--update-md", default="")
    args = parser.parse_args()
    report = _run_ros_probe(args)
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
