#!/usr/bin/env python3
"""Derive the pure tool gravity parameters by subtracting two calibrated profiles.

Typical use: combined assembly (QuickLink + tool) minus bare QuickLink -> pure tool.

  mass_tool  = mass_combined - mass_base
  G_tool     = G_combined - G_base                       (base frame gravity vector, N)
  com_tool   = (m_c * com_c - m_b * com_b) / m_tool       (sensor frame, m)

force_bias / torque_bias belong to the F/T sensor itself (not to the tool), so they are
NOT subtracted; their difference is only reported as a sensor-drift consistency check.

The result is written to a separate YAML (default: config/tool_only_gravity.yaml) so that
gravity_comp_params.yaml (used by the aggregator) is never polluted by derived values.

Example:
  python3 gravity_subtract.py --combined suction_evs01 --base empty_quicklink \
      --name suction_evs01_only --update-md ~/Desktop/robot_arm_dev/docs/HARDWARE_DEVICE_INFO.md
"""

import argparse
from datetime import datetime
from pathlib import Path
import re
import sys
from typing import Dict

import numpy as np
import yaml

G_STANDARD = 9.80665
def _default_config_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        cfg_dir = Path(get_package_share_directory("rm_data_recorder")) / "config"
        if cfg_dir.is_dir():
            return cfg_dir
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / "config"


_PKG_CONFIG = _default_config_dir()


def _mass(profile: Dict) -> float:
    if "estimated_mass_kg" in profile and float(profile["estimated_mass_kg"]) > 0.0:
        return float(profile["estimated_mass_kg"])
    return float(np.linalg.norm(np.asarray(profile["gravity_base"], dtype=float)) / G_STANDARD)


def subtract_profiles(combined: Dict, base: Dict) -> Dict:
    """Return pure-tool parameters = combined - base (both must be calibrated)."""
    for label, prof in (("combined", combined), ("base", base)):
        if not prof.get("calibrated", False):
            raise ValueError(f"{label} profile is not calibrated")
    m_c, m_b = _mass(combined), _mass(base)
    m_t = m_c - m_b
    if m_t <= 1e-3:
        raise ValueError(f"derived tool mass {m_t:.4f} kg is not positive (combined={m_c:.4f}, base={m_b:.4f})")
    g_c = np.asarray(combined["gravity_base"], dtype=float)
    g_b = np.asarray(base["gravity_base"], dtype=float)
    c_c = np.asarray(combined["com_sensor"], dtype=float)
    c_b = np.asarray(base["com_sensor"], dtype=float)
    com_t = (m_c * c_c - m_b * c_b) / m_t
    fb_diff = np.asarray(combined["force_bias"], dtype=float) - np.asarray(base["force_bias"], dtype=float)
    tb_diff = np.asarray(combined["torque_bias"], dtype=float) - np.asarray(base["torque_bias"], dtype=float)
    return {
        "mass_kg": round(float(m_t), 6),
        "weight_n": round(float(m_t * G_STANDARD), 4),
        "gravity_base": [round(float(v), 6) for v in (g_c - g_b)],
        "com_sensor": [round(float(v), 6) for v in com_t],
        "combined_mass_kg": round(float(m_c), 6),
        "base_mass_kg": round(float(m_b), 6),
        "base_com_sensor": [round(float(v), 6) for v in c_b],
        "force_bias_drift": [round(float(v), 4) for v in fb_diff],
        "torque_bias_drift": [round(float(v), 5) for v in tb_diff],
    }


def _md_section(name: str, combined_name: str, base_name: str, r: Dict, ts: str) -> str:
    c = r["com_sensor"]
    cb = r["base_com_sensor"]
    radial = (c[0] ** 2 + c[1] ** 2) ** 0.5 * 1000.0
    return (
        f"<!-- TOOL_ONLY:{name} BEGIN -->\n"
        f"### 纯工具推算：`{name}` = `{combined_name}` − `{base_name}`\n"
        f"- **推算时间**：`{ts}`（`gravity_subtract.py` 自动计算）\n\n"
        "| 项目 | 数值 | 说明 |\n"
        "| :--- | :--- | :--- |\n"
        f"| 合体质量 (`{combined_name}`) | `{r['combined_mass_kg']:.4f} kg` | 快换头 + 工具一起实测 |\n"
        f"| 快换头质量 (`{base_name}`) | `{r['base_mass_kg']:.4f} kg` | 质心 `Z = {cb[2]*1000:.1f} mm` |\n"
        f"| **纯工具质量** | **`{r['mass_kg']:.4f} kg`**（约 `{r['weight_n']:.2f} N`） | 合体 − 快换头 |\n"
        f"| 纯工具质心（传感器系） | `[{c[0]*1000:.1f}, {c[1]*1000:.1f}, {c[2]*1000:.1f}] mm` | 径向偏心 `{radial:.1f} mm` |\n"
        f"| 传感器零偏漂移（力） | `{r['force_bias_drift']} N` | 两次标定间传感器零点变化，仅作参考 |\n"
        f"| 传感器零偏漂移（力矩） | `{r['torque_bias_drift']} N·m` | 同上 |\n\n"
        "> 说明：实际运行的重力补偿仍直接使用整组实测参数（不使用推算值）；纯工具数据用于记录和以后预估新组合。\n"
        f"<!-- TOOL_ONLY:{name} END -->\n"
    )


def update_md(md_path: Path, section: str, name: str) -> None:
    text = md_path.read_text(encoding="utf-8") if md_path.exists() else ""
    pat = re.compile(rf"<!-- TOOL_ONLY:{re.escape(name)} BEGIN -->.*?<!-- TOOL_ONLY:{re.escape(name)} END -->\n?", re.S)
    if pat.search(text):
        text = pat.sub(section, text)
    else:
        text = text.rstrip("\n") + "\n\n" + section
    md_path.write_text(text, encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params-file", default=str(_PKG_CONFIG / "gravity_comp_params.yaml"))
    ap.add_argument("--combined", required=True, help="profile of QuickLink + tool, e.g. suction_evs01")
    ap.add_argument("--base", default="empty_quicklink", help="profile of bare QuickLink")
    ap.add_argument("--name", default="", help="name for the derived pure-tool entry")
    ap.add_argument("--output", default=str(_PKG_CONFIG / "tool_only_gravity.yaml"))
    ap.add_argument("--update-md", action="append", default=[], help="HARDWARE_DEVICE_INFO.md path (repeatable)")
    a = ap.parse_args()

    with open(a.params_file, "r", encoding="utf-8") as f:
        profiles = (yaml.safe_load(f) or {}).get("profiles", {})
    for n in (a.combined, a.base):
        if n not in profiles:
            print(f"[ERROR] profile '{n}' not found in {a.params_file}", file=sys.stderr)
            return 2
    name = a.name or f"{a.combined}_only"
    try:
        res = subtract_profiles(profiles[a.combined], profiles[a.base])
    except ValueError as e:
        print(f"[ERROR] {e}", file=sys.stderr)
        return 3
    ts = datetime.now().astimezone().isoformat(timespec="seconds")

    out = Path(a.output)
    data = {}
    if out.exists():
        data = yaml.safe_load(out.read_text(encoding="utf-8")) or {}
    data.setdefault("tools", {})[name] = {"derived_from": f"{a.combined} - {a.base}", "computed_at": ts, **res}
    out.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")

    print(yaml.safe_dump({name: res}, sort_keys=False, allow_unicode=True))
    print(f"[OK] written -> {out}")
    sec = _md_section(name, a.combined, a.base, res, ts)
    for p in a.update_md:
        update_md(Path(p).expanduser(), sec, name)
        print(f"[OK] md updated -> {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
