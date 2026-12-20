"""Dynamic repository and config path resolution helpers."""

import os
from pathlib import Path


def resolve_repo_root(explicit_path: str = "", pkg_name: str = "rm_data_recorder") -> Path:
    """Resolve repository root with frozen priority order:

    1. explicit_path if non-empty
    2. RM_REPO_ROOT env var if set and exists
    3. Walk up from ament_index package share dir (<repo>/rm_screw_ws/install/<pkg>/share/<pkg>)
    4. Fallback ~/Desktop/robot_arm_dev if exists else ~/Desktop/robot_arm
    """
    if explicit_path and str(explicit_path).strip():
        return Path(os.path.expanduser(str(explicit_path).strip())).resolve()

    env_root = os.environ.get("RM_REPO_ROOT", "").strip()
    if env_root:
        candidate = Path(os.path.expanduser(env_root))
        if candidate.exists():
            return candidate.resolve()

    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = Path(get_package_share_directory(pkg_name)).resolve()
        if len(share_dir.parents) >= 5 and (share_dir.parents[4] / "rm_screw_ws").is_dir():
            return share_dir.parents[4]
        for parent in share_dir.parents:
            if (parent / "rm_screw_ws").is_dir():
                return parent
        if len(share_dir.parents) >= 5:
            return share_dir.parents[4]
    except Exception:
        pass

    dev_root = Path.home() / "Desktop" / "robot_arm_dev"
    if dev_root.exists():
        return dev_root
    return Path.home() / "Desktop" / "robot_arm"


def resolve_default_output_root_dir(
    explicit_path: str = "", pkg_name: str = "rm_data_recorder"
) -> str:
    """Resolve data recording root directory; returns explicit_path if non-empty."""
    if explicit_path and str(explicit_path).strip():
        return os.path.abspath(os.path.expanduser(str(explicit_path).strip()))
    return str(resolve_repo_root(pkg_name=pkg_name) / "data_recording")
