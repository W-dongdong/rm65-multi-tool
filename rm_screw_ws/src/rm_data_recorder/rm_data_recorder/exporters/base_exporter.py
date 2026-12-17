from abc import ABC, abstractmethod
import os
from typing import Any, Dict

import yaml


def load_session_metadata(bag_dir: str) -> Dict[str, Any]:
    """Load session_meta.yaml from bag_dir or its parent session directory."""
    candidates = [
        os.path.join(bag_dir, "session_meta.yaml"),
        os.path.join(os.path.dirname(os.path.abspath(bag_dir)), "session_meta.yaml"),
    ]
    for meta_path in candidates:
        if os.path.isfile(meta_path):
            with open(meta_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            return data if isinstance(data, dict) else {}
    return {}


class BaseBagExporter(ABC):
    """Reserved offline export interface for MCAP -> CSV/HDF5/Parquet conversion.

    Recommended community-standard alignment policy for implementations:
      - Anchor timestamps on the reference camera topic (e.g. /cam_wrist/color/image_raw).
      - Apply linear interpolation for continuous joint/wrench vectors, SLERP on SO(3)
        for end-effector quaternions, and nearest-neighbor lookup for discrete enums.
      - Flag or filter samples where gap > max_gap_ms or SyncedRobotState.timing_over_threshold.
    """

    @abstractmethod
    def export(
        self,
        bag_dir: str,
        output_dir: str,
        reference_topic: str,
        interpolation_mode: str = "linear_slerp",
        max_gap_ms: float = 10.0,
        skip_over_threshold: bool = False,
    ) -> Dict[str, Any]:
        """Export time-aligned multi-modal data from an MCAP bag directory."""
        raise NotImplementedError
