"""Typed 48-parameter physical configuration for the LSTE slim kernel.

Single source of truth: loads ``scripts/config/slim_defaults.yaml`` with
optional ROS private parameter overrides. Eliminates the 3-tier implicit
override maze (hardcoded Python vs ROS param vs 335-key pipeline YAML).
"""

from dataclasses import dataclass, fields
import os
from typing import Any, Mapping, Optional

import yaml


@dataclass(frozen=True)
class SlimConfig:
    # --- Group 1: Robot Geometry, Dynamics & Safety Mux (12) ---
    robot_radius: float = 0.30
    min_obstacle_dist: float = 0.22
    planning_clearance: float = 0.56
    max_linear_speed: float = 0.50
    max_angular_speed: float = 0.80
    brake_decel: float = 0.60
    brake_min_gap: float = 0.45
    xy_goal_tolerance: float = 0.50
    pre_align_enter_deg: float = 80.0
    pre_align_exit_deg: float = 25.0
    angular_deadband: float = 0.02
    forward_only: bool = True

    # --- Group 2: Perception & Visual Pipeline Contract (12) ---
    task_json: str = "model/Data_exchange/vlm_prompt/lab/yellow_cup.json"
    task_id: str = "yellow_cup"
    vllm_model: str = "model/MiniCPM/OpenBMB/MiniCPM4-0___5B"
    prompt_cache_enabled: bool = True
    wedetect_variant: str = "base"
    wedetect_runtime: str = "tensorrt"
    score_threshold: float = 0.20
    nms_iou: float = 0.70
    spin_hz: float = 10.0
    max_image_age_s: float = 1.0
    small_object_tile_enabled: bool = True
    tile_interval_s: float = 0.40

    # --- Group 3: GP Portal Extraction, Topology & Semantic Scoring (12) ---
    gp_angle_bins: int = 120
    gp_length_scale: float = 0.14
    portal_width_min_m: float = 0.65
    portal_width_max_m: float = 2.80
    portal_match_radius_m: float = 0.70
    frontier_min_gap_m: float = 0.65
    room_view_core_deg: float = 50.0
    room_turn_defer_deg: float = 60.0
    pos_logistic_mid: float = 0.40
    pos_logistic_steep: float = 10.0
    neg_penalty_weight: float = 0.90
    prefetch_lookahead_m: float = 1.35

    # --- Group 4: Target Hypothesis, Parallax & Single Watchdog (12) ---
    sight_min_score: float = 0.20
    parallax_min_baseline_m: float = 0.20
    triangulation_max_rms_m: float = 0.20
    observe_dist_min_m: float = 0.85
    observe_dist_max_m: float = 1.85
    done_min_score: float = 0.38
    done_min_box_size: float = 0.030
    done_min_fresh_hits: int = 3
    done_min_hold_s: float = 0.30
    false_pos_empty_frames: int = 4
    action_progress_timeout_s: float = 8.0
    action_block_ttl_s: float = 120.0

    @classmethod
    def field_count(cls) -> int:
        return len(fields(cls))


def _coerce(value: Any, target_type: type) -> Any:
    if target_type is bool:
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)):
            return bool(value)
        return str(value).strip().lower() in ("1", "true", "yes", "on")
    if target_type is int:
        return int(float(value))
    if target_type is float:
        return float(value)
    return str(value)


def load_slim_config(
    yaml_path: Optional[str] = None,
    overrides: Optional[Mapping[str, Any]] = None,
) -> SlimConfig:
    """Load SlimConfig from YAML file with optional dictionary overrides."""
    raw = {}
    if yaml_path and os.path.isfile(yaml_path):
        with open(yaml_path, "r", encoding="utf-8") as fh:
            loaded = yaml.safe_load(fh) or {}
            if isinstance(loaded, dict):
                raw.update(loaded)
    if overrides:
        for k, v in overrides.items():
            if v is not None:
                raw[k] = v

    kwargs = {}
    for f in fields(SlimConfig):
        if f.name in raw:
            kwargs[f.name] = _coerce(raw[f.name], f.type)
    cfg = SlimConfig(**kwargs)
    validate_slim_config(cfg)
    return cfg


def validate_slim_config(cfg: SlimConfig) -> None:
    """Assert basic physical sanity invariants on loaded parameters."""
    if cfg.robot_radius <= 0 or cfg.min_obstacle_dist <= 0:
        raise ValueError("robot_radius and min_obstacle_dist must be positive")
    if cfg.max_linear_speed <= 0 or cfg.max_angular_speed <= 0:
        raise ValueError("velocity limits must be positive")
    if cfg.brake_decel <= 0 or cfg.brake_min_gap < 0:
        raise ValueError("invalid braking governor parameters")
    if not (0.0 < cfg.pre_align_exit_deg < cfg.pre_align_enter_deg < 180.0):
        raise ValueError("require 0 < pre_align_exit_deg < pre_align_enter_deg < 180")
    if cfg.gp_angle_bins < 36 or cfg.gp_length_scale <= 0:
        raise ValueError("invalid GP parameters")
    if cfg.portal_width_min_m <= 0 or cfg.portal_width_max_m <= cfg.portal_width_min_m:
        raise ValueError("invalid portal width bounds")
    if cfg.observe_dist_min_m <= 0 or cfg.observe_dist_max_m <= cfg.observe_dist_min_m:
        raise ValueError("invalid target observation ring bounds")
    if cfg.done_min_fresh_hits < 1 or cfg.action_progress_timeout_s <= 0:
        raise ValueError("invalid completion or watchdog bounds")


def load_from_ros_params(default_yaml: Optional[str] = None) -> SlimConfig:
    """Load SlimConfig inside a ROS node using ~slim_config_path + ~<field> overrides."""
    import rospy

    yaml_path = rospy.get_param("~slim_config_path", default_yaml or "")
    overrides = {}
    for f in fields(SlimConfig):
        pname = f"~{f.name}"
        if rospy.has_param(pname):
            overrides[f.name] = rospy.get_param(pname)
    return load_slim_config(yaml_path=yaml_path or None, overrides=overrides)
