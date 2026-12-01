"""Shared helpers for test-only artifact handoffs. No production changes."""
from pathlib import Path

import yaml
from results import ReplicabilityResult, ResolvedActionTargets
from ai_controller.models.seedo_controller.utils import validate_boundary_tolerance


def structured_scene_settings(args):
    """Use explicit CLI overrides, then the supplied YAML, then legacy defaults."""
    config_path = getattr(args, "model_config", None)
    config = {}
    if config_path:
        with Path(config_path).expanduser().open(encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
    section = config.get("structured_scene", {})
    directions = getattr(args, "directions", None)
    tolerance = getattr(args, "boundary_tolerance_deg", None)
    if directions is None:
        directions = int(section.get("directions", 8))
    if tolerance is None:
        tolerance = float(section.get("boundary_tolerance_deg", 0.0))
    if directions not in (4, 8):
        raise ValueError(f"Unsupported direction mode: {directions}")
    return directions, validate_boundary_tolerance(tolerance)


def initialize_grasp_replay(controller, pick_target, place_target):
    """Initialize an isolated execution replay after successful task resolution.

    The supplied resolved targets are part of the test fixture, NOT the
    output of a matcher run in this test. The separate structural integration
    test exercises matching and replicability. A partial grasp-only replay
    may supply an unused place ID because it never translates placement.
    Both fresh refinements are disabled unless the test explicitly supplies
    the matching acquisition; a stale frame is never passed as fresh input.
    """
    if len(controller.action_plan.steps) != 1:
        raise ValueError("The replay helper expects a single action step")
    controller.perception_mode = "generalized"
    controller.generalized_destination_resolution = "structural_2d"
    controller.use_structural_matching = True
    controller.prior_guided_task = None
    controller.grasp_planning_enabled = True
    controller.post_grasp_refinement_enabled = False
    controller.pre_insert_refinement_enabled = False
    controller.pre_insert_max_hole_model_disagreement_m = 0.050
    controller.pre_insert_peg_xy_consistency_gate_m = 0.030
    controller.replicability_result = ReplicabilityResult(
        replicable=True,
        resolved_targets=(ResolvedActionTargets(
            action_step_index=0,
            runtime_pick_object_id=pick_target,
            runtime_place_object_id=place_target,
        ),),
        failure_reasons=(),
    )
    controller.grasp_plan = None
    controller.grasp_plan_target = None
    controller.nut_pick_refinements = {}
    controller.nut_place_refinements = {}
    controller._reset_nut_visual_debug_state()



def require_structural_config(config):
    mode = str(config.get("perception_mode", "generalized")).strip().lower()
    resolution = str(config.get("generalized_destination_resolution", "structural_2d")).strip().lower()
    if (mode, resolution) != ("generalized", "structural_2d"):
        raise ValueError(
            "This canonical artifact runner requires generalized/structural_2d, "
            f"received {mode}/{resolution}."
        )


def load_eye_in_hand_npz(path):
    """Load a real separately captured eye-in-hand observation and its TCP pose."""
    import numpy as np
    from ai_controller.utils.utils import EEF_POS_NAME, EEF_QUAT_NAME

    shapes = {
        "camera_matrix": (3, 3), "T_base_camera": (4, 4), "T_base_table": (4, 4),
        "measured_tcp_position": (3,), "measured_tcp_orientation": (4,),
    }
    with np.load(Path(path).expanduser().resolve(), allow_pickle=False) as archive:
        required = {"rgb_image", "depth_image", *shapes}
        missing = required.difference(archive.files)
        if missing:
            raise ValueError(f"Missing capture arrays: {sorted(missing)}")
        rgb = archive["rgb_image"].copy()
        depth = archive["depth_image"].copy()
        arrays = {key: np.asarray(archive[key], dtype=np.float64).copy() for key in shapes}
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or not rgb.size:
        raise ValueError("Expected a non-empty HxWx3 uint8 RGB image")
    if depth.shape != rgb.shape[:2] or not np.issubdtype(depth.dtype, np.number):
        raise ValueError("Depth must align with the RGB image")
    if not np.any(np.isfinite(depth) & (depth > 0)):
        raise ValueError("Depth capture contains no valid positive depths")
    for key, shape in shapes.items():
        if arrays[key].shape != shape or not np.isfinite(arrays[key]).all():
            raise ValueError(f"Invalid capture array: {key}")
    for key in ("T_base_camera", "T_base_table"):
        transform = arrays[key]
        if not np.allclose(transform[3], [0, 0, 0, 1]) or not np.isclose(np.linalg.det(transform[:3, :3]), 1.0, atol=1e-4):
            raise ValueError(f"Invalid rigid transformation: {key}")
    if min(arrays["camera_matrix"][0, 0], arrays["camera_matrix"][1, 1]) <= 0:
        raise ValueError("Invalid camera focal length")
    quaternion = arrays["measured_tcp_orientation"]
    if not np.isclose(np.linalg.norm(quaternion), 1.0, atol=1e-3):
        raise ValueError("Measured TCP quaternion is not normalized")
    return ({"rgb_image": rgb, "depth_image": depth,
             **{key: arrays[key] for key in ("camera_matrix", "T_base_camera", "T_base_table")}},
            {EEF_POS_NAME: arrays["measured_tcp_position"], EEF_QUAT_NAME: quaternion})
