"""Minimal deterministic controller construction for unit tests."""
from types import SimpleNamespace
from unittest.mock import MagicMock

from ai_controller.models.seedo_controller.seedo_controller import SeeDoController


def make_controller(mode="generalized", resolution="structural_2d"):
    """Build state without loading models, ROS, or OpenAI usage hooks."""
    controller = SeeDoController.__new__(SeeDoController)
    for name in (
        "device", "demo_path", "task_id", "artifacts_dir",
        "_temporary_artifacts_dir", "action_plan", "demo_structured_scene",
        "perception_result", "scene_state", "primitive_plan", "grasp_plan",
        "grasp_plan_target", "runtime_structured_scene",
        "structural_matching_result", "replicability_result", "execution_error",
        "grasp_planner",
    ):
        setattr(controller, name, None)
    controller.token_usage = SimpleNamespace(reset=MagicMock())
    controller.execution_status = "idle"
    controller.perception_mode = mode
    controller.generalized_destination_resolution = resolution
    controller.use_structural_matching = mode == "generalized" and resolution == "structural_2d"
    controller.prior_guided_task = "pick_and_place" if mode == "prior_guided" else None
    controller.grasp_planning_enabled = controller.use_structural_matching
    controller.post_grasp_refinement_enabled = False
    controller.pre_insert_refinement_enabled = False
    controller.structured_scene_directions = 8
    controller.structured_scene_boundary_tolerance_deg = 0.0
    controller.nut_pick_refinements = {}
    controller.nut_place_refinements = {}
    controller._reset_nut_visual_debug_state()
    controller.workspace_bottom_left = (0.0, 0.0)
    controller.workspace_top_right = (1.0, 1.0)
    for name in (
        "keyframe_selector", "visual_prompter", "demo_structured_scene_builder",
        "action_planner", "scene_interpreter", "runtime_structured_scene_builder",
        "structural_matcher", "replicability_checker", "lmp_generator", "motion_layer",
    ):
        setattr(controller, name, SimpleNamespace())
    controller.scene_perceiver = SimpleNamespace(
        grounding_model=object(), sam=object(),
        adopt_visual_prompting_models=MagicMock(),
    )
    return controller
