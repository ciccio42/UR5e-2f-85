"""Verify execution-time grasp planning and handoff without robot or model calls."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from results import PrimitivePlan, PrimitiveStep, ReplicabilityResult, ResolvedActionTargets, SceneState
from ai_controller.models.seedo_controller import seedo_controller as module
from .controller_fixtures import make_controller
from .test_seedo_controller import _action_plan


def _execution(tmp_path, monkeypatch):
    c = make_controller()
    c.artifacts_dir = tmp_path
    c.action_plan = _action_plan()
    c.scene_state = SceneState(objects=())
    c.primitive_plan = PrimitivePlan(steps=tuple(
        PrimitiveStep(name=name, arguments={"target": "runtime_pick"})
        for name in ("reach", "approaching", "pick")
    ), source_code="")
    c.motion_layer = MagicMock()
    c.motion_layer.translate.return_value = []
    c.replicability_result = ReplicabilityResult(
        replicable=True,
        resolved_targets=(ResolvedActionTargets(action_step_index=0,
            runtime_pick_object_id="runtime_pick", runtime_place_object_id="runtime_bin"),),
        failure_reasons=(),
    )
    c.grasp_planner = MagicMock()
    c.grasp_planner.backend_name = "graspgenx"
    c.grasp_planner.plan.return_value = SimpleNamespace(
        tcp_position_base=(0.1, 0.2, 0.3), tcp_orientation_base=(0, 0, 0, 1),
        approach_direction_base=(0, 0, -1), confidence=0.8, semantic_point_px=(12, 14),
    )
    monkeypatch.setenv("SEEDO_ISAAC_GRASP_Z_OFFSET_M", "0.0")
    robot = {module.EEF_POS_NAME: (0.0, 0.0, 0.5), module.EEF_QUAT_NAME: (0, 0, 0, 1)}
    grasp = {"rgb_image": object(), "depth_image": object(), "camera_matrix": np.eye(3),
             "T_base_camera": np.eye(4), "T_base_table": np.eye(4)}
    return c, robot, grasp


def test_grasp_planning_occurs_after_reach_before_approaching(tmp_path, monkeypatch):
    c, robot, grasp = _execution(tmp_path, monkeypatch)
    events = []
    c.motion_layer.translate.side_effect = lambda **kw: events.append(kw["primitive_step"].name) or []
    plan = c.grasp_planner.plan.return_value
    c.grasp_planner.plan.side_effect = lambda **kw: events.append("plan") or plan
    c.motion_layer.set_grasp_pose.side_effect = lambda **kw: events.append("handoff")
    c.inference({"robot_state": robot}, t=1)
    c.grasp_planner.plan.assert_not_called()
    c.inference({"robot_state": robot, "grasp_input": grasp}, t=2)
    c.inference({"robot_state": robot}, t=3)
    assert events == ["reach", "plan", "handoff", "approaching", "pick"]
    c.grasp_planner.plan.assert_called_once()
    kwargs = c.grasp_planner.plan.call_args.kwargs
    assert kwargs["rgb_image"] is grasp["rgb_image"]
    assert kwargs["grasp_instruction"] == c.action_plan.steps[0].grasp_instruction
    c.motion_layer.set_grasp_pose.assert_called_once()
    np.testing.assert_allclose(c.motion_layer.set_grasp_pose.call_args.kwargs["position"], plan.tcp_position_base)
    assert c.motion_layer.set_grasp_pose.call_args.kwargs["backend_name"] == "graspgenx"


def test_approaching_requires_fresh_observation(tmp_path, monkeypatch):
    c, robot, _ = _execution(tmp_path, monkeypatch)
    with pytest.raises(ValueError, match="fresh eye-in-hand grasp_input"):
        c.inference({"robot_state": robot}, t=2)
    c.grasp_planner.plan.assert_not_called()
    c.motion_layer.translate.assert_not_called()
    assert c.execution_status == "failed"
