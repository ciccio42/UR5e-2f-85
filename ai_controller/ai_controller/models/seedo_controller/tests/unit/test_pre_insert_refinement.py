"""Pre-insertion routing and deterministic motion geometry."""
from unittest.mock import MagicMock

import numpy as np
import pytest

from results import PrimitivePlan, PrimitiveStep, SceneState
from ai_controller.models.seedo_controller.task_types import TaskType
from .controller_fixtures import make_controller
from .test_seedo_controller import _action_plan


@pytest.mark.parametrize("enabled,has_input,expected", [
    (True, True, True), (True, False, False), (False, True, False),
])
def test_pre_insert_refinement_runs_before_motion(tmp_path, enabled, has_input, expected):
    c = make_controller()
    c.artifacts_dir = tmp_path
    c.action_plan = _action_plan(task_type=TaskType.NUT_ASSEMBLY.value)
    c.scene_state = SceneState(objects=())
    c.primitive_plan = PrimitivePlan(steps=(
        PrimitiveStep(name="aligning", arguments={"target": "wooden_peg_2"}),
        PrimitiveStep(name="inserting", arguments={"target": "wooden_peg_2"}),
    ), source_code="")
    c.pre_insert_refinement_enabled = enabled
    c.motion_layer = MagicMock()
    events = []
    c._run_pre_insert_nut_refinement = MagicMock(side_effect=lambda **kw: events.append("refine"))
    c.motion_layer.translate.side_effect = lambda **kw: events.append("translate") or []
    c._record_nut_visual_debug_actions = MagicMock()
    c._export_current_nut_visual_debug = MagicMock()
    data = {"robot_state": {}}
    if has_input:
        data["pre_insert_input"] = {"fresh": object()}
    c.inference(data, t=2)
    assert events == (["refine", "translate"] if expected else ["translate"])
    if expected:
        c._run_pre_insert_nut_refinement.assert_called_once_with(
            pre_insert_input=data["pre_insert_input"], robot_state=data["robot_state"],
            place_target="wooden_peg_2",
        )
    else:
        c._run_pre_insert_nut_refinement.assert_not_called()


@pytest.mark.parametrize("offset,accepted", [(0.01, True), (0.06, False)])
def test_motion_layer_pre_insert_lateral_correction(offset, accepted):
    from .test_motion_layer import (
        _motion_layer, _reset, _install_test_nut_geometry, _nut_scene_state,
        _primitive, NUT_TARGET, PEG_TARGET,
    )
    layer = _motion_layer(direct_motion={"inserting": True})
    _reset(layer, position=(0.20, 0.40, 0.12), task_type="nut_assembly")
    _install_test_nut_geometry(layer)
    layer.current_gripper_position = layer.gripper_closed_position
    scene = _nut_scene_state()
    for name, target in (("lift_up", NUT_TARGET), ("moving", PEG_TARGET), ("aligning", PEG_TARGET)):
        layer.translate(_primitive(name, target=target), scene)
    # Model a measured lateral offset after ALIGNING, without changing Z.
    layer.current_pose.position[0] += offset
    initial = layer.current_pose.position.copy()
    if not accepted:
        with pytest.raises(RuntimeError, match="lateral correction is unexpectedly large"):
            layer.translate(_primitive("inserting", target=PEG_TARGET), scene)
        np.testing.assert_allclose(layer.current_pose.position, initial)
        assert layer._nut_phase == "aligned"
    else:
        actions = layer.translate(_primitive("inserting", target=PEG_TARGET), scene)
        np.testing.assert_allclose(actions[0][:3], initial - np.array([offset, 0, 0]), atol=1e-8)
        _, hole_bottom, _ = layer._nut_current_hole_geometry()
        np.testing.assert_allclose(hole_bottom, [0.50, 0.30, 0.11], atol=1e-8)
        assert layer._nut_phase == "inserted"
