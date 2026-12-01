"""Replay a saved grasp pose through the actual Pick-and-Place motion policy."""
import json
import numpy as np
import pytest
from results import PrimitiveStep, SceneObject, SceneState
from ai_controller.models.seedo_controller.motion_layer import SeeDoMotionLayer


def test_recorded_grasp_motion_replay(grasp_plan_path):
    with grasp_plan_path.open(encoding="utf-8") as stream:
        payload = json.load(stream)
    # Old artifacts without the backend field originated from M2T2.
    backend = str(payload.get("backend", "m2t2")).strip().lower()
    assert backend in {"m2t2", "graspgenx"}
    tcp = np.asarray(payload["tcp_position_base"], dtype=np.float64)
    quat = np.asarray(payload["tcp_orientation_base"], dtype=np.float64)
    direction = np.asarray(payload["approach_direction_base"], dtype=np.float64)
    assert tcp.shape == (3,) and np.isfinite(tcp).all()
    assert quat.shape == (4,) and np.isfinite(quat).all() and np.linalg.norm(quat) > 0
    assert direction.shape == (3,) and np.isfinite(direction).all() and np.linalg.norm(direction) > 0
    quat /= np.linalg.norm(quat)
    direction /= np.linalg.norm(direction)
    layer = SeeDoMotionLayer(grasp_orientation=[0, 0, 0, 1], min_step=0.01,
                            reach_hover_height=0.15, approach_z_offset=0.0,
                            release_height_offset=0.10, lift_height=0.15,
                            gripper_open_position=0.1, gripper_closed_position=0.8,
                            grasp_planning_enabled=True, pregrasp_distance=0.08,
                            grasp_depth_offset=0.005, retreat_distance=0.04)
    dest = tcp + np.array([0.15, -0.10, 0.02])
    def obj(name, label, category, pos):
        return SceneObject(object_id=name, label=label, category=category, attributes={},
                           pixel_coordinates=(0, 0), position_camera=(0., 0., 0.5), position_base=tuple(pos))
    scene = SceneState(objects=(obj("pick", "recorded target", "ring", tcp), obj("bin", "storage bin", "bin", dest)))
    layer.reset(current_position=tcp + [0.0, 0.0, 0.2], current_orientation=[0, 0, 0, 1], task_type="pick_and_place")
    def translate(name, target):
        actions = layer.translate(PrimitiveStep(name=name, arguments={"target": target}), scene)
        assert actions and all(a.shape == (8,) and np.isfinite(a).all() for a in actions)
        return actions
    reach = translate("reach", "pick")
    assert reach[-1][7] == pytest.approx(0.1)
    layer.set_grasp_pose(tcp, quat, direction, backend_name=backend)
    approach = translate("approaching", "pick")
    final_grasp = tcp if backend == "graspgenx" else tcp + 0.005 * direction
    np.testing.assert_allclose(approach[-1][:3], final_grasp, atol=1e-8)
    assert abs(float(np.dot(approach[-1][3:7], quat))) == pytest.approx(1.0)
    if backend == "m2t2":
        pregrasp = final_grasp - 0.08 * direction
        assert any(np.allclose(a[:3], pregrasp, atol=1e-8) for a in approach)
    pick = translate("pick", "pick")
    assert all(a[7] == pytest.approx(0.8) for a in pick)
    if backend == "graspgenx":
        assert len(pick) == 1
        np.testing.assert_allclose(pick[-1][:3], tcp, atol=1e-8)
    else:
        assert len(pick) > 1
        np.testing.assert_allclose(pick[-1][:3], final_grasp - 0.04 * direction, atol=1e-8)
    lift = translate("lift_up", "pick")
    np.testing.assert_allclose(lift[-1][:3], pick[-1][:3] + [0, 0, 0.15], atol=1e-8)
    moving = translate("moving", "bin")
    np.testing.assert_allclose(moving[-1][:3], [dest[0], dest[1], lift[-1][2]], atol=1e-8)
    placing = translate("placing", "bin")
    np.testing.assert_allclose(placing[-1][:3], dest + [0, 0, 0.10], atol=1e-8)
    assert placing[-1][7] == pytest.approx(0.1)
    assert all(a[7] == pytest.approx(0.8) for a in placing[:-1])
