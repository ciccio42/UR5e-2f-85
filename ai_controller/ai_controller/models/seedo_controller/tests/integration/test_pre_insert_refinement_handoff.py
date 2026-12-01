"""Pre-insertion integration: real controller and motion layer, mocked vision only."""
import json
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from .test_graspgenx_controller_handoff import (
    _make_nut_controller, _robot_state, _grasp_input, PEG_TARGET_ID,
)
from .replay_support import load_eye_in_hand_npz


@pytest.mark.parametrize("scenario", [
    "fresh", "occluded_peg", "rejected_hole", "inconsistent_peg",
    "excessive_correction", "misaligned_axes", "missing_capture", "disabled",
])
def test_pre_insert_perception_to_motion(tmp_path, monkeypatch, scenario):
    monkeypatch.setenv("SEEDO_ISAAC_GRASP_Z_OFFSET_M", "0.0")
    controller, planner = _make_nut_controller(tmp_path)
    reach = controller.inference({"robot_state": _robot_state()}, t=1)
    controller.inference({"robot_state": {"eef_pos": reach[-1][:3], "eef_quat": reach[-1][3:7]},
                          "grasp_input": _grasp_input()}, t=2)
    assert len(planner.calls) == 1
    for t in (3, 4, 5, 6):
        assert controller.inference({}, t=t)
    layer = controller.motion_layer
    # Make each insertion submove a direct command to independently check
    # the initial lateral correction before any axial insertion command.
    layer.direct_motion["inserting"] = True
    tcp = layer.current_pose.position.copy()
    quat = layer.current_pose.orientation.copy()
    _, old_bottom, _ = layer._nut_current_hole_geometry()
    old = controller.nut_place_refinements[PEG_TARGET_ID]
    old_xy = np.asarray(old["axis_xy_base"], dtype=float).copy()
    old_support_z = float(old["peg_support_point_base"][2])
    old_tip_z = float(old["peg_tip_point_base"][2])
    hole_shift = np.array([-0.012, 0.004, 0.0])
    if scenario == "excessive_correction":
        hole_shift = np.array([-0.06, 0.0, 0.0])
    hole_bottom = old_bottom + hole_shift
    axis = np.array([0., 0., 1.]) if scenario != "misaligned_axes" else np.array([0.2, 0., np.sqrt(0.96)])
    hole = {"accepted": scenario != "rejected_hole", "rejection_reasons": ["test rejection"] if scenario == "rejected_hole" else [],
            "hole_bottom_center_base": hole_bottom.tolist(),
            "hole_center_base": (hole_bottom + 0.020 * axis).tolist(), "hole_axis_base": axis.tolist()}
    peg_xy = old_xy + ([0.06, 0.0] if scenario == "inconsistent_peg" else [0.005, 0.0])
    peg = {"accepted": scenario != "occluded_peg", "axis_xy_base": peg_xy.tolist(),
           "center_pixel": [300., 200.], "rejection_reasons": ["occluded"] if scenario == "occluded_peg" else []}
    capture = _grasp_input()
    capture["T_base_camera"][2, 3] = -0.5  # points are in front of this synthetic camera
    vision = SimpleNamespace(
        detect_post_grasp_target_mask=MagicMock(return_value={"mask": np.ones(capture["depth_image"].shape, dtype=bool)}),
        refine_post_grasp_nut_hole=MagicMock(return_value=hole),
        refine_pre_insert_peg_top=MagicMock(return_value=peg),
    )
    controller.scene_perceiver = vision
    controller.pre_insert_refinement_enabled = scenario != "disabled"
    data = {"robot_state": {"eef_pos": tcp, "eef_quat": quat}}
    if scenario != "missing_capture":
        data["pre_insert_input"] = capture
    failures = {"rejected_hole": "Fresh pre-insert hole refinement was not accepted",
                "inconsistent_peg": "Pre-insert peg geometry is inconsistent",
                "excessive_correction": "lateral correction is unexpectedly large",
                "misaligned_axes": "Hole and peg axes are not aligned"}
    if scenario in failures:
        with pytest.raises(RuntimeError, match=failures[scenario]):
            controller.inference(data, t=7)
        assert controller.execution_status == "failed"
        assert layer._nut_phase == "aligned"
        return
    actions = controller.inference(data, t=7)
    assert actions and layer._nut_phase == "inserted"
    if scenario in {"missing_capture", "disabled"}:
        vision.detect_post_grasp_target_mask.assert_not_called()
        expected_xy = old_xy
    else:
        vision.detect_post_grasp_target_mask.assert_called_once()
        vision.refine_post_grasp_nut_hole.assert_called_once()
        vision.refine_pre_insert_peg_top.assert_called_once()
        expected_xy = old_xy if scenario == "occluded_peg" else peg_xy
        correction = np.r_[expected_xy - hole_bottom[:2], 0.]
        np.testing.assert_allclose(actions[0][:3], tcp + correction, atol=1e-8)
        with (controller.artifacts_dir / "scene_perceiver/pre_insert/pre_insert_refinement.json").open(encoding="utf-8") as stream:
            report = json.load(stream)
        assert report["hole_updated"] and report["peg_valid"]
        assert report["peg_source"] == ("old" if scenario == "occluded_peg" else "fresh")
        np.testing.assert_allclose(report["lateral_correction_base_m"], correction, atol=1e-8)
    _, final_bottom, final_axis = layer._nut_current_hole_geometry()
    np.testing.assert_allclose(final_bottom, np.r_[expected_xy, old_support_z + 0.010], atol=1e-8)
    np.testing.assert_allclose(final_axis, [0, 0, 1], atol=1e-8)
    updated = controller.nut_place_refinements[PEG_TARGET_ID]
    assert updated["peg_tip_point_base"][2] == pytest.approx(old_tip_z)
    assert updated["peg_support_point_base"][2] == pytest.approx(old_support_z)


def test_recorded_pre_insert_capture(case_dir):
    """Validate persisted acquisition and correction diagnostics without re-inference."""
    captures = list(case_dir.rglob("pre_insert_raw_input.npz"))
    if not captures:
        pytest.skip("This recorded case has no pre-insertion acquisition")
    assert len(captures) == 1, "Pass the directory of a single recorded case"
    observation, state = load_eye_in_hand_npz(captures[0])
    assert observation["rgb_image"].shape[:2] == observation["depth_image"].shape
    assert set(state) == {"eef_pos", "eef_quat"}
    report_path = captures[0].with_name("pre_insert_refinement.json")
    with report_path.open(encoding="utf-8") as stream:
        report = json.load(stream)
    correction = np.asarray(report["lateral_correction_base_m"], dtype=float)
    assert correction.shape == (3,) and np.isfinite(correction).all()
    assert correction[2] == pytest.approx(0.0)
    assert np.linalg.norm(correction) == pytest.approx(report["lateral_correction_norm_m"], abs=1e-9)
    assert report["lateral_correction_gate_ok"] == (np.linalg.norm(correction) <= report["motion_gate_m"])
    assert report["axis_gate_ok"] == (report["axis_alignment_dot"] >= 0.990)
    if report["hole_updated"] and report["peg_source"] == "fresh":
        hole = np.asarray(report["hole_refinement"]["hole_bottom_center_base"], dtype=float)
        peg_xy = np.asarray(report["peg_refinement"]["axis_xy_base"], dtype=float)
        np.testing.assert_allclose(correction[:2], peg_xy - hole[:2], atol=1e-9)
