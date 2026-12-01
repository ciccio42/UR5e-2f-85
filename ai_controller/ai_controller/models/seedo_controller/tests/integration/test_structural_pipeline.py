"""Deterministic graph builders -> matching -> replicability integration."""
import json
import math

import pytest
from results import ActionPlanningResult, ActionStep, SceneObject, SceneState, VisualPromptingResult
from ai_controller.models.seedo_controller.demo_structured_scene_builder import DemoStructuredSceneBuilder
from ai_controller.models.seedo_controller.runtime_structured_scene_builder import RuntimeStructuredSceneBuilder
from ai_controller.models.seedo_controller.structural_matcher import StructuralMatcher
from ai_controller.models.seedo_controller.replicability_checker import ReplicabilityChecker


def _plan(task):
    assembly = task == "nut_assembly"
    label = "blue ring" if assembly else "green cube"
    category = "ring" if assembly else "cube"
    destination = "peg" if assembly else "bin"
    step = ActionStep(
        pick_keyframe=1, place_keyframe=2, picked_track_id=0,
        picked_category=category, picked_color="blue" if assembly else "green",
        destination_track_id=1, destination_category=destination,
        destination_ordinal_from_left=None, relation="on" if assembly else "in",
        action=f"Pick {label} and place it at the demonstrated destination.",
        picked_detector_label=label, grasp_instruction=f"Pick up the {label}.",
    )
    return ActionPlanningResult(steps=(step,), status="completed", ambiguities=(),
                                natural_language_plan=step.action, task_type=task)


def _point(angle):
    return (int(round(100 + 80 * math.cos(math.radians(angle)))),
            int(round(100 + 80 * math.sin(math.radians(angle)))))


def _scene_object(object_id, category, center, label=None):
    return SceneObject(object_id=object_id, label=label or category,
                       category=category, attributes={}, pixel_coordinates=center,
                       position_camera=(0.0, 0.0, 0.5), position_base=(0.0, 0.0, 0.1))


@pytest.mark.parametrize("task", ["pick_and_place", "nut_assembly"])
@pytest.mark.parametrize("directions,tolerance,demo_angle,runtime_angle,wrong_category,duplicate_pick,valid_mapping,replicable", [
    (8, 0.0, 0, 0, False, False, True, True),
    (4, 0.0, 0, 0, False, False, True, True),
    (4, 15.0, 42, 48, False, False, True, True),
    (4, 0.0, 42, 48, False, False, False, False),
    (4, 15.0, 0, 90, False, False, False, False),
    (4, 15.0, 0, 0, True, False, True, False),
    (4, 15.0, 0, 0, False, True, True, False),
])
def test_graph_to_replicability(tmp_path, task, directions, tolerance, demo_angle,
                              runtime_angle, wrong_category, duplicate_pick, valid_mapping, replicable):
    plan = _plan(task)
    step = plan.steps[0]
    other = "bin" if step.destination_category == "peg" else "peg"
    visual = VisualPromptingResult(
        annotated_video_path=tmp_path / "unused-tracked.mp4",
        track_id_map={
            0: {"category": step.picked_category, "initial_center": (20, 20)},
            1: {"category": step.destination_category, "initial_center": _point(demo_angle)},
            2: {"category": step.destination_category, "initial_center": (100, 100)},
        },
        key_frame_coordinates={}, bounding_box_summary="synthetic", count_diagnostics={},
    )
    # A non-target destination changes category. Matching is spatial;
    # the checker verifies the category of the actual resolved destination.
    pick = _scene_object("runtime_pick", step.picked_category, (20, 20), step.picked_detector_label)
    objects = [pick,
               _scene_object("runtime_other", other, (100, 100)),
               _scene_object("runtime_target", other if wrong_category else step.destination_category,
                             _point(runtime_angle))]
    if duplicate_pick:
        objects.append(_scene_object("runtime_duplicate", step.picked_category, (30, 30), step.picked_detector_label))
    scene_state = SceneState(objects=tuple(objects))
    demo = DemoStructuredSceneBuilder(directions=directions, boundary_tolerance_deg=tolerance).run(visual, tmp_path)
    runtime = RuntimeStructuredSceneBuilder(directions=directions, boundary_tolerance_deg=tolerance).run(scene_state, tmp_path)
    assert len(demo.objects) == len(runtime.objects) == 2
    assert len(demo.relations) == len(runtime.relations) == 2
    assert {obj.object_id for obj in runtime.objects} == {"runtime_target", "runtime_other"}
    matching = StructuralMatcher(boundary_tolerance_deg=tolerance).run(demo, runtime, tmp_path)
    assert matching.is_valid is valid_mapping
    if valid_mapping:
        assert matching.is_unique
        assert {m.demo_object_id: m.runtime_object_id for m in matching.valid_mappings[0].matches} == {
            "1": "runtime_target", "2": "runtime_other",
        }
    else:
        assert not matching.valid_mappings
    checked = ReplicabilityChecker().run(plan, matching, scene_state, tmp_path)
    assert checked.replicable is replicable
    if replicable:
        assert not checked.failure_reasons
        assert len(checked.resolved_targets) == 1
        assert checked.resolved_targets[0].runtime_pick_object_id == "runtime_pick"
        assert checked.resolved_targets[0].runtime_place_object_id == "runtime_target"
    else:
        assert not checked.resolved_targets
        assert checked.failure_reasons
    for name in ("demo_structured_scene", "runtime_structured_scene", "structural_matching_result", "replicability_result"):
        with (tmp_path / f"{name}.json").open(encoding="utf-8") as stream:
            payload = json.load(stream)
        if name.endswith("structured_scene"):
            assert payload["directions"] == directions
            if directions == 4 and tolerance > 0:
                assert payload["boundary_tolerance_deg"] == tolerance
        if name == "replicability_result":
            assert payload["replicable"] is replicable
