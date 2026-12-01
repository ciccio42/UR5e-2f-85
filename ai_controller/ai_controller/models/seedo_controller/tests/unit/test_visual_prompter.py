"""Test the VisualPrompter wrapper without loading a detector or tracker."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from ai_controller.models.seedo_controller import visual_prompter as module


@pytest.mark.parametrize("mode,task", [
    ("generalized", None), ("prior_guided", "pick_and_place"),
    ("prior_guided", "nut_assembly"),
])
def test_forwards_preloaded_models_and_task(tmp_path, monkeypatch, mode, task):
    video = tmp_path / "demo.mp4"
    video.write_bytes(b"mock video")
    annotated = tmp_path / "annotated.mp4"
    annotated.write_bytes(b"mock output")
    result = SimpleNamespace(annotated_video_path=annotated)
    prompter = module.VisualPrompter(perception_mode=mode, prior_guided_task=task)
    monkeypatch.setattr(prompter, "_validate_model_paths", MagicMock())
    run = MagicMock(return_value=result)
    monkeypatch.setattr(module, "run_visual_prompting", run)
    grounding, sam, callback = object(), object(), MagicMock()
    assert prompter.run(video, (1, 5), tmp_path / "artifacts", grounding, sam, callback) is result
    kwargs = run.call_args.kwargs
    assert kwargs["perception_mode"] == mode
    assert kwargs["prior_guided_task"] == task
    assert kwargs["key_frames"] == "[1, 5]"
    assert kwargs["preloaded_grounding_model"] is grounding
    assert kwargs["preloaded_sam_model"] is sam
    assert kwargs["models_ready_callback"] is callback


@pytest.mark.parametrize("frames,match", [((), "At least one"), ((-1, 1), "negative"), ((3, 1), "chronological"), ((2, 2), "Duplicate")])
def test_invalid_keyframes(frames, match):
    with pytest.raises(ValueError, match=match):
        module.VisualPrompter._validate_keyframes(frames)
