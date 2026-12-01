"""Verify model reuse and prompt routing independently of GPU inference."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from ai_controller.models.seedo_controller import scene_perceiver as module


def test_adopt_visual_prompting_models_builds_fresh_predictor(monkeypatch):
    perceiver = module.ScenePerceiver.__new__(module.ScenePerceiver)
    perceiver.grounding_model = perceiver.sam = perceiver.sam_predictor = None
    predictor = object()
    factory = MagicMock(return_value=predictor)
    monkeypatch.setattr(module, "SamPredictor", factory)
    grounding, sam = object(), object()
    perceiver.adopt_visual_prompting_models(grounding, sam)
    factory.assert_called_once_with(sam)
    assert perceiver.grounding_model is grounding
    assert perceiver.sam is sam
    assert perceiver.sam_predictor is predictor
    perceiver.adopt_visual_prompting_models(grounding, sam)
    factory.assert_called_once_with(sam)
    new_sam = object()
    perceiver.adopt_visual_prompting_models(grounding, new_sam)
    assert factory.call_count == 2
    assert perceiver.sam is new_sam


@pytest.mark.parametrize("grounding,sam", [(None, object()), (object(), None), (None, None)])
def test_adopt_rejects_missing_models(grounding, sam):
    perceiver = module.ScenePerceiver.__new__(module.ScenePerceiver)
    with pytest.raises(ValueError, match="missing demonstration models"):
        perceiver.adopt_visual_prompting_models(grounding, sam)


@pytest.mark.parametrize("task,labels,required,excluded", [
    ("pick_and_place", ["green cube", "storage bin"],
     ("colored cubes", "storage bin"), ("wooden peg", "blue ring")),
    ("nut_assembly", ["blue ring", "wooden peg"],
     ("gray ring", "yellow ring", "blue ring", "wooden peg"), ("storage bin", "green cube")),
])
def test_prior_guided_discovery_selects_task_specific_prompt(monkeypatch, task, labels, required, excluded):
    perceiver = module.ScenePerceiver.__new__(module.ScenePerceiver)
    perceiver.perception_mode = "prior_guided"
    perceiver.prior_guided_task = task
    response = SimpleNamespace(choices=[SimpleNamespace(message=SimpleNamespace(
        content="Number: 2\nObjects: " + ", ".join(labels),
    ))])
    create = MagicMock(return_value=response)
    monkeypatch.setenv("OPENAI_API_KEY", "test-key")
    monkeypatch.setattr(module, "OpenAI", lambda: SimpleNamespace(
        chat=SimpleNamespace(completions=SimpleNamespace(create=create))))
    actual, metadata = perceiver._discover_detector_labels(np.zeros((8, 8, 3), dtype=np.uint8))
    assert actual == labels
    assert metadata == {}
    create.assert_called_once()
    prompt = str(create.call_args.kwargs["messages"])
    for value in required:
        assert value in prompt
    for value in excluded:
        assert value not in prompt
