"""Deterministic keyframe validation and routing, without real video inference."""
from unittest.mock import MagicMock

import numpy as np
import pytest

from ai_controller.models.seedo_controller.keyframe_selector import KeyframeSelector


@pytest.mark.parametrize("mode", ["hand_velocity", "vlm"])
def test_run_dispatches_to_selected_backend(tmp_path, monkeypatch, mode):
    video = tmp_path / "demo.mp4"
    video.write_bytes(b"mock video")
    selector = KeyframeSelector(mode=mode)
    monkeypatch.setattr(
        selector,
        "_validate_video_path",
        MagicMock(return_value=video.resolve()),
    )
    frames = (np.zeros((4, 5, 3), dtype=np.uint8), np.ones((4, 5, 3), dtype=np.uint8))
    hand = MagicMock(return_value=((2, 8), frames))
    vlm = MagicMock(return_value=((2, 8), frames))
    monkeypatch.setattr(selector, "_run_hand_velocity", hand)
    monkeypatch.setattr(selector, "_run_vlm", vlm)
    artifacts = tmp_path / "artifacts"
    result = selector.run(video, artifacts)
    selected, unused = (hand, vlm) if mode == "hand_velocity" else (vlm, hand)
    selected.assert_called_once_with(video_path=video.resolve(), artifacts_dir=artifacts.resolve())
    unused.assert_not_called()
    assert result.keyframes == (2, 8)
    assert result.keyframe_images is frames


@pytest.mark.parametrize("keyframes,match", [
    ((1,), "Expected 2 keyframes"), ((-1, 2), "negative"),
    ((2, 1), "chronological"), ((1, 1), "Duplicate"),
])
def test_invalid_keyframe_indices(keyframes, match):
    with pytest.raises(ValueError, match=match):
        KeyframeSelector()._validate_keyframes(keyframes)


@pytest.mark.parametrize("image,exception,match", [
    (None, TypeError, "NumPy array"),
    (np.zeros((4, 4), dtype=np.uint8), ValueError, "invalid shape"),
    (np.zeros((4, 4, 3), dtype=np.float32), ValueError, "invalid dtype"),
    (np.zeros((0, 4, 3), dtype=np.uint8), ValueError, "empty"),
])
def test_invalid_keyframe_image(image, exception, match):
    with pytest.raises(exception, match=match):
        KeyframeSelector._validate_keyframe_images((1,), (image,))


def test_missing_video(tmp_path):
    with pytest.raises(FileNotFoundError):
        KeyframeSelector().run(tmp_path / "missing.mp4")
