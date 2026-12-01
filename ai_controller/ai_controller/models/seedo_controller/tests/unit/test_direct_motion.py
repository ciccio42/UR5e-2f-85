"""Direct-motion configuration and waypoint behavior."""
from unittest.mock import MagicMock

import numpy as np
import pytest

from ai_controller.models.seedo_controller import motion_layer as module
from .test_motion_layer import _motion_layer, _reset, _primitive, _scene_state, _scene_object


@pytest.mark.parametrize("flags,exception,match", [
    ([], TypeError, "dictionary"), ({"unknown": True}, ValueError, "Unsupported direct_motion"),
    ({"reach": 1}, TypeError, "must be a boolean"),
])
def test_invalid_direct_motion(flags, exception, match):
    with pytest.raises(exception, match=match):
        _motion_layer(direct_motion=flags)


def test_direct_motion_applies_only_to_configured_primitive(monkeypatch):
    layer = _motion_layer(direct_motion={"reach": True})
    _reset(layer, position=(0.1, 0.2, 0.3))
    interpolator = MagicMock(return_value=[])
    monkeypatch.setattr(module, "build_linear_waypoints", interpolator)
    scene = _scene_state(_scene_object("target", position_base=(0.4, 0.5, 0.6)))
    actions = layer.translate(_primitive("reach"), scene)
    assert len(actions) == 1
    np.testing.assert_allclose(actions[0][:3], [0.4, 0.44, 0.7])
    np.testing.assert_allclose(layer.current_pose.position, actions[0][:3])
    interpolator.assert_not_called()
    assert layer.translate(_primitive("moving"), scene) == []
    interpolator.assert_called_once()
    assert layer.direct_motion["reach"] is True
    assert layer.direct_motion["moving"] is False
