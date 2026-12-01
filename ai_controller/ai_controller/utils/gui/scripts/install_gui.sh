#!/usr/bin/env bash
set -euo pipefail

# Install only the dashboard's web dependencies, inside the SeeDo container.
# Keep ROS 2, cv_bridge, OpenCV, and NumPy supplied by the container.
VENV_DIR="${SEEDO_GUI_VENV:-/opt/seedo_gui_venv}"
PYTHON_BIN="${SEEDO_GUI_PYTHON:-/usr/bin/python3}"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_ROOT="$(cd -- "${SCRIPT_DIR}/../../../.." && pwd)"
VENV_PYTHON="${VENV_DIR}/bin/python"

if [[ ! -x "${PYTHON_BIN}" ]]; then
    echo "Missing system Python: ${PYTHON_BIN}" >&2
    exit 1
fi

# Source the ROS underlay and available overlays, including when invoked
# from a new docker exec shell. ROS setup scripts may use unset variables.
set +u
if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi
for setup in /home/ros2_ws/install/setup.bash /opt/topic_based_ws/install/setup.bash; do
    if [[ -f "${setup}" ]]; then
        source "${setup}"
    fi
done
set -u

# A missing mount must not result in a non-persistent installation.
if [[ "${VENV_DIR}" == /opt/seedo_gui_venv ]]; then
    if ! mountpoint -q "${VENV_DIR}"; then
        echo "Mount .runtime/seedo_gui_venv at ${VENV_DIR} before installing." >&2
        exit 1
    fi
fi

if [[ -f "${VENV_DIR}/pyvenv.cfg" ]]; then
    if [[ ! -x "${VENV_PYTHON}" ]] || ! grep -Eiq '^include-system-site-packages[[:space:]]*=[[:space:]]*true[[:space:]]*$' "${VENV_DIR}/pyvenv.cfg"; then
        echo "Existing venv is incompatible. Back it up and recreate it explicitly." >&2
        exit 1
    fi
    echo "Reusing existing GUI venv: ${VENV_DIR}"
else
    if [[ -d "${VENV_DIR}" && -n "$(find "${VENV_DIR}" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
        echo "Refusing to overwrite non-empty directory: ${VENV_DIR}" >&2
        exit 1
    fi
    env -u PYTHONPATH PYTHONNOUSERSITE=1 "${PYTHON_BIN}" -m venv --system-site-packages "${VENV_DIR}"
fi

# Prevent SeeDo's model venv (exported by the container entrypoint) from
# affecting pip's resolution. Do not remove ROS paths for runtime checks.
# No --upgrade or --clear: preserve an already working GUI environment.
# Exact versions will be pinned after checking the known-good environment.
env -u PYTHONPATH PYTHONNOUSERSITE=1 "${VENV_PYTHON}" -m pip install \
    fastapi \
    'uvicorn[standard]' \
    websockets \
    watchfiles \
    pydantic \
    PyYAML

# Check the actual runtime imports without running a server, subscribing to
# a camera, contacting a model backend, or sending any robot command.
cd "${PACKAGE_ROOT}"
PYTHONNOUSERSITE=1 "${VENV_PYTHON}" - <<'PY'
import sys
from importlib.metadata import version
import fastapi
import uvicorn
import websockets
import watchfiles
import pydantic
import yaml
import numpy as np
import cv2
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, JointState
from ai_controller.utils.gui.backend.app import app

# Exercise the NumPy/OpenCV/cv_bridge combination with an in-memory image.
bridge = CvBridge()
image = np.zeros((2, 2, 3), dtype=np.uint8)
message = bridge.cv2_to_imgmsg(image, encoding="bgr8")
assert isinstance(message, Image)
assert np.array_equal(bridge.imgmsg_to_cv2(message, desired_encoding="bgr8"), image)
print("Python:", sys.executable)
for name in ("fastapi", "uvicorn", "websockets", "watchfiles", "pydantic", "PyYAML", "numpy"):
    print(f"{name}: {version(name)}")
print("OpenCV:", cv2.__version__)
print("NumPy source:", np.__file__)
print("OpenCV source:", cv2.__file__)
print("ROS 2 imports, cv_bridge round trip and dashboard import: OK")
print("Dashboard:", app.title)
PY

if [[ ! -x /usr/bin/ffmpeg ]]; then
    echo "Missing /usr/bin/ffmpeg (provided by the SeeDo container)." >&2
    exit 1
fi
encoders="$(/usr/bin/ffmpeg -hide_banner -encoders 2>&1)"
if ! grep -qw libx264 <<< "${encoders}"; then
    echo "FFmpeg has no libx264 encoder; H.264 recording is unavailable." >&2
    exit 1
fi

echo "GUI installation checks completed."
echo "Start the dashboard from ${PACKAGE_ROOT} with:"
echo "  PYTHONNOUSERSITE=1 ${VENV_PYTHON} -m uvicorn ai_controller.utils.gui.backend.app:app --host 0.0.0.0 --port 8765"
