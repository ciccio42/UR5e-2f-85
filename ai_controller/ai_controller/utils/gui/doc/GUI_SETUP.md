# SeeDo Experiment Dashboard — Quick Setup

The web dashboard provides an interface for launching and monitoring SeeDo experiments in the real-robot and Isaac Sim environments. Its Python backend is served by FastAPI and Uvicorn; the frontend consists of static HTML, CSS and JavaScript files. No separate frontend build or Node.js installation is required.

## 1. Expected environment

Use the SeeDo ROS 2 container described in the corresponding launch guide:

- [Real robot setup](../../../models/seedo_controller/launch/start_seedo_real_test.md)
- [Isaac Sim setup](../../../models/seedo_controller/launch/start_seedo_isaac_sim.md)

The ROS workspace, camera publishers, experiment datasets, model checkpoints and grasping services must be configured as required by the selected experiment. Installing the dashboard alone does not install or start these components.

The dashboard has a dedicated virtual environment created with the container's system Python (`/usr/bin/python3`) and `--system-site-packages`. This allows it to use the container's ROS 2, cv_bridge and image-processing packages without installing the web dependencies into the SeeDo inference or grasping environments. Unlike the grasping environments, the GUI environment must retain access to ROS libraries.

### Persistent environment

From the repository root on the Linux host, before creating the container:

```bash
mkdir -p .runtime/seedo_gui_venv
```

Include the following bind mount in the existing Docker launch command (already present in the two launch guides):

```bash
-v "$(pwd)/.runtime/seedo_gui_venv":/opt/seedo_gui_venv \
```

The host directory is persistent storage, not a host-side Python environment. Create and use the virtual environment **inside the container** to preserve Python/ROS ABI compatibility. Do not copy a Windows virtual environment into it. If the underlying container Python or ROS distribution changes, back up and recreate the environment for that image.

## 2. Install the dashboard

Enter the running SeeDo container. For example, when named `seedo_ros2_container`:

```bash
docker exec -it seedo_ros2_container bash
```

Inside the container:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/gui/scripts
bash install_gui.sh
```

The installer creates or reuses `/opt/seedo_gui_venv` and installs the web dependencies: `fastapi`, `uvicorn[standard]`, `websockets`, `watchfiles`, `pydantic` and `PyYAML`. Pydantic and PyYAML are listed explicitly because the backend imports them directly. Some packages are already transitive dependencies.

NumPy, OpenCV (`cv2`), `rclpy`, `cv_bridge`, ROS message packages and `/usr/bin/ffmpeg` are expected to be available from the SeeDo container. The installer deliberately does not install a second OpenCV wheel, upgrade NumPy, modify the Docker image, or overwrite an existing virtual environment. It checks imports, a synthetic cv_bridge image conversion, application import and FFmpeg H.264 encoder availability. These are installation checks, not a robot or end-to-end integration test.

**Version status:** the web dependencies are currently unpinned pending verification against the known-good deployed GUI environment. Record the exact versions before claiming reproducible installation or updating an existing working environment.

## 3. Start the dashboard

The GUI and experiment child processes must inherit the ROS and SeeDo runtime configuration. In a fresh container shell, load the appropriate setup files:

```bash
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /home/ros2_ws/install/setup.bash
# If available and required by the selected environment:
if [ -f /opt/topic_based_ws/install/setup.bash ]; then
    source /opt/topic_based_ws/install/setup.bash
fi
```

The normal SeeDo container startup also sets Python paths for the source checkout and model packages. Preserve the environment required by the experiment launchers; do not activate the GUI virtual environment globally or use its Python to install inference packages.

Choose the execution mode explicitly, matching the running container:

```bash
export SEEDO_EXECUTION_MODE=real  # or isaac
export QT_QPA_PLATFORM=offscreen
```

For real-robot execution, remove any Isaac-only grasp Z offset inherited from another session:

```bash
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
```

Start any required model services using the relevant grasping setup guide before launching an experiment. Keep the corresponding socket and service environment variables configured in the GUI shell, particularly when using the persistent GraspGen-X worker.

From the outer `ai_controller` package directory:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller
PYTHONNOUSERSITE=1 /opt/seedo_gui_venv/bin/python -m uvicorn \
    ai_controller.utils.gui.backend.app:app \
    --host 0.0.0.0 \
    --port 8765
```

For development, optionally append `--reload`. Use a single server process for experiment execution; do not reload or restart the server while a robot experiment is active.

Open `http://localhost:8765` on the host, or `http://<host-ip>:8765` from a machine that can reach the SeeDo host on the trusted laboratory network. The launch guides use host networking. Do not expose the dashboard to the public Internet; the current dashboard can launch robot experiments and does not provide an authentication layer at its API routes.

## 4. Health and runtime checks

```bash
curl --fail http://127.0.0.1:8765/api/health
```

Check that `status` is `ok`, `ros_available` is `true`, and `execution_mode` matches the intended environment. The mode detection uses `SEEDO_EXECUTION_MODE` first, then the presence of `ROBOT_IP`, and otherwise defaults to Isaac. The health endpoint does not certify camera availability, grasping services, or physical robot readiness.

The dashboard exposes experiment selection for Pick-and-Place and Nut-Assembly, configuration and execution-mode selection, full and precomputed execution, process logs, pipeline events, interactive prompts, a front-camera stream and artifact browsing. Precomputed structural execution requires both the Action Plan and the matching demonstration structured scene. Use artifacts compatible with the selected configuration.

### Camera stream and recording

The default front-camera topic is `/zed_front/zed_node/rgb/color/rect/image`. It can be overridden before starting the GUI:

```bash
export SEEDO_GUI_FRONT_CAMERA_TOPIC=/zed_front/zed_node/rgb/color/rect/image
export SEEDO_GUI_RECORDING_FPS=11
```

The recording frame rate defaults to 11 FPS. The backend uses `/usr/bin/ffmpeg` for H.264 encoding. Saving a recording is controlled through the GUI's experiment interaction flow; verify the saved video in the resulting artifacts when recording is selected.

## 5. Troubleshooting

| Symptom | Check |
| --- | --- |
| GUI environment missing after container recreation | Confirm the persistent bind mount and run the installer in the container. |
| `ModuleNotFoundError: fastapi` or `uvicorn` | Use `/opt/seedo_gui_venv/bin/python`, not the system or inference interpreter. |
| ROS imports fail | Source the ROS underlay and workspace overlays; check `pyvenv.cfg` for `include-system-site-packages = true`. Verify the venv was built with the container's system Python. |
| NumPy/OpenCV/cv_bridge import or conversion errors | Inspect their actual import paths and versions. Do not blindly upgrade NumPy or install another OpenCV wheel; preserve the working ROS ABI. |
| Health endpoint shows the wrong execution mode | Set `SEEDO_EXECUTION_MODE` explicitly before launching the server. |
| No camera images | Check ROS camera publishers and the topic configured through `SEEDO_GUI_FRONT_CAMERA_TOPIC`. |
| H.264 recording unavailable | Verify `/usr/bin/ffmpeg -encoders` includes `libx264` and that the artifact directory is writable. |
| GUI loads but an experiment fails | Check the selected configuration, dataset mounts, ROS nodes and required model services using the existing launch and grasping guides. |
| Cannot connect from browser | Check the server address, port 8765, host networking and laboratory network access. |

## 6. Delivery verification — priority

Before finalizing dependency versions, inspect the **existing working environment**, without reinstalling anything:

```bash
/opt/seedo_gui_venv/bin/python --version
env -u PYTHONPATH PYTHONNOUSERSITE=1 \
    /opt/seedo_gui_venv/bin/python -m pip freeze --local
```

With the normal ROS environment sourced, inspect runtime package versions and import origins:

```bash
PYTHONNOUSERSITE=1 /opt/seedo_gui_venv/bin/python - <<'PY'
from importlib.metadata import version
import cv2
import numpy
import rclpy
import cv_bridge
for name in ("fastapi", "uvicorn", "websockets", "watchfiles", "pydantic", "PyYAML", "numpy"):
    print(name, version(name))
for module in (numpy, cv2, rclpy, cv_bridge):
    print(module.__name__, module.__file__)
print("OpenCV", cv2.__version__)
PY
```

Use these results to pin the direct web dependencies in `scripts/install_gui.sh`, retaining compatibility with the container's ROS and image-processing stack. Do not treat a complete `pip freeze` from the inference environment as the GUI's requirements. Validate the installer in a separate disposable GUI environment before replacing the known-good environment; `SEEDO_GUI_VENV` can select an alternative installation directory inside the container.

Final verification: dashboard import and health endpoint, real/Isaac mode detection, camera stream and optional recording, then an explicitly supervised experiment. The installer has not yet been executed in the target ROS environment as part of this documentation refactor.
