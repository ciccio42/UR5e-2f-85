# SeeDo Experiment Dashboard — Setup and Usage

The dashboard provides a browser-based interface for configuring, launching and monitoring SeeDo experiments in Isaac Sim and on the physical robot. The backend uses FastAPI and Uvicorn; the frontend consists of static HTML, CSS and JavaScript. No Node.js installation or frontend build is required.

## 1. Prerequisites

Start the appropriate SeeDo ROS 2 container by following the corresponding guide:

- [Real robot setup](../../../models/seedo_controller/launch/start_seedo_real_test.md)
- [Isaac Sim setup](../../../models/seedo_controller/launch/start_seedo_isaac_sim.md)

The dashboard does not install the inference pipeline, ROS workspace, camera drivers, model checkpoints, datasets or grasping services. These must be configured separately according to the selected execution environment.

### Validated reference environment

The existing dashboard was checked on the NVIDIA DGX Spark on 2 December 2026:

| Component | Version / configuration |
| --- | --- |
| Docker image | `seedo_ros2:latest` |
| Platform | Linux ARM64 (aarch64) |
| System Python | 3.12.3 |
| ROS 2 | Jazzy |
| GUI environment | `/opt/seedo_gui_venv`, created with `--system-site-packages` |
| FastAPI | 0.162.0 |
| Uvicorn | 0.54.0 |
| Starlette | 1.10.0 |
| WebSockets | 17.3 |
| Pydantic | 2.14.1 installed locally; 2.13.5 imported at runtime |
| NumPy | 1.26.4 (SeeDo inference environment) |
| OpenCV | 4.10.0 (SeeDo inference environment) |
| PyYAML | 6.0.1 (system) |
| FFmpeg | 6.1.1, with `libx264` |

The dedicated GUI venv inherits the container's system packages to access ROS 2 and `cv_bridge`. The normal container `PYTHONPATH` also exposes `/opt/seedo-venv/lib/python3.12/site-packages`, which explains the runtime Pydantic version and the origin of NumPy and OpenCV. Preserve this configuration; do not activate the GUI venv globally or replace the inference environment with it.

## 2. Installation

### Persistent storage

From the repository root on the Linux host, before creating the container:

```bash
mkdir -p .runtime/seedo_gui_venv
```

Both launch guides already include the following bind mount:

```bash
-v "$(pwd)/.runtime/seedo_gui_venv":/opt/seedo_gui_venv \
```

Create and use the virtual environment inside the container, not on the host. This preserves compatibility with the container Python, ROS libraries and compiled packages. The mounted directory persists when the container is recreated.

### Install from scratch

Enter the running container (use its actual name if different):

```bash
docker exec -it seedo_ros2_container bash
```

Inside the container:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/gui/scripts
bash install_gui.sh
```

The [installer](../scripts/install_gui.sh) creates a system-Python virtual environment with `--system-site-packages` and installs the pinned web-package versions captured from the working GUI environment. It removes `PYTHONPATH` for the package installation only, to prevent interference from the inference environment. Runtime checks retain the normal ROS and SeeDo Python paths.

The installer checks Python imports, a synthetic `cv_bridge` image conversion, FastAPI application import and FFmpeg H.264 encoder availability. It does not install or upgrade NumPy, OpenCV, ROS or inference libraries directly.

If a GUI venv already exists, the installer checks it without reinstalling packages. It refuses to overwrite a non-empty directory that is not a valid GUI venv. If installation fails partway through, or the container Python/ROS ABI changes, back up the old environment and recreate it explicitly. A disposable environment may be used for testing:

```bash
SEEDO_GUI_VENV=/tmp/seedo_gui_venv_check bash install_gui.sh
```

The default path is `/opt/seedo_gui_venv`. `SEEDO_GUI_VENV` overrides the installation location; `SEEDO_GUI_PYTHON` overrides the system interpreter (default `/usr/bin/python3`). Use a compatible interpreter.

### Alternative installation — restore the delivery TAR archive

The recommended path is the installer above. As an optional shortcut, the delivery backup contains `.runtime/seedo_gui_venv.tar`, a complete snapshot of the dedicated GUI venv. The archive is specific to the reference Linux ARM64 container, system Python 3.12.3, ROS 2 Jazzy and the absolute path `/opt/seedo_gui_venv`. It does not contain the inherited ROS, NumPy, OpenCV, main SeeDo environment or FFmpeg dependencies. Prefer a clean installation when the target differs.

Backup folder: [SeeDo runtime resources](https://drive.google.com/drive/folders/1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z). Access depends on the owner retaining the share and granting permissions. Use the archive only once the delivery backup has completed and been verified; the transfer was still in progress during this documentation revision.

On the Linux host, configure Rclone (`rclone config`) with your own authorized Google Drive account. The examples call the remote `delivery_drive`; substitute its name if different. Run from the repository root before starting the container, with no GUI process using the destination:

```bash
bash <<'BASH'
set -euo pipefail
REMOTE="delivery_drive:"
DRIVE_ID="1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z"
[[ -d ai_controller/ai_controller/utils/gui ]]
DEST=.runtime/seedo_gui_venv
if [[ -e "$DEST" || -L "$DEST" ]]; then
    if [[ -L "$DEST" || ! -d "$DEST" || -n "$(find "$DEST" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
        echo "Refusing to overwrite: $DEST" >&2
        exit 1
    fi
fi
mkdir -p .runtime
ARCHIVES=$(mktemp -d "$PWD/.runtime/restore-gui.XXXXXX")
rclone copyto "${REMOTE}.runtime/seedo_gui_venv.tar" \
    "$ARCHIVES/seedo_gui_venv.tar" \
    --drive-root-folder-id "$DRIVE_ID" --checksum -P
rclone check "${REMOTE}.runtime" "$ARCHIVES" \
    --drive-root-folder-id "$DRIVE_ID" \
    --include '/seedo_gui_venv.tar' --one-way -P
tar -tf "$ARCHIVES/seedo_gui_venv.tar" > /dev/null
tar -xf "$ARCHIVES/seedo_gui_venv.tar" -C .runtime \
    --no-same-owner --same-permissions
printf 'Archive retained at: %s\n' "$ARCHIVES"
BASH
```

TAR preserves executable permissions and symbolic links, unlike a direct directory copy through Drive. Extract into `.runtime`, so the original directory name is retained. Start the compatible container with its original GUI bind mount, then run the installer in its existing-venv validation mode and the HTTP checks in Section 5. Remove the downloaded temporary TAR only after validation. If restoration fails, keep the backup separate and create a fresh environment with the installer. Do not install a Windows venv or overwrite a working GUI environment.

## 3. Launch the dashboard

Inside the container, retain the environment configured by the SeeDo launch guide. If needed, source the ROS underlay and available overlays:

```bash
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /home/ros2_ws/install/setup.bash
if [ -f /opt/topic_based_ws/install/setup.bash ]; then
    source /opt/topic_based_ws/install/setup.bash
fi
```

Choose the mode that matches the actual container and running infrastructure. For the physical robot:

```bash
export SEEDO_EXECUTION_MODE=real
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
```

For Isaac Sim (the offset below is the setting used in the existing Isaac launch guide):

```bash
export SEEDO_EXECUTION_MODE=isaac
export SEEDO_ISAAC_GRASP_Z_OFFSET_M=0.020
```

For either mode, when using the persistent GraspGen-X worker configured in the launch guides:

```bash
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock
export SEEDO_GRASPGENX_GEOMETRY_PERSISTENT=1
export SEEDO_GRASPGENX_GEOMETRY_SOCKET=/tmp/seedo_graspgenx_geometry_worker.sock
```

Start the required model services as described in the [GraspMolmo + GraspGen-X setup guide](../../grasping/doc/GRASPING_SETUP_GRASPMOLMO_GRASPGENX.md). Setting the socket variables does not start the services. The default Solution uses both the persistent inference worker and the persistent geometry worker.

Launch the dashboard from the outer `ai_controller` package directory:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller
PYTHONNOUSERSITE=1 /opt/seedo_gui_venv/bin/python -m uvicorn \
    ai_controller.utils.gui.backend.app:app \
    --host 0.0.0.0 \
    --port 8765
```

For development, optionally append `--reload`. Use a single server process and do not restart or reload it during an active experiment.

Open `http://localhost:8765` on the host, or `http://<host-ip>:8765` from a machine that can reach the host over the trusted laboratory network. The launch guides use host networking. The dashboard has no API authentication layer and can launch robot experiments; do not expose it to the public Internet. Use the normal laboratory safety procedures and supervise real-robot experiments.

## 4. Dashboard operation

The dashboard provides:

- Pick-and-Place and Nut-Assembly task selection.
- Standard, modified and custom demonstration selection.
- Isaac scene configuration when running in simulation.
- Full Pipeline execution and Precomputed execution.
- Process status and logs, pipeline events, interactive prompts, front-camera streaming and artifact browsing.

The execution environment is detected automatically and is not editable in the GUI. Detection prioritizes `SEEDO_EXECUTION_MODE`, then the presence of `ROBOT_IP`, and otherwise defaults to Isaac. The current controller configuration is also selected automatically: the default Solution YAML at `config/seedo_controller.yaml` under `models/seedo_controller`.

Full Pipeline execution processes the selected demonstration and runtime scene. Precomputed execution with the default Solution configuration requires both the Action Plan (`action_plan.json`) and the corresponding Demonstration Structured Scene (`demo_structured_scene.json`). The artifacts must come from a compatible demonstration and configuration and their paths must be accessible inside the container. Demo-only execution is available through the command-line launchers, not as a separate dashboard execution type.

### Camera stream and recording

The default front-camera topic is `/zed_front/zed_node/rgb/color/rect/image`. The topic and recording FPS may be configured before starting the server:

```bash
export SEEDO_GUI_FRONT_CAMERA_TOPIC=/zed_front/zed_node/rgb/color/rect/image
export SEEDO_GUI_RECORDING_FPS=11
```

Recording uses `/usr/bin/ffmpeg` with H.264 encoding. Saving a recording is handled by the experiment interaction flow; verify the saved video among the experiment artifacts. Camera streaming and recording require a working ROS camera publisher and writable artifact storage.

## 5. Verification and troubleshooting

With the server running, check:

```bash
curl --fail http://127.0.0.1:8765/api/health
curl --fail http://127.0.0.1:8765/api/controllers
curl --fail http://127.0.0.1:8765/api/experiment/options
```

The health response should show `status: ok`, `ros_available: true` and the expected execution mode. The controller and options endpoints should list the supported tasks and execution types. The health endpoint does not certify camera availability, grasping services or robot readiness.

To inspect the local web-package installation without the inference `PYTHONPATH`:

```bash
env -u PYTHONPATH PYTHONNOUSERSITE=1 \
    /opt/seedo_gui_venv/bin/python -m pip freeze --local
```

To inspect actual runtime import paths, retain the normal container environment:

```bash
/opt/seedo_gui_venv/bin/python - <<'PY'
import fastapi, pydantic, numpy, cv2, yaml, rclpy, cv_bridge
for module in (fastapi, pydantic, numpy, cv2, yaml, rclpy, cv_bridge):
    print(module.__name__, getattr(module, '__version__', 'N/A'), module.__file__)
PY
```

| Symptom | Recommended check |
| --- | --- |
| GUI environment missing | Verify the persistent bind mount and run the installer inside the container. |
| FastAPI or Uvicorn cannot be imported | Use `/opt/seedo_gui_venv/bin/python`, not the inference interpreter. |
| ROS imports fail | Check ROS setup files, the container Python version and `include-system-site-packages = true` in `pyvenv.cfg`. |
| Image conversion fails | Check the actual NumPy, OpenCV and `cv_bridge` import paths and ABI compatibility; avoid indiscriminate upgrades. |
| Wrong execution mode | Set `SEEDO_EXECUTION_MODE` explicitly before launching the server. |
| No camera images | Verify ROS publishers and `SEEDO_GUI_FRONT_CAMERA_TOPIC`. |
| Recording unavailable | Run `/usr/bin/ffmpeg -hide_banner -encoders` and confirm `libx264`; check writable artifact storage. |
| Experiment fails to start | Verify dataset mounts, controller configuration, ROS nodes and required model services. |
| Browser cannot connect | Verify port 8765, server address, host networking and laboratory network access. |

A `pip check` run on the reference environment reported inherited `dlimp` dependencies (`tensorflow-datasets` missing and TensorFlow 2.21.0 rather than the requested 2.15.0). These did not prevent the tested GUI imports or HTTP endpoints from working. Do not alter the inference or system TensorFlow installation merely to silence these reports; investigate separately if relevant to the selected workload.

### Validation status

On 2 December 2026, the existing Spark environment successfully imported the GUI dependencies and application, provided the `libx264` encoder, and returned valid responses from `/api/health`, `/api/controllers` and `/api/experiment/options` in Isaac mode with ROS available. No new physical or simulated experiment was launched as part of this verification.

The pinned installer was updated from the captured local package inventory. Its fresh installation and synthetic image-conversion check have not yet been rerun on a clean target container. Restoration of the new delivery TAR archive has not yet been tested. The snapshot is specific to the reference container, not a complete lockfile for all inherited system and inference dependencies. Validate a fresh or restored environment before using it for experiments.
