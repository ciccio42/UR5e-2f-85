# SeeDo ROS 2 Docker — Build and Startup

This guide describes the Docker image hierarchy and container preparation for the SeeDo controller. It applies to the final project deployment on NVIDIA DGX Spark (GB10, ARM64), Ubuntu 24.04-based containers, ROS 2 Jazzy, Python 3.12 and CUDA 13.0. The Dockerfiles include CUDA-version and GPU-architecture-specific dependencies; they are not a platform-independent installation recipe.

For controller configuration and checkpoint acquisition, see the [SeeDo Controller README](../../ai_controller/ai_controller/models/seedo_controller/README.md). For full robot or simulator startup, use the launch guides linked in Section 7.

## 1. Host prerequisites

Use a Linux host with Docker and NVIDIA Container Toolkit configured for GPU access. Ensure sufficient disk space for the image layers, model files, compilation caches, the separate component environments and experimental results. Network access to the NVIDIA/Ubuntu/ROS package repositories, Git repositories, PyTorch wheels and model providers is required for a fresh installation. Verify the host GPU and Docker installation before building:

```bash
nvidia-smi
docker version
docker system df
df -h .
```

From the repository root, initialize the Git submodules and obtain the core model checkpoints **before building the final SeeDo image**. Follow [checkpoint setup](../../ai_controller/ai_controller/models/seedo_controller/README.md#3-core-perception-checkpoints) for the recommended original downloads or the optional Rclone recovery. Do not add an API key to the build context or Dockerfile.

## 2. Build the parent images

The build hierarchy is defined by the `FROM` instructions in the repository:

```text
nvidia/cuda:13.0.1-runtime-ubuntu24.04
    -> ros2:latest                       docker/ros2Jazzy
        -> ur_ros2:latest                docker/URRos2
            -> ur_robotiq:latest         docker/UR_Robotiq
                -> ur_robotiq_teleoperation:latest
                                         docker/UR_Robotiq_Teleoperation
                    -> seedo_ros2:latest docker/models/SeeDo_Ros2
```

If `ur_robotiq_teleoperation:latest` already exists locally and is compatible with the intended deployment, it can be reused. Check with:

```bash
docker image inspect ur_robotiq_teleoperation:latest \
    --format '{{.Id}} {{.Os}}/{{.Architecture}}'
```

Otherwise, build the dependency chain in order. **From the repository root**, use the `docker/` directory as the build context for these four parent images. In particular, the Robotiq and teleoperation Dockerfiles copy entrypoint scripts relative to that context.

```bash
bash <<'BASH'
set -euo pipefail
docker build -f docker/ros2Jazzy -t ros2:latest docker
docker build -f docker/URRos2 -t ur_ros2:latest docker
docker build -f docker/UR_Robotiq -t ur_robotiq:latest docker
docker build -f docker/UR_Robotiq_Teleoperation \
    -t ur_robotiq_teleoperation:latest docker
BASH
```

The teleoperation parent also contains dependencies used by other controller backends. Its inherited CUDA/PyTorch stack is not the final SeeDo inference stack; the child Dockerfile creates a dedicated CUDA 13 environment. The parent Dockerfiles contain upstream dependencies that are not all pinned, so a fresh build can differ from the previously deployed image. Do not remove the known-good local image until a replacement is validated.

## 3. Build the SeeDo image

The final build context is the **repository root**, not `docker/` or `docker/models/`. This is necessary because the Dockerfile copies the SeeDo and GroundingDINO source trees, the lowercase `models/seedo/` checkpoint tree and the SeeDo entrypoint from the repository.

Run the following command from the repository root:

```bash
docker build \
    --build-arg BASE_IMAGE=ur_robotiq_teleoperation:latest \
    -f docker/models/SeeDo_Ros2 \
    -t seedo_ros2:latest \
    .
```

The image construction includes:

- CUDA Toolkit 13.0 and the CUDA 13 PyTorch stack (`torch==2.13.0`, `torchvision==0.28.0`) in `/opt/seedo-venv`.
- The original SeeDo and GroundingDINO submodule sources and the local perception checkpoints under `/opt/checkpoints/seedo`.
- SAM and SAM2 source repositories pinned to the revisions in the Dockerfile, the GB10 GroundingDINO CUDA extension, and the main perception/inference dependencies.
- ROS image conversion support, FFmpeg and the topic-based ROS control workspace for Isaac Sim.
- Core Python import checks and the SeeDo ROS entrypoint.

The build does not install the separately mounted GraspMolmo, GraspGen-X, M2T2 or GUI virtual environments. Do not copy their packages into `/opt/seedo-venv`.

If the repository contains large local `.runtime/`, `external/` or experiment data, avoid sending these unnecessary directories into the build context where possible. Any local `.dockerignore` must still permit the required source and checkpoint trees and `docker/models/seedo_ros2_entrypoint.sh`; do not exclude the lowercase `models/seedo/` directory. No Dockerfile changes are required for the existing layout.

Verify the image exists:

```bash
docker image inspect seedo_ros2:latest \
    --format '{{.Id}} {{.Os}}/{{.Architecture}}'
```

## 4. Persistent directories and mounts

The main repository is bind-mounted at `/home/ros2_ws/src/UR5e-2f-85`. All paths in the following table are relative to the repository root on the host.

| Host directory | Container directory |
| --- | --- |
| `.` | `/home/ros2_ws/src/UR5e-2f-85` |
| `.runtime/graspmolmo_venv` | `/opt/graspmolmo_venv` |
| `.runtime/graspgenx_venv` | `/opt/graspgenx_venv` |
| `.runtime/m2t2_venv` | `/opt/m2t2_venv` |
| `.runtime/seedo_gui_venv` | `/opt/seedo_gui_venv` |
| `.runtime/graspgenx_checkpoints` | `/opt/graspgenx_checkpoints` |
| `.runtime/graspgenx_gripper_descriptions` | `/opt/graspgenx_gripper_descriptions` |
| `external/GraspMolmo` | `/opt/GraspMolmo` |
| `external/GraspGenX` | `/opt/GraspGenX` |
| `external/M2T2` | `/opt/M2T2` |
| `.runtime/huggingface` | `/home/ros2_ws/src/UR5e-2f-85/.runtime/huggingface` (repository mount) |
| `.runtime/m2t2_checkpoints` | `/home/ros2_ws/src/UR5e-2f-85/.runtime/m2t2_checkpoints` (repository mount) |

The launch guides include these mounts. On a fresh host, create their directories before starting Docker (skip restoration into nonempty destinations):

```bash
mkdir -p .runtime/{graspmolmo_venv,graspgenx_venv,m2t2_venv,seedo_gui_venv}
mkdir -p .runtime/{huggingface,graspgenx_checkpoints,graspgenx_gripper_descriptions,m2t2_checkpoints}
mkdir -p external/{GraspMolmo,GraspGenX,M2T2}
```

The recommended procedure installs each component inside the container, using the directories as persistent storage. The optional backup procedure downloads the original sources/checkpoints and extracts the appropriate `.runtime/*_venv.tar` archives on the host, preserving their directory names and Linux file permissions. Do not mount the TAR file itself or run the installation scripts over a working recovered environment unnecessarily.

See the relevant component guides:

- [GraspMolmo + GraspGen-X (recommended)](../../ai_controller/ai_controller/utils/grasping/doc/GRASPING_SETUP_GRASPMOLMO_GRASPGENX.md)
- [GraspMolmo + M2T2 (alternative)](../../ai_controller/ai_controller/utils/grasping/doc/GRASPING_SETUP_GRASPMOLMO_M2T2.md)
- [GUI setup](../../ai_controller/ai_controller/utils/gui/doc/GUI_SETUP.md)

The core perception checkpoints are different: they are copied into the image at build time and are not an additional `/opt/checkpoints/seedo` bind mount in the current launch setup.

## 5. Start a container for installation and software checks

If installing the components from scratch, the following host command opens a shell in the SeeDo image with all the persistent component mounts. Run from the repository root after Section 4. This is a **software setup container**, not the complete real-robot or Isaac Sim launch. It deliberately omits experimental datasets, robot connections and simulator startup.

```bash
docker run --rm -it \
    --name seedo_ros2_container \
    --gpus all \
    --network host \
    --ipc=host \
    -e SEEDO_EXECUTION_MODE=isaac \
    -e ROS_DOMAIN_ID=42 \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e BUILD_SEEDO_ROS=1 \
    -e HF_HOME=/home/ros2_ws/src/UR5e-2f-85/.runtime/huggingface \
    -v "$PWD":/home/ros2_ws/src/UR5e-2f-85 \
    -v "$PWD/.runtime/graspmolmo_venv":/opt/graspmolmo_venv \
    -v "$PWD/.runtime/graspgenx_venv":/opt/graspgenx_venv \
    -v "$PWD/.runtime/m2t2_venv":/opt/m2t2_venv \
    -v "$PWD/.runtime/seedo_gui_venv":/opt/seedo_gui_venv \
    -v "$PWD/.runtime/graspgenx_checkpoints":/opt/graspgenx_checkpoints \
    -v "$PWD/.runtime/graspgenx_gripper_descriptions":/opt/graspgenx_gripper_descriptions \
    -v "$PWD/external/GraspMolmo":/opt/GraspMolmo \
    -v "$PWD/external/GraspGenX":/opt/GraspGenX \
    -v "$PWD/external/M2T2":/opt/M2T2 \
    seedo_ros2:latest
```

`SEEDO_EXECUTION_MODE=isaac` here selects the non-physical setup mode; it does not launch Isaac Sim or establish robot readiness. Host networking exposes services to the host network, so use a trusted environment. Do not start an experiment from this setup shell.

Inside the container, follow the component installation guides for the selected grasping backend and optional GUI. If the required compatible environments were already recovered and verified, this separate setup container can be skipped in favor of the actual launch guide. Leave the shell with `exit` before creating another container of the same name; its persistent bind-mounted directories remain on the host.

For an already running container, open another shell rather than creating a second container:

```bash
docker exec -it seedo_ros2_container bash
```

## 6. Entrypoint and environment checks

`docker/models/seedo_ros2_entrypoint.sh` sources the ROS underlay, configures `PYTHONPATH` for the project and model sources, and makes the dedicated SeeDo Python dependencies visible to the ROS integration. It then optionally builds the ROS workspace and sources available workspace overlays.

| Startup variable | Effect |
| --- | --- |
| `BUILD_SEEDO_ROS=1` | Builds the selected ROS packages required by SeeDo; used by both complete startup guides |
| `BUILD_ROS_WS=1` | Builds the full workspace; takes precedence over `BUILD_SEEDO_ROS` |
| Both unset or `0` | Skips the workspace build |
| `SEEDO_EXECUTION_MODE=real` or `isaac` | Explicitly selects the dashboard execution environment |
| `HF_HOME` | Points GraspMolmo/Hugging Face to the persistent cache |

The entrypoint runs only at container startup, not automatically for each `docker exec`. In a new shell, source the relevant ROS setup files and preserve the project Python paths required by the launchers. The `--rm` option removes the container writable layer at exit; files in bind mounts persist, but workspace build products outside these mounts may need to be rebuilt on the next startup. Do not set both build options merely to save time.

Inside the running setup container, the following checks do not start an experiment:

```bash
echo "ROS distribution: $ROS_DISTRO"
/opt/seedo-venv/bin/python --version
/opt/seedo-venv/bin/python - <<'PY'
import torch
import cv2
import rclpy
import groundingdino
import segment_anything
import sam2
print('PyTorch:', torch.__version__)
print('CUDA build:', torch.version.cuda)
print('CUDA available:', torch.cuda.is_available())
print('OpenCV:', cv2.__version__)
assert torch.cuda.is_available(), 'CUDA device not available'
print('Core imports: OK')
PY
ffmpeg -version | head -n 1
ls -lh /opt/checkpoints/seedo/{groundingdino,sam,sam2}
```

If the ROS imports fail in a new shell, source `/opt/ros/jazzy/setup.bash`, `/home/ros2_ws/install/setup.bash` if built, and `/opt/topic_based_ws/install/setup.bash` if available. If model imports fail, inspect their origins and the configured `PYTHONPATH` instead of upgrading the shared Python environment blindly.

## 7. Full system startup

Use exactly one of the following guides for actual execution. They contain the complete, environment-specific `docker run` commands with dataset mounts, controller settings and the correct startup order.

| Environment | Guide |
| --- | --- |
| Real UR5e + ZED cameras | [Real robot startup](../../ai_controller/ai_controller/models/seedo_controller/launch/start_seedo_real_test.md) |
| Isaac Sim | [Isaac Sim startup](../../ai_controller/ai_controller/models/seedo_controller/launch/start_seedo_isaac_sim.md) |

Both use `seedo_ros2:latest` and the container name `seedo_ros2_container`. The real setup additionally requires the appropriate ZED camera image, robot networking, External Control, calibrated transforms and physical robot safety checks. The Isaac setup additionally requires the separate `isaac-sim-ur5e:5.1.0` image and simulation project, with matching ROS domain and middleware settings. These external components are not built by `docker/models/SeeDo_Ros2`.

The complete launch guides forward `OPENAI_API_KEY` from the host at runtime. Export an authorized key in the shell that starts the container; never embed it in an image or commit it to Git. Adapt host paths, dataset locations and the physical robot IP to the installation. Use the specified Isaac-only correction only in simulation.

## 8. Validation status

The image hierarchy and build contexts above were checked against the repository Dockerfiles. The reference deployment uses `seedo_ros2:latest` with the persistent mounts listed above; ROS 2 Jazzy, Python 3.12.3, the GUI backend and the offline SeeDo test suite were verified on 2 December 2026. A complete clean rebuild of the entire parent chain or a restore from the new Drive layout was not performed during this documentation revision. Upstream changes, CUDA/driver compatibility and platform-specific compilation may affect a fresh installation. Validate the image and each required service before using the controller, and perform physical robot validation only in the supervised setup.
