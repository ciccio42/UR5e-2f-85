# GraspMolmo + GraspGen-X — Installation and operation

This is the recommended grasp-planning combination for the final SeeDo Solution. GraspMolmo predicts a task-conditioned semantic grasp point; SAM and RGB-D preprocessing produce target/background point clouds; GraspGen-X generates candidate 6-DoF grasps. A separate geometry selector evaluates the candidates and converts the selected pose into the robot TCP pose. The alternate M2T2 combination is documented [separately](GRASPING_SETUP_GRASPMOLMO_M2T2.md).

The services run in separate Python environments inside the SeeDo ROS 2 Docker container. Keep the inference dependencies out of the main ROS/SeeDo environment. The grasp planner runs during manipulation, after an eye-in-hand RGB-D observation is acquired; the selected grasp is subsequently passed to the Motion Layer.

## 1. Prerequisites and reference environment

Follow the appropriate project launch guide for the Docker image, ROS workspace, datasets, cameras and robot/simulator configuration:

- [Real robot](../../../models/seedo_controller/launch/start_seedo_real_test.md)
- [Isaac Sim](../../../models/seedo_controller/launch/start_seedo_isaac_sim.md)

The reference environment inspected on 2 December 2026 was NVIDIA DGX Spark (GB10, Linux ARM64/aarch64), `seedo_ros2:latest`, ROS 2 Jazzy and Python 3.12.3. The GPU environments use CUDA 13.0 builds of PyTorch. The M2T2 installer targets GB10 compute capability 12.1. A different platform may require different wheels, CUDA extensions and configuration.

| Environment | Python | PyTorch | CUDA build |
| --- | --- | --- | --- |
| GraspMolmo | 3.12.3 | `2.11.0+cu130` | 13.0 |
| GraspGen-X | 3.12.3 | `2.13.0+cu130` | 13.0 |

The repository is mounted at `/home/ros2_ws/src/UR5e-2f-85` inside the container. Host paths below are relative to the repository root. Create the listed directories on the Linux host before starting the container; the launch guides already include the corresponding bind mounts. The Hugging Face cache and any other repository-relative resources are accessible through the main repository mount.

| Host path | Container path |
| --- | --- |
| `.runtime/graspmolmo_venv` | `/opt/graspmolmo_venv` |
| `external/GraspMolmo` | `/opt/GraspMolmo` |
| `.runtime/graspgenx_venv` | `/opt/graspgenx_venv` |
| `external/GraspGenX` | `/opt/GraspGenX` |
| `.runtime/graspgenx_checkpoints` | `/opt/graspgenx_checkpoints` |
| `.runtime/graspgenx_gripper_descriptions` | `/opt/graspgenx_gripper_descriptions` |
| `.runtime/huggingface` | `<repository>/.runtime/huggingface` |

```bash
# Linux host, repository root
mkdir -p .runtime/{graspmolmo_venv,graspgenx_venv,graspgenx_checkpoints,graspgenx_gripper_descriptions,huggingface}
mkdir -p external/{GraspMolmo,GraspGenX}
```

The inference core additionally requires `/opt/checkpoints/seedo/sam/sam_vit_h_4b8939.pth`. The Dockerfile `docker/models/SeeDo_Ros2` copies the contents of `ai_controller/ai_controller/models/seedo_controller/models/seedo/` into `/opt/checkpoints/seedo/` during the image build. Obtain these base SeeDo checkpoints before building the image; the grasping installation alone does not provide SAM. Check that the file exists inside the container.

## 2. Recommended installation — original sources and checkpoints

Use this path on a fresh machine. Start the project container with the mounts above. Do not run these installation commands over an already working environment or during an experiment.

### GraspMolmo

Inside the running SeeDo container, using a fresh or deliberately prepared environment:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/graspmolmo/scripts
bash install_graspmolmo.sh
```

The [installer](../graspmolmo/scripts/install_graspmolmo.sh) clones [GraspMolmo](https://github.com/abhaybd/GraspMolmo) at commit `73990b5c5121ac5ab5fd402453bfeeefd270d153`, creates `/opt/graspmolmo_venv`, installs PyTorch `2.11.0+cu130`, torchvision `0.26.0+cu130`, the model and HTTP dependencies, and TorchAO `0.17.0` for FP8 weight-only quantization. It installs the model source in editable mode without allowing upstream dependency resolution to replace the CUDA PyTorch stack.

Download the [allenai/GraspMolmo](https://huggingface.co/allenai/GraspMolmo) checkpoint into the project-local Hugging Face cache:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/graspmolmo/scripts
env -u PYTHONPATH PYTHONNOUSERSITE=1 \
    /opt/graspmolmo_venv/bin/python download_graspmolmo_checkpoint.py
```

The downloader sets `HF_HOME` to `/home/ros2_ws/src/UR5e-2f-85/.runtime/huggingface`. Use that same cache when starting the service.

### GraspGen-X source and environment

Inside the SeeDo container, clone the [official source](https://github.com/NVlabs/GraspGenX) and create an isolated environment with uv. The following follows the existing project's GraspGen-X setup, with explicit venv creation before the Triangle installation. The exact upstream commit and uv lock state of the reference installation were not recorded in the existing guide; record them for a fresh installation. The archived source/venv pair in Section 3 is the alternative when the original snapshot is needed.

```bash
# Inside the container; the destination mount must be empty.
git clone https://github.com/NVlabs/GraspGenX.git /opt/GraspGenX
git config --global --add safe.directory /opt/GraspGenX
cd /opt/GraspGenX
git rev-parse HEAD

# Install uv if it is not already available.
if ! command -v uv >/dev/null 2>&1; then
    curl -LsSf https://astral.sh/uv/install.sh | sh
fi
export PATH="$HOME/.local/bin:$PATH"
export UV_PROJECT_ENVIRONMENT=/opt/graspgenx_venv
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV
export PYTHONNOUSERSITE=1

# Project compatibility adjustment and Triangle dependency.
sed -i 's/scene-synthesizer\[recommend\]/scene-synthesizer/' pyproject.toml
uv venv --python /usr/bin/python3 "$UV_PROJECT_ENVIRONMENT"
uv pip install --python "$UV_PROJECT_ENVIRONMENT/bin/python" \
    'git+https://github.com/drufat/triangle.git@595b43eb6682992a0b1012b9671bf860c0e6ae56'
UV_LINK_MODE=copy uv sync --extra serve --inexact --no-install-package triangle
```

The project used PyTorch `2.13.0+cu130` in the reference GraspGen-X venv; the upstream uv resolution may change over time and the command above is not a fully pinned recreation of that environment. Check the resulting versions and CUDA compatibility before use. Do not substitute GraspMolmo's PyTorch version. PointNet++ and other compiled dependencies must work on the chosen GPU. If the latest upstream source or resolver no longer supports the reference platform, obtain a compatible upstream revision or restore the captured snapshot instead. The fresh GraspGen-X installation commands have not been rerun as part of this documentation revision.

### GraspGen-X checkpoints and gripper assets

Download the official model and gripper-description repositories into their mounted directories, using Git LFS. Run inside the container (install `git-lfs` if missing). Destinations must be empty.

```bash
# If git-lfs is missing (requires container root):
# apt-get update && apt-get install -y git-lfs
git lfs install

git clone --depth 1 \
    https://huggingface.co/adithyamurali/GraspGenXModel \
    /opt/graspgenx_checkpoints

git clone --depth 1 \
    https://huggingface.co/datasets/adithyamurali/gripper_descriptions \
    /opt/graspgenx_gripper_descriptions

git config --global --add safe.directory /opt/graspgenx_checkpoints
git config --global --add safe.directory /opt/graspgenx_gripper_descriptions
git -C /opt/graspgenx_checkpoints lfs pull
git -C /opt/graspgenx_gripper_descriptions lfs pull
```

The launcher uses `/opt/graspgenx_checkpoints/release` and `/opt/graspgenx_gripper_descriptions/gripper_descriptions/assets`. The configured gripper is `robotiq_2f_85`. Ensure the checkpoints are actual downloaded weights, not Git LFS pointer files.

## 3. Alternative installation — restore the delivery snapshot with Rclone

The primary installation path above uses the original repositories, installers and checkpoint providers. As an optional shortcut, the delivery backup contains the captured external source trees, model data and complete virtual environments archived as uncompressed TAR files. This is a platform-specific snapshot, not a portable or fully locked software distribution.

Backup folder: [SeeDo runtime resources](https://drive.google.com/drive/folders/1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z). Its availability depends on the owner maintaining the share and granting access; the archive transfer was still in progress when these instructions were prepared. Use the snapshot only once the delivery backup has been completed and verified. Do not copy credentials or rely on access to the original owner's Rclone remote.

### Restore on the Linux host

Use the same architecture, container image, Python version, absolute container paths, GPU/CUDA compatibility and compiled-extension ABI as the reference installation. The venvs contain editable installs referring to the original `/opt` source paths. If these conditions cannot be met, install from scratch instead; model checkpoints alone may still be reusable.

Install Rclone on the host if necessary. Run `rclone config` to configure a Google Drive remote with an account authorized to read the shared folder (the example calls it `delivery_drive`). The folder ID scopes the commands to the delivery directory. Check access first:

```bash
rclone lsf delivery_drive: --drive-root-folder-id 1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z
```

Run the following block **from the root of a fresh repository checkout on the Linux host**, with no container or process using the destinations. It refuses to overwrite a populated directory. If GraspMolmo was already installed or restored and validated, remove its entries (`graspmolmo_venv`, `huggingface`, `GraspMolmo`) from the arrays rather than overwriting them. Likewise, omit any other already verified resource you intend to retain.

```bash
bash <<'BASH'
set -euo pipefail
REMOTE="delivery_drive:"
DRIVE_ID="1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z"
[[ -d ai_controller/ai_controller/utils/grasping ]]

VENVS=(graspmolmo_venv graspgenx_venv)
RESOURCES=(huggingface graspgenx_checkpoints graspgenx_gripper_descriptions)
SOURCES=(GraspMolmo GraspGenX)

# Never merge the snapshot into an existing installation.
for dir in "${VENVS[@]/#/.runtime/}" "${RESOURCES[@]/#/.runtime/}" "${SOURCES[@]/#/external/}"; do
    if [[ -e "$dir" || -L "$dir" ]]; then
        if [[ -L "$dir" || ! -d "$dir" || -n "$(find "$dir" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
            echo "Refusing to overwrite: $dir" >&2
            exit 1
        fi
    fi
done
mkdir -p .runtime external
ARCHIVES=$(mktemp -d "$PWD/.runtime/restore-archives.XXXXXX")
COMMON=(--drive-root-folder-id "$DRIVE_ID" --links --checkers 8)

for name in "${RESOURCES[@]}"; do
    rclone copy "${REMOTE}.runtime/$name" ".runtime/$name" \
        "${COMMON[@]}" --checksum --create-empty-src-dirs --transfers 8 -P
    rclone check "${REMOTE}.runtime/$name" ".runtime/$name" \
        "${COMMON[@]}" --one-way -P
done
for name in "${SOURCES[@]}"; do
    rclone copy "${REMOTE}external/$name" "external/$name" \
        "${COMMON[@]}" --checksum --create-empty-src-dirs --transfers 8 -P
    rclone check "${REMOTE}external/$name" "external/$name" \
        "${COMMON[@]}" --one-way -P
done
for name in "${VENVS[@]}"; do
    rclone copyto "${REMOTE}.runtime/$name.tar" "$ARCHIVES/$name.tar" \
        "${COMMON[@]}" --checksum -P
    rclone check "${REMOTE}.runtime" "$ARCHIVES" \
        "${COMMON[@]}" --include "/$name.tar" --one-way -P
    tar -tf "$ARCHIVES/$name.tar" > /dev/null
    tar -xf "$ARCHIVES/$name.tar" -C .runtime \
        --no-same-owner --same-permissions
    test -x ".runtime/$name/bin/python" || test -L ".runtime/$name/bin/python"
done
printf 'Restore completed. Downloaded archives retained at: %s\n' "$ARCHIVES"
BASH
```

The archive files contain the top-level venv directory names, so extract them into `.runtime`, not into an additional nested venv directory. TAR preserves executable permissions and symbolic links in the venvs. Rclone `--links` reconstructs the symbolic links in individually transferred directories, including Hugging Face cache links. Directly copied directories do not preserve Unix ownership or executable bits: inspect restored source trees and restore required executable permissions as appropriate (e.g. from trusted Git metadata), rather than making every file executable. Do not use blanket permission changes on the working environment. Downloaded TARs can be removed after the restored environments pass validation.

If the base SeeDo checkpoint directory is missing, restore the separately delivered `seedo/` directory **before building** `seedo_ros2:latest`, or obtain its checkpoints through the base SeeDo installation. To restore it into an empty destination from the same authorized remote:

```bash
DEST=ai_controller/ai_controller/models/seedo_controller/models/seedo
rclone copy delivery_drive:seedo "$DEST" \
    --drive-root-folder-id 1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z \
    --links --checksum --create-empty-src-dirs -P
rclone check delivery_drive:seedo "$DEST" \
    --drive-root-folder-id 1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z \
    --links --one-way -P
```

An already built image must contain the correct SAM checkpoint; restoring the host directory alone does not modify a previously built image.

Recreate/start the container with the original bind mounts, then run the checks below. Do not rerun an installer over a restored venv unless intentionally rebuilding it. No Docker image, ROS workspace, main `/opt/seedo-venv`, credentials or experimental datasets are restored by this block.

## 4. Start and check the services

Use separate terminals in the same container. Before starting a second instance, check that the ports and sockets are not already occupied.

### Terminal 1 — GraspMolmo

Open a dedicated terminal on the host, enter the SeeDo container and start the model using the optimized command from the current real/Isaac launch guides:

```bash
docker exec -it seedo_ros2_container bash
```

Inside the container:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/graspmolmo

SEEDO_GRASPMOLMO_POINT_ONLY=1 \
SEEDO_GRASPMOLMO_GQA=1 \
SEEDO_GRASPMOLMO_PROFILE_DECODER=0 \
SEEDO_GRASPMOLMO_FP8_TEST_LAYER=all \
SEEDO_GRASPMOLMO_FP8_COMPILE_MODE=default \
SEEDO_GRASPMOLMO_ATTN_COMPILE_LAYERS=all \
SEEDO_GRASPMOLMO_ATTN_COMPILE_PARTS=out \
TRITON_PTXAS_PATH=/usr/local/cuda/bin/ptxas \
HF_HOME=/home/ros2_ws/src/UR5e-2f-85/.runtime/huggingface \
PYTHONPATH=/home/ros2_ws/src/UR5e-2f-85/ai_controller \
PYTHONNOUSERSITE=1 \
/opt/graspmolmo_venv/bin/python server.py \
    --config config/graspmolmo_config.yaml
```

The model is loaded once, and the server performs a startup prediction with its bundled warm-up image before accepting requests. The optimized settings enable point-only generation, grouped-query attention optimization, FP8 weight-only settings for decoder layers and attention output compilation. Decoder profiling is disabled for ordinary experiments. The settings are specific to the tested GPU/software stack; they are not a guarantee of identical numerical results or performance on another platform.

The default HTTP endpoint is `127.0.0.1:8780`. Keep the server running across experiments. From another container terminal:

```bash
curl --fail --max-time 5 http://127.0.0.1:8780/health
```

Expected response: `{"status":"ok","backend":"graspmolmo"}`.

### Terminal 2 — GraspGen-X GPU server and persistent workers

From another host terminal:

```bash
docker exec -it seedo_ros2_container bash
```

Inside the container:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/graspgenx/scripts

SEEDO_GRASPGENX_PERSISTENT=1 \
SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock \
SEEDO_GRASPGENX_GEOMETRY_SOCKET=/tmp/seedo_graspgenx_geometry_worker.sock \
SEEDO_GRASPGENX_WARMUP=1 \
GRASPGENX_CHECKPOINT_DIR=/opt/graspgenx_checkpoints \
GRASPGENX_GRIPPER_CFG_DIR=/opt/graspgenx_gripper_descriptions \
PYTHONNOUSERSITE=1 \
bash start_graspgenx_services.sh
```

The [launcher](../graspgenx/scripts/start_graspgenx_services.sh) runs the following processes:

| Process | Communication |
| --- | --- |
| GraspGen-X GPU server | ZMQ TCP port 8782 (binds `0.0.0.0`; clients use `127.0.0.1`) |
| Persistent inference worker | `/tmp/seedo_graspgenx_worker.sock` (AF_UNIX) |
| Persistent geometry worker | `/tmp/seedo_graspgenx_geometry_worker.sock` (AF_UNIX) |

It checks server and worker readiness, performs an inference warm-up (enabled by default), starts the geometry worker, checks its health and prints `[READY]` with all three PIDs. The default warm-up uses a synthetic 2,048-point cuboid and requests 200 grasps through the `graspmoe` / `dense` path; the candidates are discarded. No robot command is issued. An optional recorded diagnostic cloud may be supplied through `SEEDO_GRASPGENX_WARMUP_DIAGNOSTICS`. Warm-up time occurs before experiment timing when the launcher is started in advance. Keep the launcher running between trials; use Ctrl+C to stop the group after experiments finish. Do not expose the server to untrusted networks.

The launcher also wraps GraspGen-X's point-cloud kNN routine with a memory-efficient SciPy k-d-tree implementation for supported larger clouds (`SWITCH_N=20`, default `SEEDO_GRASPGENX_KNN_WORKERS=4`). Small clouds use the original routine. This avoids constructing large dense pairwise-distance arrays in the supported path. It is not a guarantee against all memory exhaustion. The normal server launch applies the optimization; bypassing the project launcher bypasses this wrapper.

### Terminal 3 — SeeDo or GUI

These variables must also be set in the process that launches SeeDo (or the GUI backend), not only the service launch terminal:

```bash
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock
export SEEDO_GRASPGENX_GEOMETRY_PERSISTENT=1
export SEEDO_GRASPGENX_GEOMETRY_SOCKET=/tmp/seedo_graspgenx_geometry_worker.sock
export QT_QPA_PLATFORM=offscreen
```

The geometry persistence flag defaults to the inference persistence flag. The legacy nonpersistent paths exist for compatibility or controlled comparisons; do not assume automatic fallback if a configured persistent worker is unavailable. Use the same socket paths in both terminals and the same container namespace.

For the documented Isaac validation configuration only:

```bash
export SEEDO_EXECUTION_MODE=isaac
export SEEDO_ISAAC_GRASP_Z_OFFSET_M=0.020
```

For physical robot operation:

```bash
export SEEDO_EXECUTION_MODE=real
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
```

The temporary Isaac-only 20 mm correction is distinct from the GraspGen-X local approach depth offset. Do not carry it over to physical operation. Use the [real launch guide](../../../models/seedo_controller/launch/start_seedo_real_test.md), [Isaac launch guide](../../../models/seedo_controller/launch/start_seedo_isaac_sim.md) or [GUI setup guide](../../gui/doc/GUI_SETUP.md) for the actual experiment commands and prerequisites.

## 5. SeeDo configuration and grasp selection

The final default Solution configuration is `models/seedo_controller/config/seedo_controller.yaml` under the inner `ai_controller` package. Relevant existing settings (excerpt; retain the rest of the YAML):

```yaml
grasp_planner:
  enabled: true
  backend: graspgenx
  seed: 42
  semantic_radius_px: 50.0
  graspgenx_server_host: 127.0.0.1
  graspgenx_server_port: 8782
  graspgenx_gripper_name: robotiq_2f_85
  graspgenx_num_grasps: 200
  graspgenx_grasp_threshold: -1.0
  graspgenx_topk_num_grasps: -1
  graspgenx_worker_python: /opt/graspgenx_venv/bin/python
  graspgenx_table_margin_mm: 0.0
  graspgenx_depth_offset_m: 0.005
```

There is one public GraspGen-X backend (`graspgenx`), not a separate `graspgenx_v2` backend. The geometry selector uses observed point clouds, tabletop clearance, target support in the intended gripper region, semantic consistency, the two parallel-jaw symmetries and pose ranking. The resulting gripper pose is converted into the robot TCP frame. These checks do not prove complete arm/environment collision freedom, force closure or safe physical execution. Final trajectory feasibility and robot safety remain responsibilities of the motion layer and supervised laboratory procedures.

## 6. Verification and troubleshooting

Run inside the container after either installation path:

```bash
for venv in /opt/graspmolmo_venv /opt/graspgenx_venv; do
    env -u PYTHONPATH PYTHONNOUSERSITE=1 "$venv/bin/python" - <<'PY'
import sys, torch
print(sys.executable, sys.version.split()[0], torch.__version__, torch.version.cuda)
assert torch.cuda.is_available(), "CUDA unavailable"
print(torch.cuda.get_device_name(0), torch.cuda.get_device_capability(0))
PY
done

test -f /opt/checkpoints/seedo/sam/sam_vit_h_4b8939.pth
test -d /opt/graspgenx_checkpoints/release
test -d /opt/graspgenx_gripper_descriptions/gripper_descriptions/assets
```

Check the GraspGen-X persistent client with the normal SeeDo Python environment, after the launcher reports `[READY]`:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller
SEEDO_GRASPGENX_PERSISTENT=1 \
SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock \
python - <<'PY'
from ai_controller.utils.grasping.graspgenx.client import GraspGenXRemoteClient
client = GraspGenXRemoteClient(host="127.0.0.1", port=8782, gripper_name="robotiq_2f_85")
assert client.health(), "GraspGen-X persistent health check failed"
print("GraspGen-X persistent health: OK")
PY
```

Inspect the service logs and verify both UNIX sockets exist. Check the GraspMolmo endpoint as described in Section 4. A passing health check and warm-up establish availability, not task-level grasp accuracy. The repository's automated SeeDo suite is described in the [test documentation](../../../models/seedo_controller/tests/TEST.md). The optional `replay_graspgenx_runtime_case.py` utility can replay saved RGB-D/rollout cases without issuing robot commands; use `--help` for inputs. It requires external case artifacts and is not part of the final automated suite.

| Symptom | Check |
| --- | --- |
| Python import or CUDA extension error | Verify the correct venv, architecture, CUDA toolkit/driver and editable source mount; rebuild incompatible extensions. Avoid importing the main SeeDo Python packages into model environments. |
| Model cannot load | Check the Hugging Face cache, SAM file, release checkpoint folder and gripper assets; check that weights are not LFS pointers. |
| Worker connection failure | Verify `[READY]`, port 8782, both UNIX socket paths and matching exports in the SeeDo process. Stop stale instances before restarting. |
| Out of memory | Use the project launcher with its memory-efficient kNN path; inspect host/GPU memory and competing processes, rather than assuming a GPU-only error. |
| Grasp fails despite healthy services | Inspect RGB-D geometry, calibration, semantic point, candidate/geometry diagnostics and Motion Layer logs. |

Typical saved diagnostics include `input_rgb.png`, `input_depth.npy`, `target_mask.png`, `selected_grasp_overlay.png`, `grasp_plan.json`, `graspgenx_diagnostics.npz` and `graspgenx_geometry_selection.json`, depending on the executed path.

### Validation scope

The reference Python/PyTorch/CUDA build versions and mounts were inspected on the Spark on 2 December 2026. The current guide reflects the checked-in launchers and configuration; neither a fresh installation nor a restoration of the new delivery TAR snapshot was executed as part of this documentation revision. Validate either path before running supervised experiments. The source and dependencies are not fully locked by the GraspGen-X installation command; retain the source revision and local package inventory for reproducibility.

## References

- [GraspMolmo source](https://github.com/abhaybd/GraspMolmo) and [model](https://huggingface.co/allenai/GraspMolmo)
- [GraspGen-X source](https://github.com/NVlabs/GraspGenX) and [checkpoints](https://huggingface.co/adithyamurali/GraspGenXModel)
- [Gripper descriptions](https://huggingface.co/datasets/adithyamurali/gripper_descriptions)
