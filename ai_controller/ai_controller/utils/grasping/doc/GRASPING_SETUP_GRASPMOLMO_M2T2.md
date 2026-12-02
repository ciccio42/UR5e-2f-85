# GraspMolmo + M2T2 — Installation and operation

This guide describes the alternative grasp-generation backend supported by SeeDo. GraspMolmo predicts the semantic grasp point; M2T2 generates 6-DoF grasp candidates from RGB-D-derived geometry; SeeDo applies semantic and geometric selection and converts the selected pose to the robot frame. The final default Solution uses [GraspMolmo + GraspGen-X](GRASPING_SETUP_GRASPMOLMO_GRASPGENX.md) instead. M2T2 is retained as an optional backend, not a second service required by the default Solution.

The services run in separate Python environments inside the SeeDo ROS 2 Docker container. Keep the inference dependencies out of the main ROS/SeeDo environment. The grasp planner runs during manipulation, after an eye-in-hand RGB-D observation is acquired; the selected grasp is subsequently passed to the Motion Layer.

## 1. Prerequisites and reference environment

Follow the appropriate project launch guide for the Docker image, ROS workspace, datasets, cameras and robot/simulator configuration:

- [Real robot](../../../models/seedo_controller/launch/start_seedo_real_test.md)
- [Isaac Sim](../../../models/seedo_controller/launch/start_seedo_isaac_sim.md)

The reference environment inspected on 2 December 2026 was NVIDIA DGX Spark (GB10, Linux ARM64/aarch64), `seedo_ros2:latest`, ROS 2 Jazzy and Python 3.12.3. The GPU environments use CUDA 13.0 builds of PyTorch. The M2T2 installer targets GB10 compute capability 12.1. A different platform may require different wheels, CUDA extensions and configuration.

| Environment | Python | PyTorch | CUDA build |
| --- | --- | --- | --- |
| GraspMolmo | 3.12.3 | `2.11.0+cu130` | 13.0 |
| M2T2 | 3.12.3 | `2.11.0+cu130` | 13.0 |

The repository is mounted at `/home/ros2_ws/src/UR5e-2f-85` inside the container. Host paths below are relative to the repository root. Create the listed directories on the Linux host before starting the container; the launch guides already include the corresponding bind mounts. The Hugging Face cache and any other repository-relative resources are accessible through the main repository mount.

| Host path | Container path |
| --- | --- |
| `.runtime/graspmolmo_venv` | `/opt/graspmolmo_venv` |
| `external/GraspMolmo` | `/opt/GraspMolmo` |
| `.runtime/m2t2_venv` | `/opt/m2t2_venv` |
| `external/M2T2` | `/opt/M2T2` |
| `.runtime/huggingface` | `<repository>/.runtime/huggingface` |
| `.runtime/m2t2_checkpoints` | `<repository>/.runtime/m2t2_checkpoints` |

```bash
# Linux host, repository root
mkdir -p .runtime/{graspmolmo_venv,m2t2_venv,huggingface,m2t2_checkpoints}
mkdir -p external/{GraspMolmo,M2T2}
```

## 2. Recommended installation — original sources and checkpoints

Start the project container using the mounts listed above. Use the installers on a fresh environment. If the shared GraspMolmo environment has already been installed and validated, do not reinstall it merely to switch backends.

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

### M2T2

Inside the SeeDo container:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/m2t2/scripts
bash install_m2t2.sh
```

The [installer](../m2t2/scripts/install_m2t2.sh) clones [NVlabs/M2T2](https://github.com/NVlabs/M2T2) at commit `be2e5f6feae2f961615ab0f7b643f0f98b0c3a50`, creates `/opt/m2t2_venv`, installs PyTorch `2.11.0+cu130`, torchvision `0.26.0+cu130` and the M2T2 dependencies, and compiles PointNet++ with `CUDA_HOME=/usr/local/cuda-13.0` and `TORCH_CUDA_ARCH_LIST=12.1`. It installs M2T2 in editable mode. The script is designed for the Spark; adapt the CUDA architecture and compatible wheels deliberately if deploying to different hardware.

Download the generic M2T2 checkpoint from the project's [Hugging Face model distribution](https://huggingface.co/wentao-yuan/m2t2):

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/m2t2/scripts
env -u PYTHONPATH PYTHONNOUSERSITE=1 \
    /opt/m2t2_venv/bin/python download_m2t2_checkpoint.py
```

The downloader saves `m2t2.pth` at `<repository>/.runtime/m2t2_checkpoints/m2t2.pth`. The runtime uses this checkpoint and `/opt/M2T2/config.yaml`, as specified in [m2t2_config.yaml](../m2t2/config/m2t2_config.yaml). If the downloader reports that the checkpoint already exists, confirm the existing file is valid instead of assuming it was downloaded successfully.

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

VENVS=(graspmolmo_venv m2t2_venv)
RESOURCES=(huggingface m2t2_checkpoints)
SOURCES=(GraspMolmo M2T2)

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

Recreate/start the container with the original bind mounts, then run the checks below. Do not rerun an installer over a restored venv unless intentionally rebuilding it. No Docker image, ROS workspace, main `/opt/seedo-venv`, credentials or experimental datasets are restored by this block.

## 4. Start and check the services

Both services run independently and should be kept running across experiments. Use separate terminals inside the same SeeDo container.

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

### Terminal 2 — M2T2

From another host terminal:

```bash
docker exec -it seedo_ros2_container bash
```

Inside the container:

```bash
cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/m2t2

PYTHONPATH=/home/ros2_ws/src/UR5e-2f-85/ai_controller \
PYTHONNOUSERSITE=1 \
/opt/m2t2_venv/bin/python server.py \
    --config config/m2t2_config.yaml
```

M2T2 loads its checkpoint and serves requests at `127.0.0.1:8781`. From another container terminal:

```bash
curl --fail --max-time 5 http://127.0.0.1:8781/health
```

The two HTTP services use distinct ports: GraspMolmo 8780, M2T2 8781. Do not launch GraspGen-X solely to use M2T2. Avoid running unnecessary GPU models simultaneously; stop services when no experiment needs them.

## 5. Select the backend in SeeDo

The default `models/seedo_controller/config/seedo_controller.yaml` selects `graspgenx`. To use M2T2, create a separate experiment YAML based on that configuration, changing the existing grasp-planner backend and reviewing the other parameters for the selected experiment:

```yaml
grasp_planner:
  enabled: true
  backend: m2t2
```

This is an excerpt, not a complete configuration; preserve the rest of the controller YAML. Relevant parameters in the current default configuration include `num_runs: 20`, `seed: 42`, `confidence_threshold: 0.4`, `semantic_radius_px: 50.0`, `max_approach_tilt_deg: 30.0`, `max_wrist_rotation_deg: 45.0` and `m2t2_gripper_depth_m: 0.1034`. The current default sets `finger_collision_check: false`; do not confuse this setting with the standalone replay utility's defaults. Changing backends or grasp geometry settings requires renewed task-level validation.

Use the appropriate [real](../../../models/seedo_controller/launch/start_seedo_real_test.md) or [Isaac](../../../models/seedo_controller/launch/start_seedo_isaac_sim.md) command-line launcher with `--config` pointing to the new experiment YAML. The GUI automatically uses the default Solution YAML, so it is not a backend-selection interface. GraspGen-X persistent-worker variables are not required for M2T2; setting them does not select a backend. Do not assume a GraspGen-X-specific Isaac offset is suitable for M2T2; use a validated experiment configuration, and always clear the Isaac-only offset for physical operation.

The geometric and semantic filters are not a substitute for collision checking, trajectory feasibility, supervision and validation of physical robot execution.

## 6. Verification and optional offline checks

After either installation path, check the actual environment inside the container:

```bash
for venv in /opt/graspmolmo_venv /opt/m2t2_venv; do
    env -u PYTHONPATH PYTHONNOUSERSITE=1 "$venv/bin/python" - <<'PY'
import sys, torch
print(sys.executable, sys.version.split()[0], torch.__version__, torch.version.cuda)
assert torch.cuda.is_available(), "CUDA unavailable"
print(torch.cuda.get_device_name(0), torch.cuda.get_device_capability(0))
PY
done

env -u PYTHONPATH PYTHONNOUSERSITE=1 /opt/m2t2_venv/bin/python - <<'PY'
import m2t2
import pointnet2_ops
print("M2T2 and PointNet++ imports: OK")
PY

test -f /home/ros2_ws/src/UR5e-2f-85/.runtime/m2t2_checkpoints/m2t2.pth
test -f /opt/M2T2/config.yaml
```

The health endpoints in Section 4 verify service connectivity. The following optional utilities use externally supplied images or recorded data and are not part of the final automated SeeDo pytest suite. They do not issue physical robot commands. Use the normal SeeDo Python environment for the clients and `--help` for current CLI options. Only run a utility if its required data are available.

| Utility (relative to `utils/grasping`) | Required inputs |
| --- | --- |
| `graspmolmo/test_client_server.py` | RGB image, task instruction, running GraspMolmo service |
| `m2t2/test_client_server.py` | Captured scene with RGB/depth, camera information and base-to-table transform, running M2T2 service |
| `test_molmo_m2t2.py` | Recorded rollout PKL, selected eye-in-hand RGB-D step, TCP pose, table transform, task instruction, both services |

For example, to check a semantic point from an image you supply (replace placeholders with existing inputs):

```bash
cd /home/ros2_ws/src/UR5e-2f-85
python ai_controller/ai_controller/utils/grasping/graspmolmo/test_client_server.py \
    --image /path/to/rgb.png --task "Pick up the green block."
```

For the complete optional replay, inspect the CLI before supplying your own rollout and transform:

```bash
python ai_controller/ai_controller/utils/grasping/test_molmo_m2t2.py --help
```

The replay uses eye-in-hand RGB-D pairs (`eye_in_hand_image` / `eye_in_hand_depth` or `camera_gripper_image` / `camera_gripper_depth`) with `eef_pos` and `eef_quat` in the selected observation. A valid base-to-table transform is required. Saved outputs may include `input_rgb.png`, `input_depth.npy` and `grasp_plan.json`. These utilities are distinct from the [automated test suite](../../../models/seedo_controller/tests/TEST.md).

## 7. Troubleshooting

| Symptom | Check |
| --- | --- |
| GraspMolmo startup fails | Verify the model cache, pinned PyTorch stack, TorchAO import, warm-up image and service logs. |
| M2T2 startup fails | Check `/opt/M2T2/config.yaml`, the `m2t2.pth` file and PointNet++ import. |
| CUDA extension error | Verify GPU compute capability, Python/PyTorch/CUDA ABI and source/venv mounts; rebuild on the target GPU if necessary. |
| Cannot connect | Check health endpoints and ensure the two service processes use ports 8780 and 8781. |
| SeeDo invokes GraspGen-X | Verify the selected YAML uses `grasp_planner.backend: m2t2`; the default Solution and GUI select GraspGen-X. |
| Replay cannot load data | Supply actual files accessible inside the container, compatible calibration, TCP pose and table transform. |

### Validation scope

The Python/PyTorch/CUDA build versions and mounts were inspected on the Spark on 2 December 2026. The installers and startup commands are based on the checked-in source. No fresh installation, restoration of the new TAR snapshot or new M2T2 experiment was run during this documentation revision. The alternate backend must be validated separately from the final GraspGen-X Solution. Dependency resolution may change for unpinned packages; these instructions are not a complete lockfile.

## References

- [GraspMolmo source](https://github.com/abhaybd/GraspMolmo) and [model](https://huggingface.co/allenai/GraspMolmo)
- [M2T2 source](https://github.com/NVlabs/M2T2) and [checkpoint](https://huggingface.co/wentao-yuan/m2t2)
