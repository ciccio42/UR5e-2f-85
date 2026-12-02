# SeeDo Controller — Setup and Execution

SeeDo is the demonstration-based manipulation controller integrated into the ROS 2 `ai_controller` package. The final Solution supports Pick-and-Place and Nut Assembly on a UR5e with a Robotiq 2F-85 gripper, in both the physical setup and Isaac Sim. It uses pretrained perception and language models, explicit scene reasoning and geometric motion primitives rather than training a task-specific robot policy.

This guide describes the resources required to instantiate the controller. Docker construction, grasping dependencies, dashboard installation and full system startup are documented separately.

## 1. Architecture at a glance

```text
Demonstration video                     Runtime RGB-D observation
        |                                        |
KeyframeSelector                         ScenePerceiver
        |                                        |
VisualPrompter                           SceneInterpreter
        |                                        |
        +--> ActionPlanner                RuntimeStructuredSceneBuilder
        +--> DemoStructuredSceneBuilder          |
                        |                        |
                        +--> StructuralMatcher <-+
                                      |
                              ReplicabilityChecker
                                      |
                          LMPGenerator / Code as Policies
                                      |
                                PrimitivePlan
                                      |
                                  Motion Layer
                            (grasp / insertion refinement)
                                      |
                              ROS 2 / MoveIt / robot
```

The demonstration and runtime observations are processed independently. The Action Planner extracts the manipulation objective; structured scene descriptions represent the spatial organization of possible destinations. In the generalized structural mode, the matcher and replicability checker resolve the action in the new scene before a primitive plan is generated. A non-replicable task is rejected rather than deliberately executed. During motion, the enabled Grasp Planner uses a fresh eye-in-hand RGB-D observation after the initial reach, and Nut Assembly can refine alignment immediately before insertion.

`seedo_controller.py` orchestrates the modules and exposes the controller through the shared `AIController` interface. ROS integration and execution are handled by the `ai_controller` node and the motion-control stack.

## 2. Prerequisites and source checkout

The reference deployment is NVIDIA DGX Spark (GB10, ARM64), Ubuntu 24.04-based containers, Python 3.12.3, ROS 2 Jazzy and CUDA 13.0. Use a Linux host with Docker, GPU access through the NVIDIA Container Toolkit, sufficient disk space, Git and network access to the required repositories and model providers. The build is specialized for GB10 (`sm_121`); other architectures may require modifications to the Dockerfiles and CUDA extensions.

Clone the project branch and initialize the recorded submodule revisions:

```bash
git clone --branch a.infante32 --recurse-submodules \
    https://github.com/ciccio42/UR5e-2f-85.git
cd UR5e-2f-85
git submodule update --init --recursive
git submodule status --recursive
```

Repository and submodule access permissions are required. For an existing checkout, initialize the submodules without recloning the project. Do not use `git submodule update --remote` for a reproduction of the recorded project revision.

The directory names under `models/` are case-sensitive:

```text
models/
├── SeeDo/         # Git submodule: original SeeDo components
├── GroundingDINO/ # Git submodule: detector source
└── seedo/         # Local model checkpoints; not versioned in Git
```

The Dockerfile copies both source submodules and the lowercase `seedo/` directory into the image. Complete the checkpoint setup **before** building `seedo_ros2:latest`.

## 3. Core perception checkpoints

All commands in this section run on the **Linux host**, from the repository root, not inside a container. Choose either the recommended fresh download or the optional recovery route. Do not mix incomplete files from the two routes.

### 3.1 Recommended: download from the original providers

The following commands use an independent host-side Python environment only for the Hugging Face CLI. They do not modify any of the controller or grasping Python environments.

```bash
CHECKPOINTS="$PWD/ai_controller/ai_controller/models/seedo_controller/models/seedo"
mkdir -p "$CHECKPOINTS"/{groundingdino,bert-base-uncased,sam,sam2}

python3 -m venv "$HOME/.venvs/seedo-download"
"$HOME/.venvs/seedo-download/bin/python" -m pip install huggingface_hub
HF="$HOME/.venvs/seedo-download/bin/hf"

"$HF" download ShilongLiu/GroundingDINO \
    groundingdino_swinb_cogcoor.pth GroundingDINO_SwinB.cfg.py \
    --local-dir "$CHECKPOINTS/groundingdino"

"$HF" download google-bert/bert-base-uncased \
    --local-dir "$CHECKPOINTS/bert-base-uncased"

wget https://dl.fbaipublicfiles.com/segment_anything/sam_vit_h_4b8939.pth \
    -O "$CHECKPOINTS/sam/sam_vit_h_4b8939.pth"

wget https://dl.fbaipublicfiles.com/segment_anything_2/072824/sam2_hiera_large.pt \
    -O "$CHECKPOINTS/sam2/sam2_hiera_large.pt"
```

Use a new/empty checkpoint directory for a fresh download. Check each command's exit status; retry any unsuccessful download before proceeding. The full BERT directory is downloaded intentionally because the detector uses a local model directory containing configuration, weights and tokenizer data. If `venv` is not available on the host, install the host distribution's Python venv package first.

Do not substitute GroundingDINO SwinT, another SAM variant or SAM 2.1 without deliberately changing the corresponding model configuration and code versions. These are the model identifiers and filenames used in the project; the fresh-download commands do not lock every upstream repository to an immutable model revision.

### 3.2 Alternative: restore the delivered checkpoints with Rclone

The project delivery also provides the lowercase `seedo/` directory (approximately 7.3 GiB of files at the reference deployment) in the [Google Drive resource backup](https://drive.google.com/drive/folders/1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z). This is an optional shortcut, not a prerequisite for the recommended setup.

Install Rclone on the host and use `rclone config` to configure a Google Drive remote with an account authorized to read the shared folder. The example remote name is `delivery_drive`; substitute your own. No credentials belonging to the original project account are needed. Access is subject to the owner maintaining the share. The backup was still being uploaded when this document was prepared; use it only after completion and integrity verification.

From the repository root, with an empty destination:

```bash
bash <<'BASH'
set -euo pipefail
DRIVE_ID="1R9e8tO0XHnXIo65fdX6Z7DURV9BYjG7z"
DEST="$PWD/ai_controller/ai_controller/models/seedo_controller/models/seedo"
mkdir -p "$DEST"
if [[ -n "$(find "$DEST" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
    echo "Checkpoint destination is not empty: $DEST" >&2
    exit 1
fi
rclone lsd delivery_drive: --drive-root-folder-id "$DRIVE_ID"
rclone copy delivery_drive:seedo "$DEST" \
    --drive-root-folder-id "$DRIVE_ID" \
    --links --checksum --create-empty-src-dirs --transfers 8 --checkers 8 -P
rclone check delivery_drive:seedo "$DEST" \
    --drive-root-folder-id "$DRIVE_ID" --links --one-way --checkers 8 -P
BASH
```

The `--links` option restores the symbolic links represented by `.rclonelink` files in the backup. A successful check establishes that the local copy matches the remote snapshot. It does not by itself establish that the models load correctly. For the grasping and GUI archives under `.runtime/`, follow their component-specific recovery instructions in Section 5.

### 3.3 Expected checkpoint layout and checks

```text
ai_controller/ai_controller/models/seedo_controller/models/seedo/
├── groundingdino/
│   ├── GroundingDINO_SwinB.cfg.py
│   └── groundingdino_swinb_cogcoor.pth
├── bert-base-uncased/
│   ├── config.json
│   ├── model.safetensors
│   ├── tokenizer_config.json
│   ├── tokenizer.json
│   ├── vocab.txt
│   └── ...
├── sam/
│   └── sam_vit_h_4b8939.pth
└── sam2/
    └── sam2_hiera_large.pt
```

From the repository root, check the required files are present and nonempty:

```bash
bash <<'BASH'
set -euo pipefail
C=ai_controller/ai_controller/models/seedo_controller/models/seedo
for file in \
    groundingdino/GroundingDINO_SwinB.cfg.py \
    groundingdino/groundingdino_swinb_cogcoor.pth \
    bert-base-uncased/config.json \
    bert-base-uncased/model.safetensors \
    bert-base-uncased/tokenizer_config.json \
    bert-base-uncased/tokenizer.json \
    bert-base-uncased/vocab.txt \
    sam/sam_vit_h_4b8939.pth \
    sam2/sam2_hiera_large.pt
do
    test -s "$C/$file" || { echo "Missing or empty: $C/$file" >&2; exit 1; }
done
echo "Checkpoint layout: OK"
BASH
```

During the Docker build these resources are copied to `/opt/checkpoints/seedo/`, which is the path expected by `config/seedo_controller.yaml`. Updating the host checkpoint directory does not automatically update an existing image; rebuild the image if the copied files change.

## 4. Build the SeeDo Docker image

The parent image `ur_robotiq_teleoperation:latest` must already exist locally. If it does not, build its full dependency chain as documented in [Docker build and startup](../../../../docker/models/README.md).

From the repository root, after completing Sections 2–3:

```bash
docker build \
    --build-arg BASE_IMAGE=ur_robotiq_teleoperation:latest \
    -f docker/models/SeeDo_Ros2 \
    -t seedo_ros2:latest \
    .
```

The Dockerfile creates `/opt/seedo-venv` with access to ROS/system packages, installs the core SeeDo dependencies and the CUDA 13 PyTorch stack, compiles the GroundingDINO extension for GB10, installs the pinned SAM/SAM2 source revisions, copies the checkpoints, and builds the topic-based ROS 2 control integration for Isaac Sim. Do not install those dependencies into a host Python environment or replace the container's PyTorch/OpenCV stack indiscriminately.

The separate grasping and GUI environments are **not** created by this image build; they are installed or restored separately and exposed through persistent host bind mounts.

## 5. Additional components and persistent resources

Prepare the required components using their own installation guides. Each guide documents fresh installation and an optional Rclone recovery route for compatible hosts.

| Component | Role | Setup guide |
| --- | --- | --- |
| GraspMolmo + GraspGen-X | Default task-oriented grasp planning in the Solution; required for its enabled grasp planner | [Recommended grasping setup](../../utils/grasping/doc/GRASPING_SETUP_GRASPMOLMO_GRASPGENX.md) |
| GraspMolmo + M2T2 | Alternative grasp-generation backend, not required for the default Solution | [Alternative grasping setup](../../utils/grasping/doc/GRASPING_SETUP_GRASPMOLMO_M2T2.md) |
| Experiment GUI | Optional web dashboard for launching and monitoring experiments | [GUI setup](../../utils/gui/doc/GUI_SETUP.md) |

Use the Docker setup guide to create the bind-mount directories and open the installation container before running the component installers. Install inside the container, at the documented absolute paths. For backup restoration, download and extract the venv TAR archives on the host before starting the container; do not overwrite working environments. The saved venvs are Linux ARM64 snapshots, not portable Python distributions. Rebuild them if the target platform, system Python, CUDA stack or absolute installation paths differ.

The complete delivery resource layout is:

```text
Google Drive resource backup/
├── .runtime/
│   ├── huggingface/
│   ├── graspgenx_checkpoints/
│   ├── graspgenx_gripper_descriptions/
│   ├── m2t2_checkpoints/
│   ├── graspmolmo_venv.tar
│   ├── graspgenx_venv.tar
│   ├── m2t2_venv.tar
│   └── seedo_gui_venv.tar
├── external/
│   ├── GraspMolmo/
│   ├── GraspGenX/
│   └── M2T2/
└── seedo/
```

After recovery the venv directories, not the TAR files, must be mounted into `/opt/` at their original paths. The `seedo/` tree belongs under `models/` as described in Section 3, not at the repository root. See the [Docker mount table](../../../../docker/models/README.md#4-persistent-directories-and-mounts) for the corresponding host and container paths. The backup does not replace the Git checkout, the Docker image build, the experimental datasets, camera calibration or the OpenAI API credentials.

## 6. Configuration and runtime inputs

The default controller configuration is [`config/seedo_controller.yaml`](config/seedo_controller.yaml). The final Solution uses generalized perception, structural 2D destination resolution, four spatial directions with a 15-degree boundary tolerance, GraspGen-X grasp planning and pre-insertion refinement. Historical baseline configurations are retained under [`config/experiments/`](config/experiments/). Select the intended configuration explicitly for comparisons.

The current YAML uses `gpt-4o-2024-08-06` for semantic keyframe selection, action planning, scene interpretation and LMP generation. An authorized OpenAI API key with access to the selected model is needed for the corresponding inference stages. On the host, before starting the container:

```bash
read -rsp 'OpenAI API key: ' OPENAI_API_KEY; echo
export OPENAI_API_KEY
```

The launch guides forward the variable into the container. Never write API keys into the repository, Dockerfile, image build arguments or delivered artifacts. API calls may incur costs; precomputed execution still performs runtime inference.

For robot execution, the matching launch guide must also supply the calibrated camera streams (RGB, registered depth, CameraInfo), robot joint/TCP state, table-frame transform, MoveIt and motion-control services. The default scene calibration is `zed_camera/zed_camera_calibration/estimated_camera_positions.yaml`; verify the calibration and robot/table transforms for the actual deployment rather than assuming laboratory values are transferable.

The launch scripts look for standard or modified demonstration videos in these container locations:

| Task | Standard demonstration path |
| --- | --- |
| Pick-and-Place | `/test_dataset/pick_place/human_rgb_pick_place/task_XX/traj000/converted/traj000-h264.mp4` |
| Nut Assembly | `/dataset_nut/task_XX/traj000-h264.mp4` |

The task ID `XX` is zero-padded. Modified variants use `traj000-h264_modified.mp4`. Supply the appropriate dataset mounts, or use `--demo-path` with a readable MP4 inside the container. The standard demo IDs are 0–15 for Pick-and-Place and 0–8 for Nut Assembly. Experimental data is distributed separately from the resource backup.

## 7. Start the system and select the execution mode

Once the image and required components are ready, follow one complete startup guide:

- [Real UR5e + ZED setup](launch/start_seedo_real_test.md)
- [Isaac Sim setup](launch/start_seedo_isaac_sim.md)

These guides describe the order for launching the robot/simulator, camera streams, grasping services, transforms, controllers and MoveIt. Follow their environment-specific settings, including the Isaac-only grasp offset; do not use that offset on the physical robot. Keep the model servers running throughout consecutive experiments. For the persistent GraspGen-X path, the SeeDo/GUI process must inherit the worker socket settings described in the recommended grasping guide.

The scripts provide three execution modes:

| Mode | Required demonstration inputs | Behavior |
| --- | --- | --- |
| Full Pipeline | Demonstration video | Demonstration understanding, runtime reasoning and execution |
| Demo Only | Demonstration video, `--demo-only` | Produces demonstration artifacts without robot motion |
| Precomputed | `--precomputed-plan` and, for the Solution, `--precomputed-demo-scene` | Reuses the demonstration artifacts and runs the runtime phase |

In the default structural Solution, the precomputed Action Plan and demonstration structured scene must be compatible and originate from the same demonstration/configuration. The ordinal and prior-guided baselines have different requirements; consult the selected YAML and launcher help. The GUI supports Full and Precomputed execution with the default Solution; Demo Only is available through the command-line launcher.

After entering the configured container, inspect the supported arguments without launching an experiment:

```bash
cd /home/ros2_ws/src/UR5e-2f-85
bash ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_real_test.sh --help
bash ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_isaac_test.sh --help
```

Run only the launcher appropriate to the active environment. See the startup guides for actual execution commands. Physical robot execution requires a supervised, calibrated workspace and the normal controller/collision-safety checks.

## 8. Results and tests

The launch scripts create individual run directories under `/test_real` or `/test_isaac`, depending on the environment. Depending on the selected execution path, a run contains the Action Plan, demonstration/runtime scene artifacts, matching and replicability results, generated code and primitive plans, grasping/refinement diagnostics, recorded rollouts, configuration snapshot, console log and run status. Inspect the saved run directory when investigating a failed or rejected execution; not every stage is reached in every run.

The automated validation suite is documented in [TEST.md](tests/TEST.md). The reference deployment passed 613 unit tests and 24 offline integration tests (637 total) on 2 December 2026. These tests are separate from physical/simulation experiments and service-level validation.

The fresh image build, complete fresh dependency installation and recovery from the new Drive TAR layout were not rerun as part of this documentation revision. The instructions reflect the repository Dockerfiles, launchers, configuration and observed working Spark environment; repeat the component checks and supervised validation on a new deployment.
