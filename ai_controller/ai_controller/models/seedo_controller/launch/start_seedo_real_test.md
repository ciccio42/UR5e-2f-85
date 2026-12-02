# Starting the Real SeeDo Setup

## Prerequisites

This guide assumes that the SeeDo Docker image has already
been built and that the required model checkpoints, external
repositories, Python environments and experimental datasets
are available.

For component installation and optional resource recovery
from the Google Drive backup, refer to:

- [GraspMolmo + GraspGen-X (recommended)](../../../utils/grasping/doc/GRASPING_SETUP_GRASPMOLMO_GRASPGENX.md)
- [GraspMolmo + M2T2 (alternative)](../../../utils/grasping/doc/GRASPING_SETUP_GRASPMOLMO_M2T2.md)
- [SeeDo GUI Setup](../../../utils/gui/doc/GUI_SETUP.md)

The host paths, robot IP address and experimental artifact
paths shown below refer to the laboratory setup and must
be adapted when deploying the system on another machine.

The execution commands are alternatives and should be
selected according to the desired experimental configuration.

## 1. ZED Cameras

On the host system:

```bash
cd /home/asus-mivia/Desktop/Angelo/UR5e-2f-85
```

Start the ZED container:

```bash
xhost +local:docker

docker run -it --rm \
  --gpus all \
  --privileged \
  --network host \
  --ipc=host \
  --pid=host \
  --device=/dev/bus/usb \
  -v /sys:/sys:ro \
  -v /run/udev:/run/udev:ro \
  -e DISPLAY=$DISPLAY \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e XDG_RUNTIME_DIR=/tmp/runtime-root \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev:/dev \
  -v "$(pwd)/zed_camera:/home/ros2_ws/src/zed_camera" \
  --name zed_camera_container \
  5.3-ros2-devel-l4t-r38.4
```

Inside the container, start the multi-camera driver:

```bash
ros2 launch zed_camera_driver zed_multi_camera.launch.py \
  camera_model:='zedm' \
  config_camera_path:=src/zed_camera/zed_camera_driver/config/camera_config.yaml \
  cameras_yaml:=src/zed_camera/zed_camera_driver/config/multi_cameras.yaml \
  rviz:=false
```

---

## 2. SeeDo Container + UR Driver

On the host system:

```bash
cd /home/asus-mivia/Desktop/Angelo/UR5e-2f-85
```

Start the SeeDo container:

```bash
export ROBOT_IP=192.168.1.100

docker run -it --rm \
  --name seedo_ros2_container \
  --gpus all \
  --privileged \
  --cap-add=SYS_NICE \
  --network host \
  --ipc=host \
  --pid=host \
  --ulimit memlock=-1:-1 \
  --ulimit rtprio=99 \
  --shm-size=1g \
  --security-opt seccomp=unconfined \
  -e DISPLAY=$DISPLAY \
  -e ROBOT_IP=${ROBOT_IP} \
  -e OPENAI_API_KEY="${OPENAI_API_KEY}" \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e XDG_RUNTIME_DIR=/tmp/runtime-root \
  -e BUILD_SEEDO_ROS=1 \
  -e HF_HOME=/home/ros2_ws/src/UR5e-2f-85/.runtime/huggingface \
  -e SEEDO_EXECUTION_MODE=real \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev/input:/dev/input \
  -v "$(pwd)":/home/ros2_ws/src/UR5e-2f-85 \
  -v "$(pwd)/.runtime/seedo_gui_venv":/opt/seedo_gui_venv \
  -v "$(pwd)/.runtime/graspmolmo_venv":/opt/graspmolmo_venv \
  -v "$(pwd)/external/GraspMolmo":/opt/GraspMolmo \
  -v "$(pwd)/.runtime/m2t2_venv":/opt/m2t2_venv \
  -v "$(pwd)/external/M2T2":/opt/M2T2 \
  -v "$(pwd)/external/GraspGenX":/opt/GraspGenX \
  -v "$(pwd)/.runtime/graspgenx_venv":/opt/graspgenx_venv \
  -v "$(pwd)/.runtime/graspgenx_checkpoints":/opt/graspgenx_checkpoints \
  -v "$(pwd)/.runtime/graspgenx_gripper_descriptions":/opt/graspgenx_gripper_descriptions \
  -v "$(pwd)/../dataset_nut_assembly/video":/dataset_nut:ro \
  -v "$(pwd)/../test_dataset":/test_dataset:ro \
  -v "$(pwd)/../new_dataset":/new_dataset:ro \
  -v "$(pwd)/../seedo_tests":/seedo_tests \
  -v "$(pwd)/../test_isaac":/test_isaac \
  -v "$(pwd)/../test_real":/test_real \
  -v "$(pwd)/../full_nut_case":/full_nut_case \
  -v "$(pwd)/../scene_capture":/scene_capture \
  -v "$(pwd)/saved_trajectories":/home/saved_trajectories \
  seedo_ros2:latest
```

Inside the container:

```bash
source /home/ros2_ws/install/setup.bash

ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5e \
  robot_ip:=192.168.1.100 \
  use_tool_communication:=true \
  tool_voltage:=24 \
  tool_parity:=0 \
  tool_baud_rate:=115200 \
  tool_stop_bits:=1 \
  tool_rx_idle_chars:=1.5 \
  tool_tx_idle_chars:=3.5 \
  tool_device_name:=/tmp/ttyUR \
  kinematics_params_file:=/home/ros2_ws/src/UR5e-2f-85/ur5e_2f_85/real_robot_calibration.yaml \
  controllers_file:=/home/ros2_ws/src/UR5e-2f-85/ur5e_2f_85/ur5e_2f_85_description/config/ur5e_2f_85_controllers.yaml \
  description_launchfile:="/home/ros2_ws/src/UR5e-2f-85/ur5e_2f_85/ur5e_2f_85_description/launch/ur5e_2f_85_display_control.launch.py" \
  launch_rviz:=false
```

---

## 3. Enable External Control

On the UR tablet, start the **External Control** program.

---

## 5. Start the GraspMolmo server

Open a new terminal:

```bash
docker exec -it seedo_ros2_container bash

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

---

## 6. Start the GraspGen-X server

Open a new terminal:

```bash
docker exec -it seedo_ros2_container bash

cd /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/utils/grasping/graspgenx/scripts

SEEDO_GRASPGENX_PERSISTENT=1 \
SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock \
SEEDO_GRASPGENX_WARMUP=1 \
GRASPGENX_CHECKPOINT_DIR=/opt/graspgenx_checkpoints \
GRASPGENX_GRIPPER_CFG_DIR=/opt/graspgenx_gripper_descriptions \
PYTHONNOUSERSITE=1 \
  ./start_graspgenx_services.sh
```

---

## 7. `table_0` Static TF

Open a new terminal:

```bash
docker exec -it seedo_ros2_container bash

source /home/ros2_ws/install/setup.bash

ros2 run tf2_ros static_transform_publisher \
  --x 0.00 --y 0.612 --z -0.120 \
  --qx 0.000 --qy 0.000 --qz 1.000 --qw 0.000 \
  --frame-id base_link \
  --child-frame-id table_0
```

---

## 8. MoveIt

Open a new terminal:

```bash
docker exec -it seedo_ros2_container bash

source /home/ros2_ws/install/setup.bash

ros2 launch ur5e_2f_85_moveit_config move_group_servo.launch.py \
  launch_servo:=true
```

---

## 9. MoveIt Controller

Open a new terminal:

```bash
docker exec -it seedo_ros2_container bash

source /home/ros2_ws/install/setup.bash

ros2 run moveit_controller moveit_controller_node \
  --ros-args \
  -p execute_trajectory:=true
```

---

## 10. Run the SeeDo Pipeline

Open a new terminal:

```bash
docker exec -it seedo_ros2_container bash

# The --config parameter is used to select the desired inference configuration

# FULL INFERENCE SOLUTION
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock

bash /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_real_test.sh \
  --config /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/config/seedo_controller.yaml

# PRECOMPUTED INFERENCE SOLUTION
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock

bash /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_real_test.sh \
  --config /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/config/seedo_controller.yaml \
  --precomputed-plan /test_real/test_task08_1/action_planning/action_plan.json \
  --precomputed-demo-scene /test_real/test_task08_1/demo_structured_scene/demo_structured_scene.json

# DEMO ONLY SOLUTION
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock

bash /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_real_test.sh \
  --config /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/config/seedo_controller.yaml \
  --demo-only

# FULL INFERENCE EXPERIMENTS
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock

bash /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_real_test.sh \
  --config /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/config/experiments/baseline_generalized_multitask.yaml

# PRECOMPUTED INFERENCE EXPERIMENTS
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock

bash /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_real_test.sh \
  --config /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/config/experiments/baseline_generalized_multitask.yaml \
  --precomputed-plan /test_real/test_task08_1/action_planning/action_plan.json

# DEMO ONLY EXPERIMENTS
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock

bash /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/launch/run_seedo_real_test.sh \
  --config /home/ros2_ws/src/UR5e-2f-85/ai_controller/ai_controller/models/seedo_controller/config/experiments/baseline_generalized_multitask.yaml \
  --demo-only

# GUI LAUNCH
unset SEEDO_ISAAC_GRASP_Z_OFFSET_M
export QT_QPA_PLATFORM=offscreen
export SEEDO_GRASPGENX_PERSISTENT=1
export SEEDO_GRASPGENX_SOCKET=/tmp/seedo_graspgenx_worker.sock

cd /home/ros2_ws/src/UR5e-2f-85/ai_controller && \
/opt/seedo_gui_venv/bin/python -m uvicorn \
ai_controller.utils.gui.backend.app:app \
--host 0.0.0.0 \
--port 8765 \
--reload
```
