# AIKIDO Controller

The source code in this repository is experimental and actively maintained.

**Guide**

- [Demo gallery](#-demo-gallery)
- [Benchmarks](#benchmarks)
- [Quick try with the Docker image](#quick-try-with-the-docker-image)
- [Build with Docker (recommended)](#build-with-docker-recommended)
- [Build from source](#build-from-source)

## 🎬 Demo gallery

AIKIDO is designed for teleoperation, where a human operator sets the target and the controller must never let the robot collide. It was tested in the wild: over **5 hours** of real-world teleoperation with **more than 50 non-expert users**.

<p align="center"><img src="media/festival_robotica.gif" alt="Teleoperation" width="640"></p>

What unconstrained IK looks like without AIKIDO: the top half of the video replays the raw teleop commands as-is, the bottom half is the safe output of the **same** commands going through the AIKIDO controller — same task, no collisions.

<p align="center"><img src="media/teleop.gif" alt="Teleop comparison" width="640"></p>

Designed to avoid dynamic obstacles up to **1.5 m/s** of peak velocity: the arm holds the (stationary) target while dodging the incoming objects in real time.

<p align="center"><img src="media/aikido_fast_label.gif" alt="Dynamic obstacles" width="640"></p>

Reactive also during tracking: the arm follows the target throughout the interaction, deflecting without losing the task.

<p align="center"><img src="media/punchingbot.gif" alt="Punching bot" width="640"></p>

(more simulated demos in the [ros1 demo gallery](https://github.com/sssa-human-robot-interaction-lab/sim/tree/ros1#demo-gallery))

## Benchmarks

For more detailed benchmarks and experimental results, refer to the [manuscript](https://arxiv.org/abs/2607.15733) or to the [multimedia material](https://penzottimattia.github.io/aikido-frame-viewer/).

> **Penzotti, M., & Controzzi, M.** (2026). *A Task-Space Receding Horizon Controller for Fast Collision Avoidance*. arXiv preprint arXiv:2607.15733.

<details>
<summary>Cite (BibTeX)</summary>

```bibtex
@article{penzotti2026task,
  title={A Task-Space Receding Horizon Controller for Fast Collision Avoidance},
  author={Penzotti, Mattia and Controzzi, Marco},
  journal={arXiv preprint arXiv:2607.15733},
  year={2026}
}
```

</details>

## Quick try with the Docker image

We provide a pre-built image containing the controller libraries, built against PhysX Release 104.1 and GSL.

```bash
xhost + # grant access to the display before running the container
docker run -it -v /tmp/.X11-unix:/tmp/.X11-unix:rw -e DISPLAY=$DISPLAY --privileged --rm --name aikido --entrypoint bash ghcr.io/sssa-human-robot-interaction-lab/aikido
```

To test with a simulated UR arm

```bash
apt update && apt install ros-jazzy-ur-robot-driver -y # add UR arm

source /opt/ros/jazzy/aikido/setup.bash

ros2 launch ur_robot_driver ur5.launch.py robot_ip:=0.0.0.0 use_mock_hardware:=true activate_joint_controller:=false # This launch will spawn the arm
```

In another terminal (if using the pre-built image)

```bash
docker exec -it aikido bash # enter the container if using the pre-built image
```

configure and activate AIKIDO controller

```bash
source /opt/ros/jazzy/aikido/setup.bash

cat >/tmp/aikido.yaml << EOF
aikido_controller:
    ros__parameters:
        type: sim_hw_controller/SimHwController
        command_interfaces:
            - velocity
        state_interfaces:
            - position
            - velocity
        fixed_frame: base_link
        end_effector: tool0
        horizon: 0.2
        substeps: 5
        contact_threshold: 0.01
        control:
            task_scale: 0.3
            joint_scale: 0.5
        user_disabled_pairs:
            - forearm_link:wrist_1_link # convex-hull of forearm_link will cause false positive collision with wrist_1_link
            - forearm_link:base_link_inertia # same for the robot base
EOF

ros2 run controller_manager spawner aikido_controller --param-file /tmp/aikido.yaml
```

To send a command:

```bash
ros2 topic pub /target_pose geometry_msgs/msg/TransformStamped "header:
    stamp:
        sec: 0
        nanosec: 0
    frame_id: 'base_link'
child_frame_id: 'tool0'
transform:
    translation:
        x: 0.0
        y: 0.0
        z: 0.0
    rotation:
        x: 0.0
        y: 0.0
        z: 0.0
        w: 1.0
" --once
```

## Build with Docker (recommended)

A minimal [`Dockerfile`](./Dockerfile) is bundled with this branch (Jazzy base + from-source PhysX 104.1 + this package).

```bash
docker build -t aikido_ros2 .
docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw aikido_ros2
```

## Build from source

Manually, on Ubuntu 24.04 with ROS Jazzy:

1. **PhysX 104.1** — no binary distribution exists; build it and install it where
   the `CMakeLists.txt` expects it (`/usr/include/physx`, `/usr/lib/physx`):

   ```bash
   sudo apt install clang-14 libassimp-dev libgsl-dev
   sudo ln -sf /usr/bin/clang-14 /usr/bin/clang && sudo ln -sf /usr/bin/clang++-14 /usr/bin/clang++

   mkdir physx_build && cd physx_build
   git clone -b release/104.1 https://github.com/NVIDIA-Omniverse/PhysX.git
   cd PhysX/physx
   buildtools/packman/packman update -y
   ./generate_projects.sh linux
   cd compiler/linux-checked && make install -j

   cd ../../..   # back to physx_build, where `make install` drops its tree
   sudo mv bin/linux.clang/checked /usr/lib/physx
   sudo mv include /usr/include/physx
   sudo mv pvdruntime /usr/include
   sudo mv source/fastxml/include/PsFastXml.h /usr/include
   sudo mv PhysX/physx/bin/linux.clang/checked/libPhysXGpu_64.so /usr/lib
   ```

2. **Package**

   ```bash
   mkdir -p ~/aikido_ws/src && cd ~/aikido_ws/src
   git clone -b ros2 https://github.com/sssa-human-robot-interaction-lab/sim.git
   cd ..
   rosdep update
   rosdep install --from-paths . --ignore-src -r -y
   colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```

<p align="right">
<em>This package interfaces with the NVIDIA PhysX SDK. PhysX is an external dependency and is not included in this package; users must obtain and link a compatible version separately. This project is not affiliated with or endorsed by NVIDIA Corporation.</em>
</p>
