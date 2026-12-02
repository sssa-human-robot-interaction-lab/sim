# AIKIDO controller

> ⚠️ **Legacy branch — development moved to [`ros2`](https://github.com/sssa-human-robot-interaction-lab/sim/tree/ros2).**
>
> This ROS 1 (noetic) branch is where AIKIDO was first developed. It is kept in a
> **buildable, read-only state** so the historical demos below and the published
> benchmarks remain reproducible. Do not send feature PRs here.

AIKIDO provides closed-loop inverse kinematics with **motion quality** while remaining **collision-safe**.

Its main strength is the existence of an **_exact limit distance_** that can be tolerated between robot links and collision obstacles.

---

## 🎬 Demo gallery

> All the demos are simulated and run at a **100 Hz** control rate.

### “Trinity! Help!” *(the Matrix)*

Evading a series of obstacles randomly shot from the RViz scene with
[rviz_fps_plugin](https://github.com/penzottimattia/rviz_fps_plugin).

<p align="center"><img src="media/trinity_help.gif" alt="Trinity help" width="640"></p>

### Gripper collision & shape adaptation

The method adapts to the gripper shape too — e.g. as the gripper closes, the
collision model tracks it.

| visual | collision |
|---|---|
| ![gripper visual](media/gripper_visual.gif) | ![gripper collision](media/gripper_collision.gif) |

### UR — bookcase

Collision-aware interaction with a full **triangular mesh scene** (the bookcase and its
collision geometry are meshes, not a few primitive shapes).

<p align="center"><img src="media/ur_bookcase_1.gif" alt="UR bookcase" width="640"></p>

### YuMi — precise touch

Precise enforcement of an exact distance margin.

<p align="center"><img src="media/yumi_touch.gif" alt="YuMi touch" width="640"></p>

### IIWA — throws

Multiple dynamic obstacle handling.

<p align="center"><img src="media/iiwa_10_throws_1.gif" alt="IIWA throws" width="640"></p>

### IIWA — Dobby

Another very fine-grained triangular mesh.

<p align="center"><img src="media/iiwa_dobby_1.gif" alt="IIWA Dobby" width="640"></p>

---

## 🎤 Presented at

- I-RIM 2024 — [proceedings](https://proceedings.i-rim.it/#/content/details/2024/14731073)
- ICRA 2025 (Late-Breaking Result) — [project page](https://penzottimattia.github.io/aikido-late-breaking/)

---

## 🏗️ Build (legacy)

Tested on Ubuntu 20.04 LTS / ROS noetic.

### Option 1 — Docker (recommended)

A trimmed-down, minimal [`Dockerfile`](./Dockerfile) is bundled with this branch
(it builds the exact code in `ros1`, including PhysX 104.1). The robot
description packages for IIWA, Robotiq 2F-85 and YuMi are bundled in
[`docker/sim_descriptions.tar`](./docker/sim_descriptions.tar) and installed
automatically.

```bash
docker build -f Dockerfile -t sim_ros1 .
docker run --rm -it --network=host -e DISPLAY=$DISPLAY \
    -v /tmp/.X11-unix:/tmp/.X11-unix sim_ros1 bash

# inside the container
source /ws/devel/setup.bash
roslaunch sim ur_bringup.launch
```

> `six_dof_nav` (interactive 6-DoF navigation markers) and
> `mia_hand_description` are **not** in the tar (internal repos); clone them
> into `/ws/src` and build before those two demos.

### Option 2 — manual (catkin)

1. **PhysX 104.1** — no binary release exists; build from source:

   ```bash
   git clone https://github.com/NVIDIA-Omniverse/PhysX
   cd PhysX && git checkout 104.1-physx-5.1.1 && cd physx
   buildtools/packman/packman update -y
   cp /path/to/sim/linux_preset.xml buildtools/presets/public/linux.xml
   ./generate_projects.sh linux
   cd compiler/linux-release && make -j
   export PX_ROOT_DIR=$PWD/../../..   # = .../PhysX/physx, the dir containing include/, bin/, pvdruntime/
   ```

2. **System packages**

   ```bash
   sudo apt install clang libassimp-dev libgsl-dev libvtk7-dev python3-catkin-tools
   ```

3. **Workspace**

   ```bash
   mkdir -p ~/aikido_ws/src && cd ~/aikido_ws/src
   git clone -b ros1 https://github.com/sssa-human-robot-interaction-lab/sim.git
   # clone the robot description packages you need (see Option 1 notes)
   cd ..
   rosdep update
   rosdep install -r --from-paths . -i -y
   source /opt/ros/noetic/setup.bash
   catkin build sim
   ```

### Other dependencies (demo robots)

**Shipped** (in [`docker/sim_descriptions.tar`](./docker/sim_descriptions.tar), installed by the Docker build):

- `iiwa_description`
- `robotiq_2f_85_gripper_visualization`
- `yumi_description`
- UR descriptions (installed by rosdep)

**Missing** (internal repos — clone them next to `sim` and build):

- `six_dof_nav` (interactive 6-DoF navigation markers)
- `mia_hand_description` (anthropomorphic gripper)
