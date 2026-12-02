# Minimal build environment for the AIKIDO controller (ROS 2 Jazzy).
#
# Trimmed from the sssa-teleoperation stack Dockerfile: it only builds this
# package against a from-source PhysX 104.1, which is installed exactly where
# the CMakeLists.txt expects it (/usr/include/physx, /usr/lib/physx).
#
#   docker build -t aikido_ros2 .
#   docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       aikido_ros2
#   # inside: source /ws/install/setup.bash
#
# For a full bringup (UR driver, MIA hand, cartesian controllers, robot_bringup)
# use the sssa-teleoperation stack image instead.

FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive

# Convenience: source ROS + workspace on login
RUN set -ex; \
    echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc; \
    echo "source /ws/install/setup.bash" >> /root/.bashrc; \
    mkdir -p /ws/src

# --- System dependencies ----------------------------------------------------
RUN apt update && apt install -y \
        clang-14 \
        libassimp-dev \
        libgsl-dev \
    && rm -rf /var/lib/apt/lists/*

# Force clang-14 (required by the PhysX 104.1 build)
RUN ln -s /usr/bin/clang-14 /usr/bin/clang; \
    ln -s /usr/bin/clang++-14 /usr/bin/clang++

# --- PhysX 104.1 (no binary distribution) -----------------------------------
# Installed manually so the CMakeLists.txt hard-coded paths work as-is:
# headers -> /usr/include/physx (+ pvdruntime, PsFastXml.h), libs -> /usr/lib/physx
RUN set -ex; \
    mkdir -p /temp_build_physx; \
    cd /temp_build_physx; \
    git clone -b release/104.1 https://github.com/NVIDIA-Omniverse/PhysX.git; \
    cd PhysX/physx; \
    buildtools/packman/packman update -y; \
    ./generate_projects.sh linux; \
    cd compiler/linux-checked; \
    make install -j "$(nproc)"

RUN set -ex; \
    cd /temp_build_physx; \
    mv bin/linux.clang/checked /usr/lib/physx; \
    mv include /usr/include/physx; \
    mv pvdruntime /usr/include; \
    mv source/fastxml/include/PsFastXml.h /usr/include; \
    mv PhysX/physx/bin/linux.clang/checked/libPhysXGpu_64.so /usr/lib; \
    cd /; rm -rf /temp_build_physx

# --- AIKIDO ------------------------------------------------------------------
WORKDIR /ws/src

RUN set -ex; \
    git clone --depth 1 -b ros2 https://github.com/sssa-human-robot-interaction-lab/sim.git

RUN set -ex; \
    rosdep update; \
    rosdep install --from-paths . --ignore-src -r -y

WORKDIR /ws

RUN set -ex; \
    source /opt/ros/jazzy/setup.bash; \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

ENTRYPOINT ["bash", "-c", "source /root/.bashrc; exec bash"]
