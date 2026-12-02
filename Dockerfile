# Minimal build environment for the (legacy) ros1 AIKIDO sim package.
# Derived from sim_bench/docker/Dockerfile, trimmed to what this repo needs.
#
#   docker build -t sim_ros1 .
#   docker run --rm -it --network=host -e DISPLAY=$DISPLAY \
#       -v /tmp/.X11-unix:/tmp/.X11-unix sim_ros1 bash
#   # inside: source /ws/devel/setup.bash && roslaunch sim <demo>.launch

FROM moveit/moveit:noetic-release

ENV ROS_DISTRO noetic
ENV PX_ROOT_DIR /PhysX/physx
ARG DEBIAN_FRONTEND=noninteractive

RUN apt update && apt install -y --no-install-recommends \
        git \
        curl \
        clang \
        mesa-utils \
        libassimp-dev \
        libgsl-dev \
        libvtk7-dev \
        python3-catkin-tools \
    && rm -rf /var/lib/apt/lists/*

# --- Workspace -------------------------------------------------------------
WORKDIR /ws/src

RUN set -ex; \
    git clone --depth 1 -b ros1 https://github.com/sssa-human-robot-interaction-lab/sim.git

# --- PhysX 104.1 (required, no binary distribution) ------------------------
# linux_preset.xml is taken from the sim repo (same as sim_bench's Dockerfile).
RUN set -ex; \
    git clone https://github.com/NVIDIA-Omniverse/PhysX; \
    cd PhysX; git checkout 104.1-physx-5.1.1; \
    cd physx; buildtools/packman/packman update -y; \
    cp /ws/src/sim/linux_preset.xml buildtools/presets/public/linux.xml; \
    ./generate_projects.sh linux; \
    cd compiler/linux-release; make -j "$(nproc)"

# --- Robot description packages (bundled, same tar as sim_bench) -----------
# docker/sim_descriptions.tar contains: iiwa_description,
# robotiq_2f_85_gripper_visualization, yumi_description.
# NOT included: six_dof_nav (interactive 6-DoF markers) and
# mia_hand_description (internal repos) — clone them into /ws/src if you
# need the interactive demos / MIA hand demo.

COPY docker/sim_descriptions.tar /tmp/sim_descriptions.tar
RUN set -ex; \
    tar -xf /tmp/sim_descriptions.tar -C /ws/src; \
    mv /ws/src/sim_descriptions/* /ws/src/; \
    rm -rf /ws/src/sim_descriptions /tmp/sim_descriptions.tar

# --- Dependencies + build ---------------------------------------------------
RUN set -ex; \
    rosdep update; \
    rosdep install --from-paths . -i -y --rosdistro ${ROS_DISTRO}

WORKDIR /ws

RUN set -ex; \
    source /opt/ros/${ROS_DISTRO}/setup.bash; \
    catkin build sim iiwa_description yumi_description robotiq_2f_85_gripper_visualization

ENTRYPOINT ["bash", "-c", "source /ws/devel/setup.bash; exec bash"]
