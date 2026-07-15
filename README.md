# AIKIDO Controller

The source code in this repository is experimental and actively maintained. This package interfaces with the NVIDIA PhysX SDK. PhysX is an external dependency and is not included in this package. Users must obtain and link a compatible version of PhysX separately.

This project is not affiliated with or endorsed by NVIDIA Corporation.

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
