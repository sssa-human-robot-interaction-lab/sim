# AIKIDO solver - Articulations Inverse Kinematics with Impulsive Obstacle Dynamics

AIKIDO solver is meant to provide closed loop inverse kinematics **motion quality** while being also **collision-safe**. 

The main strength of this method is the existence of an **_exact limit distance_** which can be tolerated between robot links and for instance collision obstacles. 

### Simulation Loop

Three steps to combine classical IK, impulsive contact dynamics and optimal control:

1. **Compute joint velocities**
    
    Task space errors are turned into desired joint velocities with custom Jacobian inverse matrix;

2. **Compute physically plausible state** 
    
    Apply new velocities to a digital twin of the controlled system (built in the PhysX engine). The physics engine simulates evolution of the digital twis, for a certain time interval which we call the **_prediction horizon_**, solving for a new **_physically plausible state_** (no compenetrations, joint limits violations, etc.)

3. **Solve for optimal control** 
  
    Solve a reciding horizon control problem to reach the predicted state. We select the first optimal control action to actuate the robot.

## Installation

**Requirements**

Tested on Ubuntu 20.04 LTS NVIDIA Driver 470 CUDA Version 11.4 (check `nvidia-smi` in the commandline)

- [PhysX release 104.1](https://github.com/NVIDIA-Omniverse/PhysX.git)
- [acados](https://docs.acados.org/installation/index.html)/[acados_template](https://docs.acados.org/python_interface/index.html)

**Build**

Clone and build the OCP solver [cllin_ocp]() library.

Create or choose a `catkin` workspace where clone the repository, check `rosdep` dependencies and build the workspace.

**Hardware configuration**

This steps will greatly improve solver performances, in terms of both **_smooth motion synthesis_** and **_handling potential collisions_** (however, they're not mandatory):

1. Reserve GPU utilization

    - Open `NVIDIA X Server Settings` app
    - In `PRIME Profiles` panel, check `NVIDIA On-Demand`

2. Reserve CPU cores

    - In `/etc/default/grub` add the option     
        
            GRUB_CMDLINE_LINUX="isolcpus=0,1"

3. Reboot

**Other dependencies**

Few scenarios are included, but to have robots in any of them you will need some external description files:

- [mia_hand_ros_packages](https://bitbucket.org/prensiliasrl/mia_hand_ros_pkgs/src/master/)

    For a quick simulation demo of an antropomorphic gripper, you only need `mia_hand_description` package, clone it from source and add it to the workspace.

- [robotiq_2f_85_gripper_visualization](https://github.com/ros-industrial/robotiq/tree/kinetic-devel/robotiq_2f_85_gripper_visualization)

    Also for this jaw gripper, you only need the visualization package

- [universal_robot](https://github.com/ros-industrial/universal_robot)

    For any UR robot you will need both `ur_description` and `ur*_moveit_config`

- [yumi_description](https://github.com/bhomaidan1990/yumi_ros/tree/main/yumi_description)/[yumi_moveit_config](https://github.com/bhomaidan1990/yumi_ros/tree/main/yumi_moveit_config)

    To test a bimanual setup comprising of a ABB YuMi robot
