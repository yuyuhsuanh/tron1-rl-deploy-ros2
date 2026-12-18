# English | [中文](README_cn.md)
# Deployment of Training Results



## 1. Deployment Environment Configuration

- Install ROS 2 Humble: Set up a ROS 2 Humble-based algorithm Development Environment on the Ubuntu 22.04 operating system. For installation, please refer to the documentation: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html, and choose "ros-humble-desktop" for installation. After the installation of ROS 2 Humble is completed, enter the following Shell commands in the Bash end point to install the libraries required by the Development Environment:

    ```bash
    sudo apt update
    sudo apt install ros-humble-urdf \
                ros-humble-urdfdom \
                ros-humble-urdfdom-headers \
                ros-humble-kdl-parser \
                ros-humble-hardware-interface \
                ros-humble-controller-manager \
                ros-humble-controller-interface \
                ros-humble-controller-manager-msgs \
                ros-humble-control-msgs \
                ros-humble-controller-interface \
                ros-humble-gazebo-* \
                ros-humble-rviz* \
                ros-humble-rqt-gui \
                ros-humble-rqt-robot-steering \
                ros-humble-plotjuggler* \
                ros-humble-control-toolbox \
                ros-humble-ros2-control \
                ros-humble-ros2-controllers \
                ros-dev-tools \
                cmake build-essential libpcl-dev libeigen3-dev libopencv-dev libmatio-dev \
                python3-pip libboost-all-dev libtbb-dev liburdfdom-dev liborocos-kdl-dev -y
    ```

    

- Install the onnxruntime dependency, download link:https://github.com/microsoft/onnxruntime/releases/tag/v1.10.0. Please choose the appropriate version to download according to your operating system and platform. For example, on Ubuntu 24.04 x86_64, please follow the steps below for installation:
  
    ```Bash
    wget https://github.com/microsoft/onnxruntime/releases/download/v1.10.0/onnxruntime-linux-x64-1.10.0.tgz
    
    tar xvf onnxruntime-linux-x64-1.10.0.tgz
    
    sudo cp -a onnxruntime-linux-x64-1.10.0/include/* /usr/include
    sudo cp -a onnxruntime-linux-x64-1.10.0/lib/* /usr/lib
    ```



## 2. Create Workspace

You can create an RL deployment development workspace by following these steps:
- Open a Bash end point.
- Create a new directory to store the workspace. For example, you can create a directory named "limx_ws" under the user's home directory:
    ```Bash
    mkdir -p ~/limx_ws/src
    ```
    
- Download the Motion Control Development Interface:
    ```Bash
    cd ~/limx_ws/src
    git clone https://github.com/limxdynamics/limxsdk-lowlevel.git
    ```
    
- Download Gazebo Simulator:
    ```Bash
    cd ~/limx_ws/src
    git clone -b feature/humble https://github.com/limxdynamics/tron1-gazebo-ros2.git
    ```
    
- Download the robot model description file
    ```Bash
    cd ~/limx_ws/src
    git clone https://github.com/limxdynamics/robot-description.git
    ```
    
- Download Visualization Tool
    ```Bash
    cd ~/limx_ws/src
    git clone https://github.com/limxdynamics/robot-visualization.git
    ```
    
- Download RL deployment source code:
    ```Bash
    cd ~/limx_ws/src
    git clone -b feature/humble https://github.com/limxdynamics/tron1-rl-deploy-ros2.git
    ```
    
- Compile Project:
    ```Bash
    cd ~/limx_ws
    source /opt/ros/humble/setup.bash
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
    ```

- Select robot type

  - List available robot types via the Shell command tree -L 1 src/robot-description/pointfoot : 
  
    ```
    src/robot-description/pointfoot
    ├── PF_P441A
    ├── PF_P441B
    ├── PF_P441C
    ├── PF_P441C2
    ├── PF_TRON1A
    ├── SF_TRON1A
    └── WF_TRON1A
    ```
  
  - TakingPF_P441C (please replace it according to the actual robot type) as an example, set the robot model type:
  
    ```
    echo 'export ROBOT_TYPE=PF_P441C' >> ~/.bashrc && source ~/.bashrc
    ```
  
- Select training environment
  
  The currently supported training environments are isaacgym and isaaclab. Taking isaacgym as an example, set the training environment type:
  
  ```
  echo 'export RL_TYPE=isaacgym' >> ~/.bashrc && source ~/.bashrc
  ```
  
- Run Simulation
  
  ```
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch robot_hw pointfoot_hw_sim.launch.py
  ```
  ![](doc/simulator.gif)


## WF_TRON1A manual mode selection

Build from the workspace root and source the overlay in each terminal.

```bash
colcon build --packages-select robot_interfaces robot_controllers robot_hw
source install/setup.bash
ros2 interface show robot_interfaces/srv/SetMode
```

The controller starts in STAND. After the one-second ramp, the legs hold the
configured pose and both wheels remain unpowered until a mode request.
Keep the robot supported. The following commands are individual examples.
On WF hardware, L1 + Y activates the controller in STAND. Once active, the
following chords request modes via `/set_mode` and log the outcome. Release
the face button before requesting another mode. A held button does not retry.

| Chord | Request |
| --- | --- |
| L1 + Y | STAND |
| L1 + B | BALANCE |
| L1 + A | WALK |
| L1 + X | ZERO_TORQUE, with priority over the other chords |

L1 + X leaves the process running. It requires a responsive controller and
service. Keep the independent robot emergency stop available.

| Target | Command |
| --- | --- |
| ZERO_TORQUE | `ros2 service call /set_mode robot_interfaces/srv/SetMode "{mode: 3}"` |
| STAND | `ros2 service call /set_mode robot_interfaces/srv/SetMode "{mode: 0}"` |
| BALANCE | `ros2 service call /set_mode robot_interfaces/srv/SetMode "{mode: 1}"` |
| WALK | `ros2 service call /set_mode robot_interfaces/srv/SetMode "{mode: 2}"` |

Normal transitions follow STAND ↔ BALANCE ↔ WALK. Every active mode can
enter ZERO_TORQUE directly. Its only exit is STAND. Repeating the current
mode leaves timers and wheel references intact.
Support the robot before requesting STAND or ZERO_TORQUE. ZERO_TORQUE clears
all eight motor commands immediately, even during the STAND ramp. It provides
no active damping or support. ZERO_TORQUE → STAND starts a fresh one-second
ramp from measured angles. BALANCE → STAND holds the pose without replaying
the ramp.

Wheel-foot replaces `cmd_scale` with two independent parameters on
`/joint_cmd_safety_node`. WF_TRON1A loads both defaults (0.5) from
`robot_controllers/config/pointfoot/WF_TRON1A/params.yaml` at startup.
Both values are clamped to [0, 1] and
persist across mode changes. STAND and ZERO_TORQUE ignore both.

| Parameter | Effect |
| --- | --- |
| `balance_cmd_scale` | Scales BALANCE wheel torque before the per-wheel limit. Leg PD stays at full gains. |
| `walk_cmd_scale` | Scales WALK leg Kp/Kd and wheel Kd. |

Tap D-pad up or down without L1/R1 to add or subtract 0.1 from the
active mode's parameter. Holding the button does not repeat. The terminal
logs the change. Both values survive mode changes, including ZERO_TORQUE,
until the process exits. The D-pad and ROS parameter commands share the same values.

Check both values before switching. A zero WALK scale removes active PD support
even if BALANCE is at full scale. The five-second BALANCE timer still runs at
zero scale and resets on a detected fall. Verify stability before WALK.

```bash
ros2 param get /joint_cmd_safety_node balance_cmd_scale
ros2 param get /joint_cmd_safety_node walk_cmd_scale
```

Check `success`, `current_mode` and `message` after each call. A value of 255
means the mode could not be confirmed. The former SetBool service is removed.

### Local mode regression check

Use two terminals with the workspace sourced. In both, run
`export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1 ROBOT_TYPE=WF_TRON1A RL_TYPE=isaaclab`.
Use this domain exclusively for the test. Leave the real robot disconnected.
Launch `ros2 launch robot_hw pointfoot_hw_mujoco.launch.py` in the first
terminal and immediately run `python3 src/tron1-rl-deploy-ros2/robot_controllers/test/check_set_mode.py`
in the second, before automatic activation at six seconds. The test checks
the ROS service without running simulator.py. Stop the launch after the test.
