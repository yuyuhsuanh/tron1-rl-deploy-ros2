from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os
import sys

def generate_launch_description():
    robot_type = os.getenv("ROBOT_TYPE")
    if not robot_type:
        print("\033[31mError: Please set the ROBOT_TYPE using 'export ROBOT_TYPE=<robot_type>'.\033[0m")
        sys.exit(1)

    rl_type = os.getenv("RL_TYPE")
    if not rl_type:
        print("\033[31mError: Please set the RL_TYPE using 'export RL_TYPE=isaacgym/isaaclab'.\033[0m")
        sys.exit(1)

    robot_controllers_encoder_file = PathJoinSubstitution([FindPackageShare("robot_controllers"), "config/pointfoot/" + robot_type + "/policy/" + rl_type + "/encoder.onnx"])
    robot_controllers_policy_file = PathJoinSubstitution([FindPackageShare("robot_controllers"), "config/pointfoot/" + robot_type + "/policy/" + rl_type + "/policy.onnx"])
    robot_controllers_pointfoot_params_file = PathJoinSubstitution([FindPackageShare("robot_controllers"), "config/pointfoot/" + robot_type + "/params.yaml"])
    robot_controllers_file = PathJoinSubstitution([FindPackageShare("robot_controllers"), "config/robot_controllers.yaml"])
    robot_hw_joystick_file = PathJoinSubstitution([FindPackageShare("robot_hw"), "config/joystick.yaml"])
    robot_hw_file = PathJoinSubstitution([FindPackageShare("robot_hw"), "config/robot_hw.yaml"])

    return LaunchDescription([
        Node(
            package='robot_hw',
            executable='pointfoot_node',
            # Scoped to the ControllerManager node only (its real name is "controller_manager",
            # set in HardwareLoop.cpp) instead of name='robot_hw_node', which remapped every
            # node the process creates (WheelfootController, joint_cmd_safety_node) to the same
            # name, producing duplicate /robot_hw_node entries in `ros2 node list`.
            remappings=[('controller_manager:__node', 'robot_hw_node')],
            output='screen',
            arguments=["127.0.0.1"],
            parameters=[
                {
                    "robot_controllers_policy_file": robot_controllers_policy_file,
                    "robot_controllers_encoder_file": robot_controllers_encoder_file,
                    # True = auto-start the controller 6 s after launch (any sim, not only Gazebo),
                    # like tron1-rl-deploy-python/main.py does for 127.0.0.1. L1+Y is still accepted.
                    "use_gazebo": True,
                    # rqt_robot_steering below owns /cmd_vel; stop the joystick from also publishing it.
                    "use_joystick_cmd_vel": False,
                },
                robot_controllers_pointfoot_params_file,
                robot_controllers_file,
                # Compensate for leg deflection under gravity in the wheel model.
                *([{"ControllerCfg.balance_mode.leg_stiffness": 220.0}] if robot_type == "WF_TRON1A" else []),
                robot_hw_joystick_file,
                robot_hw_file,
            ],
        ),
        Node(
            package='rqt_robot_steering',
            executable='rqt_robot_steering',
            output='screen',
        ),
    ])
