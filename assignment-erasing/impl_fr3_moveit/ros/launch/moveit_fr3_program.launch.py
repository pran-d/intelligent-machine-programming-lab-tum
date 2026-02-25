"""
Based on moveit2_tutorials example: motion_planning_api_tutorial.launch.py
"""

import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, FindExecutable
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:  # parent of IOError, OSError *and* WindowsError where available
        return None

def generate_launch_description():
    robot_ip_parameter_name = 'robot_ip'
    use_fake_hardware_parameter_name = 'use_fake_hardware'
    fake_sensor_commands_parameter_name = 'fake_sensor_commands'

    robot_ip = LaunchConfiguration(robot_ip_parameter_name)
    use_fake_hardware = LaunchConfiguration(use_fake_hardware_parameter_name)
    fake_sensor_commands = LaunchConfiguration(fake_sensor_commands_parameter_name)

    # FR3 (from moveit.launch.py):
    franka_xacro_file = os.path.join(
        get_package_share_directory('franka_description'),
        'robots', 'fr3', 'fr3.urdf.xacro'
    )

    robot_description_config = Command(
        [FindExecutable(name='xacro'), ' ', franka_xacro_file, ' hand:=true',
         ' robot_ip:=', robot_ip, ' use_fake_hardware:=', use_fake_hardware,
         ' fake_sensor_commands:=', fake_sensor_commands, ' ros2_control:=true'])

    robot_description = {'robot_description': ParameterValue(
        robot_description_config, value_type=str)}

    franka_semantic_xacro_file = os.path.join(
        get_package_share_directory('franka_fr3_moveit_config'),
        'srdf',
        'fr3_arm.srdf.xacro'
    )

    robot_description_semantic_config = Command(
        [FindExecutable(name='xacro'), ' ',
         franka_semantic_xacro_file, ' hand:=true']
    )

    robot_description_semantic = {'robot_description_semantic': ParameterValue(
        robot_description_semantic_config, value_type=str)}

    kinematics_yaml = load_yaml(
        'franka_fr3_moveit_config', 'config/kinematics.yaml'
    )

    joint_goal_topic_arg = DeclareLaunchArgument('joint_goal_topic', default_value='~/joint_goal')
    velocity_factor_arg = DeclareLaunchArgument('velocity_factor', default_value='0.2')
    acceleration_factor_arg = DeclareLaunchArgument('acceleration_factor', default_value='0.5')
    moveit_planning_group_arg = DeclareLaunchArgument('moveit_planning_group', default_value='fr3_arm')
    
    # TODO: Declare launch arguments for Part 2: image topic, save image topics, and image file path:
    # NOTE: Don't forget to add them in the LaunchConfiguration list and as parameters to the node like
    #       the rest of the arguments (see below).
    # YOUR CODE HERE

    robot_ip_arg = DeclareLaunchArgument(robot_ip_parameter_name, default_value='172.16.0.11')
    use_fake_hardware_arg = DeclareLaunchArgument(use_fake_hardware_parameter_name, default_value='false')
    fake_sensor_commands_arg = DeclareLaunchArgument(fake_sensor_commands_parameter_name, default_value='false')

    return LaunchDescription(
        [
            velocity_factor_arg,
            acceleration_factor_arg,
            joint_goal_topic_arg,
            moveit_planning_group_arg,
            robot_ip_arg,
            use_fake_hardware_arg,
            fake_sensor_commands_arg,

            # Static TF to connect the world and base frames:
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="static_transform_publisher",
                output="log",
                arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "base"],
            ),
            Node(
                package="impl_fr3_moveit",
                executable="moveit_fr3_program_node",
                parameters=[
                    robot_description,
                    robot_description_semantic,
                    kinematics_yaml,
                    {'joint_goal_topic': LaunchConfiguration('joint_goal_topic')},
                    {'velocity_factor': LaunchConfiguration('velocity_factor')},
                    {'acceleration_factor': LaunchConfiguration('acceleration_factor')},
                    {'moveit_planning_group': LaunchConfiguration('moveit_planning_group')},
                ],
            ),
        ]
    )
