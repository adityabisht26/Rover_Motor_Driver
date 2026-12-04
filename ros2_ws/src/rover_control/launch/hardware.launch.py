"""Real rover: the Teensy motor bridge, the webcam if asked for, and the robot model (TF of the sensor frames)
when the package rover_description is installed.

    ros2 launch rover_control hardware.launch.py port:=/dev/ttyACM0
    ros2 launch rover_control hardware.launch.py webcam:=true          # also publish the webcam for the teleop
    ros2 run rover_control dashboard                                   # in a second terminal

The lidar and camera drivers are started separately (see the README).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def robot_model():
    """The nodes that publish the rover's frames, or a note that the model package is not there."""
    try:
        description = get_package_share_directory('rover_description')
    except PackageNotFoundError:
        return [LogInfo(msg='rover_description is not installed: starting without the robot model')]
    # no joint sensors on the real rover: rockers are drawn level and the wheels do not turn in the model
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(description, 'urdf', 'rover.urdf.xacro'),
                 ' use_sim:=false lock_rockers:=true']), value_type=str)
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': robot_description}]),
            Node(package='joint_state_publisher', executable='joint_state_publisher')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0', description='Teensy USB serial port'),
        DeclareLaunchArgument('webcam', default_value='false',
                              description='true: publish the webcam picture for the driving window'),
        DeclareLaunchArgument('webcam_device', default_value='auto',
                              description='auto (first camera that is not a RealSense) or a path like /dev/video6'),
        *robot_model(),
        Node(package='rover_control', executable='teensy_bridge', output='screen',
             parameters=[{'port': LaunchConfiguration('port')}]),
        Node(package='rover_control', executable='webcam_stream', output='screen',
             condition=IfCondition(LaunchConfiguration('webcam')),
             parameters=[{'device': LaunchConfiguration('webcam_device')}]),
    ])
