# Aula 2 — sim.launch.py
# Abre o mundo sala.sdf (deste pacote), publica o robot_description a partir do
# xacro do pacote robo_description, cria o robô no Gazebo e liga a ponte
# Gazebo <-> ROS 2.
# Uso: ros2 launch robo_gazebo sim.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('robo_gazebo')
    description_pkg = get_package_share_directory('robo_description')

    world = os.path.join(gazebo_pkg, 'worlds', 'sala.sdf')
    xacro_file = os.path.join(description_pkg, 'urdf', 'robo.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    # TODO 1: cria o robô no Gazebo a partir do tópico robot_description
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'robo',
                   '-z', '0.45'],
        output='screen')

    # TODO 2: ponte Gazebo <-> ROS 2, configurada pelo bridge.yaml
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(gazebo_pkg, 'config', 'bridge.yaml'),
            'use_sim_time': True,
        }],
        output='screen')

    return LaunchDescription([gz, rsp, spawn, bridge])