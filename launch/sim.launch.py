import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    world = os.path.join(get_package_share_directory('ekf_fusion'), 'worlds', 'ekf_world.sdf')
    seed = LaunchConfiguration('seed')
    sim = {'use_sim_time': True}
    bridge = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        '/wheel_odom_ideal@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
    ]
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('bag', default_value='run_bag'),
        # -s = server only (headless). Run `gz sim -g` in another terminal for the GUI.
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '--seed', seed, world], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge,
             remappings=[('/imu', '/imu/data'), ('/wheel_odom_ideal', '/wheel/odom_ideal')],
             parameters=[sim]),
        Node(package='ekf_fusion', executable='wheel_noise_node',
             parameters=[sim, {'seed': ParameterValue(seed, value_type=int)}]),
        Node(package='ekf_fusion', executable='ekf_node', output='screen', parameters=[sim]),
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', LaunchConfiguration('bag'),
                            '/ground_truth', '/wheel/odom', '/ekf/odom', '/imu/data',
                            '/mission_done', '/tf'], output='screen'),
    ])
