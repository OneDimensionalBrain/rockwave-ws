import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '02-mysecond.urdf')) as f:
        robot_desc = f.read()
    world = os.path.join(here, 'empty_room.sdf')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(here, 'slam.yaml'),
            'use_sim_time': 'true',
        }.items())

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'),
            'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': os.path.join(here, 'nav2_params.yaml'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_keepout_zones': 'false',
            'use_speed_zones': 'false',
        }.items())

    return LaunchDescription([
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]),

        Node(package='joint_state_publisher', executable='joint_state_publisher',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]),

        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'myfirst', '-z', '0.1']),

        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=[
               '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
               '/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist',
               '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
               '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
               '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
             ],
             parameters=[{'use_sim_time': True}]),

        Node(package='rviz2', executable='rviz2',
             parameters=[{'use_sim_time': True}]),

        # Delay SLAM until /clock, /scan, and TF are up
        TimerAction(period=5.0, actions=[slam]),

        # Delay nav2
        TimerAction(period=8.0, actions=[nav2]),
    ])
