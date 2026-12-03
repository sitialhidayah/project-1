import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('asv_sim')
    world = os.path.join(pkg, 'worlds', 'asv_field.sdf')
    rviz_cfg = os.path.join(pkg, 'rviz', 'asv.rviz')
    gui = LaunchConfiguration('gui')
    order = LaunchConfiguration('imaging_order')
    params = {'use_sim_time': True}

    gz_gui = ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen', condition=IfCondition(gui))
    gz_headless = ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world], output='screen',
                                 condition=UnlessCondition(gui))

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/model/rover/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/rover/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/model/rover/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        ],
        remappings=[('/model/rover/cmd_vel', '/cmd_vel'), ('/model/rover/pose', '/asv/pose'),
                    ('/model/rover/odometry', '/odom')],
    )

    viz = Node(package='asv_sim', executable='viz_node', output='screen', parameters=[params])
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg], output='log',
                parameters=[params], condition=IfCondition(LaunchConfiguration('rviz')))
    mission = Node(package='asv_sim', executable='mission_node', output='screen',
                   parameters=[params, {'imaging_order': order}])
    scorer = Node(package='asv_sim', executable='scorer_node', output='screen', parameters=[params])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='false = tanpa jendela Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='false = tanpa RViz'),
        DeclareLaunchArgument('imaging_order', default_value='blue,green',
                              description='urutan foto kotak: blue,green (sesuai gambar) atau green,blue'),
        gz_gui, gz_headless, bridge, viz, rviz,
        TimerAction(period=5.0, actions=[mission, scorer]),   # tunggu Gazebo siap
    ])
