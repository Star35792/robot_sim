import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    纯定位模式: map_server 加载已保存的地图 + AMCL 定位。

    与 slam.launch.py 二选一，不要同时启动（两者都发布 map -> odom TF，会冲突）。

    用法:
        1) 终端1: ros2 launch my_robot_bringup sim.launch.py
        2) 终端2: ros2 launch my_robot_bringup localization.launch.py map:=$HOME/my_map.yaml
        3) 终端3: ros2 launch my_robot_bringup nav2.launch.py
        4) 在 RViz 里用 "2D Pose Estimate" 给初始位姿，再用 "2D Nav Goal" 下发目标

    地图由 slam.launch.py 建完后保存:
        ros2 run nav2_map_server map_saver_cli -f ~/my_map
    """
    pkg = get_package_share_directory('my_robot_bringup')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(pkg, 'rviz', 'my_robot_view.rviz')
    localization_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py')

    map_arg = LaunchConfiguration('map')
    rviz_arg = LaunchConfiguration('rviz')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={
            'map': map_arg,
            'params_file': nav2_params,
            'use_sim_time': 'true',
            'autostart': 'true',
            # 注意: 官方 launch 内部用 PythonExpression(['not ', use_composition])
            # 做 Python 求值，这里必须传首字母大写的 'False'，传小写 'false' 会
            # 报 NameError: name 'false' is not defined
            'use_composition': 'False',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz_arg),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=os.path.expanduser('~/my_map.yaml'),
            description='地图 yaml 文件的完整路径（由 map_saver_cli 生成）'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否同时启动 RViz（已配好地图/激光/代价地图显示）'),
        localization,
        rviz,
    ])
