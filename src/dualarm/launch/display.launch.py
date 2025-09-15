import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    package_name = 'dualarm'
    urdf_name = "dualarm.urdf"

    # 获取包共享路径
    pkg_share = FindPackageShare(package=package_name).find(package_name) 
    urdf_model_path = os.path.join(pkg_share, 'urdf', urdf_name)

    # 读取URDF文件内容
    with open(urdf_model_path, 'r') as infp:
        robot_desc = infp.read()

    # 设置robot_state_publisher节点
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}]
    )

    # 设置RVIZ2节点（强制使用系统的 libpthread.so）
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=["-d", get_package_share_directory(package_name) + "/rviz/rviz_config.rviz"],
        additional_env={'LD_PRELOAD': '/usr/lib/x86_64-linux-gnu/libpthread.so.0'}
    )

    # 创建LaunchDescription并添加节点
    ld = LaunchDescription()
    ld.add_action(robot_state_publisher_node)
    ld.add_action(rviz2_node)

    return ld
