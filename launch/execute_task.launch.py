# ~/code/odometry_ws/src/execute_task/launch/execute_task.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 获取包的绝对路径（ROS2 标准方式）
    pkg_share = get_package_share_directory('execute_task')
    
    # 拼接航迹点文件路径（关键：确保1.yaml已安装到share目录）
    waypoints_path = os.path.join(pkg_share, 'waypoints', '1.yaml')     # 建议将waypoints移到包根目录的waypoints目录
    
    # 2. 配置节点参数（ROS2 标准方式传递参数）
    execute_task_node = Node(
        package='execute_task',
        executable='execute_task_node',
        name='execute_task',
        output='screen',
        prefix=[
            'xterm -u8 -hold -e ',  # -u8强制xterm使用UTF-8编码
        ],  #需要专门弹出一个终端，否则输入输出流将无法与终端同步
        # 核心：传递参数（键值对形式，与代码中参数名完全一致）
        parameters=[
            # 覆盖/设置单个参数（优先级高于yaml）
            {
                "DEBUG": True,
                "START_VINS": False,     # 初始化当前位置为0，启动视觉导航程序
                "USE_YAW": False,
                "MAX_XYZ_VEL": 0.5,    # 速度限制参数
                "MAX_YAW_RATE": 0.1,
                "ARRIVAL_DIST": 0.1,
                "ARRIVAL_YAW": 0.05,
                "FENCE_ABS": [20.0, 20.0, 5.0],     # 电子围栏参数，单位：米，与上电时的位置不可超过该范围
                "waypoints_filepath": waypoints_path  # 传递航迹点文件绝对路径
            }
        ]
    )

    return LaunchDescription([execute_task_node])