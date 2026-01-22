# ROS安装
## 创建你的工作空间ros_ws
ros_ws:
    src(源码)
编译工具：
    colcon build

工作空间生效：source ros_ws/install/setup.bash

## 仿真环境相关：PX4
px4编译环境，px4版本：1.16.0

# 关于ros功能包开发：

创建功能包：
    1. 可以通过命令行
    2. 可以通过code的功能
    需要设置参数：包名，依赖(roscpp )

功能包运行：
    1. ros2 run 包名  节点名
    2. ros2 launch 包名 launch.py文件

编译功能包：
    1. CMakeLists.txt中
        i. find_package中需要的依赖，对应源码的头文件

## 关于executive功能包的作用：
    坐标系：
        QGC中显示的是NED坐标系，实际控制时使用的/mavros/local_position/pose坐标系是ENU坐标系
        不直观，期望机头方向为x轴，向右为y轴，向上为z轴, 即：坐标系 forwrd(x) -> right(y) -> up(z)
        任务配置文件中，坐标系的设置也需要注意，为更直观，设计使用FLU坐标系，即：坐标系 forwrd(x) -> left(y) -> up(z)
