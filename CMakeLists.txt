cmake_minimum_required(VERSION 3.8)
project(execute_task)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED) # 添加这一行
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

find_package(rosidl_default_generators REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(execute_task_node src/execute_task_node.cpp)
target_include_directories(execute_task_node PRIVATE
  ${YAML_CPP_INCLUDE_DIRS}
)
target_link_libraries(execute_task_node ${YAML_CPP_LIBRARIES})
ament_target_dependencies(execute_task_node
  rclcpp
  nav_msgs
  geometry_msgs
  mavros_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS
  execute_task_node
  DESTINATION lib/${PROJECT_NAME}
)


set(srv_files
  "srv/UpdateLastWaypoint.srv"
)

# 生成srv对应的C++/Python接口
rosidl_generate_interfaces(${PROJECT_NAME}
  ${srv_files}
  # 依赖的消息包（srv中用到geometry_msgs/PoseStamped）
  DEPENDENCIES geometry_msgs
)

# 链接生成的接口库（关键：让可执行文件找到srv头文件）
ament_target_dependencies(execute_task_node
  rclcpp
  geometry_msgs
  mavros_msgs
  tf2
  tf2_geometry_msgs
)
# 新增：将生成的srv接口链接到可执行文件
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(execute_task_node "${cpp_typesupport_target}")


ament_export_dependencies(rosidl_default_runtime)

# 安装config目录（含config.yaml）
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "config.yaml"
)

# 安装waypoints目录（含1.yaml）
install(DIRECTORY launch/waypoints/
  DESTINATION share/${PROJECT_NAME}/waypoints
  FILES_MATCHING PATTERN "*.yaml"
)

# 保留之前的launch/目录安装（用于.launch.py）
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py"
)

ament_package()
