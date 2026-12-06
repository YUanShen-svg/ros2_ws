cmake_minimum_required(VERSION 3.8)
project(turtle_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---------------------------------------------------------------- 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)   # C++ 节点 / 服务客户端
find_package(turtlesim REQUIRED) # turtlesim/srv/Spawn 类型

# ---------------------------------------------------------------- 可执行文件
add_executable(spawn_robotz src/spawn_robotz.cpp)
ament_target_dependencies(spawn_robotz rclcpp turtlesim)

# ---------------------------------------------------------------- 安装
# 可执行文件 → install/turtle_bringup/lib/turtle_bringup/ ，ros2 run 从这里找
install(TARGETS spawn_robotz
  DESTINATION lib/${PROJECT_NAME}
)

# launch 文件 → install/turtle_bringup/share/turtle_bringup/launch/ ，ros2 launch 从这里找
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# ---------------------------------------------------------------- 测试
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
