cmake_minimum_required(VERSION 3.8)
project(my_turtle)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(turtle_tf_broadcaster src/turtle_tf_broadcaster.cpp)
target_compile_features(turtle_tf_broadcaster PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  turtle_tf_broadcaster
  "rclcpp"
  "geometry_msgs"
  "turtlesim"
  "tf2_ros"
)

add_executable(turtle_follower src/turtle_follower.cpp)
target_compile_features(turtle_follower PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  turtle_follower
  "rclcpp"
  "geometry_msgs"
  "tf2"
  "tf2_ros"
  "tf2_geometry_msgs"
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

install(
  TARGETS
  turtle_tf_broadcaster
  turtle_follower
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
