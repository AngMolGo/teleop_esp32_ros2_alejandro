cmake_minimum_required(VERSION 3.8)
project(dfrobot_imu_can)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)  

install(DIRECTORY 
  description 
  launch
  rviz
  # include/
  DESTINATION share/${PROJECT_NAME}
)


add_executable(can_imu_receiver_node src/can_imu_node.cpp)
ament_target_dependencies(can_imu_receiver_node rclcpp sensor_msgs)

install(TARGETS can_imu_receiver_node DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/imu_rviz.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
