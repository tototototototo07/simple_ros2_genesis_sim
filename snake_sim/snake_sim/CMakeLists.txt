cmake_minimum_required(VERSION 3.5)
project(snake_sim)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(snake_sim_interfaces REQUIRED)

include_directories(${PROJECT_SOURCE_DIR}/include)

add_executable(pub_joint src/publisher_joint_target.cpp)
ament_target_dependencies(pub_joint rclcpp std_msgs sensor_msgs snake_sim_interfaces)

install(TARGETS
  pub_joint
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_controller test/test_controller.py
    ENV "SNAKE_PUBLISHER=$<TARGET_FILE:pub_joint>" "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
    TIMEOUT 45)
endif()

ament_package()
