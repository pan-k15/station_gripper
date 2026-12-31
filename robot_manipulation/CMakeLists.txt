cmake_minimum_required(VERSION 3.16)
project(robot_manipulation)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(robot_manipulation_arm_ik_plugin SHARED src/arm_ik.cpp src/arm_ik_plugin.cpp)
target_include_directories(robot_manipulation_arm_ik_plugin PRIVATE include)
target_link_libraries(robot_manipulation_arm_ik_plugin Eigen3::Eigen)
ament_target_dependencies(robot_manipulation_arm_ik_plugin
  geometry_msgs moveit_core moveit_msgs pluginlib rclcpp tf2_eigen)
pluginlib_export_plugin_description_file(moveit_core arm_ik_plugin.xml)
install(TARGETS robot_manipulation_arm_ik_plugin LIBRARY DESTINATION lib)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/calibrate_hand_eye.py scripts/charuco_tracker.py scripts/generate_dataset.py scripts/item_detector.py scripts/train_detector.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models moveit_config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_ik test/test_arm_ik.cpp src/arm_ik.cpp)
  target_include_directories(test_arm_ik PRIVATE include)
  target_link_libraries(test_arm_ik Eigen3::Eigen)
  find_package(ament_cmake_pytest REQUIRED)
  # The ROS pytest plugins do not load with pytest 9; this test needs none of them.
  ament_add_pytest_test(test_perception test/test_perception.py ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_mock_motion.py TIMEOUT 120 ENV ROS_DOMAIN_ID=64)
endif()

ament_package()
