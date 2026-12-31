cmake_minimum_required(VERSION 3.16)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  action/StationPick.action
  msg/VacuumState.msg
  srv/DetectItem.srv
  srv/SetVacuum.srv
  DEPENDENCIES action_msgs geometry_msgs std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The ROS pytest plugins do not load with pytest 9; this test needs none of them.
  ament_add_pytest_test(test_interfaces test/test_interfaces.py
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
