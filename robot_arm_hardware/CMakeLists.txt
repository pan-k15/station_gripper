cmake_minimum_required(VERSION 3.16)
project(robot_arm_hardware)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/arm_driver.cpp
  src/config.cpp
  src/gravity_model.cpp
  src/mock_bus.cpp
  src/station_arm_system.cpp
  src/template_bus.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}
  PUBLIC hardware_interface::hardware_interface rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
    kdl_parser::kdl_parser orocos-kdl
  PRIVATE ament_index_cpp::ament_index_cpp pluginlib::pluginlib yaml-cpp::yaml-cpp)
pluginlib_export_plugin_description_file(hardware_interface plugins.xml)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(arm_station_description REQUIRED)
  foreach(name test_config test_gravity test_arm_driver)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} ${PROJECT_NAME})
    target_compile_definitions(${name} PRIVATE
      ACTUATORS_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/actuators.yaml"
      ARM_URDF="${arm_station_description_DIR}/../urdf/station_arm.urdf")
  endforeach()
  # own domains, so that the tests can run at the same time
  add_launch_test(test/test_mock_system.py TIMEOUT 60 ENV ROS_DOMAIN_ID=61)
  add_launch_test(test/test_comms_loss.py TIMEOUT 60 ENV ROS_DOMAIN_ID=62)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface kdl_parser orocos_kdl_vendor rclcpp rclcpp_lifecycle)
ament_package()
