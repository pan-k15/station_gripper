cmake_minimum_required(VERSION 3.16)
project(robot_simulation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-sim8 REQUIRED)

add_library(robot_simulation_vacuum SHARED src/vacuum_joint.cpp)
target_link_libraries(robot_simulation_vacuum PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
install(TARGETS robot_simulation_vacuum LIBRARY DESTINATION lib)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/light_curtain_sim.py scripts/tote_feeder.py scripts/vacuum_sim.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # The ROS pytest plugins do not load with pytest 9; this test needs none of them.
  ament_add_pytest_test(test_models test/test_models.py ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  add_launch_test(test/test_station_sim.py TIMEOUT 240
    ENV ROS_DOMAIN_ID=63 GZ_PARTITION=robot_simulation_test)
endif()

ament_package()
