cmake_minimum_required(VERSION 3.16)
project(brake_guard_ros C CXX)
set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
foreach(package rclcpp rclcpp_components geometry_msgs nav_msgs sensor_msgs diagnostic_msgs std_msgs)
  find_package(${package} REQUIRED)
endforeach()

# The same C file as on the PC, in the browser and on the chip. It is not copied.
set(CONTROLLER ${CMAKE_CURRENT_SOURCE_DIR}/../../controller)

add_library(guard STATIC src/guard.cpp ${CONTROLLER}/src/aeb.c)
target_include_directories(guard PUBLIC include ${CONTROLLER}/include)
set_target_properties(guard PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(guard_node SHARED src/guard_node.cpp)
target_link_libraries(guard_node guard)
ament_target_dependencies(guard_node rclcpp rclcpp_components geometry_msgs nav_msgs sensor_msgs diagnostic_msgs std_msgs)
rclcpp_components_register_node(guard_node PLUGIN "brake_guard::GuardNode" EXECUTABLE brake_guard)

install(TARGETS guard_node LIBRARY DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/robot_sim.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_guard test/test_guard.cpp)
  target_link_libraries(test_guard guard)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_robot.py TIMEOUT 180)
endif()
ament_package()
