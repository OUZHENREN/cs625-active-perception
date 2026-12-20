cmake_minimum_required(VERSION 3.16)
project(cs625_motion_adapter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# Keep existing Python package and all 6 console scripts intact
ament_python_install_package(${PROJECT_NAME})

file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/py_scripts")
foreach(script_entry
    "reachability_filter:reachability_filter"
    "sim_view_executor:sim_view_executor"
    "real_preflight:real_preflight"
    "real_readiness_monitor:real_readiness_monitor"
    "real_view_executor:real_view_executor"
    "gripper_bridge:gripper_bridge")
  string(REPLACE ":" ";" pair ${script_entry})
  list(GET pair 0 exe_name)
  list(GET pair 1 mod_name)
  set(wrapper "${CMAKE_CURRENT_BINARY_DIR}/py_scripts/${exe_name}")
  file(WRITE "${wrapper}" "#!/usr/bin/env python3\nfrom cs625_motion_adapter.${mod_name} import main\nif __name__ == '__main__':\n    main()\n")
  install(PROGRAMS "${wrapper}" DESTINATION lib/${PROJECT_NAME})
endforeach()

# C++17 real-time admittance & hand-guiding node (125-1000 Hz)
add_executable(cs625_realtime_admittance_node src/realtime_admittance_node.cpp)
target_include_directories(cs625_realtime_admittance_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(cs625_realtime_admittance_node Eigen3::Eigen)
ament_target_dependencies(cs625_realtime_admittance_node
  rclcpp geometry_msgs sensor_msgs std_msgs std_srvs)

# C++17 persistent MoveIt planner/retimer (eliminates subprocess cold starts)
add_executable(cs625_persistent_planner_executor src/persistent_planner_executor.cpp)
target_include_directories(cs625_persistent_planner_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(cs625_persistent_planner_executor Eigen3::Eigen)
ament_target_dependencies(cs625_persistent_planner_executor
  rclcpp rclcpp_action control_msgs geometry_msgs moveit_msgs sensor_msgs std_msgs std_srvs trajectory_msgs)

# C++17 standalone unit & 1 kHz latency benchmark executable
add_executable(test_admittance_cpp test/test_admittance_cpp.cpp)
target_include_directories(test_admittance_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(test_admittance_cpp Eigen3::Eigen)

install(TARGETS
  cs625_realtime_admittance_node
  cs625_persistent_planner_executor
  test_admittance_cpp
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_package()
