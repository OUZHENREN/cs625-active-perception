cmake_minimum_required(VERSION 3.16)
project(cs625_target_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cs625_ap_interfaces REQUIRED)

# Keep existing Python package and console script intact
ament_python_install_package(${PROJECT_NAME})

file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/py_scripts")
set(wrapper "${CMAKE_CURRENT_BINARY_DIR}/py_scripts/target_pose_relay")
file(WRITE "${wrapper}" "#!/usr/bin/env python3\nfrom cs625_target_perception.target_pose_relay import main\nif __name__ == '__main__':\n    main()\n")
install(PROGRAMS "${wrapper}" DESTINATION lib/${PROJECT_NAME})

# C++17 + Eigen 3.4 fast point-to-plane CAD ICP + 6x6 Fisher uncertainty node (<150 ms)
add_executable(fast_cad_icp_node src/fast_cad_icp_node.cpp)
target_include_directories(fast_cad_icp_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(fast_cad_icp_node Eigen3::Eigen)
ament_target_dependencies(fast_cad_icp_node
  rclcpp geometry_msgs sensor_msgs cs625_ap_interfaces)

# C++17 standalone ICP accuracy & speed benchmark
add_executable(test_fast_cad_icp_cpp test/test_fast_cad_icp_cpp.cpp)
target_include_directories(test_fast_cad_icp_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(test_fast_cad_icp_cpp Eigen3::Eigen)

# C++17 lightweight CLI bridge for Python fine_pose / measure_object acceleration (<20 ms/group)
add_executable(fast_cad_icp_cli src/fast_cad_icp_cli.cpp)
target_include_directories(fast_cad_icp_cli PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(fast_cad_icp_cli Eigen3::Eigen)

# C++17 in-process shared library (ctypes ABI) with OpenMP + cached obs KD-tree (~5 ms/call)
add_library(fast_cad_icp_capi SHARED src/fast_cad_icp_capi.cpp)
target_include_directories(fast_cad_icp_capi PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(fast_cad_icp_capi Eigen3::Eigen)
if(OpenMP_CXX_FOUND)
  target_link_libraries(fast_cad_icp_capi OpenMP::OpenMP_CXX)
endif()

# C++17 24-core OpenMP station-free 6-DOF NBV solver (workpiece + dynamic slot_fine, <40 ms)
add_library(nbv_fast_capi SHARED src/fast_nbv_capi.cpp)
target_include_directories(nbv_fast_capi PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(nbv_fast_capi Eigen3::Eigen)
if(OpenMP_CXX_FOUND)
  target_link_libraries(nbv_fast_capi OpenMP::OpenMP_CXX)
endif()

install(TARGETS
  fast_cad_icp_node
  test_fast_cad_icp_cpp
  fast_cad_icp_cli
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  fast_cad_icp_capi
  nbv_fast_capi
  LIBRARY DESTINATION lib
)
install(DIRECTORY include/ DESTINATION include)

ament_package()
