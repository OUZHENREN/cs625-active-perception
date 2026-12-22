cmake_minimum_required(VERSION 3.16)
project(cs625_sensor_adapter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Keep existing Python package and console scripts intact
ament_python_install_package(${PROJECT_NAME})

file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/py_scripts")
foreach(exe_name point_cloud_relay rgbd_sensor_adapter)
  set(wrapper "${CMAKE_CURRENT_BINARY_DIR}/py_scripts/${exe_name}")
  file(WRITE "${wrapper}" "#!/usr/bin/env python3\nfrom cs625_sensor_adapter.point_cloud_relay import main\nif __name__ == '__main__':\n    main()\n")
  install(PROGRAMS "${wrapper}" DESTINATION lib/${PROJECT_NAME})
endforeach()

# C++17 1 kHz KWR75 real-time FT driver & gravity compensator
add_executable(kwr75_rt_driver_node src/kwr75_rt_driver_node.cpp)
target_include_directories(kwr75_rt_driver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(kwr75_rt_driver_node Eigen3::Eigen)
ament_target_dependencies(kwr75_rt_driver_node rclcpp tf2_ros geometry_msgs std_msgs std_srvs)

# C++17 + OpenCV 4 60 fps overhead eye-to-hand USB observer
add_executable(overhead_usb_observer_node src/overhead_usb_observer_node.cpp)
target_link_libraries(overhead_usb_observer_node ${OpenCV_LIBS})
target_include_directories(overhead_usb_observer_node PUBLIC ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(overhead_usb_observer_node rclcpp geometry_msgs sensor_msgs std_msgs std_srvs)

# C++17 standalone protocol & throughput benchmark
add_executable(test_kwr75_protocol_cpp test/test_kwr75_protocol_cpp.cpp)
target_include_directories(test_kwr75_protocol_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(test_kwr75_protocol_cpp Eigen3::Eigen)

install(TARGETS
  kwr75_rt_driver_node
  overhead_usb_observer_node
  test_kwr75_protocol_cpp
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_package()
