cmake_minimum_required(VERSION 3.16)
project(bitsim_ros2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)

# bitsim 22.1 or a later 22.x: bitsim accepts only its own major version, and 22 has the robot
# interfaces (DiffDriveInterfaceBase) and the clocks in runtime/clock/. The simulator needs it built
# with Chrono
find_package(bitsim 22.1 REQUIRED)
if(NOT bitsim_WITH_CHRONO OR NOT bitsim_WITH_OPENCV)
  message(FATAL_ERROR "bitsim_ros2 needs bitsim built with ENABLE_CHRONO=ON and ENABLE_OPENCV=ON")
endif()

set(ROS_DEPENDENCIES rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs rosgraph_msgs tf2_ros tf2_msgs)

# The bridge: messages from bitsim's sensors, and the robot application that connects a bitsim
# robot to ROS 2
add_library(${PROJECT_NAME} SHARED
  src/conversions.cpp
  src/diff_drive_bridge.cpp
  src/world.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC bitsim::bitsim)
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${ROS_DEPENDENCIES})

# The simulator node
add_executable(bitsim_diff_drive_sim src/bitsim_diff_drive_sim.cpp)
target_link_libraries(bitsim_diff_drive_sim ${PROJECT_NAME})
ament_target_dependencies(bitsim_diff_drive_sim ament_index_cpp)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS bitsim_diff_drive_sim DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch worlds robots rviz config maps DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bitsim_ros2
    test/test_conversions.cpp
    test/test_bridge.cpp
    test/test_world.cpp)
  target_link_libraries(test_bitsim_ros2 ${PROJECT_NAME})
  target_compile_definitions(test_bitsim_ros2 PRIVATE
    BITSIM_ROS2_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${ROS_DEPENDENCIES} bitsim)
ament_package()
