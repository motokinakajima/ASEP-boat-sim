cmake_minimum_required(VERSION 3.8)
project(sim_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(boat_defs REQUIRED)
find_package(wirelink REQUIRED)

# same lookup as lookout
list(APPEND CMAKE_MODULE_PATH "/usr/share/cmake/geographiclib")
find_package(GeographicLib REQUIRED)

add_executable(sim_bridge src/sim_bridge.cpp)
target_compile_features(sim_bridge PUBLIC cxx_std_17)
target_link_libraries(sim_bridge PUBLIC rclcpp::rclcpp ${msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${rosgraph_msgs_TARGETS} boat_defs::boat_defs wirelink::wirelink ${GeographicLib_LIBRARIES})
target_include_directories(sim_bridge PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(sim_recorder src/sim_recorder.cpp)
target_compile_features(sim_recorder PUBLIC cxx_std_17)
target_link_libraries(sim_recorder PUBLIC rclcpp::rclcpp ${msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS})

install(TARGETS sim_bridge sim_recorder
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/progress.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config worlds scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE)

ament_package()
