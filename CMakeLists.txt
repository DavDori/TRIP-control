cmake_minimum_required(VERSION 3.5)
project(trip_control)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Libraries =========================

add_library(differential_drive_model src/differential_drive_model.cpp)

target_include_directories(differential_drive_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Executable =========================

add_executable(trip_ctrl src/trip_ctrl.cpp)

target_link_libraries(trip_ctrl differential_drive_model)

target_include_directories(trip_ctrl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(trip_ctrl 
  rclcpp 
  geometry_msgs
  sensor_msgs
  std_msgs
)

# Intsall =========================

install(TARGETS
  differential_drive_model
  EXPORT export_trip_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install executable
install(TARGETS
  trip_ctrl
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Export =========================

ament_export_targets(export_trip_control)
ament_export_libraries(differential_drive_model)
ament_export_include_directories(include)

# Tests =========================

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  
  ament_add_gtest(${PROJECT_NAME}_test 
    test/main.cpp
    test/differential_drive_model_unittest.cpp
  )

  target_link_libraries(${PROJECT_NAME}_test
    differential_drive_model
  )

  ament_target_dependencies(${PROJECT_NAME}_test 
    rclcpp
    geometry_msgs
    sensor_msgs
    std_msgs
  )
  target_link_libraries(${PROJECT_NAME}_test differential_drive_model)
endif()

ament_package()
