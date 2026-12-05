cmake_minimum_required(VERSION 3.8)
project(lart_to_pacsim_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(lart_msgs REQUIRED)
find_package(pacsim REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_runtime REQUIRED)

add_executable(lart_to_pacsim_bridge src/lart_to_pacsim_bridge.cpp)

target_include_directories(lart_to_pacsim_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/../lart_common
)

ament_target_dependencies(
  lart_to_pacsim_bridge 
  rclcpp 
  lart_msgs
  pacsim
  geometry_msgs
  sensor_msgs
  rosidl_default_runtime
)

install(TARGETS lart_to_pacsim_bridge
 RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
