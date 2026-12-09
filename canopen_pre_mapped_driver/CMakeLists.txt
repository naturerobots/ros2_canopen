cmake_minimum_required(VERSION 3.16)
project(canopen_pre_mapped_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wpedantic -Wextra -Wno-unused-parameter)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(canopen_base_driver REQUIRED)
find_package(canopen_core REQUIRED)
find_package(canopen_interfaces REQUIRED)
find_package(canopen_proxy_driver REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(dependencies
  canopen_base_driver
  canopen_core
  canopen_interfaces
  canopen_proxy_driver
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
  sensor_msgs
  std_srvs
)

set(dependency_targets
  ${canopen_base_driver_TARGETS}
  ${canopen_core_TARGETS}
  ${canopen_interfaces_TARGETS}
  ${canopen_proxy_driver_TARGETS}
  ${rclcpp_TARGETS}
  ${rclcpp_lifecycle_TARGETS}
  ${rclcpp_components_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

add_library(lely_pre_mapped_controller_bridge
  src/motor.cpp
)
add_library(${PROJECT_NAME}::lely_pre_mapped_controller_bridge ALIAS lely_pre_mapped_controller_bridge)
target_compile_features(lely_pre_mapped_controller_bridge PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(lely_pre_mapped_controller_bridge PUBLIC -Wl,--no-undefined)
target_include_directories(lely_pre_mapped_controller_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(lely_pre_mapped_controller_bridge PUBLIC
  ${dependency_targets}
)


add_library(node_canopen_pre_mapped_driver
  src/node_interfaces/node_canopen_pre_mapped_driver.cpp
)
add_library(${PROJECT_NAME}::node_canopen_pre_mapped_driver ALIAS node_canopen_pre_mapped_driver)
target_compile_features(node_canopen_pre_mapped_driver PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(node_canopen_pre_mapped_driver PUBLIC -Wl,--no-undefined)
target_include_directories(node_canopen_pre_mapped_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(node_canopen_pre_mapped_driver PUBLIC
  lely_pre_mapped_controller_bridge
)
target_link_libraries(node_canopen_pre_mapped_driver PUBLIC
  ${dependency_targets}
)


add_library(pre_mapped_driver
  src/pre_mapped_driver.cpp
)
add_library(${PROJECT_NAME}::pre_mapped_driver ALIAS pre_mapped_driver)
target_compile_features(pre_mapped_driver PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(pre_mapped_driver PUBLIC -Wl,--no-undefined)
target_include_directories(pre_mapped_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pre_mapped_driver PUBLIC
  node_canopen_pre_mapped_driver
  lely_pre_mapped_controller_bridge
)

target_link_libraries(pre_mapped_driver PUBLIC
  ${dependency_targets}
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(pre_mapped_driver PRIVATE "CANOPEN_pre_mapped_driver_BUILDING_LIBRARY")

rclcpp_components_register_nodes(pre_mapped_driver "ros2_canopen::PreMappedDriver")
set(node_plugins "${node_plugins}ros2_canopen::PreMappedDriver;$<TARGET_FILE:pre_mapped_driver>\n")

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS pre_mapped_driver node_canopen_pre_mapped_driver lely_pre_mapped_controller_bridge
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(
  include
)
ament_export_targets(
  export_${PROJECT_NAME} HAS_LIBRARY_TARGET
)
ament_export_dependencies(
  ${dependencies}
)

ament_package()
