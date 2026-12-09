cmake_minimum_required(VERSION 3.8)
project(canopen_teleop_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(canopen_core REQUIRED)
find_package(canopen_interfaces REQUIRED)
find_package(canopen_base_driver REQUIRED)
find_package(canopen_proxy_driver REQUIRED)
find_package(lely_core_libraries REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(dependencies
rclcpp
rclcpp_components
rclcpp_lifecycle
lifecycle_msgs
canopen_core
canopen_interfaces
canopen_base_driver
canopen_proxy_driver
lely_core_libraries
geometry_msgs
std_msgs
std_srvs
)

set(dependency_targets
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${rclcpp_lifecycle_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${canopen_core_TARGETS}
  ${canopen_interfaces_TARGETS}
  ${canopen_base_driver_TARGETS}
  ${canopen_proxy_driver_TARGETS}
  ${lely_core_libraries_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

# Functionality library
add_library(node_canopen_teleop_driver
src/node_interfaces/node_canopen_teleop_driver.cpp
)
add_library(${PROJECT_NAME}::node_canopen_teleop_driver ALIAS node_canopen_teleop_driver)
target_compile_features(node_canopen_teleop_driver PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(node_canopen_teleop_driver PUBLIC -Wl,--no-undefined)
target_include_directories(node_canopen_teleop_driver PUBLIC
$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
$<INSTALL_INTERFACE:include>)

target_link_libraries(node_canopen_teleop_driver PUBLIC
  ${dependency_targets}
)

# Non lifecycle driver
add_library(teleop_driver
  SHARED
  src/teleop_driver.cpp
)
add_library(${PROJECT_NAME}::teleop_driver ALIAS teleop_driver)
target_compile_features(teleop_driver PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(teleop_driver PUBLIC -Wl,--no-undefined)
target_include_directories(teleop_driver PUBLIC
$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
$<INSTALL_INTERFACE:include>)
target_link_libraries(teleop_driver PUBLIC
node_canopen_teleop_driver
)

target_link_libraries(teleop_driver PUBLIC
  ${dependency_targets}
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(teleop_driver PRIVATE "CANOPEN_TELEOP_DRIVER_BUILDING_LIBRARY")

rclcpp_components_register_nodes(teleop_driver "ros2_canopen::TeleopDriver")
set(node_plugins "${node_plugins}ros2_canopen::TeleopDriver;$<TARGET_FILE:teleop_driver >\n")

install(
DIRECTORY include/
DESTINATION include
)

install(
TARGETS teleop_driver node_canopen_teleop_driver
EXPORT export_${PROJECT_NAME}
ARCHIVE DESTINATION lib
LIBRARY DESTINATION lib
RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
endif()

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
