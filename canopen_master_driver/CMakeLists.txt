cmake_minimum_required(VERSION 3.16)
project(canopen_master_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wpedantic -Wextra -Wno-unused-parameter)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(canopen_core REQUIRED)
find_package(canopen_interfaces REQUIRED)
find_package(lely_core_libraries REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

set(dependencies
  canopen_core
  canopen_interfaces
  lely_core_libraries
  rclcpp
  rclcpp_components
  rclcpp_lifecycle
)

set(dependency_targets
  ${canopen_core_TARGETS}
  ${canopen_interfaces_TARGETS}
  ${lely_core_libraries_TARGETS}
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${rclcpp_lifecycle_TARGETS}
)

add_library(lely_master_bridge
  src/lely_master_bridge.cpp
)
add_library(${PROJECT_NAME}::lely_master_bridge ALIAS lely_master_bridge)
target_compile_features(lely_master_bridge PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(lely_master_bridge PUBLIC -Wl,--no-undefined)
target_include_directories(lely_master_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(lely_master_bridge PUBLIC
  ${dependency_targets}
)


add_library(node_canopen_basic_master
  src/node_interfaces/node_canopen_basic_master.cpp
)
add_library(${PROJECT_NAME}::node_canopen_basic_master ALIAS node_canopen_basic_master)
target_compile_features(node_canopen_basic_master PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(node_canopen_basic_master PUBLIC -Wl,--no-undefined)
target_include_directories(node_canopen_basic_master PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(node_canopen_basic_master PUBLIC
  lely_master_bridge
)

target_link_libraries(node_canopen_basic_master PUBLIC
  ${dependency_targets}
)



add_library(lifecycle_master_driver
  src/lifecycle_master_driver.cpp
)
add_library(${PROJECT_NAME}::lifecycle_master_driver ALIAS lifecycle_master_driver)
target_compile_features(lifecycle_master_driver PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(lifecycle_master_driver PUBLIC -Wl,--no-undefined)
target_include_directories(lifecycle_master_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(lifecycle_master_driver PUBLIC
  node_canopen_basic_master
  lely_master_bridge
)

target_link_libraries(lifecycle_master_driver PUBLIC
  ${dependency_targets}
)
# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(lifecycle_master_driver PRIVATE "CANOPEN_MASTER_DRIVER_BUILDING_LIBRARY")

rclcpp_components_register_nodes(lifecycle_master_driver "ros2_canopen::LifecycleMasterDriver")
set(node_plugins "${node_plugins}ros2_canopen::LifecycleMasterDriver;$<TARGET_FILE:lifecycle_master_driver >\n")




add_library(master_driver
  src/master_driver.cpp
)
add_library(${PROJECT_NAME}::master_driver ALIAS master_driver)
target_compile_features(master_driver PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(master_driver PUBLIC -Wl,--no-undefined)
target_include_directories(master_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(master_driver PUBLIC
  node_canopen_basic_master
  lely_master_bridge
)

target_link_libraries(master_driver PUBLIC
  ${dependency_targets}
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(master_driver PRIVATE "CANOPEN_MASTER_DRIVER_BUILDING_LIBRARY")

rclcpp_components_register_nodes(master_driver "ros2_canopen::MasterDriver")
set(node_plugins "${node_plugins}ros2_canopen::MasterDriver;$<TARGET_FILE:master_driver >\n")

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS lifecycle_master_driver master_driver node_canopen_basic_master lely_master_bridge
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  add_subdirectory(test)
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
