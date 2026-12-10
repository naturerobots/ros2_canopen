cmake_minimum_required(VERSION 3.16)
project(canopen_ros2_controllers)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  canopen_402_driver
  canopen_core
  canopen_interfaces
  canopen_proxy_driver
  controller_interface
  controller_manager
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  std_srvs
)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

set(THIS_PACKAGE_DEPENDENCY_TARGETS
  ${canopen_402_driver_TARGETS}
  ${canopen_core_TARGETS}
  ${canopen_interfaces_TARGETS}
  ${canopen_proxy_driver_TARGETS}
  controller_interface::controller_interface
  controller_manager::controller_manager
  hardware_interface::hardware_interface
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${rclcpp_lifecycle_TARGETS}
  realtime_tools::realtime_tools
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

add_library(
  ${PROJECT_NAME}
  SHARED
  src/canopen_proxy_controller.cpp
  src/cia402_device_controller.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_DEPENDENCY_TARGETS})

target_compile_definitions(${PROJECT_NAME} PRIVATE "CANOPEN_PROXY_CONTROLLER_BUILDING_DLL" "_USE_MATH_DEFINES")
# realtime_tools has no version header; used by include/canopen_ros2_controllers/compat.hpp
string(REGEX MATCH "^[0-9]+" CANOPEN_REALTIME_TOOLS_VERSION_MAJOR "${realtime_tools_VERSION}")
target_compile_definitions(${PROJECT_NAME} PUBLIC
  "CANOPEN_REALTIME_TOOLS_VERSION_MAJOR=${CANOPEN_REALTIME_TOOLS_VERSION_MAJOR}")
pluginlib_export_plugin_description_file(controller_interface canopen_ros2_controllers.xml)

install(
  TARGETS
    ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_ros REQUIRED)

  ament_add_ros_isolated_gmock(test_load_canopen_proxy_controller test/test_load_canopen_proxy_controller.cpp)
  target_include_directories(test_load_canopen_proxy_controller PRIVATE include)
  target_link_libraries(
    test_load_canopen_proxy_controller
    controller_manager::controller_manager
    hardware_interface::hardware_interface
    ${canopen_interfaces_TARGETS}
  )

  ament_add_ros_isolated_gmock(test_load_cia402_device_controller test/test_load_cia402_device_controller.cpp)
  target_include_directories(test_load_cia402_device_controller PRIVATE include)
  target_link_libraries(
    test_load_cia402_device_controller
    controller_manager::controller_manager
    hardware_interface::hardware_interface
    ${canopen_interfaces_TARGETS}
  )

  ament_add_ros_isolated_gmock(test_load_cia402_robot_controller test/test_load_cia402_robot_controller.cpp)
  target_include_directories(test_load_cia402_robot_controller PRIVATE include)
  target_link_libraries(
    test_load_cia402_robot_controller
    controller_manager::controller_manager
    hardware_interface::hardware_interface
    ${canopen_interfaces_TARGETS}
  )

  ament_add_ros_isolated_gmock(test_canopen_proxy_controller test/test_canopen_proxy_controller.cpp)
  target_include_directories(test_canopen_proxy_controller PRIVATE include)
  target_link_libraries(test_canopen_proxy_controller ${PROJECT_NAME})
  target_link_libraries(
    test_canopen_proxy_controller
    controller_interface::controller_interface
    hardware_interface::hardware_interface
    ${canopen_interfaces_TARGETS}
  )
endif()

ament_export_include_directories(
  include
)
ament_export_targets(
  export_${PROJECT_NAME} HAS_LIBRARY_TARGET
)
ament_export_dependencies(
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_package()
