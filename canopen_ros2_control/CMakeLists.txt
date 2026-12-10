cmake_minimum_required(VERSION 3.16)
project(canopen_ros2_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    # add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  canopen_402_driver
  canopen_core
  canopen_proxy_driver
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_srvs
)

find_package(ros2_control_test_assets)
find_package(ament_cmake_gmock REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/AdjustPositionOffset.srv"
  "srv/HomeJoint.srv"
)

set(THIS_PACKAGE_DEPENDENCY_TARGETS
  ${canopen_402_driver_TARGETS}
  ${canopen_core_TARGETS}
  ${canopen_proxy_driver_TARGETS}
  hardware_interface::hardware_interface
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${rclcpp_lifecycle_TARGETS}
  ${std_srvs_TARGETS}
)

# The library target can't be called ${PROJECT_NAME}, that name is taken by
# rosidl_generate_interfaces. OUTPUT_NAME keeps the file name libcanopen_ros2_control.so
# that canopen_ros2_control.xml refers to.
add_library(
  ${PROJECT_NAME}_lib
  SHARED
  src/canopen_system.cpp
  src/cia402_system.cpp
  src/motor_manager.cpp
  src/robot_system.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME}_lib ALIAS ${PROJECT_NAME}_lib)

set_target_properties(${PROJECT_NAME}_lib PROPERTIES OUTPUT_NAME ${PROJECT_NAME})

target_compile_features(${PROJECT_NAME}_lib PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_options(${PROJECT_NAME}_lib PUBLIC -fPIC -Wl,--no-undefined)

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(${PROJECT_NAME}_lib PUBLIC
  ${THIS_PACKAGE_DEPENDENCY_TARGETS}
  "${cpp_typesupport_target}"
)

# prevent pluginlib from using boost
target_compile_definitions(${PROJECT_NAME}_lib PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

pluginlib_export_plugin_description_file(hardware_interface canopen_ros2_control.xml)

install(
  TARGETS
  ${PROJECT_NAME}_lib
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  #find_package(ament_cmake_gmock REQUIRED)
  #find_package(ros2_control_test_assets REQUIRED)

  #ament_add_gmock(test_canopen_system test/test_canopen_system.cpp)
  #target_include_directories(test_canopen_system PRIVATE include)
  #ament_target_dependencies(
    #test_canopen_system ${THIS_PACKAGE_INCLUDE_DEPENDS} ros2_control_test_assets)
endif()

ament_export_include_directories(
  include
)
ament_export_targets(
  export_${PROJECT_NAME} HAS_LIBRARY_TARGET
)
ament_export_dependencies(
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
  rosidl_default_runtime
)

ament_package()
