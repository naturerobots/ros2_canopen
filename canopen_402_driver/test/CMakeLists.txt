ament_add_ros_isolated_gtest(test_driver_component
test_driver_component.cpp
)
target_link_libraries(test_driver_component
  ${dependency_targets}
)
target_include_directories(test_driver_component PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
