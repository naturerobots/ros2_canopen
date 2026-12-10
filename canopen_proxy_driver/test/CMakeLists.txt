ament_add_ros_isolated_gtest(test_node_interface
test_node_interface.cpp
)
target_link_libraries(test_node_interface
  ${dependency_targets}
)
target_include_directories(test_node_interface PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_node_interface
  node_canopen_proxy_driver
)




ament_add_ros_isolated_gtest(test_driver_component
test_driver_component.cpp
)
target_link_libraries(test_driver_component
  ${dependency_targets}
)
target_include_directories(test_driver_component PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)


file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/master.dcf DESTINATION ${CMAKE_CURRENT_BINARY_DIR})
