ament_add_ros_isolated_gmock(test_node_canopen_driver
    test_node_canopen_driver.cpp
)
target_link_libraries(test_node_canopen_driver
  ${dependency_targets}
)
target_include_directories(test_node_canopen_driver PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_node_canopen_driver
    node_canopen_driver
)

ament_add_ros_isolated_gmock(test_node_canopen_master
  test_node_canopen_master.cpp
)
target_link_libraries(test_node_canopen_master
  ${dependency_targets}
)
target_include_directories(test_node_canopen_master PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_node_canopen_master
    node_canopen_master
)

# Temporary fixing ci build stability
if(DEVICE_CONTAINER_TESTING)
ament_add_ros_isolated_gmock(test_device_container
  test_device_container.cpp
)
target_link_libraries(test_device_container
  ${dependency_targets}
)
target_include_directories(test_device_container PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_device_container
    node_canopen_master
    node_canopen_driver
    device_container
)
endif()
file(COPY bus_configs DESTINATION ${CMAKE_CURRENT_BINARY_DIR})

ament_add_ros_isolated_gmock(test_canopen_driver
test_canopen_driver.cpp
)
target_link_libraries(test_canopen_driver
  ${dependency_targets}
)
target_include_directories(test_canopen_driver PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_canopen_driver
    node_canopen_driver
)

ament_add_ros_isolated_gmock(test_lifecycle_canopen_driver
test_lifecycle_canopen_driver.cpp
)
target_link_libraries(test_lifecycle_canopen_driver
  ${dependency_targets}
)
target_include_directories(test_lifecycle_canopen_driver PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_lifecycle_canopen_driver
    node_canopen_driver
)

ament_add_ros_isolated_gmock(test_canopen_master
test_canopen_master.cpp
)
target_link_libraries(test_canopen_master
  ${dependency_targets}
)
target_include_directories(test_canopen_master PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_canopen_master
    node_canopen_master
)

ament_add_ros_isolated_gmock(test_lifecycle_canopen_master
test_lifecycle_canopen_master.cpp
)
target_link_libraries(test_lifecycle_canopen_master
  ${dependency_targets}
)
target_include_directories(test_lifecycle_canopen_master PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_lifecycle_canopen_master
    node_canopen_master
)

ament_add_ros_isolated_gmock(test_lifecycle_manager
test_lifecycle_manager.cpp
)
target_link_libraries(test_lifecycle_manager
  ${dependency_targets}
)
target_include_directories(test_lifecycle_manager PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_lifecycle_manager
  device_container
)

ament_add_gmock(test_errors
test_errors.cpp
)
target_link_libraries(test_errors
  ${dependency_targets}
)
target_include_directories(test_errors PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_errors
  device_container
  node_canopen_master
  node_canopen_driver
)
