cmake_minimum_required(VERSION 3.5)
project(urg_node)

find_package(ament_cmake REQUIRED)

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(Boost REQUIRED)
find_package(locus_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(urg_node_msgs REQUIRED)

find_package(diagnostic_updater REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(laser_proc REQUIRED)
find_package(urg_c REQUIRED)

generate_parameter_library(urg_node_parameters params/urg_node.yaml)

# Low-level UAM protocol workers and TCP transport. Also used by the URG
# driver, which reuses the AR00 worker for its detailed status query.
add_library(uam_workers SHARED
  src/uam/workers/sensing_data/ar00_worker.cpp
  src/uam/workers/sensing_data/ar01_worker.cpp
  src/uam/workers/sensing_data/ar06_worker.cpp
  src/uam/workers/vr00_worker.cpp
  src/uam/workers/xr00_worker.cpp
  src/uam/workers/id00_worker.cpp
  src/uam/workers/uam_command_worker.cpp
  src/uam/io/tcp_client.cpp
)
target_include_directories(uam_workers
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(uam_workers PUBLIC Boost::headers ${locus_cpp_TARGETS} rclcpp::rclcpp)

add_library(urg_node_driver SHARED
  src/urg_c_wrapper.cpp
  src/urg_node_driver.cpp
)
target_include_directories(urg_node_driver
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(urg_node_driver SYSTEM PUBLIC ${laser_proc_INCLUDE_DIRS} ${urg_c_INCLUDE_DIRS})
target_link_libraries(urg_node_driver PUBLIC
  Boost::headers
  diagnostic_updater::diagnostic_updater
  ${laser_proc_LIBRARIES}
  ${locus_cpp_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${urg_c_LIBRARIES}
  ${urg_node_msgs_TARGETS}
  PRIVATE rclcpp_components::component
)
target_link_libraries(urg_node_driver PUBLIC uam_workers PRIVATE urg_node_parameters)
rclcpp_components_register_node(urg_node_driver
  PLUGIN "urg_node::UrgNode"
  EXECUTABLE urg_node)

add_executable(getID src/getID.cpp)
target_link_libraries(getID urg_node_driver)

install(TARGETS urg_node_driver getID
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/urg_node include/uam
  DESTINATION include
)

install(PROGRAMS scripts/set_urg_ip.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY urdf meshes
  DESTINATION share/${PROJECT_NAME}
)

find_package(visualization_msgs REQUIRED)
# uam_get_configuration_id's command-line parsing and JSON output needs
# these; they are not needed by the rest of the UAM driver.
find_package(Boost REQUIRED COMPONENTS program_options filesystem)
find_package(json_transport REQUIRED)

generate_parameter_library(uam_driver_parameters params/uam_driver.yaml)
generate_parameter_library(uam_status_aggregator_parameters params/uam_status_aggregator.yaml)

add_library(uam_driver SHARED src/uam/uam_driver.cpp)
target_link_libraries(uam_driver PUBLIC uam_workers)
target_link_libraries(uam_driver PUBLIC ${locus_cpp_TARGETS} ${sensor_msgs_TARGETS} ${urg_node_msgs_TARGETS})

add_library(uam_driver_ros SHARED
  src/uam/uam_driver_ros.cpp
  src/uam/uam_driver_ros_params.cpp
)
target_link_libraries(uam_driver_ros PUBLIC uam_driver PRIVATE uam_driver_parameters)
target_link_libraries(uam_driver_ros PUBLIC
  ${locus_cpp_TARGETS}
  rclcpp::rclcpp
  ${std_srvs_TARGETS}
  ${visualization_msgs_TARGETS}
  PRIVATE rclcpp_components::component
)
rclcpp_components_register_node(uam_driver_ros
  PLUGIN "uam::UamROS"
  EXECUTABLE uam_driver_ros_node
  EXECUTOR MultiThreadedExecutor)
# A MultiThreadedExecutor (not the default SingleThreadedExecutor) is
# required here: UamROS::lidarHardReset() blocks a timer callback while
# waiting for a service response, and that response is only delivered if
# another executor thread is free to process it concurrently (via the
# node's dedicated reentrant callback group).

add_executable(uam_get_configuration_id src/uam/uam_get_safety_configuration_id.cpp)
target_include_directories(uam_get_configuration_id SYSTEM PRIVATE ${json_transport_INCLUDE_DIRS})
target_link_libraries(uam_get_configuration_id
  uam_driver
  Boost::program_options
  Boost::filesystem
  ${json_transport_LIBRARIES}
)

add_executable(uam_status_aggregator_node src/uam/uam_status_aggregator_node.cpp)
target_link_libraries(uam_status_aggregator_node PRIVATE
  ${locus_cpp_TARGETS}
  rclcpp::rclcpp
  ${urg_node_msgs_TARGETS}
  uam_status_aggregator_parameters
)

install(TARGETS
    uam_workers
    uam_driver
    uam_driver_ros
    uam_get_configuration_id
    uam_status_aggregator_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(locus_cmake REQUIRED)
  locus_lint()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_urg_node_parameters test/test_urg_node_parameters.cpp)
  target_link_libraries(test_urg_node_parameters urg_node_parameters)

  ament_add_gtest(test_uam_parameters test/test_uam_parameters.cpp)
  target_link_libraries(test_uam_parameters
    uam_driver_ros
    uam_driver_parameters
    uam_status_aggregator_parameters
  )
endif()

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
ament_export_dependencies(
  Boost
  generate_parameter_library
  locus_cpp
  rclcpp
  rclcpp_components
  sensor_msgs
  std_srvs
  urg_node_msgs
)
ament_export_include_directories(include)

ament_export_dependencies(
  diagnostic_updater
  laser_proc
  urg_c
)
ament_export_libraries(urg_node_driver)

ament_export_dependencies(visualization_msgs)
ament_export_libraries(uam_workers uam_driver uam_driver_ros)

ament_package()
