cmake_minimum_required(VERSION 3.10)
project(rtk_slam_backend)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters registration)

add_library(rtk_slam_core
  src/geo_converter.cpp
  src/lio_interpolator.cpp
  src/rtk_lever_arm_factor.cpp
  src/rtk_quality_gate.cpp
  src/global_initializer.cpp
  src/recapture_manager.cpp
  src/pose_graph_manager.cpp
  src/trajectory_exporter.cpp
)
target_include_directories(rtk_slam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
)
target_link_libraries(rtk_slam_core PUBLIC gtsam Geographic Eigen3::Eigen)

add_executable(rtk_slam_backend_node src/rtk_slam_backend_node.cpp)
target_include_directories(rtk_slam_backend_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(rtk_slam_backend_node rtk_slam_core ${PCL_LIBRARIES})
ament_target_dependencies(rtk_slam_backend_node
  rclcpp nav_msgs sensor_msgs geometry_msgs std_srvs tf2_ros pcl_conversions)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_backend_node test/test_backend_node.py TIMEOUT 60
    ENV ROS_DOMAIN_ID=101 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        PYTHONDONTWRITEBYTECODE=1)
  ament_add_gtest(test_core_math test/test_core_math.cpp)
  target_link_libraries(test_core_math rtk_slam_core)

  ament_add_gtest(test_init_and_recapture test/test_init_and_recapture.cpp)
  target_link_libraries(test_init_and_recapture rtk_slam_core)

  ament_add_gtest(test_pose_graph_and_export test/test_pose_graph_and_export.cpp)
  target_link_libraries(test_pose_graph_and_export rtk_slam_core)
  set_tests_properties(test_pose_graph_and_export PROPERTIES ENVIRONMENT "MALLOC_PERTURB_=181")
endif()

install(TARGETS rtk_slam_core rtk_slam_backend_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

ament_package()
