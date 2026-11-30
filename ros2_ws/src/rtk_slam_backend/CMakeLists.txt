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
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)

add_library(rtk_slam_core
  src/geo_converter.cpp
  src/lio_interpolator.cpp
  src/rtk_lever_arm_factor.cpp
  src/rtk_quality_gate.cpp
  src/global_initializer.cpp
  src/recapture_manager.cpp
)
target_include_directories(rtk_slam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
)
target_link_libraries(rtk_slam_core PUBLIC gtsam Geographic Eigen3::Eigen)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core_math test/test_core_math.cpp)
  target_link_libraries(test_core_math rtk_slam_core)

  ament_add_gtest(test_init_and_recapture test/test_init_and_recapture.cpp)
  target_link_libraries(test_init_and_recapture rtk_slam_core)
endif()

install(TARGETS rtk_slam_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_package()
