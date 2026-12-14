cmake_minimum_required(VERSION 3.8)
project(bxi_elf3_fast_io)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(communication REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(bxi_elf3_fast_io SHARED
  src/fast_io_bridge.cpp
)
target_compile_features(bxi_elf3_fast_io PUBLIC cxx_std_17)
target_include_directories(bxi_elf3_fast_io PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(bxi_elf3_fast_io
  rclcpp
  communication
  sensor_msgs
)

install(TARGETS bxi_elf3_fast_io
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_fast_io_state test/fast_io_state_test.cpp)
    target_compile_features(test_fast_io_state PRIVATE cxx_std_17)
    target_compile_definitions(test_fast_io_state PRIVATE USE_GTEST)
    target_include_directories(test_fast_io_state PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(bxi_elf3_fast_io)
ament_export_dependencies(rclcpp communication sensor_msgs)
ament_package()
