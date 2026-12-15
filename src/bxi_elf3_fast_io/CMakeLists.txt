cmake_minimum_required(VERSION 3.8)
project(bxi_elf3_fast_io LANGUAGES C CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(communication REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

set(BXI_RT_CORE_SOURCES
  src/bxi_mm_gripper.c
  src/rt_scheduler.cpp
  src/rt_inference.cpp
  src/rt_policy_kernels.cpp
  src/rt_sonic_policy.cpp
  src/pxrea_pico_reader.cpp
  src/rt_control_engine.cpp
  src/rt_c_api.cpp
)

add_library(bxi_elf3_fast_io SHARED
  src/fast_io_bridge.cpp
  ${BXI_RT_CORE_SOURCES}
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
target_link_libraries(bxi_elf3_fast_io
  Threads::Threads
  ${CMAKE_DL_LIBS}
  m
)

install(TARGETS bxi_elf3_fast_io
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

# Optional standalone zero-GIL C++ SONIC SMPL reference bridge node
# (built automatically when libzmq, nlohmann/json.hpp, and std_msgs are installed).
find_package(std_msgs QUIET)
find_library(BXI_ZMQ_LIBRARY zmq)
find_path(BXI_ZMQ_INCLUDE_DIR zmq.h)
find_path(BXI_NLOHMANN_JSON_INCLUDE_DIR nlohmann/json.hpp)
if(std_msgs_FOUND AND BXI_ZMQ_LIBRARY AND BXI_ZMQ_INCLUDE_DIR AND BXI_NLOHMANN_JSON_INCLUDE_DIR)
  add_executable(sonic_smpl_bridge_node
    src/sonic_smpl_bridge_node.cpp
  )
  target_compile_features(sonic_smpl_bridge_node PRIVATE cxx_std_17)
  target_include_directories(sonic_smpl_bridge_node PRIVATE
    ${BXI_ZMQ_INCLUDE_DIR}
    ${BXI_NLOHMANN_JSON_INCLUDE_DIR}
  )
  ament_target_dependencies(sonic_smpl_bridge_node
    rclcpp
    std_msgs
  )
  target_link_libraries(sonic_smpl_bridge_node
    ${BXI_ZMQ_LIBRARY}
    Threads::Threads
  )
  install(TARGETS sonic_smpl_bridge_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    add_library(bxi_test_fake_backends SHARED
      test/fake_backends_lib.cpp
    )
    target_compile_features(bxi_test_fake_backends PRIVATE cxx_std_17)

    ament_add_gtest(test_fast_io_state
      test/fast_io_state_test.cpp
    )
    add_dependencies(test_fast_io_state bxi_test_fake_backends)
    target_compile_features(test_fast_io_state PRIVATE cxx_std_17)
    target_compile_definitions(test_fast_io_state PRIVATE
      USE_GTEST
      FAKE_BACKEND_LIB_PATH="$<TARGET_FILE:bxi_test_fake_backends>"
    )
    target_include_directories(test_fast_io_state PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(test_fast_io_state
      bxi_elf3_fast_io
      Threads::Threads
      ${CMAKE_DL_LIBS}
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(bxi_elf3_fast_io)
ament_export_dependencies(rclcpp communication sensor_msgs)
ament_package()
