cmake_minimum_required(VERSION 3.12)
project(bxi_fast_io LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  if(CMAKE_BUILD_TYPE MATCHES "^(Release|RelWithDebInfo)$")
    add_compile_options(-O3)
    string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" BXI_FAST_IO_ARCH)
    if(BXI_FAST_IO_ARCH MATCHES "^(aarch64|arm64)$")
      include(CheckCXXCompilerFlag)
      check_cxx_compiler_flag("-mcpu=cortex-a76" BXI_HAS_MCPU_CORTEX_A76)
      if(BXI_HAS_MCPU_CORTEX_A76)
        add_compile_options(-mcpu=cortex-a76)
      endif()
    endif()
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(communication REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)

add_library(bxi_fast_io SHARED
  src/fast_io/fast_io_bridge.cpp
  src/rt_engine/rt_scheduler.cpp
  src/rt_engine/rt_inference.cpp
  src/rt_engine/rt_policy_kernels.cpp
  src/rt_engine/rt_control_engine.cpp
)
target_compile_features(bxi_fast_io PUBLIC cxx_std_17)
target_include_directories(bxi_fast_io PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(bxi_fast_io
  rclcpp
  communication
  sensor_msgs
)
target_link_libraries(bxi_fast_io
  Threads::Threads
  ${CMAKE_DL_LIBS}
  m
)

install(TARGETS bxi_fast_io
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# Register PYTHONPATH environment hook and obtain ROS 2 Python site/dist-packages dir.
_ament_cmake_python_register_environment_hook()

pybind11_add_module(bxi_rt_native MODULE NO_EXTRAS
  src/bindings/py_module.cpp
)
target_compile_features(bxi_rt_native PRIVATE cxx_std_17)
target_link_libraries(bxi_rt_native PRIVATE
  bxi_fast_io
)
set_target_properties(bxi_rt_native PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  INSTALL_RPATH "$ORIGIN/../../../../lib;$ORIGIN/../../../lib"
  BUILD_WITH_INSTALL_RPATH FALSE
)
install(TARGETS bxi_rt_native
  LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}"
)

ament_export_include_directories(include)
ament_export_libraries(bxi_fast_io)
ament_export_dependencies(rclcpp communication sensor_msgs)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_joint_effort test/test_joint_effort.cpp)
  target_compile_features(test_joint_effort PRIVATE cxx_std_17)
  target_include_directories(test_joint_effort PRIVATE include)
  add_test(NAME test_joint_effort COMMAND test_joint_effort)
  add_executable(test_plan_sync test/test_plan_sync.cpp)
  target_link_libraries(test_plan_sync PRIVATE bxi_fast_io)
  add_test(NAME test_plan_sync COMMAND test_plan_sync)
  add_executable(test_safety_timeouts test/test_safety_timeouts.cpp)
  target_link_libraries(test_safety_timeouts PRIVATE bxi_fast_io)
  add_test(NAME test_safety_timeouts COMMAND test_safety_timeouts)
endif()

ament_package()
