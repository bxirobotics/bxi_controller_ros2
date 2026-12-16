cmake_minimum_required(VERSION 3.12)
project(bxi_elf3_fast_io LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(communication REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)

add_library(bxi_elf3_fast_io SHARED
  src/fast_io/fast_io_bridge.cpp
  src/rt_engine/rt_scheduler.cpp
  src/rt_engine/rt_inference.cpp
  src/rt_engine/rt_policy_kernels.cpp
  src/rt_engine/rt_control_engine.cpp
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
  bxi_elf3_fast_io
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
ament_export_libraries(bxi_elf3_fast_io)
ament_export_dependencies(rclcpp communication sensor_msgs)
ament_package()
