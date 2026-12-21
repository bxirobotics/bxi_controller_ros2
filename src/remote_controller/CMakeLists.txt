cmake_minimum_required(VERSION 3.5)
project(remote_controller)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(CheckCXXCompilerFlag)
set(REMOTE_CTRL_OPT_FLAGS -O3)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  check_cxx_compiler_flag("-mcpu=cortex-a76" REMOTE_CTRL_HAS_CORTEX_A76)
  if(REMOTE_CTRL_HAS_CORTEX_A76)
    list(APPEND REMOTE_CTRL_OPT_FLAGS -mcpu=cortex-a76)
  endif()
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic ${REMOTE_CTRL_OPT_FLAGS})
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(communication REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_core
  src/config.cpp
  src/drivers/driver_registry.cpp
  src/drivers/crsf_input_driver.cpp
  src/drivers/input_driver_base.cpp
  src/drivers/joystick_input_driver.cpp
  src/drivers/keyboard_input_driver.cpp
  src/input_device_manager.cpp
  src/input_mapper.cpp
  src/motion_commands_adapter.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_core communication)
target_link_libraries(${PROJECT_NAME}_core yaml-cpp)

add_executable(${PROJECT_NAME}
  src/main.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME} rclcpp std_srvs communication)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}
        EXPORT ${PROJECT_NAME}_targets
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
        DESTINATION include)

install(DIRECTORY launch
         DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config
         DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/stop_robot.sh
        DESTINATION share/${PROJECT_NAME}/scripts)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_targets(${PROJECT_NAME}_targets)
ament_export_dependencies(communication yaml-cpp)

ament_package()
