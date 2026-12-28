cmake_minimum_required(VERSION 3.14)
project(bxi_depth_camera VERSION 0.1.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ROS 2 Humble is built against the Ubuntu C++ ABI. An activated Conda
# environment otherwise becomes an implicit CMake prefix and can inject its
# incompatible fmt/TBB libraries into the link graph.
if(DEFINED ENV{CONDA_PREFIX} AND IS_DIRECTORY "$ENV{CONDA_PREFIX}")
  list(APPEND CMAKE_IGNORE_PATH
    "$ENV{CONDA_PREFIX}/bin"
    "$ENV{CONDA_PREFIX}/include"
    "$ENV{CONDA_PREFIX}/lib"
    "$ENV{CONDA_PREFIX}/lib/cmake"
    "$ENV{CONDA_PREFIX}/lib/cmake/fmt"
    "$ENV{CONDA_PREFIX}/lib/cmake/TBB"
  )
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)

option(BXI_DEPTH_CAMERA_USE_REALSENSE2_CAMERA_MSGS
  "Use optional realsense2_camera_msgs/msg/RGBD when the package is available"
  ON)
if(BXI_DEPTH_CAMERA_USE_REALSENSE2_CAMERA_MSGS)
  find_package(realsense2_camera_msgs QUIET)
endif()

option(BXI_DEPTH_CAMERA_USE_SYSTEM_REALSENSE
  "Prefer system/ROS librealsense2 (kernel V4L2 backend) over bundled vendor library"
  ON)
option(BXI_DEPTH_CAMERA_ALLOW_RSUSB_FALLBACK
  "Allow falling back to a FORCE_RSUSB_BACKEND=ON vendor librealsense2 on aarch64 (NOT recommended)"
  OFF)
set(BXI_USING_SYSTEM_REALSENSE FALSE)
if(BXI_DEPTH_CAMERA_USE_SYSTEM_REALSENSE)
  find_package(realsense2 QUIET)
  if(realsense2_FOUND AND TARGET realsense2::realsense2)
    set(BXI_USING_SYSTEM_REALSENSE TRUE)
    message(STATUS "bxi_depth_camera: using system librealsense2 ${realsense2_VERSION} (V4L2 kernel backend)")
  endif()
endif()

include(CheckCXXCompilerFlag)
set(BXI_DEPTH_OPT_FLAGS -O3)
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" BXI_SYSTEM_PROCESSOR)
if(BXI_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
  set(BXI_VENDOR_PLATFORM "linux-x86_64")
elseif(BXI_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(BXI_VENDOR_PLATFORM "linux-aarch64")
  check_cxx_compiler_flag("-mcpu=cortex-a76" BXI_DEPTH_HAS_CORTEX_A76)
  if(BXI_DEPTH_HAS_CORTEX_A76)
    list(APPEND BXI_DEPTH_OPT_FLAGS -mcpu=cortex-a76)
  endif()
else()
  message(FATAL_ERROR
    "bxi_depth_camera has no SDK bundle for CMAKE_SYSTEM_PROCESSOR="
    "${CMAKE_SYSTEM_PROCESSOR}. Supported platforms: x86_64 and aarch64.")
endif()

set(BXI_VENDOR_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/vendor/cpp/${BXI_VENDOR_PLATFORM}")
set(BXI_ORBBEC_ROOT "${BXI_VENDOR_ROOT}/orbbec_sdk_v2")
set(BXI_REALSENSE_ROOT "${BXI_VENDOR_ROOT}/realsense2")
set(BXI_ORBBEC_LIBRARY
  "${BXI_ORBBEC_ROOT}/lib/libOrbbecSDK.so.2.9.3")
set(BXI_REALSENSE_LIBRARY
  "${BXI_REALSENSE_ROOT}/lib/librealsense2.so.2.57.7")

set(BXI_REQUIRED_VENDOR_FILES
  "${BXI_ORBBEC_ROOT}/include/libobsensor/ObSensor.hpp"
  "${BXI_ORBBEC_LIBRARY}"
  "${BXI_ORBBEC_ROOT}/lib/OrbbecSDKConfig.xml"
)
if(NOT BXI_USING_SYSTEM_REALSENSE)
  set(BXI_VENDOR_MANIFEST "${BXI_VENDOR_ROOT}/MANIFEST.md")
  set(BXI_VENDOR_IS_RSUSB FALSE)
  if(EXISTS "${BXI_VENDOR_MANIFEST}")
    file(READ "${BXI_VENDOR_MANIFEST}" BXI_VENDOR_MANIFEST_CONTENT)
    if(BXI_VENDOR_MANIFEST_CONTENT MATCHES "FORCE_RSUSB_BACKEND=ON")
      set(BXI_VENDOR_IS_RSUSB TRUE)
    endif()
  endif()
  if(BXI_VENDOR_PLATFORM STREQUAL "linux-aarch64"
     AND BXI_VENDOR_IS_RSUSB
     AND NOT BXI_DEPTH_CAMERA_ALLOW_RSUSB_FALLBACK)
    message(FATAL_ERROR
      "Refusing to fall back to FORCE_RSUSB_BACKEND=ON vendor librealsense2 on aarch64: "
      "userspace libusb/usbfs detaches kernel uvcvideo and causes high CPU, USBDEVFS_CLEAR_HALT, "
      "and multi-camera contention. Install ros-humble-librealsense2 (kernel V4L2 backend) or "
      "rebuild vendor/cpp/linux-aarch64 with tools/build_sdk_bundle.sh (FORCE_RSUSB_BACKEND=OFF). "
      "Pass -DBXI_DEPTH_CAMERA_ALLOW_RSUSB_FALLBACK=ON only if you explicitly want RSUSB.")
  endif()
  list(APPEND BXI_REQUIRED_VENDOR_FILES
    "${BXI_REALSENSE_ROOT}/include/librealsense2/rs.hpp"
    "${BXI_REALSENSE_LIBRARY}"
  )
endif()
foreach(BXI_REQUIRED_FILE IN LISTS BXI_REQUIRED_VENDOR_FILES)
  if(NOT EXISTS "${BXI_REQUIRED_FILE}")
    message(FATAL_ERROR
      "Incomplete ${BXI_VENDOR_PLATFORM} camera SDK bundle: missing "
      "${BXI_REQUIRED_FILE}. Generate it with tools/build_sdk_bundle.sh on "
      "the target architecture and copy the resulting directory into "
      "vendor/cpp/.")
  endif()
endforeach()

add_library(bxi_vendor_orbbec SHARED IMPORTED GLOBAL)
set_target_properties(bxi_vendor_orbbec PROPERTIES
  IMPORTED_LOCATION "${BXI_ORBBEC_LIBRARY}"
  IMPORTED_SONAME "libOrbbecSDK.so.2"
  INTERFACE_INCLUDE_DIRECTORIES "${BXI_ORBBEC_ROOT}/include"
)
add_library(ob::OrbbecSDK ALIAS bxi_vendor_orbbec)

if(NOT BXI_USING_SYSTEM_REALSENSE)
  add_library(bxi_vendor_realsense SHARED IMPORTED GLOBAL)
  set_target_properties(bxi_vendor_realsense PROPERTIES
    IMPORTED_LOCATION "${BXI_REALSENSE_LIBRARY}"
    IMPORTED_SONAME "librealsense2.so.2.57"
    INTERFACE_INCLUDE_DIRECTORIES "${BXI_REALSENSE_ROOT}/include"
  )
  add_library(realsense2::realsense2 ALIAS bxi_vendor_realsense)
  set(BXI_BUILD_RPATH "${BXI_ORBBEC_ROOT}/lib;${BXI_REALSENSE_ROOT}/lib")
else()
  set(BXI_BUILD_RPATH "${BXI_ORBBEC_ROOT}/lib")
endif()

add_library(bxi_depth_camera_core SHARED
  src/common.cpp
  src/manager.cpp
  src/orbbec_camera.cpp
  src/realsense_camera.cpp
)
target_include_directories(bxi_depth_camera_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(bxi_depth_camera_core
  ob::OrbbecSDK
  realsense2::realsense2
  ${OpenCV_LIBRARIES}
)
target_include_directories(bxi_depth_camera_core SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(bxi_depth_camera_core
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
)
if(realsense2_camera_msgs_FOUND)
  ament_target_dependencies(bxi_depth_camera_core realsense2_camera_msgs)
  target_compile_definitions(bxi_depth_camera_core PUBLIC
    BXI_DEPTH_CAMERA_HAS_RGBD_MSG=1)
else()
  target_compile_definitions(bxi_depth_camera_core PUBLIC
    BXI_DEPTH_CAMERA_HAS_RGBD_MSG=0)
endif()
target_compile_options(bxi_depth_camera_core PRIVATE -Wall -Wextra -Wpedantic ${BXI_DEPTH_OPT_FLAGS})
set_target_properties(bxi_depth_camera_core PROPERTIES
  BUILD_RPATH "${BXI_BUILD_RPATH}"
  INSTALL_RPATH "$ORIGIN"
)

add_executable(cameras src/main.cpp)
target_compile_options(cameras PRIVATE -Wall -Wextra -Wpedantic ${BXI_DEPTH_OPT_FLAGS})
target_link_libraries(cameras bxi_depth_camera_core)
set_target_properties(cameras PROPERTIES INSTALL_RPATH "$ORIGIN/..")

# Compile src/inspect.cpp once and dispatch behavior via argv[0] / --tool-mode.
add_executable(cameras-inspect src/inspect.cpp)
target_link_libraries(cameras-inspect
  ob::OrbbecSDK
  realsense2::realsense2
)
target_compile_definitions(cameras-inspect PRIVATE
  BXI_DEPTH_CAMERA_TOOL_MODE=0
)
target_compile_options(cameras-inspect PRIVATE -Wall -Wextra -Wpedantic ${BXI_DEPTH_OPT_FLAGS})
set_target_properties(cameras-inspect PROPERTIES
  BUILD_RPATH "${BXI_BUILD_RPATH}"
  INSTALL_RPATH "$ORIGIN/.."
)
add_custom_command(TARGET cameras-inspect POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E create_symlink
    "$<TARGET_FILE_NAME:cameras-inspect>"
    "$<TARGET_FILE_DIR:cameras-inspect>/cameras-validate"
  COMMAND ${CMAKE_COMMAND} -E create_symlink
    "$<TARGET_FILE_NAME:cameras-inspect>"
    "$<TARGET_FILE_DIR:cameras-inspect>/cameras-fps-test"
  VERBATIM
)

install(
  TARGETS bxi_depth_camera_core cameras cameras-inspect
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)
install(CODE "
  set(_bxi_cam_bin_dir \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}\")
  file(MAKE_DIRECTORY \"\${_bxi_cam_bin_dir}\")
  execute_process(
    COMMAND \"${CMAKE_COMMAND}\" -E create_symlink
      \"cameras-inspect\" \"\${_bxi_cam_bin_dir}/cameras-validate\"
  )
  execute_process(
    COMMAND \"${CMAKE_COMMAND}\" -E create_symlink
      \"cameras-inspect\" \"\${_bxi_cam_bin_dir}/cameras-fps-test\"
  )
")
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES launch/cameras.launch.py DESTINATION share/${PROJECT_NAME}/launch)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS tools/install_udev_rules.sh
  DESTINATION lib/${PROJECT_NAME}
  RENAME install-udev-rules
)
install(
  DIRECTORY "${BXI_ORBBEC_ROOT}/lib/"
  DESTINATION lib
  USE_SOURCE_PERMISSIONS
  PATTERN "enhanced_depth_filter" EXCLUDE
)
if(NOT BXI_USING_SYSTEM_REALSENSE)
  install(
    DIRECTORY "${BXI_REALSENSE_ROOT}/lib/"
    DESTINATION lib
    USE_SOURCE_PERMISSIONS
  )
endif()
# Rebuild vendor SONAME symlinks during install so builds from Windows/non-symlink
# git checkouts never ship plain-text stub files in place of ELF symlinks.
install(CODE "
  set(_bxi_lib_dir \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib\")
  if(EXISTS \"\${_bxi_lib_dir}/libOrbbecSDK.so.2.9.3\")
    file(REMOVE \"\${_bxi_lib_dir}/libOrbbecSDK.so.2\" \"\${_bxi_lib_dir}/libOrbbecSDK.so\")
    execute_process(COMMAND \"${CMAKE_COMMAND}\" -E create_symlink \"libOrbbecSDK.so.2.9.3\" \"\${_bxi_lib_dir}/libOrbbecSDK.so.2\")
    execute_process(COMMAND \"${CMAKE_COMMAND}\" -E create_symlink \"libOrbbecSDK.so.2\" \"\${_bxi_lib_dir}/libOrbbecSDK.so\")
  endif()
  if(EXISTS \"\${_bxi_lib_dir}/extensions/depthengine/libdepthengine.so.2.0\")
    file(REMOVE \"\${_bxi_lib_dir}/extensions/depthengine/libdepthengine.so\")
    execute_process(COMMAND \"${CMAKE_COMMAND}\" -E create_symlink \"libdepthengine.so.2.0\" \"\${_bxi_lib_dir}/extensions/depthengine/libdepthengine.so\")
  endif()
  if(EXISTS \"\${_bxi_lib_dir}/librealsense2.so.2.57.7\")
    file(REMOVE \"\${_bxi_lib_dir}/librealsense2.so.2.57\" \"\${_bxi_lib_dir}/librealsense2.so\")
    execute_process(COMMAND \"${CMAKE_COMMAND}\" -E create_symlink \"librealsense2.so.2.57.7\" \"\${_bxi_lib_dir}/librealsense2.so.2.57\")
    execute_process(COMMAND \"${CMAKE_COMMAND}\" -E create_symlink \"librealsense2.so.2.57\" \"\${_bxi_lib_dir}/librealsense2.so\")
  endif()
")
install(
  DIRECTORY "${BXI_ORBBEC_ROOT}/shared/"
  DESTINATION share/${PROJECT_NAME}/vendor/orbbec_sdk_v2
  USE_SOURCE_PERMISSIONS
)
install(
  DIRECTORY "${BXI_REALSENSE_ROOT}/shared/"
  DESTINATION share/${PROJECT_NAME}/vendor/realsense2
  USE_SOURCE_PERMISSIONS
)
install(
  DIRECTORY "${BXI_ORBBEC_ROOT}/licenses/"
  DESTINATION share/${PROJECT_NAME}/vendor/licenses/orbbec_sdk_v2
)
install(
  DIRECTORY "${BXI_REALSENSE_ROOT}/licenses/"
  DESTINATION share/${PROJECT_NAME}/vendor/licenses/realsense2
)
install(
  FILES "${BXI_VENDOR_ROOT}/MANIFEST.md"
  DESTINATION share/${PROJECT_NAME}/vendor
)

ament_export_dependencies(
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
)
if(realsense2_camera_msgs_FOUND)
  ament_export_dependencies(realsense2_camera_msgs)
endif()

ament_package()
