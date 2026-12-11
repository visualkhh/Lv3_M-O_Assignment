################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
project(p3_capture_hardware)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(dynamixel_sdk REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# opencr.cpp is NOT copied: it must be the target machine's own file (Pi: right-wheel sign fix, SHA 850187eb...).
set(P3_OPENCR_CPP "" CACHE FILEPATH "path to the target's existing turtlebot3_manipulation_hardware/src/opencr.cpp")
set(P3_OPENCR_SHA256 "" CACHE STRING "expected SHA256 of P3_OPENCR_CPP")
if(NOT P3_OPENCR_CPP OR NOT P3_OPENCR_SHA256)
  message(FATAL_ERROR "P3_OPENCR_CPP and P3_OPENCR_SHA256 are required")
endif()
file(SHA256 "${P3_OPENCR_CPP}" P3_OPENCR_ACTUAL)
if(NOT P3_OPENCR_ACTUAL STREQUAL P3_OPENCR_SHA256)
  message(FATAL_ERROR "opencr.cpp SHA mismatch: ${P3_OPENCR_ACTUAL} != ${P3_OPENCR_SHA256}")
endif()
file(READ "${P3_OPENCR_CPP}" P3_OPENCR_SRC)
string(REPLACE "turtlebot3_manipulation_hardware" "p3_capture_hardware" P3_OPENCR_SRC "${P3_OPENCR_SRC}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/opencr_from_target.cpp" "${P3_OPENCR_SRC}")
message(STATUS "P3 opencr.cpp from ${P3_OPENCR_CPP} sha256=${P3_OPENCR_ACTUAL}")

add_library(${PROJECT_NAME} SHARED
  src/dynamixel_sdk_wrapper.cpp
  ${CMAKE_CURRENT_BINARY_DIR}/opencr_from_target.cpp
  src/turtlebot3_manipulation_system.cpp
)

target_link_libraries(${PROJECT_NAME} PUBLIC ${CMAKE_DL_LIBS} dynamixel_sdk::dynamixel_sdk hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

pluginlib_export_plugin_description_file(hardware_interface p3_capture_hardware.xml)

################################################################################
# Install
################################################################################
install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

################################################################################
# Macro for ament package
################################################################################
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

ament_export_dependencies(
  dynamixel_sdk
  hardware_interface
  pluginlib
  rclcpp
)

ament_package()
