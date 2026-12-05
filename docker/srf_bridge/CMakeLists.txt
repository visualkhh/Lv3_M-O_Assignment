cmake_minimum_required(VERSION 3.25)
project(srf_extra_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# srf 저장소는 읽기 전용으로 마운트한다. 빌드 산출물은 /build 에만 쓴다.
set(SRF_ROOT "/srf" CACHE PATH "srf repository root")

add_subdirectory(${SRF_ROOT}/bridges/ros2 srf_ros2_bridge_build)

add_executable(srf_extra_bridge extra_bridge.cpp)
target_link_libraries(srf_extra_bridge PRIVATE srf::ros2_bridge)
target_compile_options(srf_extra_bridge PRIVATE -Wall -Wextra)
