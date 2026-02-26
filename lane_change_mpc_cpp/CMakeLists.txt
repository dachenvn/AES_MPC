cmake_minimum_required(VERSION 3.10)
project(lane_change_mpc_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找 Eigen3
find_package(Eigen3 REQUIRED NO_MODULE)
if(NOT Eigen3_FOUND)
    # 备用: 手动指定
    set(EIGEN3_INCLUDE_DIR "/usr/local/include/eigen3")
    include_directories(${EIGEN3_INCLUDE_DIR})
endif()

# 头文件目录
include_directories(${CMAKE_SOURCE_DIR}/include)

# # 源文件
# set(SOURCES
#     src/tire_model.cpp
#     src/vehicle_model.cpp
#     src/discretization.cpp
#     src/lane_change_planner.cpp
#     src/constraints.cpp
#     src/lateral_mpc.cpp
#     src/simulation.cpp
#     src/main.cpp
# )

# 源文件
aux_source_directory(${PROJECT_SOURCE_DIR}/src SOURCES)

add_executable(lane_change_mpc ${SOURCES})
target_link_libraries(lane_change_mpc Eigen3::Eigen)

