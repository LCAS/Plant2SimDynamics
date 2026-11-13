cmake_minimum_required(VERSION 3.10)
project(delayed_plant_self_collision)

find_package(gazebo REQUIRED)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS}")
include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_library(delayed_plant_self_collision SHARED delayed_plant_self_collision.cc)
target_link_libraries(delayed_plant_self_collision ${GAZEBO_LIBRARIES})
