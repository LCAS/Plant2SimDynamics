cmake_minimum_required(VERSION 3.10)
project(vx300s_pad_contacts)

find_package(gazebo REQUIRED)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS}")
include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(vx300s_pad_contacts SHARED vx300s_pad_contacts.cc)
target_link_libraries(vx300s_pad_contacts ${GAZEBO_LIBRARIES})

add_executable(test_pinch_classifier test_pinch_classifier.cc)
target_link_libraries(test_pinch_classifier ${GAZEBO_LIBRARIES})
