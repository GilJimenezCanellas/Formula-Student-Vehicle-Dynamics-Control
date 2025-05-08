cmake_minimum_required(VERSION 3.0.2)
project(torque_vectoring)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-std=c++17>)
set(CMAKE_BUILD_TYPE "Release")

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  std_msgs
  shrd_msgs
  el_msgs
  ctrl_msgs
  as_msgs
  sensor_msgs
)

catkin_package(
 INCLUDE_DIRS include
 CATKIN_DEPENDS roslib
 LIBRARIES ${PROJECT_NAME}
)

find_path(CASADI_INCLUDE_DIR
  casadi/casadi.hpp
  HINTS ${HOME}/casadi/
)

if(CASADI_INCLUDE_DIR)
  set(CASADI_INCLUDE_DIR ${CASADI_INCLUDE_DIR} ${CASADI_INCLUDE_DIR}/casadi)
  set(CASADI_FOUND_INCLUDE TRUE)
  message(STATUS "Found CasADi include dir: ${CASADI_INCLUDE_DIR}")
else()
  message(STATUS "Could not find CasADi include dir")
endif()

if(CASADI_FOUND_INCLUDE AND CASADI_LIBRARIES)
  set(CASADI_FOUND TRUE)
endif()

find_library(CASADI_LIBRARY 
    NAMES casadi 
    PATHS ${HOME}/casadi/build/lib/
    )
if(CASADI_LIBRARY)
    set(CASADI_LIBRARIES ${CASADI_LIBRARIES} ${CASADI_LIBRARY})
endif()

if(CASADI_LIBRARIES)
  message(STATUS "Found CasADi libs: ${CASADI_LIBRARIES}")
else()
  message(STATUS "Could not find CasADi libs")
endif()

include_directories(${catkin_INCLUDE_DIRS})

add_subdirectory($ENV{HOME}/osqp-cpp ${CMAKE_BINARY_DIR}/osqp-cpp)
include_directories($ENV{HOME}/osqp-cpp/include)

find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

add_executable(${PROJECT_NAME}  src/main.cpp
                                src/TorqueVectoring.cpp
                                src/utils/lut.cpp
                                src/utils/Subscribers.cpp
                                src/modules/IdealBraking.cpp)

target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})

target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES} ${CASADI_LIBRARY} osqp-cpp)
