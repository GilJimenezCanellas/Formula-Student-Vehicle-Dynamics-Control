cmake_minimum_required(VERSION 3.0.2)
project(regenerative_control)
set(CMAKE_BUILD_TYPE "Release")


find_package(catkin REQUIRED)

add_compile_options(-std=c++11)
# add_definitions(-D_GLIBCXX_USE_CXX11_ABI=0)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  shrd_msgs
  ctrl_msgs
  el_msgs
  as_msgs
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES ${PROJECT_NAME}
)

# find_package(casadi REQUIRED)
# include_directories(${casadi_INCLUDE_DIRS})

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



include_directories(
    include
    ${catkin_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME}
    src/utils/params.cpp
    src/utils/lut.cpp
    src/regenerate.cpp
    src/modules/slip_controller.cpp
    src/modules/intensity_controller.cpp
    src/main.cpp)

add_dependencies(${PROJECT_NAME} ctrl_msgs_generate_messages_cpp
                                shrd_msgs_generate_messages_cpp
                                el_msgs_generate_messages_cpp
                                as_msgs_generate_messages_cpp)


target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})

target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES} ${CASADI_LIBRARY})
