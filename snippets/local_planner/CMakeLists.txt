cmake_minimum_required(VERSION 2.8.12)
project(local_planner_v1)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(Boost_PYTHON_LIBRARY /lib/x86_64-linux-gnu/libboost_python38.so)


## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages

find_package(Python3 REQUIRED COMPONENTS Development)
find_package(Boost REQUIRED COMPONENTS python${Python3_VERSION_MAJOR}${Python3_VERSION_MINOR})



find_package(PCL 1.7 REQUIRED)
find_package(PythonLibs 3 REQUIRED)

if(DISABLE_SIMULATION)
  message(STATUS "Building avoidance without Gazebo Simulation")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -DDISABLE_SIMULATION")
endif()

################################################
## Gazebo Simulation
################################################
## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system python38)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a run_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a run_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a run_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/LocalPlannerNode.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if you package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
# catkin_package(
#   INCLUDE_DIRS include
#   LIBRARIES local_planner_v1
#   CATKIN_DEPENDS roscpp rospy std_msgs mavros_msgs geometry_msgs sensor_msgs message_runtime tf avoidance
# #  DEPENDS system_lib
# )

###########
## Build ##
###########

option(Verbose_debug "Enable verbose debug output" OFF)

if(Verbose_debug)
    add_definitions(-DVerbose_debug)
endif()

## CMake Setup
# Build in Release mode if nothing is specified
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif(NOT CMAKE_BUILD_TYPE)

## Specify additional locations of header files
## Your package locations should be listed before other locations
# include_directories(include)
include_directories(
  include
  # ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR}
  /usr/include/python3.8
  /usr/include/pcl-1.10
  /usr/include/eigen3
  ${Boost_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include/
  ${PYTHON_INCLUDE_DIRS}
)

## Declare a C++ library
# add_library(avoidance
#   src/${PROJECT_NAME}/avoidance.cpp
# )
set(local_planner_v1_CPP_FILES   "src/local_planner_v1.cpp"

                              "src/tree_node.cpp"
                              "src/star_planner.cpp"
                              "src/planner_functions.cpp"
                              "src/common.cpp"
                              "src/histogram.cpp"
                              "src/local_planner_v1.cpp"

                              "src/planner_functions.cpp"
                              "src/star_planner.cpp"
                              "src/tree_node.cpp"
                          


)

add_library(local_planner_v1  SHARED   "${local_planner_v1_CPP_FILES}")
add_library(planner_module SHARED src/path_estimator.cpp)




## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(local_planner_v1 ${${PROJECT_NAME}_EXPORTED_TARGETS})

if(${PROJECT_NAME}_EXPORTED_TARGETS)
  add_dependencies(local_planner_v1 ${${PROJECT_NAME}_EXPORTED_TARGETS})
endif()




## Declare a C++ executable
# add_executable(avoidance_node src/avoidance_node.cpp)

# add_executable(path_estimator src/path_estimator.cpp)


# add_dependencies(path_estimator  local_planner_v1)

add_dependencies(planner_module local_planner_v1)

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(avoidance_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
# target_link_libraries(avoidance_node
#   ${catkin_LIBRARIES}
#   ${PCL_LIBRARIES}
# )
target_link_libraries(
  local_planner_v1
  PUBLIC
  ${YAML_CPP_LIBRARIES})




set_target_properties(planner_module PROPERTIES PREFIX "")


target_link_libraries(
  planner_module
  local_planner_v1  # Link to the `local_planner_v1` library
  # ${CMAKE_BINARY_DIR}/devel/lib/liblocal_planner_v1.so

  ${PCL_LIBRARIES}
  ${Boost_LIBRARIES} 
  ${Boost_PYTHON_LIBRARY}    # Link against Boost.Python (e.g., -lboost_python38)
  ${Python3_LIBRARIES}            # Link against Python library (e.g., -lpython3.8)
  
)

# target_link_libraries(planner_module path_estimator ${Boost_LIBRARIES} ${Python3_LIBRARIES})

message(STATUS "Boost.Python library: ${Boost_PYTHON_LIBRARY}")
message(STATUS "Python3 library: ${Python3_LIBRARIES}")


#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# install(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables and/or libraries for installation
# install(TARGETS avoidance avoidance_node
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )


# Add Python bindings for LocalPlanner and PathEstimator
# add_library(local_planner_module SHARED local_planner_v1.cpp)
# target_link_libraries(local_planner_module ${Boost_LIBRARIES} ${Python3_LIBRARIES})

# target_link_libraries(path_estimator_lib ${Boost_LIBRARIES} ${Python3_LIBRARIES})