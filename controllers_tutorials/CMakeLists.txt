cmake_minimum_required(VERSION 2.8.3)
project(controllers_tutorials)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  control_msgs
  sensor_msgs
  realtime_tools
  controller_interface
  actionlib
  trajectory_msgs
  std_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

## -------------------------------
## Executables
## -------------------------------
add_executable(run_traj_control src/run_traj_control_A.cpp)
target_link_libraries(run_traj_control ${catkin_LIBRARIES})

add_executable(run_traj_control_B src/run_traj_control_B.cpp)
target_link_libraries(run_traj_control_B ${catkin_LIBRARIES})

add_executable(raise_head src/raise_head.cpp)
target_link_libraries(raise_head ${catkin_LIBRARIES})

## -------------------------------
## Install rules
## -------------------------------
install(TARGETS run_traj_control run_traj_control_B raise_head
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

foreach(dir config launch)
  install(DIRECTORY ${dir}
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  )
endforeach()

install(FILES tutorial_controller_plugins.xml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
