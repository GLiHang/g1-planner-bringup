cmake_minimum_required(VERSION 3.0.2)
project(g1_tare_bringup)
add_compile_options(-std=c++14 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS roscpp rospy gazebo_msgs geometry_msgs
  nav_msgs sensor_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs
  pcl_ros pcl_conversions)
find_package(PCL REQUIRED COMPONENTS common filters)
catkin_package(CATKIN_DEPENDS roscpp rospy gazebo_msgs geometry_msgs nav_msgs
  sensor_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions)
include_directories(${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
add_executable(gazebo_state_adapter src/gazebo_state_adapter.cpp)
target_link_libraries(gazebo_state_adapter ${catkin_LIBRARIES} ${PCL_LIBRARIES})
install(TARGETS gazebo_state_adapter RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
catkin_install_python(PROGRAMS src/command_adapter.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_install_python(PROGRAMS test/test_adapters.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  add_rostest(test/adapters.test)
endif()
