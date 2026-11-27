cmake_minimum_required(VERSION 3.0.2)
project(g1_ego_bringup)
add_compile_options(-std=c++14 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS roscpp rospy gazebo_msgs geometry_msgs nav_msgs
  sensor_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions
  ego_planner plan_env bspline_opt traj_utils)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
catkin_package(CATKIN_DEPENDS roscpp rospy gazebo_msgs geometry_msgs nav_msgs sensor_msgs
  std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions ego_planner)
include_directories(${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
add_executable(gazebo_state_adapter src/gazebo_state_adapter.cpp)
target_link_libraries(gazebo_state_adapter ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_executable(ego_ground_node src/ego_ground_node.cpp)
target_link_libraries(ego_ground_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(ego_ground_node ${catkin_EXPORTED_TARGETS})
install(TARGETS gazebo_state_adapter ego_ground_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_install_python(PROGRAMS test/test_ground_planner.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  add_rostest(test/ground_planner.test)
endif()
