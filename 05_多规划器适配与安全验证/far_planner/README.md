在当前目录下执行：
roslaunch g1_far_bringup simulation.launch
rosrun unitree_guide junior_ctrl
roslaunch g1_far_bringup far.launch

随便打开终端：
rosservice call /gazebo/unpause_physics
rosservice call /g1_far/enable "data: true"

停止导航：
rosservice call /g1_far/enable "data: false"
