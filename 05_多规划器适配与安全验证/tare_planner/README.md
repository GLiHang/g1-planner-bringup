在当前目录下执行：
roslaunch g1_tare_bringup simulation.launch
rosrun unitree_guide junior_ctrl
roslaunch g1_tare_bringup tare.launch

随便打开一个新终端：
rosservice call /gazebo/unpause_physics
rosservice call /g1_tare/enable "data: true"

停止导航：
rosservice call /g1_tare/enable "data: false"
