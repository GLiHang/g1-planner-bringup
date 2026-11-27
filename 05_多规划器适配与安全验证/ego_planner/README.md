在当前目录下执行：
roslaunch g1_ego_bringup simulation.launch
rosrun unitree_guide junior_ctrl
roslaunch g1_ego_bringup ego.launch

随便打开一个终端执行：
rosservice call /gazebo/unpause_physics
rosservice call /g1_ego/enable "data: true"

如果需要停止执行：
rosservice call /g1_ego/enable "data: false"

默认前进速度上限为 0.25 m/s，启动时可通过
roslaunch g1_ego_bringup ego.launch max_speed:=0.35 覆盖，并同步规划器的速度约束。

