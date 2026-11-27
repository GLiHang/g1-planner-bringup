# Unitree G1 多规划器适配与安全验证

## 项目定位

以 G1 仿真行走和运动控制为支撑，将 EGO-Planner、FAR-Planner、TARE-Planner 接入人形机器人导航系统，并补充安全停车、速度约束和自动化回归测试。

本仓库重点保存 G1 适配层、Launch、配置、测试和验证记录。三套上游规划器和训练框架需按各自公开说明安装，仓库不提交其完整源码、`build`、`devel` 或大型安装包。

![EGO planner navigation in RViz](05_多规划器适配与安全验证/ego_planner/validation/g1_ego_rviz.png)

## 内容结构

| 子目录 | 对应原项目 | 主要内容 |
| --- | --- | --- |
| `02_G1行走策略与Sim2Sim` | 原 `2` | Isaac Gym、rsl_rl、G1 行走策略训练、MuJoCo Sim2Sim |
| `05_多规划器适配与安全验证` | 原 `5` | EGO/FAR/TARE 接入、G1 地面适配层、安全机制和 rostest |

## 项目重点

- 将 EGO、FAR、TARE 的路径和速度输出适配到 G1。
- 完成地图坐标系、时间戳、`TwistStamped` 和底盘速度接口转换。
- 约束 B 样条规划高度、线速度、转向速度和运动状态。
- 处理传感器超时、路径失效、NaN 输入、障碍物出现和暂停停车。
- 建立坐标变换、速度限幅、目标门控及异常场景回归测试。

## 验证边界

- EGO、FAR、TARE 属于开源规划框架，本项目工作应描述为接入、适配、参数整定、问题修复和验证。
- 不要把目录 `2` 的行走策略训练表述为已与所有规划器完成联合闭环，除非另有一次完整联调记录。

## 复现说明

1. 安装 ROS Noetic、Gazebo 11 和 Unitree G1 仿真环境。
2. 按上游项目说明准备 EGO-Planner、FAR-Planner、TARE-Planner 及 Unitree RL Gym。
3. 将本仓库中的 `g1_*_bringup` 包放入对应 Catkin 工作空间的 `src`。
4. 重新运行 `catkin_make`，然后按各子项目 README 启动。

上游项目的版权和许可证保持不变；本项目只声明自己完成的接入、适配和验证工作。
