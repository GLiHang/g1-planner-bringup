# G1 RL Sim2Sim Configuration

本目录保存从 Unitree RL Gym 工作空间中提取的 G1 训练和部署交接文件，便于在 GitHub 中审阅而无需提交完整上游仓库。

## 文件说明

- `g1_config.py`：G1 行走任务与奖励配置，其中 `action_rate` 调整为 `-0.05`。
- `deploy_mujoco_g1.yaml`：MuJoCo Sim2Sim 配置，策略路径指向导出的 LSTM Actor。
- `policy_lstm_1.pt`：训练后导出的轻量 LSTM 策略。

## 上游项目

完整训练和部署代码来自 Unitree RL Gym、legged_gym 与 rsl_rl。使用时应先按上游项目说明安装 Isaac Gym、PyTorch 和 MuJoCo 依赖，再将本目录配置应用到对应的上游文件。

本项目完成的是配置调整、策略导出和 Sim2Sim 接入验证，不代表对 PPO 或 RSL-RL 网络结构的原创实现。
