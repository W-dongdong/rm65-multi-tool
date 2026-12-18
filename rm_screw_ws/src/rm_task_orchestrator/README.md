# rm_task_orchestrator

RM65-6F 独立轨迹示教录制与 `Ruckig` 6 轴同步 S 曲线（最小 Jerk、时间最优）回放功能包。

## 目录组织（与 `data_recording/` 彻底分离）

每次录制在 `trajectories_recording/YYYY-MM-DD_HH-MM-SS[_name]/` 下生成 3 个扁平文件：
- `trajectory_meta.yaml`：规划摘要、6 轴同步到达校验、最大速度/加速度/Jerk 统计
- `waypoints_data.csv`：示教起止点与可选检查点（`start` / `checkpoint` / `end`）
- `planned_trajectory_data.csv`：50Hz 完整 S 曲线离散序列（`q, qd, qdd, jerk, x, y, z`）

同时支持 **0 个检查点（仅起点→终点，6 轴同步时间最优 S 曲线直达）** 与 **多检查点顺滑不停顿过点**，以及垂直下压 `linear_scurve` 直线段与 12 孔阵列推算。
