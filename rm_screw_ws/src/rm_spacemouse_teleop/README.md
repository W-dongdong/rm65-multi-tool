# rm_spacemouse_teleop

RM65-6F 的 3Dconnexion SpaceMouse Compact 6 自由度末端遥操作功能包。

## 核心设计

1. **KDL 读官方 `rm_65_6f.urdf` 解算雅可比 → `/rm_driver/movej_canfd_cmd`（弧度）**
   - 无需手推逆解公式，也绕开了 `rm_driver` 内部 `movep_canfd` 的 `quat2euler` 转换（另保留 `backend_mode:=movep_canfd` 供真机对比）。
2. **严格保轴、限位不偏**：
   - 任一关节接近 URDF 限位或接近奇异点（SVD $\sigma_{\min}$）时，对全部 6 个关节施加**统一比例缩放**（到顶即整臂停住，绝不为了硬凑 X 而把 Y 扯歪）；
   - 未操控轴自动锁定当前位置/姿态（Idle-Axis Lock）。
3. **无万向锁旋转**：角速度向量直接输入几何雅可比（或四元数指数映射），垂直朝下 $\pm 90^\circ$ 无死锁。
4. **安全保护链**：死区归一化 + 指数曲线 + 非对称一阶低通滤波 + 150ms 断流看门狗急停 + 左键使能（Deadman）+ 右键防抖采集 YAML 示教点位 + Z 轴桌面软限位。

## 常用命令

```bash
# 按需启动 SpaceMouse 后台驱动（默认禁止开机自启）
sudo systemctl start spacenavd

source /opt/ros/humble/setup.bash
source ~/Desktop/robot_arm/rm_screw_ws/install/setup.bash

# 启动遥操作（base 或 tool 坐标系）
ros2 launch rm_spacemouse_teleop spacemouse_teleop.launch.py control_frame:=base

# 用完可停掉 spacenavd
sudo systemctl stop spacenavd
```
