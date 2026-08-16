# VINS-Mono 迁移至 ROS2 Humble —— 项目交付说明

本工作区为 VINS-Mono（HKUST-Aerial-Robotics）从 ROS1 到 ROS2 Humble 的完整迁移，
附合成数据离线验证（无需任何硬件）。

> **详细迁移文档（含每一步 diff、错误与解决、验证数据）：先读 `submission/migration_guide.md`**

## 快速开始

```bash
source /opt/ros/humble/setup.bash
cd ~/catkin_ws
MAKEFLAGS=-j2 colcon build --executor sequential    # 本机 14GB 内存必须限并行（见 guide 5.6）
source ~/catkin_ws/install/setup.bash
~/catkin_ws/kill_vins.sh
ros2 launch vins_estimator vins_synthetic.launch.py    # 合成数据 90 秒验证
```

看到 `Initialization finish!` 后（另开终端）启动 rviz2：

```bash
source /opt/ros/humble/setup.bash
source ~/catkin_ws/install/setup.bash
rviz2 -d ~/catkin_ws/submission/vins_synthetic.rviz
```

等 30-60 秒可见闭合圆形轨迹（绿色关键帧轨迹 + 白色特征点云）。结束运行后执行 `~/catkin_ws/kill_vins.sh`。

## 目录

```
src/vins_mono/      迁移后的 6 个 ROS2 包源码（camera_model、feature_tracker、
                    vins_estimator、pose_graph、benchmark_publisher、vins_data_player）
submission/         交付物：迁移文档、源码 tar.gz、rviz 配置、截图、结果、日志
kill_vins.sh        运行前后清理残留节点（防 OOM，见 guide 5.6）
analyze_csv.py      结果 CSV 分析脚本（guide §7 中的数字来源）
analyze_scene.py    场景密度分析脚本（guide 5.3 调试所用）
```

## 验证结论（详见 guide §7）

- 编译 0 错误（6 包，限并行 2min53s）；
- 无回环 / 回环双模式各 90 秒运行：各 1 次初始化、**0 次 failure**；
- 圆拟合半径 2.63 m vs 真值 2.5 m（误差 5%），航向速率 0.497 vs 真值 0.5 rad/s；
- 所有算法文件与上游逐文件 diff 零改动，仅接口层迁移（guide §4）。
