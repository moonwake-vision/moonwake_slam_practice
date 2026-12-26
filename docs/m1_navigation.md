# M1 · 基于已有地图的自主导航

沿用第一阶段的走廊 A、差速车、LiDAR、IMU 和训练域接口。队员自行加载原有地图，自选定位、规划及控制算法，允许使用 Nav2。目标可能出现在原场景的任何可达区域，包括个人地图尚未覆盖的地方。

## 启动

按 [README](../README.md) 构建。使用 ROS 2 Humble、MVSim 2.2.0 及其配套的 Python 通信模块。请先关闭其他 MVSim 实例，默认共用 TCP 端口 23700。以下命令每次选一条启动。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1

# 练习，随机出生，支持原生窗口键盘驾驶
ros2 launch moonwake_sim navigation.launch.py

# 调试，第一关目标在原点前方 2.8 m
ros2 launch moonwake_sim navigation.launch.py random_spawn:=false seed:=165

# 考核，强制随机出生、无窗口，关闭原生键盘驾驶
ros2 launch moonwake_sim navigation.launch.py mode:=exam
```

练习也可传入 `gui:=false`。使用 `seed:=整数` 可重现同配置下的出生位置、朝向及每轮目标序列，默认随机。考核人员应管理仿真端、随机种子及控制程序。域隔离仅控制正常训练接口，同机用户依然可能访问模拟器、切换域或通过外部程序发送遥控指令。

另开终端连接队员的工程，使用 `use_sim_time:=true`。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=43
ros2 topic echo /challenge/goals --once
# 可选，需要安装 RViz
rviz2 -d "$(ros2 pkg prefix --share moonwake_sim)/rviz/navigation.rviz"
```

## 目标与坐标

`/challenge/goals` 的 `header.frame_id` 为 `world`。所有坐标均以米为单位。**原点 O = (0, 0, 0) 位于第一阶段启动走廊 A 时机器人底盘中心在地面的投影处**，距西侧外墙内表面 1.20 m，距南侧外墙内表面 1.40 m。即使稍后才开始录包或建图，原点也保持在这里。

从上往下看，第一阶段启动时的车头朝图右。下图只标轴向与外墙，未按比例绘制。

```text
                     北墙  y = 5.0
               ┌───────────────────────────┐
               │                           │
               │      +Y                   │
   西墙        │       ↑                   │  东墙
   x = -1.2    │       │                   │  x = 8.2
               │       ⊙ O ──────→ +X      │
               │                           │
               └───────────────────────────┘
                     南墙  y = -1.4
```

| 正方向 | 以第一阶段启动时的车身为参照 | 图中方向 |
|---|---|---|
| +X | 车头正前方 | 向右，朝东墙 |
| +Y | 车身左侧 | 向上，朝北墙 |
| +Z | 从地面竖直向上 | ⊙ 垂直纸面朝向读者 |

初始偏航角为 0°，从 +X 向 +Y 逆时针转动为正。**第二阶段随机出生、行驶、转向和重置都不会移动或旋转 `world` 坐标系。** 例如球心 `(2.8, 0, 0.15)` 位于原点沿 +X 方向 2.8 m、离地 0.15 m 处。只有机器人位于原点且朝向 +X 时，这个目标才正好在车头前方 2.8 m。

### 对齐自己的地图

用第一阶段保存的初始车姿或外墙位置核对个人 `map` 与 `world` 的原点和轴向。两者重合时可使用单位变换。若存在偏移或旋转，请先将球心从 `world` 变换到 `map` 再规划。若以初始雷达位置建图，还要考虑 [雷达相对底盘的安装偏移](../README.md#传感器安装)。仿真只提供传感器静态外参，队员自行提供地图对齐与定位 TF。RViz 配置显示目标与网格，个人地图需按自己的话题另行添加。

### 训练域接口

| 训练域接口 | 类型 | 含义 |
|---|---|---|
| /challenge/goals | geometry_msgs/msg/PoseArray | 全部剩余球心，z 为 0.15 m，朝向没有任务含义 |
| /challenge/markers | visualization_msgs/msg/MarkerArray | 红球及已消失目标的 DELETE 标记 |
| /challenge/stage | std_msgs/msg/UInt8 | 1 或 2 |
| /challenge/status | std_msgs/msg/String | RUNNING 或 SUCCESS |
| /challenge/reset | std_srvs/srv/Trigger | 成功停车后手动开始新一轮 |

四个话题在状态改变时立即更新，平时约 2 Hz，使用可靠、Transient Local、深度 1。每次以最新目标数组为准，移除目标后数组下标可能变化。通过原有 `/cmd_vel` 发布速度。目标球是半径 0.15 m 的静态障碍物，有激光回波和碰撞。规划停车点时要留出底盘及避障余量，直接将球心设为导航终点可能被代价地图拒绝。

## 判定与重置

1. 第一关随机生成一个球。以底盘中心到球心的水平距离为准，默认不超过 0.50 m，平面速度不超过 0.02 m/s 且偏航角速度绝对值不超过 0.05 rad/s，连续保持 2 个仿真秒。超出范围、继续移动或真值采样中断超过 0.5 秒都会重新计时。允许任意朝向，无需触碰。
2. 第一关完成时保留车辆位姿，原球消失，两个新球同时出现。每完成一个就移除一个，顺序任选。
3. 目标数组清空时状态锁定为 SUCCESS。无超时，碰撞只记录。停止发送运动指令后手动刷新，并让自己的定位与导航节点重新初始化。仿真时钟持续推进。

```bash
ros2 service call /challenge/reset std_srvs/srv/Trigger '{}'
```

判定距离与时长可用 `success_distance:=0.5 hold_duration:=2.0` 设置。仿真端从第一条真值采样开始累计时间，按相邻位置累加路程，按碰撞信号从无到有计数。成功后每轮追加一行 JSON 到启动目录的 `runs/challenge.jsonl`，包含种子、轮次、仿真耗时、路程、碰撞次数及结果。可通过 `results:=/path/to/results.jsonl` 指定文件。

## 维护与复验

启动器读取原始 XML，临时副本只调整出生位姿、解析模型引用并添加两个静态球体。球面网格供显示与激光渲染，八边形轮廓供平面碰撞。未激活球体移至场地外、雷达量程之外。脚本按原始矩形碰撞轮廓在 0.1 m 网格上搜索从旧起点连通的区域，出生点与目标至少留出 0.4 m 障碍间距。目标距本关开始位置至少 2 m，双目标间距至少 2 m。采样不读取队员地图。

```bash
ctest --test-dir build/moonwake_sim --output-on-failure
```

在固定起点、种子 165 的练习中，向前行驶约 2.4 m 并停车。确认未满两秒时第一关仍在，随后目标数由 1 变为 2。依次完成两个目标，检查目标数降为 1 和 0、成绩写入、手动重置后恢复第一关。考核模式重复验证。域 43 不应出现机器人真值、模拟里程计或碰撞话题。原有 `verify_sensors` 的干净话题白名单仅用于第一阶段。
