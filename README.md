# patrol-sim

室内巡检小车：Gazebo 里跑 Nav2 + AMCL 的差速底盘，按配置航点（当前 10 个）自主巡逻、
到点拍照、收摊，并给出与真值的末端误差。全程由 `scripts/run_one_experiment.sh` 一条命令完成，
另有本地网页看板可看话题频率、TF 链与 Nav2 生命周期。

<!-- 数据来源：experiment_logs/patrol_runs.csv、experiment_logs/truth_last_pose.csv、docs/experiments/UNATTENDED_CLOSURE_20261128.md 7.5（2026-11-28 三次实跑）、docs/experiments/EKF_AB_20261129.md（2026-11-29 A/B/B′ 各三轮）。标注「待验证」的条目尚无实测数据支撑。 -->

每轮运行结束后都会留下记录：

- 航点数、成功数、仿真耗时：逐轮写入 `experiment_logs/patrol_runs.csv`
- 图片数、RTF、退出码：不落 CSV，只在当轮日志与脚本输出里
- 末点误差、航向误差、最大偏差：不在 `patrol_runs.csv`；`baseline_summary.csv` 有现成值，但只到 2026-11-07；原始位姿见 `truth_last_pose.csv`
- 当轮轨迹：`experiment_logs/run_one_<时间戳>/pose_trace.csv`
- 单变量对照的结论与数字：`docs/experiments/`

个人项目，目前只在本机验证，暂未进行 Docker 部署实验。

## 它能做什么

1. 按 `patrol_config.yaml` 的 `target_point` 逐点导航，一轮跑完全部航点；到达后调用拍照服务并落盘。
2. 单点失败重试 2 次（`nav_retry_count`），仍失败按 `nav_fail_action: skip` 跳过该点，不阻塞整轮。
3. 每轮落一组可复核的数字：
   - 航点数、仿真耗时：`patrol_runs.csv`
   - 图片数、RTF、退出码：当轮日志与脚本输出
   - 末点定位误差、航向误差：不在 `patrol_runs.csv`，需用 `truth_last_pose.csv` 复算，现成值只到 2026-11-07

## 真值来源

误差数据来源于 Gazebo 的 `/gazebo/model_states` 话题，与 AMCL 的 `/amcl_pose` 话题采集后对比。
两条原始坐标记录位置：`experiment_logs/truth_last_pose.csv`。
真值不参与导航，只用于误差计算。

<!-- 待补：一张总览图（Gazebo 场景 / RViz 中的地图+轨迹截图） -->

## 实测结果

> 下面这组测试来自三次独立冷启动，每次运行一轮（`max_rounds: 1`），三次之间重新启停整套仿真。

2026-11-28 10:29–10:42，同一配置，未改任何文件与参数，RViz 保持开启：

| `run_id`             |  航点 |  图片 | `pos_err_m` | `yaw_err_deg` | `total_time_s` | 墙钟 s |  RTF  | 收摊                 | exit |
| :------------------- | :---: | :---: | :---------: | :-----------: | :------------: | :----: | :---: | :------------------- | :--: |
| `20261128_102949_r1` | 10/10 | 10/10 |    0.0375   |      4.47     |      207.6     |  211   | 0.984 | clean（TERM 快路径） |   0  |
| `20261128_103411_r1` | 10/10 | 10/10 |    0.0149   |      1.89     |      206.0     |  208   | 0.990 | clean（KILL 慢路径） |   0  |
| `20261128_103842_r1` | 10/10 | 10/10 |    0.0171   |      0.06     |      197.1     |  199   | 0.990 | clean（KILL 慢路径） |   0  |

三次极差：`pos_err` 0.0226 m、`yaw_err` 4.41°、`total_time_s` 10.5 s、墙钟 12 s。

**口径**

1. `pos_err_m` = 末点 `hypot(amcl_x - gt_x, amcl_y - gt_y)`
2. `yaw_err_deg` = `degrees(wrap_pi(amcl_yaw - gt_yaw))`，已换算到 ±180°。
3. `total_time_s` 是仿真钟（`use_sim_time=true`）；与墙钟的差额即仿真滞后，RTF 已单列。
4. 本次为三轮重复测试。

## 定位链路对照（2026-11-29）

同一张地图、同一组航点、同一份 Nav2 与 AMCL 参数，只改定位链路，每组 3 轮独立冷启动：

| 组 | 定位链路 | 位置均值 m | yaw 均值 ° |
| :-- | :--- | :-------: | :-------: |
| A | 不用 EKF，插件发 `odom→base_footprint` |   0.139   |   3.12    |
| B | EKF，`odom0` 只取速度 |   0.143   |   3.77    |
| B′ | EKF，`odom0` 取速度 + 姿态 |   0.144   |   3.27    |

位置三组互相重叠（0.137~0.152），无法分辨。yaw 上 B 组三轮最小 3.51 高于 A 组三轮  
最大 3.43，两组没有交叉；B′ 补回姿态观测后落到 3.13~3.39，与 A 组区间重合。

原因是 B 组把编码器已经算好的姿态观测丢掉，改用「odom + IMU 两路角速度」重新积分一次，  
重新积分必然劣于原来那次。**所以这组配置下融合的贡献是「没有变坏」，不是「变好」**——  
无打滑的仿真里编码器本身就足够准，IMU 与融合的用武之地在打滑与轮径磨损的真实底盘上。  
明细、机制与复算命令见 [EKF_AB_20261129.md](docs/experiments/EKF_AB_20261129.md)。

## 快速开始

一条命令跑完：前置检查 → Gazebo → Nav2 → RViz → patrol → 收摊，结束时打印本轮日志目录 `experiment_logs/run_one_<时间戳>`（即本轮 `run_id`）与 `summary` 行。

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
bash scripts/run_one_experiment.sh
```

当前脚本中工作目录为硬编码。

## 数据路径

| 路径 | 内容 |
|:---|:---|
| `experiment_logs/patrol_runs.csv` | 每轮一行：`total_goals`/`succeeded`/`failed`/`timeout`/`total_time_s`/`note` |
| `experiment_logs/truth_last_pose.csv` | 每轮末点真值与 AMCL 位姿（`gt_x`/`gt_y`/`gt_yaw`/`amcl_x`/`amcl_y`/`amcl_yaw`） |
| `patrol_images/` | 每个航点一张 PNG |
| `experiment_logs/run_one_<时间戳>/` | 本轮 `gazebo.log`/`nav2.log`/`patrol.log`/`rviz.log`/`pose_trace.csv`；融合路径另有 `run.log`（判据执行记录）与失败时的 `fail.log`（失败步与现场） |

## 起监控看板（可选，建议开着）

```bash
cd ~/ros2_ws && source install/setup.bash
python3 tools/monitor/collector.py --serve 8000 --static-dir tools/monitor/web
```

浏览器打开 `http://localhost:8000/static/`（从宿主机访问就用虚拟机 IP）。看板刷新频率 1 Hz，呈现话题频率、TF 链、Nav2 生命周期与关键进程。

## 目录结构

```text
ros2_ws/
├── 源码包 src/
│   ├── 巡检任务 patrol_mission/
│   ├── 到点拍照 patrol_image/
│   ├── 服务接口 patrol_interfaces/
│   ├── IMU 协方差与零偏修正 patrol_odom_tf/
│   ├── 仿真与参数 patrol_simulation/
│   └── 语音播报 patrol_speech/
├── 实验脚本 scripts/
│   └── 一键实验 run_one_experiment.sh
└── 根级文件 README.md 等
```

## 系统结构

```mermaid
flowchart LR
  P["patrol_node<br/>航点循环"] -->|"/navigate_to_pose"| BT["bt_navigator"]
  BT --> PS["planner_server"]
  BT --> CT["controller_server"]
  CT -->|"/cmd_vel"| GZ["Gazebo 差速插件"]

  GZ -->|"/scan"| AMCL["AMCL"]
  GZ -->|"odom→base_footprint TF"| AMCL
  AMCL -->|"map→odom TF"| BT
  GZ -.->|"/odom"| BT

  P -->|"/capture_image"| IMG["patrol_image"]
  P -->|"/speech_text"| SPK["patrol_speech"]

  GZ -.->|"/model_states"| TR["capture_truth_pose<br/>真值对照"]
  GZ -.->|"/imu"| REL["imu_covariance_fix<br/>零偏标定 + 协方差覆盖"]
  REL -.->|"/imu/fixed"| EKF["EKF<br/>仅 ekf 路径启用"]
  EKF -.->|"odom→base_footprint TF<br/>取代插件的那条"| AMCL
```

实线是主链路，虚线是旁路。注意 `odom→base_footprint` 有两个可能的发布者：基线路径由 Gazebo 差速插件发，融合路径由 EKF 发，两者同时发会让 RViz 里车身来回抽，所以融合脚本给插件传 `publish_odom_tf:=false`。`/imu` 在基线路径上仍然没有消费者。

包职责、每个参数的归属与行号、地图与航点数值都在 [docs/architecture.md](docs/architecture.md)。

## 工程方法

1. 真值对照：真值在轮末比对一次，不进入导航回路，避免反馈污染。
2. 固定协议：每轮跑满配置航点数；跑前不修改参数，跑后只做记录，同一轮不更换变量。
3. 无效轮判定：单步跳变 > 1 m、末点误差 > 0.5 m、出现 lethal 且未跑完全部目标等，判 invalid，不混进均值。
4. 收摊验证：进程组、话题发布者、共享内存三项都要清，清完才允许下一轮启动。
5. 图片对齐：跑前取一次文件快照、跑后取一次，用差集算本轮新图数；因此 10 个航点对应 10 张，历史图片不干扰计数。
6. 时间口径：耗时同时记仿真钟与墙钟，跨运行比较先换算 RTF。
7. 运行可观测：监控看板只读话题、TF、lifecycle 与进程状态，不改参数、不发目标，可随时开停，不影响本轮结果。

## 已知限制

1. 默认启动不走融合，`/imu` 只在 EKF 路径（`run_one_experiment_ekf.sh`）被消费。
2. 融合未测出收益，机制见上文「定位链路对照（2026-11-29）」。
3. 样本量小：目前可引用的重复性数据是 n=3（同日同时段），不能外推到其他时段或环境。
4. 收摊快慢路径不稳定：同一配置下出现过 TERM 快路径与 KILL 慢路径（相差约 10 s）；融合路径另有 daemon 重建超时导致的约 20 s 慢路径。不影响正确性，但会放大耗时波动。
5. Nav2 启动时序：曾出现只加载 3 个组件即停摆，原因是点位初始化互相等候；已修复，记录见 `BUGLOG.md` 2026-11-28 条。
6. 看板只在本机/局域网：collector 是本地 HTTP 服务，无鉴权，未暴露到公网。

## 依赖

依赖以各 `package.xml` 为准（Nav2、`gazebo_ros_pkgs`、`slam_toolbox` 等），未提供 rosdep 验证过的安装步骤。

ROS 之外只有一项：`patrol_speech` 直接 `import espeakng`，不在 ROS 依赖体系内，包名与安装方式需自行确认。

`patrol.launch.py` 的图片目录由环境变量 `PATROL_IMG_DIR` 指定，未设置时拍照只记录错误、不落盘，S5 会以 `image_count_mismatch` 退出。

`patrol_node.py` 的默认值只作不经 launch 时的兜底。

## 文档索引

| 文件 | 内容 |
|---|---|
| docs/architecture.md | 包职责、数据流、参数归属、地图与航点、IMU/EKF 现状 |
| docs/README.md | 文档索引（每份文档一句话说明 + 什么时候看） |
| docs/experiments/EKF_AB_20261129.md | A/B/B′ 对照：组定义、口径、机制、复算命令 |
| docs/experiments/UNATTENDED_CLOSURE_20261128.md | 无人值守闭环加固与噪声底判据 |
| scripts/analyze_pose_trace.py | 从 pose_trace.csv 复算定位指标 |
| scripts/capture_truth_pose.py | 采集 Gazebo 与 AMCL 末点位姿，写入 truth_last_pose.csv |

## 许可

自研部分：Apache License 2.0，全文见 [LICENSE](LICENSE)，第三方组件声明见 [NOTICE](NOTICE)。
各包 `package.xml` 另有 `<license>` 声明的，以包内声明为准。第三方包 `rplidar_ros` 为 BSD、`wpr_simulation2` 为 GPLv3，明细见 [NOTICE](NOTICE)。