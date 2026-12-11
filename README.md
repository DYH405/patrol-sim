# patrol-sim

室内巡检小车：Gazebo 里跑 Nav2 + AMCL 的差速底盘，按配置航点（当前 10 个）自主巡逻、
到点拍照、收摊，并给出与真值的末端误差。全程由 `scripts/run_one_experiment.sh` 一条命令完成，
另有本地网页看板可看话题频率、TF 链与 Nav2 生命周期。

<!-- 数据来源：experiment_logs/patrol_runs.csv、experiment_logs/truth_last_pose.csv、docs/experiments/UNATTENDED_CLOSURE_20261128.md 7.5（2026-11-28 三次实跑）、docs/experiments/EKF_AB_20261129.md（2026-11-29 A/B/B′ 各三轮）。标注「待验证」的条目尚无实测数据支撑。 -->

重点在**可复算**，不在功能本身：每轮都记录可重算的指标
（末点误差、耗时、RTF、图片数、退出码），改参数是否成立
依靠 `patrol_runs.csv` 的逐轮行和 `docs/experiments/` 的单变量归档。
正结果和负结果都留在仓库里。

个人项目，当前只在本机进行验证，**未经从零安装验证**，暂无实车数据。

## 它能做什么

1. 按 `patrol_config.yaml` 的 `target_point` 逐点导航，一轮跑完全部航点；到达后调用拍照服务并落盘。
2. 单点失败重试 2 次（`nav_retry_count`），仍失败按 `nav_fail_action: skip` 跳过该点，不阻塞整轮。
3. 每轮落一组可复核的数字：航点数、图片数、末点定位误差、航向误差、仿真耗时、墙钟耗时、RTF、退出码。

### 真值从哪来

误差不是 AMCL 自报的。每轮末点的**真值取自 Gazebo 的 `/gazebo/model_states`**，
与 `/amcl_pose` 并排比对，两条原始坐标都落在 `experiment_logs/truth_last_pose.csv`。
真值不参与导航，只在事后算误差——避免「用定位评价定位」。

<!-- 待补：一张总览图（Gazebo 场景 / RViz 中的地图+轨迹截图） -->

## 实测结果

> 下面这组数据来自**三次独立冷启动**：每次只跑一轮（`max_rounds: 1`），
> 三次之间重新起停整套仿真，全程无人工干预。
> 它证明的是「三次冷启动都成功」，**不是**「一个进程连跑三轮」——
> 后者需 `ROUNDS=3` 才能测，本文没有这项数据。

2026-11-28 10:29–10:42，同一配置，未改任何文件与参数，RViz 保持开启：

| `run_id`             |  航点 |  图片 | `pos_err_m` | `yaw_err_deg` | `total_time_s` | 墙钟 s |  RTF  | 收摊                 | exit |
| :------------------- | :---: | :---: | :---------: | :-----------: | :------------: | :----: | :---: | :------------------- | :--: |
| `20261128_102949_r1` | 10/10 | 10/10 |    0.0375   |      4.47     |      207.6     |  211   | 0.984 | clean（TERM 快路径） |   0  |
| `20261128_103411_r1` | 10/10 | 10/10 |    0.0149   |      1.89     |      206.0     |  208   | 0.990 | clean（KILL 慢路径） |   0  |
| `20261128_103842_r1` | 10/10 | 10/10 |    0.0171   |      0.06     |      197.1     |  199   | 0.990 | clean（KILL 慢路径） |   0  |

三次极差：`pos_err` 0.0226 m、`yaw_err` 4.41°、`total_time_s` 10.5 s、墙钟 12 s。

**口径**

1. `pos_err_m` = 末点 `hypot(amcl_x - gt_x, amcl_y - gt_y)`；真值取 `/gazebo/model_states`，AMCL 取 `/amcl_pose`，两列原始坐标落在 `experiment_logs/truth_last_pose.csv`。
2. `yaw_err_deg` = `degrees(wrap_pi(amcl_yaw - gt_yaw))`，先归一化到 ±180° 再换算，避免 ±π 跳变被记成 360° 级误差。
3. `total_time_s` 是仿真钟（`use_sim_time=true`）；与墙钟的差额即仿真滞后，RTF 已单列。
4. 这 3 次是**同一时段**的重复性复测，只证明「当前配置在同一天内可重复」；跨时段比较不能用这组小极差，需用合并样本的保守阈值，见 [UNATTENDED_CLOSURE_20261128.md](docs/experiments/UNATTENDED_CLOSURE_20261128.md) 7.5。
5. 样本量 n=3，不足以支撑「任意环境都稳定」的说法。

### 定位链路对照（2026-11-29）

同一张地图、同一组航点、同一份 Nav2 与 AMCL 参数，只改定位链路，每组 3 轮独立冷启动：

| 组 | 定位链路 | 位置均值 m | yaw 均值 ° |
| :-- | :--- | :-------: | :-------: |
| A | 不用 EKF，插件发 `odom→base_footprint` |   0.139   |   3.12    |
| B | EKF，`odom0` 只取速度 |   0.143   |   3.77    |
| B′ | EKF，`odom0` 取速度 + 姿态 |   0.144   |   3.27    |

位置三组互相重叠（0.137~0.152），无法分辨。yaw 上 B 组三轮最小 3.51 高于 A 组三轮最大 3.43，两组没有交叉；B′ 补回姿态观测后落到 3.13~3.39，与 A 组区间重合。

原因是 B 组把编码器已经算好的姿态观测丢掉，改用「odom + IMU 两路角速度」重新积分一次，重新积分必然劣于原来那次。**所以这组配置下融合的贡献是「没有变坏」，不是「变好」**——无打滑的仿真里编码器本身就足够准，IMU 与融合的用武之地在打滑与轮径磨损的真实底盘上，本仓库没有实车数据，不做外推。明细、机制与复算命令见 [EKF_AB_20261129.md](docs/experiments/EKF_AB_20261129.md)。

## 快速开始

一条命令跑完：前置检查 → Gazebo → Nav2 → RViz → patrol → 收摊，结束时打印本轮日志目录 `experiment_logs/run_one_<时间戳>`（即本轮 `run_id`）与 `summary` 行。

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
bash scripts/run_one_experiment.sh
```

脚本里的工作目录是硬编码的 `/home/robot/ros2_ws`，`cd ~/ros2_ws` 只在 `~` 解析为 `/home/robot` 时对得上；换机器得先改脚本头部的 `WS=`。

连跑多轮用环境变量：`ROUNDS=3 bash scripts/run_one_experiment.sh`（默认 `ROUNDS=1`）。融合路径换成 `run_one_experiment_ekf.sh`，流程相同，差别只在多起 `imu_covariance_fix` 与 `ekf_node`，并在 S2.3 做零偏标定与 `/imu/fixed` 自检，标定失败直接报错退出。

不要先起 `gazebo.sh` 再跑脚本：前置检查发现 `/scan` 或 `/amcl_pose` 已有发布者会判为残留，以 `S2 stale_ros_graph:scan_or_amcl_published`（exit 5）退出。超时、残留清理等变体见 [docs/architecture.md](docs/architecture.md)。

### 结果落在哪

| 路径 | 内容 |
|:---|:---|
| `experiment_logs/patrol_runs.csv` | 每轮一行：`total_goals`/`succeeded`/`failed`/`timeout`/`total_time_s`/`note` |
| `experiment_logs/truth_last_pose.csv` | 每轮末点真值与 AMCL 位姿（`gt_x`/`gt_y`/`gt_yaw`/`amcl_x`/`amcl_y`/`amcl_yaw`） |
| `patrol_images/` | 每个航点一张 PNG |
| `experiment_logs/run_one_<时间戳>/` | 本轮 `gazebo.log`/`nav2.log`/`patrol.log`/`rviz.log`/`pose_trace.csv`；融合路径另有 `run.log`（判据执行记录）与失败时的 `fail.log`（失败步与现场） |

### 起监控看板（可选，建议开着）

```bash
cd ~/ros2_ws && source install/setup.bash
python3 tools/monitor/collector.py --serve 8000 --static-dir tools/monitor/web
```

浏览器打开 `http://localhost:8000/static/`（从宿主机访问就用虚拟机 IP）。看板每秒轮询一次，看话题频率、TF 链、Nav2 生命周期和关键进程；数据超过 3 秒没更新会整页转灰并注明中断时长，不会拿旧数据接着显示——仿真卡住时它显示的是"卡住"，不是"一切正常"。

只想取一次快照：`python3 tools/monitor/collector.py --once --window 5`，结果打印到终端并写入 `tools/monitor/out/latest.json`。

## 目录结构

```text
ros2_ws/
├── src/                  # patrol_* 等 ROS 2 包，职责见 docs/architecture.md
├── scripts/              # 实验执行：跑一轮、批量、复算
├── tools/                # 本地监控：collector.py + web/ 网页看板，不参与实验流程
├── tests/                # 健康判定（冒烟），与 scripts/ 分工：只判活不跑实验
│   ├── run_all.sh        #   一级：按阶段串接全流程
│   ├── s1_smoke/         #   阶段1 冒烟，五个探针在 checks/
│   ├── s2_localization/  #   阶段2 定位与建图，五段顺序执行
│   ├── s3_nav_single/    #   阶段3 单目标导航（骨架，需人工发目标）
│   ├── lib/              #   probe / record / precheck
│   └── results/          #   运行产物，运行时生成，不进 git
├── docs/
├── experiment_logs/
├── patrol_images/        # 每个航点一张 PNG，运行时生成
└── README.md
```

## 测试平台（tests/）

健康判定，不跑实验、不写实验数据，与 `src/`、`scripts/` 平级按阶段组织。

```bash
cd ~/ros2_ws/tests
bash s1_smoke/run.sh           # 阶段1：冒烟
bash s2_localization/run.sh    # 阶段2：定位与建图（需 Nav2 已起）
bash run_all.sh                # 串 s1、s2
```

退出码：`0` PASS、`2` FAIL、`3` SKIP（系统未启动）、`4` 结果重复、`130` 中断。入口先做 5 秒预检，`/clock` 与 `/odom` 都收不到帧时整阶段判 SKIP。

阶段2 已实测通过（2026-12-01，五段全 PASS），但初始位姿是按真值直发的、车全程只原地转，只证明链路通与误差量级合理，不代表定位/建图精度。阶段3（单目标导航）目前只有骨架，需人工发目标，`run_all.sh` 不串；s4/s5 是计划。逐项判据与失败排查见 [tests/README.md](tests/README.md)。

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

  P -->|"/capture_image"| IMG["patrol_vision"]
  P -->|"/speech_text"| SPK["patrol_speech"]

  GZ -.->|"/model_states"| TR["capture_truth_pose<br/>真值对照"]
  GZ -.->|"/imu"| REL["imu_covariance_fix<br/>零偏标定 + 协方差覆盖"]
  REL -.->|"/imu/fixed"| EKF["EKF<br/>仅 ekf 路径启用"]
  EKF -.->|"odom→base_footprint TF<br/>取代插件的那条"| AMCL
```

实线是主链路，虚线是旁路。注意 `odom→base_footprint` 有两个可能的发布者：基线路径由 Gazebo 差速插件发，融合路径由 EKF 发，两者同时发会让 RViz 里车身来回抽，所以融合脚本给插件传 `publish_odom_tf:=false`。`/imu` 在基线路径上仍然没有消费者。

包职责、每个参数的归属与行号、地图与航点数值都在 [docs/architecture.md](docs/architecture.md)。

## 工程方法

1. **真值对照**：真值只在轮末比对一次，不进入导航回路，避免反馈污染误差。
2. **固定协议**：每轮跑满配置航点数；跑前不改参数，跑后只记录，不在同一轮里换变量。
3. **无效轮判定**：单步跳变 > 1 m、末点误差 > 0.5 m、出现 lethal 且未跑完全部目标等，判 invalid，不混进均值。
4. **收摊验证**：进程组、话题发布者、共享内存三项都要清；清完才允许下一轮启动。
5. **图片对齐**：跑前取一次文件快照、跑后取一次，用差集算本轮新图数；因此 10 个航点对应 10 张，历史图片不干扰计数。
6. **时间口径**：耗时同时记仿真钟与墙钟，跨运行比较先换算 RTF。
7. **运行可观测**：监控看板只读话题、TF、lifecycle 与进程状态，不改参数、不发目标，可随时开停，不影响本轮结果。

## 已知限制

1. **默认启动不走融合**：`gazebo_test.launch.py` 仍由差速插件发 `odom→base_footprint`，EKF 只在 `ekf_test.launch.py`（即 `run_one_experiment_ekf.sh`）里启用，`/imu` 在基线路径上没有消费者。
2. **融合没有测出收益**：见上表，B 略差、B′ 回到 A 水平。无打滑、编码器足够准的仿真里，EKF 没有可修正的对象；要把融合做出收益，得先引入打滑或轮速误差这类真实扰动源，本仓库暂无。
3. **样本量小**：目前可引用的重复性数据是 n=3（同日同时段），不能外推到其他时段或环境。
4. **收摊快慢路径不稳定**：同一配置下出现过 TERM 快路径与 KILL 慢路径（相差约 10 s）；融合路径另有 daemon 重建超时导致的约 20 s 慢路径。不影响正确性，但会放大耗时波动。
5. **未在实物平台验证**：<!-- 待补：实车迁移进度与差异数据 -->
6. **Nav2 启动时序**：曾出现只加载 3 个组件即停摆、patrol 卡在等 `amcl/get_state`。根因是互等：AMCL 要先收到 `/initialpose` 才发 `map→odom`，global_costmap 依赖这帧才能激活，patrol 若先等 Nav2 ACTIVE 就成了三方死锁；反过来提早发目标又会被 `bt_navigator` 拒——它在 configure 阶段就注册了 action server。现在 patrol 先发初始位姿直到 AMCL 确认，再等三个节点 ACTIVE，最后发第一个目标；脚本 S3 只查 action server 存在、不等 lifecycle。记录见 [BUGLOG.md](BUGLOG.md) 2026-11-28 条。
7. **看板只在本机/局域网**：collector 是本地 HTTP 服务，没有鉴权，不要暴露到公网；宿主机访问需在 VM 网络里做端口转发。

## 依赖

依赖以各 `package.xml` 为准（Nav2、`gazebo_ros_pkgs`、`slam_toolbox` 等），未提供 rosdep 验证过的安装步骤。

ROS 之外只有一项：`patrol_speech` 直接 `import espeakng`，不在 ROS 依赖体系内，包名与安装方式需自行确认。

两个细节：`gazebo.sh` 的 `headless:=true` 是未声明参数、会被忽略；`patrol.launch.py` 的图片目录由 `PATROL_IMG_DIR` 指定，默认 `/home/robot/ros2_ws/patrol_images/`。

目录名与仓库名不一致是有意为之。包内路径由 `config/paths.env` 统一，`patrol_node.py` 的默认值只作不经 launch 时的兜底，但 `scripts/` 下仍有硬编码路径，改目录名要一并替换。

## 文档索引

| 文件 | 内容 |
|---|---|
| [HANDOFF.md](HANDOFF.md) | 现状 |
| [BUGLOG.md](BUGLOG.md) | 踩坑与负结果 |
| [docs/architecture.md](docs/architecture.md) | 包职责、数据流逐条、参数归属（带行号）、地图与航点、IMU/EKF 现状 |
| [docs/](docs/) | 实验记录与索引 |
| [docs/experiments/UNATTENDED_CLOSURE_20261128.md](docs/experiments/UNATTENDED_CLOSURE_20261128.md) | 无人值守闭环加固归档与噪声底判据 |
| [docs/experiments/EKF_AB_20261129.md](docs/experiments/EKF_AB_20261129.md) | A/B/B′ 定位链路对照：组定义、指标口径、机制、复算命令 |
| [scripts/analyze_pose_trace.py](scripts/analyze_pose_trace.py) | 从 `pose_trace.csv` 复算全部定位指标 |

## 许可

自研部分：Apache License 2.0，全文见 [LICENSE](LICENSE)，第三方组件声明见 [NOTICE](NOTICE)。
各包 `package.xml` 另有 `<license>` 声明的，以包内声明为准。第三方包 `rplidar_ros` 为 BSD、`wpr_simulation2` 为 GPLv3，明细见 [NOTICE](NOTICE)。