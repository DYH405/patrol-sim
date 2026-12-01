# patrol-sim

室内巡检小车：Gazebo 里跑 Nav2 + AMCL 的差速底盘，按 10 个航点自主巡逻、到点拍照，每轮结束自动收摊并给出与真值的误差。

<!-- 数据来源：experiment_logs/patrol_runs.csv、experiment_logs/truth_last_pose.csv、docs/experiments/UNATTENDED_CLOSURE_20261128.md 7.5（2026-11-28 三次实跑）、docs/experiments/EKF_AB_20261129.md（2026-11-29 A/B/B′ 各三轮）。标注「待验证」的条目尚无实测数据支撑。 -->

定位是「实验台」而不是「成品系统」，理由是仓库的价值在可复算的前后差异：参数改动是否成立，只能看 `patrol_runs.csv` 的逐轮实测行和 `docs/experiments/` 的单变量对照归档；只看代码无法判断某个阈值是否有效，也无法排除「跑通一次」的偶然性。

个人项目，**未经从零安装验证**，仓库用于阅读/复盘。

## 它能做什么

1. 按 `patrol_config.yaml` 的 `target_point` 逐点导航，一轮 10 个点；到达后调用拍照服务并写入记录。
2. 三次**独立启动**、每次只跑单轮（`max_rounds: 1`）、全程无人工干预。这证明的是「三次冷启动都成功」，**不是**「一个进程连跑三轮」——后者需 `ROUNDS=3` 才能测，本文没有这项数据。
3. 每轮产出可复核的数字：末点定位误差、航向误差、仿真耗时、墙钟耗时、图片数、RTF，以及是否干净退出（exit code）。
4. 失败处理：单点导航失败重试 `nav_retry_count` 次（当前 2），仍失败按 `nav_fail_action: skip` 跳过该点，不阻塞整轮。
5. 仿真真值来自 Gazebo 的 `/gazebo/model_states`，不依赖 AMCL 自报位置。

<!-- 待补：一张总览图（Gazebo 场景 / RViz 中的地图+轨迹截图） -->

## 实测结果

2026-11-28 10:29–10:42，同一配置**独立启动 3 次**（每次 `max_rounds: 1`，三次之间重新起停整套仿真），未改任何文件与参数，RViz 保持开启：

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

两条路径**互斥**，不要混用。

### 路径 A：无人值守跑一轮（推荐）

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
bash scripts/run_one_experiment.sh        # 基线路径（A 组）：定位不经 EKF
bash scripts/run_one_experiment_ekf.sh    # 融合路径（B/B′）：起 EKF 接管 odom→base_footprint
```

两个脚本流程一致（Gazebo → Nav2 → RViz → patrol → 收摊，并打印 `run_id`），差别只在后者多起 `imu_covariance_fix` 与 `ekf_node`，并在 S2.3 做零偏标定与 `/imu/fixed` 自检；标定失败会原地报错退出，不会带着无效的融合标签继续跑。

**不要先起 `gazebo.sh` 再跑它**：脚本的前置检查发现已有发布者时会判为残留并以 `S2 stale_ros_graph` 退出非零码，这是防两套仿真并发的保护。

### 路径 B：手动观察（要在 RViz 里看过程）

```bash
bash src/patrol_simulation/scripts/gazebo.sh            # 起 Gazebo+Nav2+RViz，前台，Ctrl+C 收
bash src/patrol_simulation/scripts/gazebo.sh --no-rviz  # 只想跑数据

# 另开终端
ros2 launch patrol_mission patrol.launch.py                    # 开始巡逻，用 yaml 里的 max_rounds
ros2 launch patrol_mission patrol.launch.py max_rounds:=3      # 显式覆盖轮数
```

超时、连跑轮数、残留清理等变体见 [docs/architecture.md](docs/architecture.md)。

### 结果落在哪

| 路径 | 内容 |
|:---|:---|
| `experiment_logs/patrol_runs.csv` | 每轮一行：`total_goals`/`succeeded`/`failed`/`timeout`/`total_time_s`/`note` |
| `experiment_logs/truth_last_pose.csv` | 每轮末点真值与 AMCL 位姿（`gt_x`/`gt_y`/`gt_yaw`/`amcl_x`/`amcl_y`/`amcl_yaw`） |
| `patrol_images/` | 每个航点一张 PNG |
| `experiment_logs/run_one_<时间戳>/` | 本轮 `gazebo.log`/`nav2.log`/`patrol.log`/`rviz.log`/`pose_trace.csv`；融合路径另有 `run.log`（判据执行记录）与失败时的 `fail.log`（失败步与现场） |

### 在线看板（演示数据）

介绍页与看板已合并成一个在线站点，手机和桌面浏览器都能打开，看板每 3 秒刷新；当前展示的是**演示数据**，真实结果的回传方式尚未确定。链接待补（`TODO: 粘贴分享链接`），两页结构、对外口径与已知限制见 [docs/operations/ONLINE_DASHBOARD.md](docs/operations/ONLINE_DASHBOARD.md)。

## 目录结构

```text
ros2_ws/
├── src/              # patrol_* 等 ROS 2 包（职责见 docs/architecture.md）
├── scripts/          # 实验执行脚本：跑一轮、批量、复算
├── tests/            # 健康判定（冒烟），与 src/、scripts/ 平级
│   ├── run_all.sh            # 一级：全流程入口，按阶段串接
│   ├── s1_smoke/             # 二级：阶段1 总脚本
│   │   ├── run.sh
│   │   └── checks/           # 三级：五个 Python 探针
│   │       ├── clock.py
│   │       ├── model.py
│   │       ├── topics.py
│   │       ├── tf.py
│   │       └── cmd_vel.py
│   ├── s2_localization/      # 二级：阶段2（定位与建图）
│   │   ├── run.sh
│   │   └── checks/
│   │       ├── pose_init.py
│   │       ├── initialpose_subs.py
│   │       ├── tf_map_odom.py
│   │       ├── amcl_pose.py
│   │       └── ate.py
│   ├── s3_nav_single/        # 二级：阶段3（单目标导航，旁路式，骨架）
│   │   ├── run.sh
│   │   ├── observe/          # action 状态 / 反馈 / 路径
│   │   └── stimulus/         # 用户维护：自己的 nav_single.py
│   ├── lib/                  # probe（轮询/超时）、record（结果 JSON）、precheck（系统预检）
│   └── results/              # 运行产物，不进 git
├── docs/
├── experiment_logs/
└── README.md
```

## 测试平台（tests/）

目前实现了阶段1（`s1_smoke` 冒烟）、阶段2（`s2_localization` 定位与建图）和
阶段3 的骨架（`s3_nav_single` 单目标导航，旁路式，目标由你维护的
`stimulus/nav_single.py` 发出），`s4`/`s5` 是后续计划。阶段2 已实测通过（五段全
PASS、`exit=0`）；阶段3 的主动式 `nav_single.py` 未完成、未跑过，`run_all.sh`
不串 s3（需要人工发目标）。

```bash
cd ~/ros2_ws/tests
bash s1_smoke/run.sh                 # 只跑阶段1
bash s2_localization/run.sh          # 只跑阶段2（需要 Nav2 已起）
bash run_all.sh                      # 全流程入口（当前串了 s1、s2）
python3 s1_smoke/checks/topics.py    # 单跑某个 check
```

入口先做 5 秒预检：`/clock` 与 `/odom` 都收不到帧时整阶段判 SKIP，不再逐项 FAIL。

| 退出码 | 含义 |
| :-- | :-- |
| 0 | PASS |
| 2 | FAIL |
| 3 | SKIP（系统未启动） |
| 4 | 结果重复（汇总拒绝，见 `lib/record.py`） |
| 130 | Ctrl-C 中断（`current.json` 记为 `INTERRUPTED`） |

阶段1 五个检查：

| 检查 | 判据 |
| :-- | :-- |
| `clock` | `/clock` 在 3 秒窗口内持续推进 |
| `model` | `/gazebo/model_states` 里含 `basic_diff_drive_robot` |
| `topics` | `/scan`、`/odom`、`/imu` 均收到帧且 3 秒内计数有增量 |
| `tf` | `base_link→lidar_link`、`base_link→imu_link` 两条变换可查 |
| `cmd_vel` | 发 `linear.x=0.15` 两秒后，`/odom` 位移 > 0.02 m 或航向变化 > 0.02 rad |

阶段2 按定位链路顺序执行，任一段失败会写清下一步该查什么：

| 段 | 检查 | 判据 |
| :-- | :-- | :-- |
| 1 | `pose_init` | 向 `/initialpose` 发出 map 系初始位姿 |
| 2 | `initialpose_subs` | `/initialpose` 至少有一个订阅者（AMCL） |
| 3 | `tf_map_odom` | 20 秒内 `map→odom` 可查 |
| 4 | `amcl_pose` | 15 秒内至少 3 条且时间戳递增；停车不更新时会原地转 ±0.5 rad 触发 |
| 5 | `ate`（可选） | 与 Gazebo 真值的水平误差均值 ≤0.5 m、最大 ≤1.5 m；同样原地转动触发；无真值时 SKIP |

实测（2026-12-01，VM）：五段全 PASS、`exit=0`；段4 收到 5 条 `/amcl_pose`，
段5 ATE 均值 0.024 m、最大 0.029 m。前提：初始位姿按真值直接发出，车全程只原地
转 ±0.5 rad，只证明链路通、误差量级合理，**不代表真实定位/建图精度**。
AMCL 停车不更新（`update_min_d` 0.25 m / `update_min_a` 0.2 rad）是本阶段的已知
行为，段4/段5 的转动会带来小幅姿态扰动，正式采数据前不要跑阶段2。

细节与失败排查见 [tests/README.md](tests/README.md)。

```text
tests/results/
├── current.json              # 最近一次运行
└── runs/<YYYYMMDD_HHMMSS>/
    ├── results.json          # 本轮汇总
    ├── result-<check>.json   # 单项结果（每项一份）
    └── <check>.log           # 单项日志
```

`tests/results/` 已加入 `.gitignore`，运行产物不进 git。判活一律走 rclpy 订阅计数，不用 `ros2 topic echo/list` 这类 daemon 缓存路径。

分工：`scripts/` 负责实验执行（起仿真、跑轮次、产出 CSV），`tests/` 只做健康判定，不跑实验、不写实验数据。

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

1. **真值对照**：用 Gazebo 的 `/gazebo/model_states` 作为位置真值，与 `/amcl_pose` 逐点比对，避免「用定位评价定位」。
2. **固定协议**：每轮跑满配置航点数；跑前不改参数，跑后只记录，不在同一轮里换变量。
3. **无效轮判定**：单步跳变 > 1 m、末点误差 > 0.5 m、出现 lethal 且未跑完全部目标等，判 invalid，不混进均值。
4. **收摊验证**：进程组、话题发布者、共享内存三项都要清；清完才允许下一轮启动。
5. **图片对齐**：跑前取一次文件快照、跑后取一次，用差集算本轮新图数；因此 10 个航点对应 10 张，历史图片不干扰计数。
6. **时间口径**：耗时同时记仿真钟与墙钟，跨运行比较先换算 RTF。

## 已知限制

1. **默认启动不走融合**：`gazebo_test.launch.py` 仍由差速插件发 `odom→base_footprint`，EKF 只在 `ekf_test.launch.py`（即 `run_one_experiment_ekf.sh`）里启用，`/imu` 在基线路径上没有消费者。
2. **融合没有测出收益**：见上表，B 略差、B′ 回到 A 水平。无打滑、编码器足够准的仿真里，EKF 没有可修正的对象；要把融合做出收益，得先引入打滑或轮速误差这类真实扰动源，本仓库暂无。
3. **样本量小**：目前可引用的重复性数据是 n=3（同日同时段），不能外推到其他时段或环境。
4. **收摊快慢路径不稳定**：同一配置下出现过 TERM 快路径与 KILL 慢路径（相差约 10 s）；融合路径另有 daemon 重建超时导致的约 20 s 慢路径。不影响正确性，但会放大耗时波动。
5. **未在实物平台验证**：<!-- 待补：实车迁移进度与差异数据 -->
6. **Nav2 容器偶发启动失败**：曾出现只加载 3 个组件即停摆、patrol 卡在等 `amcl/get_state`，重启即恢复；未定位到根因，记录见 [BUGLOG.md](BUGLOG.md) 2026-11-28 条。

## 依赖

依赖以各 `package.xml` 为准（Nav2、`gazebo_ros_pkgs`、`slam_toolbox` 等），未提供 rosdep 验证过的安装步骤。

ROS 之外的额外依赖：`patrol_speech` 直接 `import espeakng`（Python 包，不在 ROS 依赖体系内，包名与安装方式请自行确认）。

两个已知细节：

1. `gazebo.sh` 里 `headless:=true` 是未声明参数、会被忽略。
2. `patrol.launch.py` 的图片目录改由 `PATROL_IMG_DIR` 指定，默认值为 `/home/robot/ros2_ws/patrol_images/`，路径不同时设该环境变量即可。

仓库名与目录名 `~/ros2_ws` 不一致是有意为之：排除 `docs/`、`.git` 与本段，代码中仍有 32 处（15 个文件），其中 27 处仍是硬编码（`scripts/` 与 `patrol_simulation/scripts/`），5 处为 `paths.env` 与默认值兜底；文档中另有 42 处（9 个文件）提及，改目录名需同步替换。包内路径由 `config/paths.env` 统一，`patrol_node.py` 默认值仅作不经 launch 兜底；ament 只按 `package.xml` 索引。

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