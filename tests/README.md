# 测试平台

阶段1（s1_smoke，冒烟）与阶段2（s2_localization，定位与建图）。不启动 Gazebo，
假设仿真与机器人已经跑起来。

## 怎么跑

```bash
cd ~/ros2_ws/tests
bash run_all.sh                        # 全流程（当前串了 s1、s2）
bash s1_smoke/run.sh                   # 只跑阶段1
bash s2_localization/run.sh            # 只跑阶段2
python3 s1_smoke/checks/topics.py      # 单个探针，可独立跑
python3 s2_localization/checks/tf_map_odom.py
```

前提：已 `source /opt/ros/humble/setup.bash`；需要 `rosgraph_msgs`、`gazebo_msgs`、
`nav_msgs`、`sensor_msgs`、`geometry_msgs`、`tf2_ros`（Humble 默认都有）。
阶段2 还要求 Nav2（AMCL、map_server）已启动。

“一次运行”指执行一次某阶段的 `run.sh`（或 `run_all.sh` 里的该阶段），对应一个
`results/runs/<YYYYMMDD_HHMMSS>/` 目录，并保证：

- 每个 check 只执行一次，只写一份 `result-<check>.json`（s1/s2 各 5 项，s3 3 项）；
- 控制台每个检查只打印一行，结尾只有一行整体结论，不重列单项；
- `current.json` / `results.json` 的 `checks` 里 check 名唯一。

阶段1 的 `cmd_vel` 因此只驱动一次（约 0.3 m）。如果看到两行完全相同的位移值，
那是结果被重复打印，不是跑了两遍。

## 五个检查

| 检查 | 判据 |
|:--|:--|
| `clock` | 订阅 `/clock`，3 秒窗口内新增 ≥2 帧且 sim 时间递增 |
| `model` | `/gazebo/model_states` 的 `name` 里出现 `basic_diff_drive_robot` |
| `topics` | `/scan`、`/odom`、`/imu` 都收到首帧，且 3 秒窗口内各自计数有增量 |
| `tf` | `base_link→lidar_link`、`base_link→imu_link` 两条变换均可查（帧名取自仓库 URDF） |
| `cmd_vel` | 发 `linear.x=0.15` 持续 2 s，`/odom` 位移 > 0.02 m 或航向变化 > 0.02 rad |

注意：`cmd_vel` 会真的移动仿真机器人（约 0.3 m），跑正式实验前不要执行；
它也假设没有别的节点在同时发 `/cmd_vel`。

所有"有没有数据"的判断都用 rclpy 订阅计数，**不走** `ros2 topic echo/list`、
`topic_has_publisher` 这类 daemon 缓存路径（仓库里曾有 4 轮实验因此假 timeout）。
每个探针内部都有超时，外层 `timeout` 只是兜底；超时记 FAIL。

## 阶段2：定位与建图（s2_localization）

按“定位链路探针”顺序执行，前一段失败会直接影响后一段，`actual` 里写明该查什么：

| 段 | 检查 | 判据 | FAIL 时先查 |
|:--|:--|:--|:--|
| 1 | `pose_init` | 向 `/initialpose` 发布 map 系初始位姿（默认 0,0,0） | 发布是否抛异常、话题是否被重映射 |
| 2 | `initialpose_subs` | `/initialpose` 至少 1 个订阅者 | AMCL 是否启动、QoS 是否 reliable |
| 3 | `tf_map_odom` | 20 秒内 `map→odom` 可查 | 初始位姿是否落地、`/scan` 有无数据、粒子是否全灭 |
| 4 | `amcl_pose` | 15 秒内至少 3 条且时间戳递增；停车时先原地 ±0.5 rad 触发更新 | 按 `actual` 分档：无发布者 / 有发布者但 0 条（查 `/scan` 与 amcl 节点）/ QoS 不匹配 |
| 5 | `ate`（可选） | AMCL 与 Gazebo 真值的水平误差均值 ≤0.5 m、最大 ≤1.5 m；停车时同样原地转动触发 | 真值/Codometry 是否可用；无真值时判 SKIP |

段5 与段4 同源：`/amcl_pose` 按发布端 QoS 订阅（发布端 `transient_local` 时不会拿到
留档），没有新鲜位姿时同样原地 ±0.5 rad 触发；`ModelStates` 没有 header，真值时间取
`/clock`，要求 AMCL 的 stamp 与当前仿真时间差 ≤1.5 s（`/clock` 缺失时退回收包时刻），
避免拿旧位姿比当前真值。误差阈值不变。

段4 说明：AMCL 只在位移/转角超过 `update_min_d`(0.25 m) / `update_min_a`(0.2 rad)
时才更新并发布 `/amcl_pose`，车停着不动本来就没有消息。所以收不到时探针会原地转
+0.5 rad 再转回（净转角≈0）主动触发一次，再按原判据（≥3 条且 stamp 递增）判定，
不会用降条数的方式放行。这会有小幅姿态扰动，正式实验前不要跑本阶段；`actual` 里会带
`update_min_d` / `update_min_a` / `set_initial_pose` 的当前值。

段5 无 `/gazebo/model_states` 时判 SKIP，且**不**把整阶段拉成 SKIP；AMCL 没有公开的
似然分数话题，本段只算位置误差，并在 `actual` 里注明。

仓库里的定位链路（已核对）：`map→odom` 只由 Nav2 的 `amcl` 发布（`scripts/gazebo.sh`、
`run_one_experiment*.sh` 调用 `nav2_bringup`，参数 `nav2_params_hybrid.yaml`，地图
`my_map.yaml`）；`patrol_odom_tf` 只把 `/odom` 转成 `odom→base_footprint`，EKF 的
`world_frame: odom`，两者都不碰 `map→odom`。所以段3 能查到 TF、段4 却是 0 条时，
按段4 的 `actual` 依次看：`/amcl_pose` 有没有发布者 → 图中 `amcl` 节点在不在 →
`/scan` 有没有发布者与帧；段4 会自动按发布端 QoS 订阅，若发布端是 `best_effort`
会在 `actual` 里点名“QoS 不匹配”。

退出码与中断行为和阶段1 一致；`run_all.sh` 在 s1 通过后串行执行 s2。

实测（2026-12-01，VM）：五段全 PASS、`exit=0`；段4 收到 5 条 `/amcl_pose`，
段5 ATE 均值 0.024 m、最大 0.029 m。这个数字的前提必须一起看：初始位姿是我们
按真值（world 系）直接发出的，车全程只原地转 ±0.5 rad。它只证明“位姿链路通、
误差量级合理”，**不代表真实定位/建图精度**；精度要在完整跑图、正常运动下另测。

## 阶段3：单目标导航（s3_nav_single，骨架）

旁路式：`run.sh` **不发目标**，只并行启动三个只读观察探针；目标由用户自己的
`stimulus/nav_single.py` 在观察窗口内发出（默认 120 秒，`S3_TIMEOUT` 可调）。

```bash
# 终端 A
cd ~/ros2_ws/tests && bash s3_nav_single/run.sh; echo exit=$?
# 终端 B（120 秒内）
ros2 run <你的包> nav_single        # 或 python3 stimulus/nav_single.py
```

| 检查 | 判据 | 阈值 |
|:--|:--|:--|
| `action_status` | 在 `/navigate_to_pose/_action/status` 观察到目标被接受（非 UNKNOWN），记录最终状态 | 窗口 `S3_TIMEOUT` |
| `feedback` | 收到 `/navigate_to_pose/_action/feedback`，记录 `number_of_recoveries` / `distance_remaining` | recovery > `S3_RECOVERY_FAIL`（默认 3）才 FAIL |
| `plan_path` | `/plan` 非空；起点与当前位姿距离 ≤ `S3_START_TOL`（0.5 m）；有目标时末端偏差 ≤ `S3_GOAL_TOL`（0.75 m） | 同上，均可环境变量覆盖 |

“到点偏差”的目标来源：`stimulus/goal.json` 的 `{"x":..,"y":..}`，或单跑探针时
`--goal x,y`。没有目标时只记录末端坐标，不判偏差。`stimulus/` 归用户维护，
平台不代写 `nav_single.py`；骨架只立字段与阈值，判据细节可再调。

现状：只有旁路骨架（`run.sh` + `observe/` 三个探针），主动式的
`stimulus/nav_single.py` **尚未完成、也未跑过**。`run_all.sh` 因此不自动串 s3：
它需要人工在另一个终端发目标，自动串只会空等到超时；单独运行
`bash s3_nav_single/run.sh` 即可。

## 退出码

| 码 | 含义 |
|:--|:--|
| 0 | PASS |
| 2 | FAIL |
| 3 | SKIP |
| 130 | 中断（Ctrl-C） |

`s1_smoke/run.sh`、`s2_localization/run.sh` 汇总后返回整体码（任一 FAIL 即 2；
无 FAIL 但有非可选 SKIP 则 3）；`run_all.sh` 按阶段串接，任一阶段非 0 立即退出并透传该码。

## 预检与中断

- 入口预检（`lib/precheck.py`）：5 秒内 `/clock` 与 `/odom` 都收不到帧时，整阶段判 SKIP，
  打印“系统未启动：先起 Gazebo 和主程序，再跑本阶段”，不再让 5 个检查挨个 FAIL。
  单跑某个探针时，缺数据同样会把这句附在 `actual` 后面。
- Ctrl-C：`run.sh` 捕获 INT/TERM，0.3 秒内对本检查及其子进程先 TERM 后 KILL，
  整体退出码 130；`results/current.json` 的 `verdict` 写 `INTERRUPTED`
  并带 `interrupted_check`，不会记成 PASS/FAIL。已完成的单项结果仍保留在 `checks` 里。

## results 结构

```
tests/results/
├── current.json              # 最近一次运行（同一个 JSON 的副本）
└── runs/<YYYYMMDD_HHMMSS>/
    ├── results.json          # 本轮的汇总
    ├── result-<check>.json   # 每项检查的单项结果
    └── <check>.log           # 每项检查的 stdout/stderr
```

单项字段（schema 只在 `lib/record.py` 定义）：
`stage`、`check`、`expected`、`actual`、`elapsed`（秒）、`verdict`、`log`（日志文件名）。

自证约束：`finalize` 发现同名 check 重复会直接报错退出（record.py 退出码 4，不静默去重）；
`run.sh` 收尾还会校验 `result-*.json` 条数必须为 5，否则整体判 FAIL。
每个阶段用自己的 check 名单（`--checks`）汇总；`--optional` 里的 check 判 SKIP 不影响整体。

`tests/results/` 已在 `.gitignore` 中，运行产物不入库。

## 目录

```
tests/
├── run_all.sh
├── s1_smoke/
│   ├── run.sh
│   └── checks/{clock,model,topics,tf,cmd_vel}.py
├── s2_localization/
│   ├── run.sh
│   └── checks/{pose_init,initialpose_subs,tf_map_odom,amcl_pose,ate}.py
├── s3_nav_single/
│   ├── run.sh
│   ├── observe/{action_status,feedback,plan_path}.py
│   └── stimulus/     # 用户维护：nav_single.py（可选 goal.json）
├── lib/{probe,record,precheck}.py
├── results/          # 运行后生成
└── README.md
```
