# 测试平台

阶段1（s1_smoke）冒烟检查。不启动 Gazebo，假设仿真与机器人已经跑起来。

## 怎么跑

```bash
cd ~/ros2_ws/tests
bash run_all.sh          # 全流程（当前只有 s1）
bash s1_smoke/run.sh     # 只跑阶段1
python3 s1_smoke/checks/topics.py   # 单个探针，可独立跑
```

前提：已 `source /opt/ros/humble/setup.bash`；需要 `rosgraph_msgs`、`gazebo_msgs`、
`nav_msgs`、`sensor_msgs`、`geometry_msgs`、`tf2_ros`（Humble 默认都有）。

“一次运行”指执行一次 `s1_smoke/run.sh`（或 `run_all.sh` 里的该阶段），对应一个
`results/runs/<YYYYMMDD_HHMMSS>/` 目录，并保证：

- 每个 check 只执行一次，只写一份 `result-<check>.json`，5 项共 5 份；
- 控制台每个检查只打印一行，结尾只有一行整体结论，不重列单项；
- `current.json` / `results.json` 的 `checks` 里 check 名唯一。

`cmd_vel` 因此只驱动一次（约 0.3 m）。如果看到两行完全相同的位移值，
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
每个探针内部都有超时，外层 `timeout 60` 只是兜底；超时记 FAIL。

## 退出码

| 码 | 含义 |
|:--|:--|
| 0 | PASS |
| 2 | FAIL |
| 3 | SKIP |
| 130 | 中断（Ctrl-C） |

`s1_smoke/run.sh` 汇总后返回整体码（任一 FAIL 即 2；无 FAIL 但有 SKIP 则 3）；
`run_all.sh` 按阶段串接，任一阶段非 0 立即退出并透传该码。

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

`tests/results/` 已在 `.gitignore` 中，运行产物不入库。

## 目录

```
tests/
├── run_all.sh
├── s1_smoke/
│   ├── run.sh
│   └── checks/{clock,model,topics,tf,cmd_vel}.py
├── lib/{probe,record,precheck}.py
├── results/          # 运行后生成
└── README.md
```
