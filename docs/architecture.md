# 架构与参数归属

本文给「要改这套东西的人」看：包职责、数据流逐条、参数归属（带行号）、地图与航点、IMU/EKF 现状。
README 只留一张流程图和一句指引，凡这里写到的参数，行号都以 `nav2_params_hybrid.yaml` 的当前版本为准。

## 包职责

| 包 | 职责 | 入口 |
|:---|:---|:---|
| `patrol_simulation` | Gazebo 世界 + URDF + Nav2 参数 + 启动脚本，整套仿真的入口 | `scripts/gazebo.sh` |
| `patrol_mission` | 巡逻节点：航点循环、拍照、语音、CSV 记录 | `ros2 launch patrol_mission patrol.launch.py` |
| `patrol_interfaces` | 拍照/语音两个自定义 srv（`CaptureImage`、`SpeechText`） | `srv/*.srv` |
| `patrol_speech` | 语音播报节点，`espeakng` 合成，服务名 `speech_text` | `speech_node` |
| `patrol_image` | 订阅 `/camera/image_raw`，服务 `capture_image` 落盘 | `image_capture_node` |

旁路与其余包（`patrol_odom_tf`、
`pkg01_backup_20260808_py`、`pkg02_backup_20260811`、第三方 `rplidar_ros`/`wpr_simulation2`）见 [../src/README.md](../src/README.md)。

## 定位与导航链路

### AMCL 的输入到底是什么

`amcl` 段为 `nav2_params_hybrid.yaml` L1–L213，段内只有 `scan_topic: scan`（L212）这一个话题输入。

**AMCL 不订阅 `/odom` 话题**。它通过 TF 拿里程计：`odom_frame_id: "odom"`（L146）、
`base_frame_id: "base_footprint"`（L93），即消费 `odom → base_footprint` 这条 TF。
`tf_broadcast: true`（L188）让它反过来发布 `map → odom`，这就是下游与 RViz 看到的定位结果。

这条 TF 由 Gazebo 差速插件发布：`publish_odom` 与 `publish_odom_tf` 见
`urdf/parts/plugins.urdf.xacro` L61–L62，默认值由 `urdf/model.xacro` L21 传入（`default="true"`）。
EKF 场景下 launch 会传 `publish_odom_tf:=false`，把这条 TF 的发布权让给 `robot_localization`，
否则两方抢发同一条 TF，下游会看到跳变。

### 段内其余参数（断言「只有某几个参数」最容易出错，这里列全）

| 参数 | 行 | 作用 |
|:---|:---:|:---|
| `alpha1`~`alpha4` | L85–L88 | 里程计运动模型噪声系数，与运动量成正比；取值理由见段内长注释（含 2026-11-23 降到 0.05 后跟丢的负结果） |
| `laser_max_range` | L114 | 激光最大量程 |
| `max_beams` | L143 | 每次更新取用的波束数 |
| `max_particles` / `min_particles` | L144 / L145 | 粒子数上下限 |
| `recovery_alpha_fast` / `_slow` | L174 / L175 | 随机粒子注入，当前双 0 即关闭 |
| `resample_interval` | L176 | 重采样间隔 |
| `robot_model_type` | L177 | `nav2_amcl::DifferentialMotionModel`，即轮式差速运动模型，靠轮式里程计约束 |
| `sigma_hit` | L187 | 观测模型命中概率标准差 |
| `transform_tolerance` | L189 | `map → odom` 的容忍时间窗 |
| `update_min_a` / `update_min_d` | L190 / L191 | 触发一次滤波更新的最小转角/位移 |
| `scan_topic` | L212 | 唯一的激光话题输入 |

### `odom_topic` 属于谁

`odom_topic: /odom` 在 L219，属 **`bt_navigator` 段（L214 起）**，是 BT 侧读取里程计用的，
不是 AMCL 的输入。同一段还有 `global_frame: map`（L217）、`robot_base_frame: base_link`（L218）。

### 拍照与语音

1. `patrol_node` → `capture_image`(srv) → `image_capture_node` → 落盘 `patrol_images/`。
2. `patrol_node` → `speech_text`(srv) → `speech_node` → 扬声器（`espeakng`）。

### 真值对照

Gazebo `/gazebo/model_states` → `scripts/capture_truth_pose.py` → `experiment_logs/truth_last_pose.csv`。
真值不参与导航，只用于事后算误差；`/amcl_pose` 是被评价对象。

## IMU 与 EKF 现状（2026-12-28 更新）

`/imu` 由 Gazebo 插件发布（`urdf/parts/sensors/imu.urdf.xacro` 内 `libgazebo_ros_imu_sensor.so`），
但**主链路中没有任何节点订阅它**：

1. AMCL 段内没有 `imu_topic`（L1–L213 全段确认），Nav2 的 `nav2_amcl` 也不提供 IMU 输入口；
2. EKF 只在 `launch/ekf_test.launch.py` 里起，主启动走 `launch/gazebo_test.launch.py`，不含 EKF；
3. 该话题在基线路径下的消费者只有 `src/patrol_simulation/scripts/record_30s.sh`（录进 bag），EKF 路径下另由 `imu_covariance_fix` 消费并转发为 `/imu/fixed`。

因此 README 实测表里 A 组（基线）的指标不含 IMU 融合效果，B/B′ 组（EKF 路径）含。`/imu` 进定位链这一路线已经落地：
`ekf_test.launch.py` 里 `/odom` 与 `/imu/fixed` 进 EKF，由 EKF 发布 `odom → base_footprint`（基线路径该 TF 由 Gazebo 差速插件发，融合脚本传 `publish_odom_tf:=false`，避免两个发布者同时发）。

## 启动职责：`gazebo.sh` 与 `run_one_experiment.sh` 互斥

`gazebo.sh`（`src/patrol_simulation/scripts/`）负责起 Gazebo + Nav2 + RViz，前台运行，Ctrl+C 收摊。
`run_one_experiment.sh`（仓库根 `scripts/`）自己依次拉起 Gazebo → Nav2 → RViz → patrol，跑完自动收摊。

两者职责重叠，**不能串起来用**：`run_one_experiment.sh` 的前置检查若发现 `/scan` 或 `/amcl_pose`
已有发布者，会判定为残留并以 `S2 stale_ros_graph` 退出非零码 —— 这是防两套仿真并发的保护，不是 bug。

`run_one_experiment.sh` 的常用变体：

```bash
PATROL_TIMEOUT=1800 bash scripts/run_one_experiment.sh   # 放宽单轮超时（默认 900 s）
ROUNDS=3 bash scripts/run_one_experiment.sh              # 一个进程内连跑 3 轮
RECOVER=1 bash scripts/run_one_experiment.sh             # 检测到残留时自动清理再跑
bash scripts/run_one_experiment.sh --clean-only          # 只清理残留，不启动任何节点
```

注意 `ROUNDS=3` 与 README 实测表里的三次**独立启动**不是一回事：前者是一个进程内连跑三轮，
后者是三次冷启动各跑单轮。README 表里 `max_rounds` 列全为 `1`，属后者。

## 地图与航点

`src/patrol_simulation/maps/my_map.yaml`：

| 项 | 值 |
|:---|:---|
| 图像 | `my_map.pgm`，202×161，P5 灰度 |
| `resolution` | 0.05 m/px |
| `origin` | `[-5.03, -3.99, 0]`（左下角） |
| 覆盖范围 | x −5.03 → 5.07 m（202 × 0.05 = 10.1 m），y −3.99 → 4.06 m（161 × 0.05 = 8.05 m） |
| 航点数 | 10（`patrol_config.yaml` 的 `target_point`，每点 3 值 x/y/yaw） |
| 起点 | `initial_point: [0.0, 0.0, 0.0]` |

## 会过期的地方（2026-12-29 更新）

EKF 已按 B/B′ 路径落地：`launch/ekf_test.launch.py` 把 `/odom` 与 `imu_covariance_fix` 转发的
`/imu/fixed` 送进 `ekf_node`，由 EKF 发布 `odom → base_footprint`，xacro 解析时传
`publish_odom_tf:=false` 停掉差速插件的同一条 TF；README 流程图已按这一状态画，该路保持虚线，
因为主启动 `launch/gazebo_test.launch.py`（`scripts/run_one_experiment.sh` 走这条）不含 EKF，
基线组仍由插件发 TF，`/imu` 在基线路径上只被 `record_30s.sh` 录进 bag。下面三处只在 EKF 进主启动时才需要改：

1. 流程图里 `/imu` → `imu_covariance_fix` → `/imu/fixed` → EKF → TF 这一路虚线变实线；
2. 基线路径的 `/odom` 走向也改为「Gazebo → EKF → `odom → base_footprint` TF → AMCL」；
3. `gazebo_test.launch.py` 需同样传 `publish_odom_tf:=false`（目前只有 `ekf_test.launch.py` 传），
   否则差速插件与 EKF 抢发同一条 TF。