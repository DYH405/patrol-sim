# src/

| 分类           | 目录                         | 一句话                                       | 入口                                                  |
|:------------ |:-------------------------- |:----------------------------------------- |:--------------------------------------------------- |
| 主线           | `patrol_simulation`    | Gazebo 世界 + URDF + Nav2 参数 + 启动脚本，整套仿真的入口 | `scripts/gazebo.sh`                                 |
| 主线           | `patrol_mission`         | 巡逻节点：航点列表逐点 `goToPose`、拍照、语音、CSV 记录                    | `ros2 launch patrol_mission patrol.launch.py` |
| 主线           | `patrol_interfaces`    | 拍照/语音两个自定义 srv                            | `srv/*.srv`                                         |
| 主线           | `patrol_speech`             | 语音播报节点                                    | `speech_node`                                       |
| 主线           | `patrol_image`              | 图像抓取/拍照节点                                 | `image_capture_node`                                |
| 旁路           | `patrol_odom_tf`           | IMU 修正旁路：按实测覆盖 `/imu` 协方差、扣除静置零偏后转发 `/imu/fixed`，供 EKF 的 `imu0` 使用 | `imu_covariance_fix`                                |
| 学习备份（**待定**） | `pkg01_backup_20260808_py` | Python 基础示例备份（话题/TF/导航）                   | —                                                   |
| 学习备份（**待定**） | `pkg02_backup_20260811`    | C++ 基础示例备份（节点/服务/Action）                  | —                                                   |
| 第三方          | `rplidar_ros`              | Slamtec 雷达驱动，BSD                          | `launch/`                                           |
| 第三方          | `wpr_simulation2`          | 6-robot 仿真包，GPLv3                         | `launch/`                                           |

主线 5 个：`patrol_simulation` / `patrol_mission` / `patrol_interfaces` / `patrol_speech` / `patrol_image`。

`pkg01_backup_20260808_py`、`pkg02_backup_20260811` 是学习备份，位置待定，不要当主线读。