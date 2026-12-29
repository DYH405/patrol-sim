| 文件 | 状态 | 主要功能 | 日期 |
|:---|:---|:---|:---|
| tools/monitor/collector.py | 新增 | ROS2 运行状态采集器：每秒采集进程、话题、TF、导航和系统资源，输出带四色标记的状态快照 JSON，支持单次采集、常驻 HTTP 服务、回放样例、挂载静态页面等运行方式。 | 2026-12-10 |
| tools/monitor/web/index.html | 新增 | 监控主页面：每秒读取 /latest.json，用四色状态展示接入自检、系统拓扑、话题频率、TF 链、导航和事件时间线。 | 2026-12-10 |
| tools/monitor/web/simple.html | 新增 | 简版对照页面：同样读取 /latest.json，用总状态横幅和分区表格呈现进程、话题、TF、导航等状态，供快速核对。 | 2026-12-10 |
| tools/monitor/examples/sample_normal.json | 新增 | 接口样例（正常状态）：与采集器输出同结构，可直接用于离线预览页面和 --replay。 | 2026-12-10 |
| tools/monitor/examples/sample_nav2_down.json | 新增 | 接口样例（Nav2 未启动）：展示红色故障告警的样子，用于故障展示和页面联调。 | 2026-12-10 |
| tools/monitor/.gitignore | 新增 | 让 Git 忽略采集器默认输出目录 out/，避免运行生成的快照被提交。 | 2026-12-10 |
| src/patrol_simulation/scripts/gazebo.sh | 修改 | 一键启动 Gazebo、Nav2、RViz 的脚本；本次加入启动巡逻任务，并补上 Ctrl+C 时的巡逻关闭逻辑，旧版备份为 gazebo.sh.bak。 | 2026-12-10 |
| scripts/run_one_experiment.sh | 修改 | 一键端到端实验脚本的新版：自动完成残留清理、启动仿真与导航、跑巡逻、CSV/轮数/图片校验、真值末点采集和收摊复检，失败按步骤返回退出码；收尾等待 20s 改 10s，S3 就绪判据改为只查 action server（不能等 lifecycle，会死锁）；旧版备份为 run_one_experiment.sh.bak。 | 2026-12-10 |
| src/patrol_mission/patrol_mission/patrol_node.py | 修改 | 初始位姿改为重发直到 AMCL 确认；发目标前等待 Nav2 三个节点 lifecycle ACTIVE；目标被拒时重试 3 次。 | 2026-12-10 |
| src/patrol_image/patrol_image/image_capture_node.py | 修改 | 图片保存目录只认 launch 注入的 img_save_path（源自环境变量 PATROL_IMG_DIR），删掉 '~/ros2_ws/patrol_images/' 硬编码兜底，未配置时直接报错，不再静默写到另一处目录；旧图清理的判断由 not isdir 改回 isdir，修掉首次运行目录未建时报错退出的问题。 | 2026-12-29 |
| src/patrol_mission/launch/patrol.launch.py | 修改 | 拍照节点包名由 patrol_vision 换成 patrol_image；img_save_path 默认值从 '/home/robot/ros2_ws/patrol_images/' 改为空串，只透传环境变量，不再保留第二份写死路径（否则改完环境变量也不生效）。 | 2026-12-29 |
| src/patrol_vision/、src/motion_control_system/、src/ros2_node_monitor/、tests/ | 删除 | 清理冗余内容：patrol_vision 与 patrol_image 职责重复（拍照统一归 patrol_image）、motion_control_system 是未接入主链路的 pluginlib 运动控制示例、ros2_node_monitor 是旧版节点监控 GUI，以上三包整包移除；tests/ 下 S1–S3 分阶段测试框架连同各保留包的模板 test 一并删除，验证改由 scripts 下的跑测脚本承担。 | 2026-12-29 |
| scripts/run_one_experiment.sh、scripts/run_one_experiment_ekf.sh | 修改 | 跑测脚本对齐：补 export PATROL_IMG_DIR 透传给 launch（不设则拍照只报错不落盘）；收摊等待由 10s/20s 统一为 5s，日志同步改口径；EKF 版位姿缓存文件名改为 pose_storage，Gazebo 就绪判据由 sleep 3 改为等待 /clock 出现。 | 2026-12-29 |
| scripts/（旧脚本与 bag_tools/） | 删除 | 脚本目录精简：删除 run_base_line.sh、run_batch_experiments.sh、run_ekf_line.sh、run_one_experiment_1.sh、run_one_experiment_copy_2.sh、run_one_experiment.sh.bak、summarize_baseline.py、delete_old_images.py 及 bag_tools/（bag_extract、bag_record、handlers），只保留主链路脚本。 | 2026-12-29 |
| src/graduation_ws/notes/ | 迁移 | 学习笔记整体迁出 src 到 docs/graduation_ws/notes/，src 下只留参与构建的包，避免构建时扫到非包目录。 | 2026-12-29 |
| README.md | 修改 | 按现状重写：指标记录与真值来源改为清单式说明并写明落点，目录结构改为纯文本树并删掉 tests/ 等已删目录，删除整节测试平台说明，依赖说明改为 PATROL_IMG_DIR 无默认值、不再提 paths.env，系统结构图节点名统一为 patrol_image，全文标题层级统一。 | 2026-12-29 |
| src/patrol_simulation/config/nav2_params_hybrid.yaml | 修改 | 删除 local_costmap 下未被加载的 static_layer 块：局部代价地图不加载静态层，这段声明从未生效，留着容易误判为已在用。 | 2026-12-29 |
| docs/architecture.md | 修改 | 「会过期的地方」一节原先以「EKF 未接入、/imu 无消费者」为前提，与 `ekf_test.launch.py` 已把 `/odom`、`/imu/fixed` 送进 EKF、由 EKF 发 `odom→base_footprint` 的现状矛盾；改为陈述当前状态（EKF 在 B/B′ 路径已落地，主启动仍不含 EKF），三处待改项限定为「EKF 进主启动时」。 | 2026-12-29 |

> 2026-12-10「一键启动无法执行」的排查全过程见 [ISSUE_20261210.md](ISSUE_20261210.md)。
