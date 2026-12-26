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

> 2026-12-10「一键启动无法执行」的排查全过程见 [ISSUE_20261210.md](ISSUE_20261210.md)。
