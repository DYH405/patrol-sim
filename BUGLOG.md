# BUGLOG - 问题记录

## 2026-10-26 while循环被意外删除导致导航瞬间返回unknown

**现象**：所有7个巡逻点在2毫秒内全部返回unknown，机器人没有移动

**根因**：`nav_to_pose()` 中 `while not self.isTaskComplete()` 循环被意外删除，`goToPose()` 发送目标后立刻调 `getResult()`，目标还没执行完就返回unknown

**修改前**（partol_node.py 第85-90行）：
```python
elapsed = 0.0
last_log_time = 0.0
log_interval = 1.0
# self.cancelTask()
# 结果处理-统计信息
result = self.getResult()          # 直接取结果，目标还没执行
```

**修改后**（partol_node.py 第85-102行）：
```python
elapsed = 0.0
last_log_time = 0.0
log_interval = 1.0
while not self.isTaskComplete():   # 恢复循环，等待导航完成
    rclpy.spin_once(self,timeout_sec=0.05)
    elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
    if elapsed > timeout:
        self.cancelTask()
        is_timeout = True
        break
    feedback = self.getFeedback()
    if feedback is not None and elapsed - last_log_time >= log_interval:
        self.get_logger().info(f'剩余距离：{feedback.distance_remaining}')
        last_log_time = elapsed
# self.cancelTask()
# 结果处理-统计信息
result = self.getResult()
```

**修复项**：
- 恢复while循环：`goToPose()`只发送目标，必须循环等待`isTaskComplete()`才能取结果
- `timeout_sec=0.05`：顺手修复忙等问题（之前是0.0）

---

## 2026-10-26 use_sim_time作为Node()关键字参数导致launch报错

**现象**：`ros2 launch autopartol_robot autopartol.launch.py` 报错 `TypeError: Action.__init__() got an unexpected keyword argument 'use_sim_time'`

**根因**：`use_sim_time` 是ROS2节点的参数，不是 `launch_ros.actions.Node` 的关键字参数

**修改前**（autopartol.launch.py）：
```python
Node(
    parameters=[default_param_path],
    output="screen",
    use_sim_time=True,   # 错误：Node()没有这个参数
)
```

**修改后**：
```python
Node(
    parameters=[default_param_path, {'use_sim_time': True}],
    output="screen",
)
```

**修复项**：三个Node（partol_node、speaker_node、image_capture_node）的 `use_sim_time` 都从关键字参数移入 `parameters` 字典

---

## 2026-10-25 巡逻统计计数器跨轮累加，日志数字不可信（P0）

**现象**：`max_rounds > 1` 时，第2轮起日志打印 `成功14/7`、`成功21/7` 等错误数字

**根因**：`success_count`/`failed_count`/`timeout_count`/`canceled_count` 四个计数器在 `while` 循环外初始化（第189-192行），循环内无清零，导致跨轮累加。日志分母 `total_points` 是本轮点数（7），分子却是全程累计值

**修改前**（partol_node.py）：
```python
# while 外初始化（只执行一次）
success_count = 0
timeout_count = 0
canceled_count = 0
failed_count = 0

while rclpy.ok() and round_count < partol.max_rounds:
    # 循环内没有清零
    ...
    partol.get_logger().info(f'成功{success_count}/{total_points},')  # 累加值/本轮值
```

**修改后**（partol_node.py）：
```python
# while 外初始化（保留，作为全程累计起点）
success_count = 0
timeout_count = 0
canceled_count = 0
failed_count = 0
total_success = 0  # 全程累计
total_failed = 0
total_timeout = 0
total_canceled = 0

while rclpy.ok() and round_count < partol.max_rounds:
    # 每轮清零
    success_count = 0
    timeout_count = 0
    canceled_count = 0
    failed_count = 0
    ...
    # 每轮日志（现在是本轮真实值）
    partol.get_logger().info(f'成功{success_count}/{total_points},')
    # 累加到全程
    total_success += success_count
    total_failed += failed_count
    total_timeout += timeout_count
    total_canceled += canceled_count

# while 结束后打印全程汇总
partol.get_logger().info(f'巡逻结束，全程统计：成功{total_success}, 失败{total_failed}, 超时{total_timeout}, 取消{total_canceled}')
```

**修复项**：
- while 循环内每轮清零四个计数器，日志打印本轮真实值
- 新增四个全程累计变量（total_success/total_failed/total_timeout/total_canceled）
- while 循环结束后打印全程汇总日志

**注意**：当前 `max_rounds=1`（每轮重启 Gazebo），此 bug 不会触发。但代码逻辑本身有误，`max_rounds>1` 时必触发

---

## 2026-10-25 rclpy.shutdown() 与 destroy_node() 顺序反了（P2）

**现象**：`rclpy.shutdown()` 在 `destroy_node()` 之前执行，不符合 ROS2 官方推荐顺序

**根因**：`destroy_node()` 需要向 DDS 层注销话题、释放资源，依赖 rclpy 运行时。先 shutdown 再 destroy 可能导致资源释放不干净

**修改前**（partol_node.py）：
```python
rclpy.shutdown()
partol.destroy_node()
```

**修改后**（partol_node.py）：
```python
partol.destroy_node()
rclpy.shutdown()
```

**修复项**：交换两行顺序，符合 ROS2 官方推荐：先 destroy_node 再 shutdown

---

## 2026-10-25 巡逻目标点配置更新

**变更内容**（partol_config.yaml）：

| 编号 | 原坐标 | 新坐标 | 说明 |
|---|---|---|---|
| 5 | -4.0, -0.5, -2.356 | **4.0, -1.0, -0.785** | 改为东南方向 |
| 6 | 4.0, -2.5, -0.785 | **4.0, -3.0, -2.356** | 改为西南方向 |
| 新增5.5 | 无 | **-4.0, -2.0, -1.571** | 4-5之间新增，朝南 |
| 新增8 | 无 | **0.0, 0.0, 1.571** | 回到原点，朝北 |

更新后共 9 个目标点

---

## 2026-11-01 不重启 Gazebo 时第二轮 AMCL 重定位漂移（记录不修，改流程约定）

**现象**：第一轮巡逻结束后，只关闭巡逻节点脚本、Gazebo 保持运行，再执行一次巡逻。开始时 RViz 中小车定位四处漂移，持续重定位，一段时间后雷达边界才与地图边缘重合。漂移期间导航不可信。

**根因**：`init_robot_pose()` 无条件用 `initial_point` 给 AMCL 设初始位姿：

```python
self.initial_pose = self.get_parameter('initial_point').value   # [0.0, 0.0, 0.0]
init_pose = self.get_pose_by_xyyaw(..., self.initial_pose[2])   # yaw = 0.0（朝东）
self.setInitialPose(init_pose)
```

- 巡逻点表末点为 `[0.0, 0.0, 1.571]` → yaw = 1.571（朝北）
- 不重启 Gazebo 时机器人物理位姿保留上一轮终态（yaw ≈ 1.571）
- AMCL 被告知 yaw = 0 → **偏差约 90°**

AMCL 粒子云按错误初始假设撒开 → 与地图匹配失败 → 粒子发散 → RViz 四处漂移 → 随运动与观测累积逐步收敛。

**触发条件**：末点 yaw 与 `initial_point` yaw 不一致，且不重启 Gazebo。

**处置（方案 A，本卡不修代码）**：每次实验 run 前重启 Gazebo，机器人回到 yaw = 0，与 `initial_point` 一致。写入交接文档 12.3 节，并由 T-P1-02 批量脚本强制执行。

**未采用的方案**：
- 方案 B（末点改 yaw=0）：会削弱"回到原点朝北"的巡逻语义
- 方案 C（保留现状）：批量实验会污染全部 run

**不改的原因**：`init_robot_pose()` 的"无条件覆盖初始位姿"在单轮实验下是正确且必要的（保证每次 run 起点确定）；漂移的真正来源是"跨 run 复用同一仿真实例"，属于实验流程问题，不是代码问题。

**实测证据**：见交接文档 12.4 节（数值待真实 Gazebo 采集，不得估算填充）。

---

## 2026-11-01 CSV 表头 11→12 列未同步导致列错位（已处置）

**现象**：新增 `rejected` 字段后表头变 12 列，但已存在的 CSV 仍是 11 列表头，新数据行追加后整体错位一列。`total_time_s` 被读成 `0`，`max_rounds` 被读成 `252.5`：

```
20261101_175657_r1,...,9,9,0,0,0,0,252.5,1,completed
                                ↑ total_time_s 读到 0，max_rounds 读到 252.5
```

**根因**：`append_run_record()` 的写表头条件只判断「文件不存在 或 大小为 0」：

```python
write_header = not path.exists() or path.stat().st_size == 0
```

**它不校验列数**。只要表头已存在，字段增删后仍会闷头追加，静默错列，且无任何告警。

**处置**：
- 原文件备份为 `experiment_logs/patrol_runs_v1_11cols_backup.csv`
- 主文件重写为 12 列，历史两行补 `rejected=0`，第 3 行（本就 12 列）原样保留
- 交接文档 12.1 节固定 12 列表头与字段语义

**遗留风险（本卡不修，列入后续候选）**：再次增删字段时会重演。建议后续卡给 `append_run_record()` 加「列数不匹配则 warn 并拒绝写入」的防御。

---

## 2026-11-01 failed 计数口径拆分（变更记录）

**变更内容**：`failed_count` 不再包含 `timeout`/`canceled`/`rejected`，四类失败各自独立计数。

**原因**：原口径下 `failed` 是"所有失败之和"，与验收等式 `succeeded+failed+timeout+canceled == total_goals` 冲突（超时/取消会被重复计入）。拆分后五类互斥，等式恒成立：

```
succeeded + failed + timeout + canceled + rejected == total_goals
```

**配套变更**：
- CSV 表头新增 `rejected`（第 9 列，`canceled` 之后），共 12 列
- `nav_fail_action` 由 `stop` 改为 `skip`，保证每个点都会尝试、必落五分支之一，等式不会因中途停止而少项
- console 日志同步打印「拒绝{rejected_count}」

**注意**：`skip` 下 `partol_failed` 恒为 `False`，CSV 的 `note` 字段恒为 `completed`；单点失败不再中止本轮。

---

## 2026-11-01 巡逻点新增过渡点（9 → 10）

**变更内容**（partol_config.yaml）：在第 8 点与第 9 点之间插入过渡点。

| 索引 | 坐标 | 说明 |
|:---:|:---|:---|
| 7 | `4.0,-3.0,-2.356` | 原第8点（西南），不变 |
| **8** | **`2.0,-3.0,3.1416`** | **新增过渡点**，yaw = 初始角 0° + 180°（朝西） |
| 9 | `0.0,0.0,1.571` | 原第9点（原点朝北），不变 |

**影响**：巡逻点总数 9 → 10，`total_goals` 语义同步改为 10，验收等式右侧由 9 改为 10。

**注意**：yaw = 3.1416 恰好位于 [-π, π] 边界。HANDOFF 10.2.2 曾记录"yaw 超出 [-π,π] 导致粒子发散"，3.1416 未超出，但若后续观察到该点附近定位异常，可改用 `-3.1416`（等价朝向）。

---

## 2026-11-04 虚拟机内 git push 异常 → 主机共享文件夹推送

**现象**：在虚拟机 `~/ros2_ws` 执行 `git push` 失败，提交无法上传远端；改在主机（共享文件夹路径）执行推送后成功。本卡 T-P1-01-PUSH 的提交即由主机侧完成。

**证据**（2026-11-04 采集，2026-11-05 逐字节复核并更正）：

```
$ git remote -v
origin  `https://github.com/DYH405/ROS2-.git` (fetch)
origin  `https://github.com/DYH405/ROS2-.git` (push)

$ git config --get remote.origin.url | od -c
0000000   h   t   t   p   s   :   /   /   g   i   t   h   u   b   .   c
0000020   o   m   /   D   Y   H   4   0   5   /   R   O   S   2   -   .
0000040   g   i   t  \n

$ GIT_TERMINAL_PROMPT=0 timeout 20 git fetch origin ; echo "fetch_exit=$?"
fetch_exit=124
```

- **`git remote -v` 输出里的反引号是显示层假象**：`git config` 原始值与 `od -c` 逐字节核对均无反引号（结尾为 `R O S 2 - . g i t \n`），URL 本身干净
- `fetch_exit=124` = 20 秒内无任何响应被 `timeout` 强杀 → VM 内**无法与 GitHub 建立连接**
- VM 内 HEAD = `4cf679e`，VM 内 `origin/master` = `f44c7ac`（**落后 1 条**，因推送在主机侧执行，VM 的远端跟踪引用未更新）

**根因**（2026-11-05 更正）：**VM 侧网络不可达 GitHub（网络/DNS 层）**，与 remote URL 配置无关。原记录"URL 残留反引号导致认证失败"的结论**已被上述逐字节证据推翻**，作废。

**处置**：本卡只写文档，**不修 remote**（URL 本身正确，无可修之处）。推送改由主机共享文件夹执行；VM 内推送能力待排查网络后修复，修复前每次提交后需在主机侧推送。

**教训**：

1. **`git remote -v` 的显示可能误导判断**——确认 URL 是否被污染，必须用 `git config --get remote.origin.url | od -c` 逐字节回读，不能只看 `remote -v`。
2. 推送/拉取失败先做分层诊断：`GIT_TERMINAL_PROMPT=0 timeout 20 git fetch origin; echo $?` → **124/超时 = 网络层**，**128 = 认证或 URL 层**，不要跳步直接猜 URL。
3. VM 与主机共享同一仓库时，两边 remote 配置与 remote-tracking 引用需**分别核对**；一处推送不代表另一处状态同步。
4. `git status` 不显示「ahead」不等于已推送——本环境中 VM 侧引用长期滞后，**"推送成功"必须以主机侧或 `git fetch` 后回读为准**。

---

## 2026-11-05 CSV 数据行缺换行导致两条 run 粘连

**现象**：`experiment_logs/patrol_runs.csv` 第 4 个物理行出现 `...252.5,1,completed20261101_192218_r1,...`，即 `20261101_175657_r1` 的 `completed` 与下一条 `run_id` 粘连为一行。`wc -l` 得 7 行（表头 1 + 数据 6），但实际含 **7 条 run**，严格按行解析会丢一条记录并污染 `note` 字段。

**证据**：

```
$ wc -l experiment_logs/patrol_runs.csv
7
$ tail -c 40 experiment_logs/patrol_runs.csv | od -c
... 1 , c o m p l e t e d \r \n     ← 文件末行换行正常
```

- 粘连发生在**文件中间**，不在末尾；末尾 `\r\n` 完好，证明 `csv.writer` 的写入行为本身正确
- 修复前备份 `patrol_runs_pre_tp102a_backup.csv`（7 行）
- 修复后 `patrol_runs.csv` 8 行，`rows=8 all12=True`（表头 1 + 数据 7，全部 12 字段）

**根因**：缺换行来自 **T-P1-01-FIX 期间人工重写文件**（末行未落 `\n`），非 `append_run_record()` 的代码缺陷。

**处置**：① 备份后按 `completed` 与 `run_id` 边界拆行；② 给 `append_run_record()` 加**防御守卫**——写前用 `rb` 读末字节，非 `\n` 则先补 `\r\n`；`write_header` 判据改为 `has_content`。12 列表头、`rejected` 独立、5 项等式、异常只 `warn` 全部未动。

**教训**：

1. **`wc -l` 的行数不等于记录数**——文件被人工编辑后必须逐行验证字段数（`csv.reader` + `len(row)==12`），不能只看行数。
2. **写文件脚本要有幂等防御**：追加前检查末字节换行，代价 3 行代码，可避免整条记录被后续解析吞掉。
3. **人工改数据文件前必须备份并命名可追溯**（本次 `*_pre_tp102a_backup.csv`），否则出错无法回退。
4. 判定"本轮实验完成"若依赖 CSV 行数，粘连会直接导致**误判为未完成而超时**——这也是本卡优先修该缺陷的原因。

---

## 2026-11-05 `gzserver -s` 加载 `libgazebo_ros_state.so` 失败（插件类型不匹配）

**现象**：为获取 `/gazebo/model_states` 真值，在 `gazebo_test.launch.py` 的 `gzserver` 参数追加 `-s libgazebo_ros_state.so`。gzserver 正常启动、机器人正常 spawn，但 `/gazebo/model_states` 始终不出现。

**证据**：

```
[Err] [gazebo_shared.cc:46] System is attempting to load a plugin,
      but detected an incorrect plugin type. Plugin filename[libgazebo_ros_state.so].

$ nm -C -D /opt/ros/humble/lib/libgazebo_ros_state.so | grep gazebo::WorldPlugin
00000000000662e0 D typeinfo for gazebo::WorldPlugin
00000000000662d0 D typeinfo for gazebo::PluginT<gazebo::WorldPlugin>

$ strings -a /opt/ros/humble/lib/libgazebo_ros_state.so | grep -iE "model_states|link_states"
model_states
link_states
```

**根因**：`gazebo_ros_state` 是 **`WorldPlugin`**，而 `gzserver -s` 只能加载 **`SystemPlugin`**。类型不匹配 → Gazebo 拒绝加载，但**不致命、不退出**，只在日志留一条 `[Err]`，极易被忽略。

**处置**：撤销 `-s` 那行，改为在 `robocup_home.world` 的 `<world>` 内声明：

```xml
<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
  <ros><namespace>/gazebo</namespace></ros>
  <update_rate>30.0</update_rate>
</plugin>
```

**教训**：

1. **Gazebo 插件先查类型再选加载方式**：`nm -C -D <so> | grep WorldPlugin|SystemPlugin|ModelPlugin` 一条命令即可判定；`SystemPlugin` 走 `-s`，`WorldPlugin`/`ModelPlugin` 走 SDF 声明。
2. **`-s` 加载失败不致命、不报错退出**，只留 `[Err]`——排查"话题不存在"时必须先 `grep -i error` 启动日志，不能只看进程是否存活。
3. **`gazebo_ros_state` 的话题名是相对名**（源码内为 `model_states`/`link_states`），最终名字由 `<ros><namespace>` 决定：设 `/gazebo` → `/gazebo/model_states`，不设 → `/model_states`。**订阅方应同时兼容两种命名**，不要硬编码。
4. 改 `world` 会影响所有共用该 world 的启动脚本（本仓 `gazebo.sh`、`slam.sh`、批量脚本），改动前需评估对建图/巡逻基线的影响面。

---

## 2026-11-05 单 run 内 AMCL 发散（两轮复现：154240 差 2.27m / 220630 差 7.15m）

**现象**：两轮均出现 >1 m 的 AMCL 定位跳变，末点真值与 AMCL 严重不符，成功数下降、耗时翻倍。

| run_id | 成功/总 | 耗时 s | 末点真值 | 末点 AMCL | 位置差 |
|:---|:---:|:---:|:---|:---|:---:|
| 20261105_154240_r1 | 8/10 | 392.6 | (3.875,-1.373) | (1.818,-2.335) | 2.27 m |
| 20261105_220630_r1 | 7/10 | 566.5 | (-3.281,3.181) | (1.95,-1.692) | 7.15 m |

**证据**：

```
# 220630：pose_trace.csv 逐秒采样，t=340s 单步跳变 9.97m 且此后不回正
339.0,4.180,-3.092,-0.821,3.839,-3.022,-0.711
340.0,4.172,-3.098,-0.994,-3.817,2.860,2.221   ← 1 秒内位移 9.97 m
571.0,-3.360,3.130,-0.000,2.530,-1.540,-0.000  ← 250s 后仍偏 7.52 m
# 该轮 587 个有效采样中 325 个（55%）|gt-amcl|>1 m

# 154240：patrol.log wp6→wp7 途中剩余距离反向跳变
[1793864751.712] 剩余距离：0.33698388934135437
[1793864752.625] 剩余距离：1.8163375854492188   ← +1.48 m

# nav2.log：AMCL 把机器人估进障碍格，规划器拒绝出解
[1793887626.414] [planner_server]: GridBased: failed to create plan,
                 invalid use: Starting point in lethal space!
```

**根因**：**单 run 内 AMCL 定位跳变（本次可复现）**。正常阶段 `|gt-amcl|` 稳定在 0.08~0.25 m（220630 的 t=31~211 s、165259 全轮 mean 0.165 m / max 0.52 m），跳变发生后误差升至 2~10 m 且**长期不收敛**，导致规划器以"起点在致命格"拒绝出解、目标点重试耗尽。

220630 跳变点相对真值近似**点对称**（真值 ≈(4.1,-3.1) → AMCL ≈(-3.8,+2.9)），指向地图对称性/激光特征退化引发的**全局重定位错解**（属假设，待另卡验证）。

**排除项**：

| 假设 | 排除依据 |
|:---|:---|
| 重启失败 | `run_one_experiment.sh` S1 已 `pkill -9 gzserver/gzclient/nav2_container` + `rm -rf /dev/shm/gz* /dev/shm/rmw*`；各轮真值起点不同（153829≈(0,0)、154240≈(3.9,-1.4)、220630≈(-3.3,3.2)），证明确为独立新实例 |
| 真值坐标系问题 | `/gazebo/model_states` 为 Gazebo world 系；两轮正常段（153829 差 0.05 m、165259 差 0.038 m）证明帧对齐正常 |
| 全局漂移（缓慢累积） | 正常段偏差 ≤0.25 m 且不随时间增长；跳变是单步突变（1 s 内 9.97 m），非渐进 |
| yaw 公式缺陷 | yaw 归一化只影响角度输出范围，不影响位置；位置跳变在归一化前后同样存在 |

**处置**：154240、220630 末点标 **invalid**，不纳入 yaw 统计；本卡不改 AMCL 参数（`min_particles`、`alpha1~4` 等一律不动），发散排查另开卡。仅 2 次样本，发生概率需 T-P1-02B 批量观察（**不写"偶发"，也不写"已修复"**）。

**教训**：

1. **CSV 的 `succeeded` 统计不等于轨迹可信**——必须与真值交叉校验后才可用于统计，否则发散轮次会被当作正常样本。
2. **真值链路是判断"谁错"的唯一手段**：单看 AMCL 或单看 Nav2 日志都无法区分"机器人没走到"与"定位估错"。
3. **偏差曲线比末点更有效**：末点只给一个数，`pose_trace.csv` 逐秒采样才能定位跳变发生的时刻与幅度（220630 靠它锁定 t=340s、9.97 m）。
4. **"成功率高"与"定位正确"是两个独立指标**：165259 是 10/10 且 mean 偏差 0.165 m，才可作为基线；只看 10/10 会漏掉发散轮。

## 2026-11-07 批脚本重复执行导致两套实验并发（数据污染，已处置）

**现象**：同一批命令（`BATCH_ID=b1c`）被连续执行两次，两套批脚本同时运行，抢占同一个 Gazebo 实例。

**观察（记录事实，不下结论）**：

| 观察项 | 实测 |
|:---|:---|
| `batch_ledger.csv` | b1c 记 6 条流水，但只有 3 轮真实执行：seq=1 出现两次（251s / 286s），seq=3 出现两次（852s / 855s） |
| `baseline_summary.csv` | 同一 `run_id=20261107_172028_r1` 写出 3 行，分别指向 `171909` / `171938` / `172013` 三个目录 |
| 三目录 truth.log | 首行 run_id 全部相同（`20261107_172028_r1`），gt 末点完全相同（0.017,-0.155,1.729） |
| 三目录 amcl 末点 | 差异巨大：(1.734,0.830) / (2.355,1.107) / (0.009,-0.180) |
| 三目录采样行数 | 20 / 28 / 243（前两个采集进程起步极晚，很快被另一实例清理掉） |
| `patrol_runs.csv` | 新增 `172448_r1`（7.4s，0/10）、`172447_r1`（12.0s，0/10）两条瞬时全败行 |
| 批脚本 out 文件 | `batch_b1c_1.out`/`_2.out`/`_3.out` 只剩 3 个，两次执行的同名文件互相覆盖 |

**机制**：`capture_truth_pose.py` 的 `last_run_id()` 取 `patrol_runs.csv` **最后一行**作为本轮 run_id（[capture_truth_pose.py:L42-48](file:///home/robot/ros2_ws/scripts/capture_truth_pose.py#L42-L48)），并发时多个采集进程读到同一行，于是同一 run_id 落到多个目录；同时 `run_one_experiment.sh` 的 `cleanup()` 用 `pkill -9 -f partol_node` 按名字全局杀，会打掉另一实例正在跑的巡逻节点。

**处置（已修，均带注释）**：

| 编号 | 改动 | 位置 |
|:---|:---|:---|
| D9 | 批脚本加 `flock` 非阻塞单实例锁，第二实例立即 `[ABORT]` 退出 | [run_batch_experiments.sh](file:///home/robot/ros2_ws/scripts/run_batch_experiments.sh#L49-L63) |
| D8 | 汇总侧按 run_id 去重，保留 `pose_trace.csv` 采样最多的一条，其余标 `note=dup_of=<目录>` 只留痕不统计 | [summarize_baseline.py](file:///home/robot/ros2_ws/scripts/summarize_baseline.py#L441-L476) |
| D11 | `cleanup()` 分阶段：`PIDS` 空（S1 清残留）按名字全局杀；`PIDS` 非空（EXIT 收尾）只杀本轮子孙 | [run_one_experiment.sh](file:///home/robot/ros2_ws/scripts/run_one_experiment.sh#L29-L57) |
| P2 | 单轮输出文件名加启动时刻 `batch_${BATCH_ID}_${BATCH_RUN_TS}_${SEQ}.out`，避免覆盖 | [run_batch_experiments.sh](file:///home/robot/ros2_ws/scripts/run_batch_experiments.sh#L190-L191) |

**保留不删**：`patrol_runs.csv` 的 `172448_r1`、`172447_r1` 两条 0/10 畸形行原样保留（数据完整性）。这两条没有对应的 `run_one_*` 目录，故本就不会进入 `baseline_summary.csv`；`171909`、`171938` 两个目录的原始数据亦保留，仅在统计口径剔除。

**教训**：

1. **体检输出出现「gzserver + nav2_container + capture --watch + partol_node + speech_node」五件套同时在线，且 `--watch` 指向一个活跃目录，说明有一轮实验正在进行，不是残留**——此时绝不能启动新批次。
2. **按名字全局 `pkill` 是并发场景下的自毁操作**：只应杀本轮 PID 派生的子孙；全局清扫只适用于「本轮尚未启动任何节点」的阶段。
3. **run_id 不能靠「读别人表的最后一行」推导**：并发时会读到同一行，必须由本轮自身携带；当前仅在 D9 串行化后不再触发，属治标。

## 2026-11-07 AMCL 伪吸引子假设（M3 假设清单新增，待验证，未下结论）

**来源**：2026-11-07 评审要求，M3 假设清单新增条目。

**假设 H2**：AMCL 存在**伪吸引子**——激光观测与地图在若干位姿处形成局部最优，粒子云收敛到错误位姿后不再脱离；EKF 融合 IMU 航向先验能否抑制这种误收敛。

**验证前提（当前不具备）**：需先接入 `robot_localization`，把 IMU 角速度/航向进 EKF 链路。当前 IMU 未接入（见 HANDOFF 2.3），故 H2 属研究内容 3 范围，不在 P1 基线内展开。**本条只登记假设，不构成结论。**

**支撑事实（仅记录）**：

| 事实 | 数据 |
|:---|:---|
| 跳变后长期不回正 | `220630` 跳变 9.97m 后 217s 不回正，末点 7.149m；`203153` 跳变 8.014m 后 256s 不回正，末点 8.014m |
| 跳变落点贴近巡逻点 | `220630`(-3.817,2.860)→wp3 0.23m；`190212`(-3.745,2.918)→wp3 0.27m；`194611`(-4.283,2.699)→wp3 0.41m；`160101`(-4.454,3.106)→wp3 0.47m；`203153`(-4.510,3.166)→wp3 0.54m |
| 同落点不同恢复 | `220630` 与 `190212` 落点相距 0.09m，但越阈持续 217s vs 110s、末点 7.149m vs 0.272m（n=2，不下结论） |

**已排除的原因（批 1e 跳变率上升，2026-11-07 核查）**：

| 候选原因 | 排除依据 |
|:---|:---|
| 仿真场景与地图不一致 | `robocup_home.world` 的 diff **只新增 `gazebo_ros_state` 插件（+6 行），无任何几何/家具/障碍改动**；地图 `robocup_home_map`（2026-08-13）、`my_map`（2026-08-21）mtime 早于全部实验，且场景几何自建图后未变 |
| 巡逻逻辑被改 | `partol_node.py` 的 diff 只有 CSV 末行补 CRLF（+10 行），不涉及目标点序列与导航流程 |
| 并发抢占 | 批 1e 两次执行是**串行**（19:35 与 20:25），`flock` 锁未报 ABORT，`[PRE]` 无 `unexpected_file_change` |

**跳变率实测（只记事实）**：

| 区间 | truth 轮 | 含 `jump_gt_1m` | 比例 |
|:---|:---:|:---:|:---:|
| 批 1e 之前 | 10 | 4 | 40% |
| 批 1e（连续 5 轮） | 5 | 5 | **100%** |
| 累计 | 15 | 9 | 60% |

**同时观察**：批 1e 五轮的跳变时刻为 213 / 252 / 276 / 281 / 545 s，而 7 个 valid 轮的总耗时全部落在 220~230 s（mean 224.3 s、std 3.6 s）。跳变时刻与 valid 轮的结束时刻在时间上接近甚至重叠，**故「跳变率上升」与「批 1e 各轮实际运行更久」两件事无法从现有数据分离**，需专门设计对照实验才能区分，当前不做推断。

---

## 2026-11-08 M3 EKF 融合配置落地（改动 1-3），待验证清单 9 项

**状态**：代码已写入 `src/`，**未 build、未实跑**。批量实验仍在运行，`install/` 内仍是旧副本，运行中进程不受影响。

**落地内容**：

| 改动 | 文件 | 内容 |
|:---|:---|:---|
| 1 | `urdf/parts/plugins.urdf.xacro` | 宏签名加 `params="publish_odom_tf"`，L24 改为 `${publish_odom_tf}` |
| 2 | `urdf/model.xacro` | 新增 `xacro:arg publish_odom_tf` default=`true`，透传给宏 |
| 3 | `config/ekf.yaml` | 新建，robot_localization 融合配置 |

**默认值保持 `true`，`gazebo_test.launch.py` 不传该参数，基线解析结果与改动前逐字一致**（已用 `xacro urdf/model.xacro | grep publish_odom_tf` 待验，见下 V1）。

**与任务书原稿的两处偏离**：

| 项 | 任务书原稿 | 落地值 | 理由 |
|:---|:---|:---|:---|
| `use_sim_time` | 未声明 | `true` | EKF 定时器若不跟仿真时钟，`sensor_timeout: 0.1` 会把墙钟与仿真时间戳相减，导致判定全超时或永不超时，`frequency: 50.0` 失效 |
| `imu0_config` 的 `ax` | `true` | `false` | Gazebo 线性加速度是速度差分得来，抖动大且与 `/odom` 的 vx 高度相关，融合等于重复加权；协方差为 0 时抖动会被当作完美测量灌进速度估计。待 IMU 补噪声后再评估 |

另新增 `print_diagnostics: true`（只打印诊断表，不改融合结果），用于 V3/V5 取证。

**待验证清单（首次实跑时逐条查验，结论栏留空待填）**：

| 编号 | 待验证项 | 查验命令 | 判据 | 结论 |
|:---:|:---|:---|:---|:---|
| V1 | 默认参数未破坏基线 | `xacro urdf/model.xacro \| grep publish_odom_tf` | 输出 `true` | 待验 |
| V2 | 参数能透传到底 | `xacro urdf/model.xacro publish_odom_tf:=false \| grep publish_odom_tf` | 输出 `false` | 待验 |
| V3 | `/odom` twist 协方差是否全 0 | `ros2 topic echo --once /odom --field twist_covariance` | 对角有非零值 = 无雷；全 0.0 = 需 relay 重发带协方差的消息（插件未暴露参数，无法直接改） | 待验 |
| V4 | `/imu` 三组协方差是否全 0 | `ros2 topic echo --once /imu --field orientation_covariance`（另两组同理） | 全 0.0 = 需在 `imu.urdf.xacro` 的 `<sensor>` 内补 gaussian 噪声 | 待验 |
| V5 | EKF 参数是否真的加载 | `ros2 param get /ekf_filter_node frequency` | 返回 `50.0`；若为 `30.0` 说明 yaml 顶层 key 与 launch `name=` 不一致 | 待验 |
| V6 | `use_sim_time` 是否生效 | `ros2 param get /ekf_filter_node use_sim_time` | 返回 `True` | 待验 |
| V7 | TF 发布权是否真的交接 | **减法验证**：起 launch 但不启 `ekf_node`，`ros2 run tf2_ros tf2_echo odom base_footprint` | 该 TF **应完全不存在**（证明 `publish_odom_tf:=false` 生效）；再启 EKF 后 TF 回来 = EKF 接管成功 | 待验 |
| V8 | 融合输出频率是否 50Hz | `ros2 topic hz /odometry/filtered` | ≈50Hz；显著偏离说明仿真时钟未对齐或数据积压 | 待验 |
| V9 | yaw 是否锁死或阶梯抖动 | `ros2 topic echo /odometry/filtered --field pose.pose.orientation.z`（原地小幅转向对照） | 平滑跟随 = 正常；第一帧即固定不动或阶梯跳变 = 零协方差问题（关联 V3/V4） | 待验 |

**已知设计风险（不影响本次链路验证，但影响 M3 结论能否成立）**：

Gazebo 的 `/odom` 是**理想积分**——不打滑、无噪声、几乎不漂。这意味着「EKF 融合比纯里程计更准」在这套仿真里**天然缺少可对比的误差来源**。链路跑通 ≠ 论点成立。要做出可写入报告的对比，需额外设计：

- 对比组：A = 纯 `/odom`，B = `/odometry/filtered`
- 真值：`/gazebo/model_states` 的世界位姿作 ground truth
- 制造差异：给轮子加打滑/接触噪声，或给 `/odom` 人为注入噪声后再喂 EKF
- 指标：转向过程的 yaw 瞬时误差 + 长时间累积角误差，比终点位置误差更能体现"IMU 修航向"的价值

**另一条隐含假设需写入报告**：Gazebo IMU 的 yaw 是**世界系绝对朝向**，而真机 IMU 的 yaw 相对磁北。本配置 `world_frame: odom` 之所以成立，仅因为仿真中 odom 系原点与 world 原点重合、姿态始终对齐。换真机不可直接照搬。

---

## 2026-11-12 多轮次巡航（同一进程 `max_rounds=3`）实测通过（观察级，n=1）

**现象**：把 `partol_config.yaml` 的 `max_rounds` 由 `1` 改为 `3`，单次启动后连续跑完 3 轮（每轮 10 点）巡逻，**轮次交接处过渡流畅，未观察到重定位漂移、原地空转或粒子云散开**。

**测试方法（必须随结论一起引用）**：只改参数 + **肉眼观察 RViz / 终端日志**；未采 CSV、未比对 `/gazebo/model_states` 真值、未记录粒子云分布。故本条结论强度为「**观察级**」，**不是**「数据级」。

**为什么与 2026-11-01「不重启 Gazebo 第二轮漂移 ~90°」不冲突**：

| 场景 | 是否重设初始位姿 | 结果 |
|:---|:---|:---|
| 2026-11-01：跑完一轮 → **关掉巡逻节点 → 重新启动脚本**，Gazebo 保持运行 | ✅ `main()` 内 `init_robot_pose()` **再次执行**，把 AMCL 覆盖为 `initial_point` 的 yaw=0，而车实际停在 yaw≈1.571 | 偏差 ~90° → 粒子发散 → RViz 四处漂移 |
| 2026-11-12：**一次启动**，`max_rounds=3` 在同一进程内循环 | ❌ `init_robot_pose()` 位于 `while` 循环**之外**，全程只执行一次；第 2、3 轮沿用上一轮末态 | 无覆盖 → 无 90° 偏差 |

即：前者是「**跨进程重复初始化**」，后者是「**同进程多轮**」，代码路径不同，两者不能互相证伪。`init_robot_pose()` 的位置见 [partol_node.py:L230](file:///home/robot/ros2_ws/src/autopartol_robot/autopartol_robot/partol_node.py#L230-L230)，多轮循环见 [partol_node.py:L240](file:///home/robot/ros2_ws/src/autopartol_robot/autopartol_robot/partol_node.py#L240-L240)。

**结论边界（措辞纪律）**：

- 只能写「**本次 3 轮、肉眼观察、过渡流畅**」；**不得**写「多轮问题已解决」或「可无限连跑」
- 未验证项：第 2、3 轮的末点位置/航向是否逐轮劣化（CSV 未看）、粒子云是否逐轮变宽、`max_rounds` 更大（如 10）时是否仍稳定
- 本次测试时 `recovery_alpha_fast/slow` **仍为 `0.0`**（见下一条），故本结果**不含恢复机制的作用**，属"关闭恢复下的连跑基线"

**遗留**：`partol_config.yaml` 第 17 行注释「不重启会导致第二轮起 AMCL 初始化位姿与上一轮末点 yaw 不一致」易被误读为「`max_rounds>1` 也会漂」。建议改为「**重新启动巡逻脚本**（而非同一次启动内的多轮）时…」。

---

## 2026-11-12 AMCL 随机粒子注入被完全关闭（`recovery_alpha_fast/slow = 0.0`）→ 已开启 0.1 / 0.001（待实跑）

**现象**：两个定位顽疾的共同根因之一——①「初始化朝上、实际朝左」时 AMCL **自信地错下去**；②「角落旋转漂移后被粒子云包围」长期不回正。

**根因**：这两个 alpha 是**两条观测质量滑动平均的衰减率**，不是概率：

```
w_slow += alpha_slow * (w_avg - w_slow)     # 长期平均观测质量
w_fast += alpha_fast * (w_avg - w_fast)     # 当前观测质量
w_diff  = max(0, 1 - w_fast / w_slow)       # 随机注入概率
```

- 两值都为 `0.0` 时，`w_slow` / `w_fast` 仅在首次更新被置为当帧 `w_avg`，**此后永不更新**，两者恒相等 ⇒ `w_diff ≡ 0`
- 于是**无论雷达与地图多不匹配，都不会注入均匀分布随机粒子**，粒子云只能朝"错误但自洽"的方向继续收敛

**修改前 → 修改后**（[nav2_params_hybrid.yaml:L26-L30](file:///home/robot/ros2_ws/src/pkg03_gazebo_20260814/config/nav2_params_hybrid.yaml#L26-L30)）：

```yaml
    # 修改前
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    # 修改后（Nav2 推荐值）
    recovery_alpha_fast: 0.1
    recovery_alpha_slow: 0.001
```

**只改一个文件：三处出现，仅一处生效**：

| 文件 | 是否生效 | 依据 |
|:---|:---|:---|
| `config/nav2_params_hybrid.yaml` | ✅ 生效 | [gazebo.sh:L56](file:///home/robot/ros2_ws/src/pkg03_gazebo_20260814/scripts/gazebo.sh#L56-L56)、[gazebo_ekf.sh:L70](file:///home/robot/ros2_ws/src/pkg03_gazebo_20260814/scripts/gazebo_ekf.sh#L70-L70) 均传 `params_file:=.../nav2_params_hybrid.yaml` |
| `config/nav2_params.yaml` | ❌ 未引用 | 两脚本均未指向它，**仍为 0.0/0.0** |
| `wpr_simulation2/config/nav2_params.yaml` | ❌ 未引用 | 同上，**仍为 0.0/0.0** |

**不需要 `colcon build`**：`params_file` 是**指向 `src/` 的绝对路径**，不是 `install/` 副本，下次启动 `gazebo.sh` 即生效。

**调参方向（实跑后按现象二选一）**：

| 现象 | 判断 | 调整 |
|:---|:---|:---|
| 正常直行时粒子云频繁炸开、位姿抖动 | `alpha_fast` 偏大（恢复过度敏感） | `alpha_fast` 下调至 0.05 左右 |
| 给错 90° 后迟迟不恢复 | `alpha_fast` 偏小（自救太慢） | 上调至 0.2 |
| 轻微观测退化就触发注入 | `alpha_slow` 偏小 | 上调至 0.005 左右 |

**预期形态**：恢复不是"立刻纠正"。注入粒子从自由空间均匀采样，需若干次重采样 + 运动累积才能收敛，表现应为「粒子云先扩散、再逐步收紧到正确位姿」。

**状态**：配置**已改、未 build、未实跑**。待验证 3 项：

| 编号 | 待验证项 | 判据 |
|:---:|:---|:---|
| R1 | 故意给错 90° 初始位姿 | 若干秒内粒子云从错误位姿收回到正确位姿（自救窗口存在） |
| R2 | 正常直行/转弯是否过度发散 | 粒子云不频繁散开、位姿无明显抖动 |
| R3 | 角落旋转后是否仍被粒子云包围 | 若仍发生，说明根因不只在注入，需查 `update_min_a/d`（0.2/0.25 偏大）与 `max_beams: 60` |

**关联**：本条与 2026-11-07「AMCL 伪吸引子假设（H2）」直接相关——恢复机制开启后，H2 的"收敛到错误位姿后不再脱离"前提被削弱，H2 的 A/B 对照需重新设计基线。

---

## 2026-11-23 `alpha1~alpha4` 压至 0.05 导致粒子耗尽，滤波器彻底跟丢（失败实验，已回滚）

**现象**：单变量对照 C 组（`z_hit 0.9 / z_rand 0.1` 保持，仅把 `alpha1~alpha4` 由 0.2 降到 0.05）出现量级崩塌：

| 指标 | A 基线（α 0.2） | C 组（α 0.05） |
|:---|:---:|:---:|
| 航点成功 / 失败 | 10 / 0 | **8 / 2** |
| 巡航耗时 s | 207.7 | **462.0** |
| 末点位置误差 m | 0.033 | **6.892** |
| 末点 yaw 误差 deg | −2.92 | **+107.49** |
| 全样本最大位置误差 m | 0.433 | **9.030** |
| `bt_log` FAILURE 计数 | 9 | **12651** |
| 恢复行为 | 无 | **Spin 4 / BackUp 3 / 规划连续失败** |

失败时序（`pose_trace.csv`）：79~88 s 原地转向 180°，yaw 滞后从 28° 涨到 41°（A 组同期仅 16°）；88.6 s 误差 0.65 m；99~101 s 误差 3.3 m，估计跳入另一块区域；102.6~117.6 s 原地不动，估计冻结在错误位置 15 s；**118.6 s 在 0.5 s 内位姿瞬移 3.6 m、yaw 跳 258°**；290.6 s 达到全程最大误差 9.030 m。

**根因：粒子耗尽（particle depletion）。**

```
trans_hat_stddev = sqrt(alpha3 * d_trans^2 + alpha1 * d_rot^2)
rot_hat_stddev   = sqrt(alpha4 * d_rot^2   + alpha2 * d_trans^2)
```

`update_min_a = 0.2 rad` 时 `alpha = 0.05` 给出的航向散开仅 `sqrt(0.05 * 0.04) = 0.045 rad ≈ 2.6°`，而实测 180° 转向的航向漂移约 40°。粒子云比真实漂移窄十几倍，真值不在粒子覆盖范围内。叠加 `resample_interval: 1`（每次更新都重采样），每轮砍掉一半多样性，几十次更新后 2000 个粒子全挤在同一错误假设上，`recovery_alpha_slow/fast` 注入的少量随机粒子无法翻盘。118.6 s 的 3.6 m 瞬移是**滤波器整体切换到另一个错误全局假设**，不是漂移。

**一个被推翻的推理（记录在案）**：改动前曾判断「实测每 0.4 m 行进偏差 0.098 m，`alpha=0.05` 给出 0.089 m，同量级所以合理」。该推理错误：

- `alpha` 建模的是**每步独立随机噪声**，随步数开方增长、可互相抵消；
- ENCODER 的真实误差是**系统性比例误差**（轮距/轮径比例偏差、轮子打滑），**随距离线性累积、不可抵消**。

正确比较对象是「一个更新间隔（0.25 m 平移 / 0.2 rad 旋转）内累积多少偏差」，而非「每 0.4 m 的瞬时偏差」。若航向存在 25% 比例误差，转 180° 就积 45°，与实测 40° 吻合。

**结论与处置**：`alpha1~alpha4` **回退至 0.2**（不回 0.1，因这是灾难性失败而非边际劣化，0.1 无证据安全，0.2 已被 A/B 两轮证明可用）。本项作为**有效负结果**保留：仿真里程计误差是系统性偏差，`alpha` 不能按「每步标准差匹配」定标。

**关联**：详细三组参数、口径方法论、数据缺陷清单见 [docs/experiments/AMCL_PARAM_SWEEP_ARCHIVE.md](file:///home/robot/ros2_ws/docs/experiments/AMCL_PARAM_SWEEP_ARCHIVE.md)。

**事后更正（同日）**：上述「180° 转向航向漂移约 40°」的真实来源不是轮胎打滑，而是差速插件 `wheel_separation` 配错（0.24 vs 实际 0.36），详见下一条。C 组结论不变且更充分。

---

## 2026-11-23 差速插件 `wheel_separation` 配 0.24、实际轮距 0.36（差 1.5 倍）

**现象**：AMCL 原地转向段 yaw 误差始终压不下去（三组实测超调 +17~20°、旋转期滞后 40°），无论怎么调 `alpha`、`z_hit`、`sigma_hit` 都无效。

**根因：几何参数错误，与调参无关。**

| 依据 | 值 |
|:---|:---|
| `model.xacro` 左右轮组挂载 | `y = ±0.12` |
| `wheel.urdf.xacro` 轮心相对轮组再外移 | `motor_l/2 + shaft_length + wheel_length/2 = 0.03+0.02+0.01 = ±0.06` |
| 轮心实际位置 | `±(0.12+0.06) = ±0.18` |
| **接触点实际间距** | **0.36** |
| 插件配置 | **0.24** |

`sep` 在差速运动学里同时用于两处：

```
反解轮速：v_L = v - w*sep/2 ,  v_R = v + w*sep/2   ⇒ sep 偏小 ⇒ 两轮差速偏小 ⇒ 物理转向变慢
积分航向：th = (d_R - d_L)/sep                      ⇒ sep 偏小 ⇒ 同样轮程积出更大转角 ⇒ odom 航向被放大
```

后果：**物理转向速率只有指令的 2/3**（发 1.0 rad/s 实际约 0.67）；**`/odom` 航向是真实转动的 1.5 倍**（物理转 60°、odom 报 90°）。两者叠加后 `/odom` 恰好与指令一致，形成「里程计很准」的假象，掩盖了错误。轮径 0.10 与 `wheel_radius 0.05` 自洽，**直线不受影响，偏的只有转向**。

**取证（`scripts/odom_spin_probe.py`，发 0.5 rad/s 转 2 s，同时采 `/odom` 与 `/gazebo/model_states`）**：

| 比值 | 修正前 | 修正后 |
|:---|:---:|:---:|
| `odom / 真值` | 1.500（预期） | **1.055** |
| `真值 / 指令` | 0.667（预期） | **0.955** |
| `odom / 指令` | 1.000 | 1.008 |

修正后残余 5.5% 为 Gazebo 真实轮胎滑移（轮子转够、地面没跟上），正常量级。

**修复**：`urdf/parts/plugins.urdf.xacro` 的 `wheel_separation` 由 `0.24` 改为 `0.36`（带完整注释说明两处使用、几何推导、后果、与 C 组的关联）。`worlds/one.world` 中同样有 0.24，但该 world 无任何引用（实际启动用 `robocup_home.world` + `spawn_entity` 注入 xacro），为死副本，未动。

**影响范围**：A~D 四组 AMCL 对照实验的 **yaw 类指标全部失效**（输入自带 50% 比例误差），位置类指标不受影响。数据保留不删，已在归档中标注。

**踩坑**：首次修改时在 xacro 注释里写了 ASCII `--`（`colcon build --packages-select ...`），XML 注释不允许双连字符，导致 `xacro` 解析失败（`line 52, column 27`）。已改写该句。检查命令：

```bash
cd ~/ros2_ws/src/pkg03_gazebo_20260814 && grep -rn -- '--' urdf/ | grep -v '<!--' | grep -v '-->'
```

**关联**：详见 [docs/experiments/AMCL_PARAM_SWEEP_ARCHIVE.md](file:///home/robot/ros2_ws/docs/experiments/AMCL_PARAM_SWEEP_ARCHIVE.md) 第 4.5 节、[docs/operations/VERIFY_ODOM_SOURCE.md](file:///home/robot/ros2_ws/docs/operations/VERIFY_ODOM_SOURCE.md) 第九节。

## 2026-11-25 HANDOFF 现状段三处过时（文档校正）

**现象**：`HANDOFF.md` 第二章「正常定位 + 正常导航」与 2.4 节描述与当前代码/脚本不符。

**三处偏差**：

| 位置 | 原文 | 实际 |
|:---|:---|:---|
| L46 | Nav2 参数 `nav2_params.yaml` | `gazebo.sh` L56 用的是 `nav2_params_hybrid.yaml`，基线 yaml 备用 |
| L58 | IMU 未接入 EKF 融合链路 | `ekf_test.launch.py` / `gazebo_ekf.sh` / `run_ekf_line.sh` / `ekf.yaml` 均已就位 |
| L63 | 录 9 个话题 | `record_30s.sh` L87-L98 实际 12 个（多 `/odometry/filtered`、`/gazebo/model_states`、action status） |

**处置**：按当前 `master` 校正三行，并在文首加一行校正说明；原文留档 `docs/archive/handoff/HANDOFF_pre_correction.md`。

## 2026-11-28 Nav2 容器只加载 3 个组件即停摆，patrol 卡死等 amcl（偶发，未复现）

**现象**：`run_one_20261128_155836` 一轮。终端停在 `[INFO] launching patrol (rounds=1)` 之后无任何进展；
`patrol.log` 连续 22 行 `amcl/get_state service not available, waiting...`，手动 Ctrl+C 中断。
同一份代码与配置重启后立即正常，故记为偶发，未做代码改动。

**证据（全部取自该 run 目录日志，时间戳为仿真钟秒）**：

| 时刻 | 事件 | 出处 |
|:---|:---|:---|
| 1795852717.8 | `robot_state_publisher` 拿到 12 个 segment | `gazebo.log` L5-L16 |
| 1795852721.4 | `nav2_container` 加载 `libmap_server_core.so` | `nav2.log` L3-L5 |
| 1795852721.5 | `load_node` 应答超时 #1 | `nav2.log` L14 |
| 1795852721.7 | `load_node` 应答超时 #2，**此后日志再无输出** | `nav2.log` L28 |
| 1795852721.8 | 机器人 `basic_diff_drive_robot` spawn 成功 | `gazebo.log` L60 |
| 1795852745.2 | patrol 开始刷 `amcl/get_state ... waiting` | `patrol.log` L9 |
| 1795852766.5 | RViz 收到 SIGINT（人工中断） | `rviz.log` L21 |

`nav2.log` 全文仅 28 行，只实例化了 `map_server`、`controller_server`、`local_costmap` 三个组件；
正常一轮需 9 个以上（`amcl`、`planner_server`、`bt_navigator`、`behavior_server`、`smoother_server`、
`waypoint_follower`、`velocity_smoother` 等）。**`amcl` 与 `bt_navigator` 全程未出现**。

**因果链（三段）**：

1. `action ready: navigate_to_pose (0s)` 是假阳性。`run_one_experiment.sh` 用 `ros2 action list` 判定就绪，
   读的是 ros2 daemon 的图缓存；该检测发生在 nav2 启动后约 3.5 s，而加载 9 个 `.so` 并逐个
   configure/activate 不可能在 3.5 s 内完成。故这 0 s 只可能是缓存里残留的上一次 `navigate_to_pose`。
   后果：脚本误判就绪并立即拉起 patrol，patrol 与 RViz 的 GLSL 编译、nav2 的组件加载三方同时抢 CPU
   （正是脚本 L352-L359 注释所警告的场景）。
2. nav2 组件加载链在第二次 `load_node` 超时后断裂，launch 未继续加载后续组件。
   `failed to send response ... (timeout)` 是**服务端**警告：容器处理请求耗时超过客户端等待窗口。
3. patrol 的等待无上限。`amcl/get_state service not available, waiting...` 文案在 `src/` 内 grep 不到，
   来自 `nav2_simple_commander` 的 `BasicNavigator.waitUntilNav2Active()`，其等 amcl 无超时，
   因此 patrol 不会自行失败退出，只能人工中断。

**猜想（三条，均未取证，按优先级）**：

1. **内存不足触发 OOM killer**。Gazebo 已跑 + Nav2 加载 9 组件 + RViz 编译 GLSL 三者同时内存达峰；
   OOM 为 SIGKILL，进程无 flush 机会，可解释 `nav2.log` 恰在 28 行（约 3 KB，接近 4 KB 块缓冲边界）处截断。
2. **`/dev/shm` 空间耗尽**。Fast DDS 默认走共享内存；Gazebo + Nav2 + RViz 参与者增多后分配失败。
   脚本收摊会 `rm -rf /dev/shm/gz* /dev/shm/rmw*`，但**上一轮若被强杀或直接关终端，该清理不会执行**，
   残留段会累积到下一轮。
3. **`rclcpp_components` 在负载下 `load_node` 服务死锁**。Nav2 Humble 已知偶发问题，无可复现路径。

**"重启即好"的解释**：重启同时打破三个条件 —— daemon 缓存被清（消除第 1 段假阳性）、
内存与 `/dev/shm` 被回收（消除猜想 1/2 的触发前提）、无残留进程抢核（组件加载不再超时）。

**排查命令（只读，尚未执行）**：

```bash
dmesg -T | grep -iE "out of memory|oom-kill|killed process" | tail -20
df -h /dev/shm && ls -la /dev/shm | head -20
```

**建议（未落地，仅记录）**：

1. `wait_for_action` 调用前先 `ros2 daemon stop; sleep 1`，避免旧 action 缓存造成假阳性。
   代价：多约 1 s 建图；且新 daemon 建图未完成时可能漏判真实存在的 action（假阴性），
   故须与第 2 条配合。
2. 就绪判据由 `navigate_to_pose` 改为查 `/amcl` 节点是否存在。理由：`amcl` 节点存在是 patrol
   能跑的必要条件（patrol 卡的正是 `amcl/get_state`），节点名为唯一标识，不像 action 那样被旧缓存长期残留。
3. 开跑前查 `/dev/shm` 可用量，低于约 200 MB 时打告警，便于事后归因到猜想 2。
4. 给 patrol 的 `waitUntilNav2Active()` 包一层超时，超时后 `error` 日志并退出非零码，
   使脚本能感知失败，而不是靠人肉眼盯 22 s。

**处置**：重跑 `run_one_20261128_160243` 正常走完全程，未改动任何代码；本条作为负结果留档。

**关联**：本轮 bag `bag_20261128_155843`（40.18 s / 8,727 条，无位移）为失败轮录制；
`bag_20261128_160243`（222.27 s / 39,852 条）为成功轮录制。

## 2026-11-28 加噪声让定位变差（预注册陷阱，尚未复现，代码已按此顺序规避）

**性质**：本条不是已观测故障，是加噪声前先算出的必然后果，用于解释「为什么必须先补协方差、再加噪声」。
按项目约定保留为负结果记录，若后续有人调换顺序、观察到本条描述的现象，直接引用本条即可。

**触发条件（两条同时满足）**：

1. `imu.urdf.xacro` 已加 `<noise>`，即 `/imu` 的数值带噪声；
2. `/imu` 的 `*_covariance` 仍为 0，即没有 `imu_covariance_fix` 这类补协方差节点在链路里。

**因果链（可复算）**：

`gazebo_ros_imu_sensor` 只把传感器数值搬进 `sensor_msgs/Imu`，三组协方差保持默认构造的 0，
与 SDF 的 `<noise>` 完全解耦。`robot_localization` 用该协方差作为观测噪声矩阵 R：

```
K = P·Hᵀ·(H·P·Hᵀ + R)⁻¹ ，R → 0 时 K → 1
→ 状态后验 = 该测量本身，滤波器完全放弃预测
```

于是带噪的 `vyaw` 被当作完美测量逐帧灌入，EKF 输出的角速度比纯 `/odom` 更抖；
航向因 `orientation` 仍是世界真值而看不出变差，掩盖了问题，故现象是「位置/航向指标没明显改善，
但角速度与速度估计明显变糙」，容易被误读为「融合没用」。

**为什么先加协方差才安全**：R 非零时 K < 1，滤波器才真正在预测与测量之间加权；
此时噪声的作用是「让权重变小」而非「被全量采纳」，噪声越大反而越能体现融合价值。

**处置（已落地）**：

1. 先上线 `patrol_odom_tf/patrol_odom_tf/imu_covariance_fix.py`（订阅 `/imu`、重发 `/imu/fixed`，
   填陀螺方差 3.73e-7 rad²/s²、加计方差 2.40e-5 m²/s⁴、`orientation_covariance[0] = -1`）；
2. 再在 `imu.urdf.xacro` 加 `<noise>`（陀螺 stddev 6.11e-4 rad/s、加计 4.90e-3 m/s²）；
3. EKF 侧接线属 T2，未在本次改动中执行。

**验证判据（运行时，非读代码）**：`ros2 topic echo /imu/fixed --once --field angular_velocity_covariance`
首元素应为 3.73e-7 而非 0；`/imu`（原始）首元素仍应为 0，两话题同时存在即证明顺序正确。

**[2026-11-29 更正] 本条因果链的第一句与实测相反，前半条结论作废，原文保留不改写。**

1. 错在哪一句：原文「`gazebo_ros_imu_sensor` 只把传感器数值搬进 `sensor_msgs/Imu`，
   三组协方差保持默认构造的 0，与 SDF 的 `<noise>` 完全解耦」——这一句被实测推翻。
   实测：`ros2 topic info /imu -v` 显示 `/imu` 唯一发布者为 `gazebo_ros_imu_controller`，
   其填出的协方差逐位等于 xacro 中 stddev 的平方（陀螺 `6.11e-4^2 = 3.73321e-7`、
   加计 `4.90e-3^2 = 2.401e-5`）。机理见 `/opt/ros/humble/include/gazebo_ros/utils.hpp`
   的 `NoiseVariance`：Gaussian 返回 stddev 的平方、no noise 返回 0、custom 返回 -1。
2. 连带作废：由「R=0 使 K 退化为 1」推出的「必须先补协方差、再加噪声」顺序约束，
   在本环境不成立。协方差与噪声由插件同一次读取产生，不存在 R 为 0 的窗口期。
   **本条的预注册陷阱降级为「理论存在、本环境不触发」的负结果**，
   仍保留原文，用于说明「若换用不填协方差的插件，该陷阱会真实发生」。
3. 仍然成立的部分：插件只按 SDF 填白噪声方差，不含接触求解器带来的物理抖动。
   实测静置总 stdev `1.0866e-3` rad/s（方差 `1.1807e-6`），对配置的 `3.733e-7`
   是 3.16 倍。故 `imu_covariance_fix` 仍需存在，但职责由「补缺失的协方差」
   改为「用实测方差覆盖被低估的协方差」，另加零偏扣除与 orientation 置 -1。
4. 为什么当初会得出错结论（归因，标「假设、待验证」）：2026-11-28 20:08 那次
   「已由执行端实跑确认」的观测，很可能是在 `install/` 副本仍为旧无噪声版本、
   噪声块未注册的状态下做的，此时协方差自然为 0。该归因**尚未通过「移除噪声块后
   重测协方差是否为 0」验证**，故只作假设，不作定论。
5. 原文「验证判据」整句作废，替换为：`ros2 topic echo /imu --once --field
   angular_velocity_covariance` 首元素应为 `3.733e-7`（非 0，说明插件确实填了）；
   `/imu/fixed` 首元素应为 `1.1807e-6`（实测方差覆盖值，比上游高 3.16 倍）；
   两话题同时存在即证明 relay 在链路里。判据从「上游为 0」翻转为「上游非 0 且
   与 SDF stddev 平方吻合」，这正是本条被推翻的直接表现。

## 2026-11-29 协方差填对了不等于零偏被扣除（方法论错误，已修正）

**性质**：不是故障，是认知错误。上一版结论把「补协方差」当成「加噪声的全部前置工作」，
漏掉了常值零偏这条与协方差完全无关的误差通道。记录在此，防止后续再按「协方差准 = 融合准」推导。

**错误推理与推翻依据**：

1. 旧推理：B 分支下协方差恒为 0 使 K 退化为 1，故补上协方差后融合即可正确工作。
   错在只覆盖了「随机噪声被过度信任」这一条，未覆盖「常值偏差被无条件信任」这一条。
2. 关键差异：协方差只改变卡尔曼增益 K（预测与测量的加权比例），不改变测量值本身。
   零偏是叠加在 `angular_velocity.z` 上的常数，无论 R 取 1e-7 还是 1e-3，
   该常数都会被原样送入状态更新，只是权重不同。
3. 推翻依据（实测量）：`imu_bias` 为真时 `angular_velocity.z` 的静置均值比
   `imu_bias` 为假时高约 0.01745 rad/s（1 deg/s）。单轮巡逻约 200 s，
   累积航向偏差约 200 deg；即便 R 取到最优，200 deg 也不会缩小。

**被否决的方案：`differential: true`**（我的错误建议，TRAE 驳回）

`robot_localization` 的 `differential` 是对该测量量做时间差分后再融合。
对 `vyaw` 差分得到的是**角加速度**，常值偏置确实被消掉，但物理量语义已经错位，
EKF 会把角加速度当作角速度融合，误差比带偏更严重。故零偏只能显式扣除，不能靠差分。

**处置（已落地）**：`imu_covariance_fix.py` 增加静置零偏标定，仅作用于 `angular_velocity.z`：

1. `bias_calib` 默认 true，`calib_start_delay` 5.0 s、`calib_window` 3.0 s，
   时间基准为消息头仿真时间戳（非墙钟，因实时因子不恒为 1）；
2. 统计量用中位数而非均值，避免落地振荡期的离群样本拖偏估计；
3. 可信性检查：窗口 stdev 超过静止基线 1.0866e-3 的 2 倍（2.1732e-3）即判不可信，
   此时**保留估计值打日志但不扣除**——若车在转，中位数减掉的是真实转速
   （0.5 rad/s 旋转时引入 28.6 deg/s 误差，是 1 deg/s 偏置的 28 倍）；
4. 标定判决前不发布 `/imu/fixed`，避免 8 s 窗口内约 8 deg 的带偏数据进入 EKF。

**验证判据**：节点启动日志出现 `zero-bias calibration OK: bias_z=... n=... stdev=...`，
且 `/imu/fixed` 的 `angular_velocity.z` 在车静止时应回到 ±2e-3 rad/s 量级，
而 `/imu` 原始值仍在 0.01745 rad/s 附近，两者差值即扣除量。

**[2026-11-29 12:06 更正] 本条两处措辞与两处处置已按 TRAE 裁决修改，原文保留不改写。**

1. 「推翻依据（实测量）」措辞错误，实为**反推**。我们从未实跑 `imu_bias:=false` 组；
   真实证据是：`/imu` 的 `angular_velocity.z` 实测 `0.0178425`，与无偏基线的差值
   反推为 `0.01745` rad/s。反推只能说明「偏置在数值上存在」，不能说明「关闭开关后
   该偏置消失」，后者仍需一次对照实跑才能标「已确认」。
2. 「可信性检查不可信时保留估计值打日志但不扣除」已改为 **fail fast**：
   打 ERROR、进程非零退出。理由：不扣除却继续发布，会让下游 EKF 融合一组未扣偏置
   的数据，结果与「没接 IMU」那组等价，而实验标签仍写着已接 IMU，属静默数据污染。
   失败必须可见，故退出而不降级运行。
3. 「标定判决前不发布」保留，但性质澄清：这是**短暂的、有日志预告的**空窗（约 8 s），
   与「标定失败后静默不发」不同。后者已被上一条的 fail fast 取代。
4. 「B 组 / C 组」组别口径已按 2026-11-29 12:06 裁决取消：C 组（不标定）不再作为
   实验组执行，`bias_calib` 开关保留仅作手工对照能力。本条正文中的 B/C 提法
   属旧口径，以 12:06 裁决为准。
5. 本条同时是「协方差填对了不等于零偏被扣除」的落点：R 取实测 `1.0866e-3`
   （方差 `1.1807e-6`），比插件按 SDF 填的 `3.733e-7` 高 3.16 倍，R 更准之后
   200 deg 的零偏累积仍然存在——这两件事互不替代，正是本条要固定的结论。

## 2026-11-29 初始位姿未送达 AMCL，patrol 空转 900 s（B 组首轮，已加补偿与快速失败）

**现象**：`run_one_ekf_20261129_151341`。终端停在 `launching patrol (rounds=1)` 之后，
`patrol.log` 仅 9 行，停在 `语音合成成功：正在准备初始化位置`；脚本一直等满
`PATROL_TIMEOUT=900 s` 才报 `[FAIL] step=S5 reason=patrol_timeout:900s exit=6`。
从外面看像「卡住不动」，实际是两条互等。

**证据（取自该 run 目录日志）**：

| 时刻（仿真钟） | 事件 | 出处 |
|:---|:---|:---|
| 1795936426.3 | `imu_covariance_fix` 开始持有 `/imu/fixed` | `gazebo.log` |
| 1795936434.7 | 零偏标定 OK，bias_z=1.7870e-02 rad/s | `gazebo.log` |
| 1795936444.0 | amcl 收到 202×161 地图 | `nav2.log` L52 |
| 1795936446.1 | amcl 首次告警 `cannot publish a pose ... Please set the initial pose` | `nav2.log` L225 |
| 1795936452.5 | patrol_node 打印 `Publishing Initial Pose` | `patrol.log` L7 |
| 1795936452.7 | amcl 仍在告警（即该消息未生效） | `nav2.log` L241 |
| 1795937350.1 | 最后一条同类告警 | `nav2.log` L2455 |

计数核对：全 `nav2.log` 中 `cannot publish a pose` = **423**，从 15:14:06 持续到 15:27:50 被杀；
而 patrol 在 15:14:12 确实发过一次。即 AMCL 全程处于「没有初始位姿」状态。

**[2026-11-29 16:50 更正] 本条初稿用「`Received a 2D initial pose` 计数 = 0」作证据，该证据无效，已撤。**
2026-11-29 16:31 那轮跑通后复查发现：该字符串在本版 Nav2（Humble）的输出里**根本不存在**，
无论是否收到位姿都不会打印。故「计数 0」只能证明日志里没有这句话，不能证明 AMCL 没收到位姿。
这正是「grep 无命中即断言无」的错误用法。**站得住的证据是告警条数的对比**：
失败轮 423 条持续 13 分钟；成功轮 16:31 只有 5 条即停，之后正常出位姿。二者差两个数量级，
说明失败轮确实没收到、成功轮确实收到了。初稿其余结论（互等结构、处置）不受影响。

**因果链**：AMCL 无初始位姿 → 不发布 `/amcl_pose`、不更新 `map→odom`；
`patrol_node` 发完位姿后进入 `waitUntilNav2Active()`，它等 `/amcl_pose`；
两侧互等，谁也不会先动 → 脚本侧只有一个 900 s 超时兜底。

**与 2026-11-28 那条的关系**：同一处缺口（`waitUntilNav2Active()` 无超时、阻塞不可见），
但触发原因不同。11-28 那条是 nav2 容器只加载 3 个组件、`amcl` 根本没起来；
本次 nav2 完整加载、`amcl` 活着并在持续告警，是「消息没落地」。
故不能把 11-28 的「重启即好」直接套用为解释。

**未取证的部分**：为何这条 `/initialpose` 没被 AMCL 收到，日志无法判定。
候选：AMCL 激活与发布时刻的竞态、QoS 不匹配、发布后 publisher 立即析构导致未发出。
不做结论，只按「可观测判据 + 可恢复动作」处理。

**处置（已改 `scripts/run_one_experiment_ekf.sh`，记为 F3）**：
新增 S4.7，patrol 启动后等 `/amcl_pose`：
等 15 s 未出现 → 从 `ros2 param get /patrol_node initial_point` 取同一组位姿重发一次
`/initialpose`（不另存一份，避免与配置漂移）；再等 15 s 仍无 → `fail S4.7
localization_not_ready exit=7`，并把 `nav2.log` 末尾 20 行并入 `fail.log`。
效果：同类故障从「静默 900 s 报废」变为「最多 30 s 给出明确原因」；若为单次丢失则自动救回。
附带收益：11-28 那种「amcl 组件没起来」的变体也会在此处被拦下，因为同样没有 `/amcl_pose`。

**公平性声明**：A 组基线脚本未加此补丁（A 组三轮由旧脚本跑出，改动即破坏可复算前提）。
若 A 组后续复现同类故障，应给基线脚本加同一补丁并重跑基线，不能只让 B 组单方面享有补偿。

**状态**：补丁已改，**未在虚拟机验证**；下一次 B 组实跑为该补丁的首次验证。

## 2026-11-29 收摊顺序错误造出「活着但传输已断」的 daemon，连续误杀 4 轮实验

**现象**：B′ 组连跑三轮，首轮成功，之后每轮都在 S2.3 被判失败，两种形态：

| run | 报错 | 同一份 `gazebo.log` 里的事实 |
|:---|:---|:---|
| `171108` / `171204` | `relay_calib_timeout:50s` | `zero-bias calibration OK ... bias_z=1.75e-02`，标定 9 s 就成功了 |
| `171938` / `171959` | `relay_count:0` | 同上，标定同样成功 |

即：**节点活着、发布正常、标定完成，脚本却说它不存在。**

**根因**：`teardown()` 里两步顺序反了。

```
wait_topics_gone()      # 内部 ros2 daemon stop，再拉一个新 daemon 重建图
rm -rf /dev/shm/gz* /dev/shm/rmw*    # 紧接着把共享内存删了
```

新 daemon 刚站起来，脚下的共享内存段就被删除。FastDDS 的传输层随之失效，而进程仍在运行、命令也不报错，于是一个**永久返回空图**的 daemon 被留在了系统里。下一轮所有 `ros2 node list` / `topic echo` 都读到空图，判据据此把有效轮次判死。

只有首轮能过，是因为它处在本次删除尚未发生的窗口内。

**为什么难查**：失败信息（`relay_count:0`）指向「节点没起来」，而真实原因在上一轮的收摊阶段。判据没错，被观测的对象（CLI 看到的图）已经不代表真实系统了。

**处置（两处，均已改）**：

1. `teardown()` 与 `recover_stale()` 中，把 `ros2 daemon stop` 移到 `rm -rf /dev/shm/...` **之前**，并 `sleep 0.5` 等它真正退出。收摊结束时系统里不存在 daemon，下一轮 CLI 会自己起一个干净的。
2. S2.3 判死前把现场写入 `fail.log`：`ros2 node list`、`ros2 topic info /imu/fixed -v`、`ps -ef | grep imu_covariance`、`ros2 daemon status`。下次同类问题不必再靠猜。

**附带修订**：S2.3 的标定判据从「`ros2 topic echo` 能收到消息」改为「日志出现 `zero-bias calibration OK`」为主、echo 为后备。理由是前者把「CLI 能否收到」当成「节点是否已发布」，多了一层间接依赖；节点自己写的日志才是第一手证据。

**验证**：修后 B′ 组连跑三轮全部成功（`170633` / `172311` / `172750`），10/10 航点、图片 10/10。

**遗留**：修后收摊会出现 `TERM 后 20s + daemon 重建确认仍报发布者，转 KILL`，即慢路径被触发，每轮多约 20 s。`cleanup verify` 仍为 clean，数据不受影响，但收摊变慢的原因未单独取证——登记为待查项，不在本轮解决。

---

## 2026-12-28 local_costmap 下的 static_layer 是死配置（未加载，已删除）

**改动目的**：`local_costmap` 的 `plugins` 只加载 `["voxel_layer", "inflation_layer"]`，`static_layer` 从未被加载，但参数里仍留着 `static_layer` 块，永远不生效。留着会让人误以为局部代价地图吃了静态地图，按死配置清掉。

**涉及文件**：`src/patrol_simulation/config/nav2_params_hybrid.yaml`（只改这一个文件）

**现象**：`local_costmap.local_costmap.ros__parameters` 下存在 `static_layer:` 三行，而同级的 `plugins` 里没有它，参数与插件列表对不上。

**根因**：早期从 `nav2_params.yaml` 抄参数时，把 global 段用的 `static_layer` 块一并带进了 local 段；之后 local 的 `plugins` 定为 `voxel_layer` + `inflation_layer`（滚动窗口走体素层），这段参数没人清理，成了残留。

**修改前**（`local_costmap` 段，原 L393-395）：

```yaml
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: True
```

**修改后**：整块删除，`voxel_layer.scan` 之后直接接 `always_send_full_costmap: True`。

**修复项**：只删 local 段的死配置；local 的 `plugins` 列表不动；`global_costmap` 下的同名 `static_layer` 块一字不动。

**验证**：
- 用 `python -c` 调 `yaml.safe_load` 读整份文件，解析通过，15 个顶层 key；
- `local_costmap` 的 `plugins` 仍为 `["voxel_layer", "inflation_layer"]`，`static_layer` 已不存在；
- `global_costmap` 的 `plugins` 仍为 `["static_layer", "obstacle_layer", "inflation_layer"]`，其 `static_layer` 原样保留（`plugin: "nav2_costmap_2d::StaticLayer"` / `map_subscribe_transient_local: True`）；
- `git diff --stat` 为 `3 deletions(-)`，无其他行变动；文件换行符仍全为 LF（未整体改动）。

**备注**：`config/nav2_params.yaml` 是未被引用的备用参数副本（`scripts/` 与 `src/patrol_simulation/scripts/` 下的脚本、launch 全部指向 `nav2_params_hybrid.yaml`），其中同样的 `static_layer` 块本次**刻意不动**，避免一次改动牵扯两个文件。

---

## 2026-12-28 已知问题（暂不修）：同一分钟、同一航点的照片同名覆盖

**性质**：代码审查（同日全仓扫描）查出，本轮判定**暂不修**，仅登记，代码一行未动。

**现象**：`patrol_image` 落盘的文件名是 `img_<分组名>_<x>_<y>_<z>.png`。分组名在节点构造时取一次「当前分钟」，文件名里既没有轮次、也没有自增序号。同一分钟内、同一航点、同一位姿再拍一次，会直接覆盖上一次的文件（不报错、日志仍打「图片保存成功」）。

**根因**（`src/patrol_image/patrol_image/image_capture_node.py`）：

| 位置 | 代码 | 说明 |
|:---|:---|:---|
| L31 | `self.group_name_ = datetime.now().strftime('%Y%m%d_%H%M')` | 分组名在 `__init__` 里定死，整个节点生命周期只有这一个值 |
| L74-L76 | `f'{save_dir}img_{self.group_name_}_{pose.translation.x:3.2f}_...png'` | 文件名 = 分组名 + 位姿（两位小数），无轮次/序号 |

`patrol.launch.py` 只起一个 image 节点，而 `patrol_node` 是在**同一进程内**循环 `max_rounds` 轮，故多轮复用同一个分组名与同一批航点坐标。

**触发条件**：`ROUNDS>1`（即 `max_rounds>1`），且多轮都访问同一航点。当前只跑单轮——`run_one_experiment.sh` 的 `ROUNDS` 默认 1、`patrol_config.yaml` 的 `max_rounds: 1`——所以**当前不触发**。

**触发后的具体表现**（3 轮 × 10 航点为例）：

1. 实际写入 30 次，磁盘上只剩 **10 个文件**（20 次被覆盖）；
2. `scripts/run_one_experiment.sh` S5 的图片核验取跑前/跑后快照差集，`new_imgs` = 10，而 CSV 最后一行的 `succeeded` = 30；
3. 二者不等 → `fail S5 "image_count_mismatch:new=10 succ=30"`，**退出码 6**，整轮被记为失败——尽管导航本身 10/10 全对，问题只在图片计数。

**状态**：**未修（当前不跑多轮次）**。修法备选：文件名加轮次或自增序号，或每轮重建 `group_name_`；改动只在 image 节点一侧，不影响已跑出的单轮数据与基线对照。

## 2026-12-28 已知问题（暂不修）：副本工作区会按进程名误杀另一套工作区

**性质**：同上一条，代码审查查出，本轮判定**暂不修**，仅登记，代码一行未动。

**现象**：把仓库复制到别处（如桌面副本）后跑实验脚本，脚本仍以 `/home/robot/ros2_ws` 为工作区；清理残留时还会把**另一套正在运行的工作区**的 Nav2 与巡逻节点一起杀掉。事后 `cleanup verify` 仍打印 clean，`fail.log` 里没有任何异常，从日志看不出误杀过谁。

**根因**（两处，都在 `scripts/run_one_experiment.sh`）：

| 位置 | 代码/行为 | 问题 |
|:---|:---|:---|
| L6 | `WS=/home/robot/ros2_ws` | 工作区路径写死。副本里执行时，CSV/地图/参数仍指向原工作区，与「我在副本里改代码」的预期相反 |
| L189-193 | `pgrep -f` 交替匹配 `robocup_home\.world`、`nav2_bringup`、`patrol_mission`、`image_capture_node`、`patrol_node`、`capture_truth_pose` 六个模式 | 匹配的是**通用进程名**，不含任何工作区路径；而同处注释写的是「只认命令行含本工作区指纹的进程，避免误杀别的工作区实例」。`nav2_bringup`、`patrol_node` 这类名字任何一套工作区都会命中，按进程名区分不了归属 |

**触发条件**（两条同时满足）：

1. 执行 `--clean-only` 或 `RECOVER=1`（即进入残留清理分支 L353-366）；
2. 机器上另一套工作区（例如原 `~/ros2_ws`）正在运行。

**触发后的表现**：

1. `residual_pids` 把另一套的 Nav2、patrol、`capture_truth_pose` 一并列入残留；
2. `recover_stale`（L216-235）调用 `pkill_pgid`（L204-214），按**真实 pgid 整组**先 `TERM` 再 `KILL`，连同该进程组的子进程一起终止；
3. 另一套工作区的仿真当场中断；而本脚本侧 `teardown_verify`（L161-187）只复检本次脚本自己记录的 PID（L164 的判断条件），被误杀的别人进程不在复检范围内，于是日志照常打印 `cleanup verify: clean`，对外表现为「正常收摊」。

**状态**：**未修（当前只跑单轮、单套工作区）**。修法备选：`WS` 由 `BASH_SOURCE` 推导；残留匹配串补上 `$WS` 前缀，或在 `pgrep` 结果上二次过滤命令行是否含 `$WS`；两处应一起改，只改路径仍会误杀。

## 2026-12-28 已知问题（暂不修）：语音链路的 10 处已知弱点

**性质**：代码审查查出，逐条核实后判定**均不阻断当前基础流程**（语音播报 + 拍照 + 导航巡检，走 `run_one_experiment.sh` 那条路），本轮**暂不修**，仅登记。

**逐条现象与位置**：

| 编号 | 现象 | 位置 |
|:---|:---|:---|
| A1 | 服务端单线程 `rclpy.spin`，回调里 `say()` 后同步 `wait()`，播报期间收不到新请求，多句请求只能排队串行 | speech_node.py L17-18、L26 |
| A2 | 回调无 try/except，且不考虑播报结果直接 `response.result = True`；`espeakng` 一旦抛异常（如音频设备缺失），回调中断、响应不回、`spin` 退出 | speech_node.py L15-20 |
| A3 | 客户端 `call_async` 后只挂 `add_done_callback`，无超时、无取消路径；服务端不回则 future 永久 pending，只留一条 warn | patrol_node.py L258、L262-271 |
| A4 | `voice = 'zh'` 写死，节点不声明任何参数（无 `declare_parameter`），音色/语速不可配 | speech_node.py L13、L8-13 |
| A5 | 无语音识别、无唤醒词、无音频话题：全文件只有一个服务，无 publisher/subscription | speech_node.py L10-11（全文 28 行） |
| A6 | 服务响应只有 `bool result`，无法区分「未就绪」「合成失败」「播到一半中断」 | SpeechText.srv L1-3 |
| A7 | `python3-espeakng` 依赖键不可靠：`espeakng` 是 Python 包、不在 ROS 依赖体系内，键名与实际安装方式未经校验 | patrol_speech/package.xml L12；README.md L167 自述「需自行确认」 |
| A8 | `main()` 无 try/finally，Ctrl+C 时 `destroy_node`/`shutdown` 被跳过（当前靠进程退出兜底） | speech_node.py L23-28 |
| A9 | 实验脚本就绪检查与监控都不覆盖 `speech_text` 服务，服务未起也能进 S4 | run_one_experiment.sh L21（`READY_TOPICS` 只有 `/scan /odom /cmd_vel`）、L429；tools/monitor 无 speech 相关采集 |
| B10 | `patrol_speech`、`patrol_mission` 的 `test_depend` 悬空：两包均无 `test/` 目录，`setup.py` 的 `exclude=['test']` 也指向不存在的目录，`colcon test` 无测试可跑却仍拉 lint 依赖 | patrol_speech/package.xml L14-17；patrol_mission/package.xml L18-21；两包 setup.py L8 |

**为什么判「暂不影响当前基础流程」**：导航巡检与拍照不依赖本链路——`patrol_node` 的播报是 fire-and-forget（A3），服务端串行阻塞（A1）只影响播报节奏，不会反过来堵导航；`patrol_node` 侧另有 5×1 s 的服务就绪重试，服务起晚最多丢首句播报（A9）；A2 的崩溃路径需 `espeakng` 真的抛异常才触发，当前音频环境可用故未发生。

**状态**：**未修（暂不影响基础流程）**。若日后要修，优先级建议 A2 > A9 > A3：A2 是唯一可能让语音**静默失效**的路径（异常→spin 退出→launch 不重启→后续全程无播报，日志里只有一条 traceback）。

## 2026-12-28 已知问题（暂不修）：patrol_image 的 4 处局部缺陷

**性质**：代码审查查出，原为 4 条独立发现，合并登记；均局限在图片落盘环节，不改变图片数量、不改变 CSV 统计口径、不影响导航。编号沿用审查报告的原编号（第 2 条「图片与位姿不同时刻」已在上文单独登记，此处不重复；第 6、7 条不纳入本文）。

| 编号 | 现象 | 位置 |
|:---|:---|:---|
| 1（截断） | 文件名第三段坐标恒为 `0.00`：2D 导航下 `base_footprint` 的 z 恒等于 0，`{pose.translation.z:3.2f}` 永远打印 0.00，占一个字段却无信息量 | image_capture_node.py L74-76 |
| 3 | `record_img` 逻辑中间夹着一个悬空的字符串字面量 `"""功能：保存图片"""`：它位于旧图清理之后、保存逻辑之前，不绑定任何函数（真正的 docstring 在 L39-41），读起来像一段被遗忘的旧文档 | image_capture_node.py L59-61 |
| 4 | 旧图清理对 `os.scandir` 的条目直接调 `e.stat()` 与 `os.remove()`，无 try/except：扫描到删除之间文件若被外部删掉或占用，会抛 `FileNotFoundError`/`PermissionError`，把整个 `capture_image` 请求打断 | image_capture_node.py L56、L58 |
| 5 | `tf_transformations` 在 package.xml 里声明为 `<depend>`，但本包代码从未 import（只用 `tf2_ros`），rosdep 会白解析一个不用的依赖 | patrol_image/package.xml L14（对照 image_capture_node.py L1-9 的 import 清单） |

**为什么判「暂不影响当前基础流程」**：第 1 条只影响文件名可读性——文件名的唯一性由「分组名 + x/y 两位小数」承担，z 段恒 0 不引入碰撞（多轮覆盖是另一个问题，另有条目）；第 3 条是恒真表达式，解释器求值后即丢弃，运行时无行为；第 4 条需「扫描之后、删除之前文件被外部改动」才触发，当前只有单进程在写，跑完才做统计，无并发写者，即便触发也只是该次拍照返回失败、CSV 记一次 `failed`，导航照常继续；第 5 条只影响依赖解析，不影响运行。

**状态**：**未修（暂不影响基础流程）**。