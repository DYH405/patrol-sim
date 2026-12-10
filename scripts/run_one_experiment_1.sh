#!/bin/bash
# 单次端到端实验：重启Gazebo -> 等就绪 -> 跑一轮巡逻 -> 落CSV -> 采真值末点 -> 关仿真
set -u

##----------路径命名----------
WS=/home/robot/ros2_ws
CSV=$WS/experiment_logs/patrol_runs.csv
TRUTH_CSV=$WS/experiment_logs/truth_last_pose.csv
MAP=$WS/src/patrol_simulation/maps/my_map.yaml
NAV2_PARAMS=$WS/src/patrol_simulation/config/nav2_params_hybrid.yaml
CAPTURE=$WS/scripts/capture_truth_pose.py

RUN_TS=$(date +%Y%m%d_%H%M%S)
LOG_DIR=$WS/experiment_logs/run_one_$RUN_TS
mkdir -p "$LOG_DIR"
FAIL_LOG=$LOG_DIR/fail.log

READY_TIMEOUT=${READY_TIMEOUT:-60}
ACTION_TIMEOUT=${ACTION_TIMEOUT:-120}
PATROL_TIMEOUT=${PATROL_TIMEOUT:-900}
READY_TOPICS=${READY_TOPICS:-"/scan /odom /cmd_vel"}
# ROUNDS 同时透传给 launch 的 max_rounds 与 S5 的「第N轮完成」计数校验，两者必须同源
ROUNDS=${ROUNDS:-1}
# 必须与 launch 中 image_capture_node 的 img_save_path 一致，否则跑前/跑后快照差集恒为空
IMG_DIR=$WS/patrol_images

##----------PID组----------
GAZEBO_PID= NAV2_PID= PATROL_PID= CAPTURE_PID= RVIZ_PID=

##----------运行开关----------
TEARDOWN_DONE=0
TEARDOWN_DIRTY= # 收摊复检结果，非空表示仍有残留，S7 据此返回非 0
RECOVER=${RECOVER:-0} # 1=发现本工作区残留时自动清理后再跑；0=只报告并退出（默认，避免误清手动实例）
CLEAN_ONLY=0 # 1=只做清理+复检后退出，不启动任何节点（--clean-only 触发）
RVIZ=${RVIZ:-1} # 1=启动 RViz2 可视化（默认，与 gazebo.sh 一致）；0=不启动
RVIZ_WARMUP=${RVIZ_WARMUP:-15} # 起巡逻前等 RViz 渲染就绪的上限秒数，见 S4 预热段注释

log() { echo "[INFO] $*"; }
fail() { echo "[FAIL] step=$1 reason=$2 exit=$3" | tee -a "$FAIL_LOG"; exit "$3"; }

log "log dir: $LOG_DIR" # 一开始就给出日志位置，便于另开终端 tail -f 观察进度

# 三个参数均不致命：--no-rviz 沿用 gazebo.sh 约定，--clean-only 是恢复入口，未知参数仅提示以免拼错被静默吞掉
for arg in "$@"; do
  case $arg in --no-rviz) RVIZ=0 ;; --clean-only) CLEAN_ONLY=1 ;; *) log "warning: 未知参数已忽略: $arg" ;; esac
done

# 仅订阅者也会让话题出现在列表，故必须按发布者计数判定「是否真有节点在发」
topic_has_publisher() { local n; n=$(ros2 topic info "$1" 2>/dev/null | awk '/^Publisher count:/{print $3}'); [ "${n:-0}" -gt 0 ] 2>/dev/null; }

collect_tree() { echo "$1"; local c; for c in $(pgrep -P "$1" 2>/dev/null); do collect_tree "$c"; done; }

# setsid 生效时 PID 自成会话/进程组，可按 -PID 整组发信号；否则退化为按进程树逐个发
signal_pid() {
  local pid=$1 sig=$2 pgid sid
  [ -n "$pid" ] || return 0
  pgid=$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' '); sid=$(ps -o sid= -p "$pid" 2>/dev/null | tr -d ' ')
  if { [ -n "$pgid" ] && [ "$pgid" = "$pid" ] && [ "$sid" = "$pid" ]; } || ps -eo pgid= 2>/dev/null | tr -d ' ' | grep -qx -- "$pid"; then
    kill -"$sig" -- "-$pid" 2>/dev/null
  else
    kill -"$sig" $(collect_tree "$pid") 2>/dev/null
  fi
}

# /scan 与 /amcl_pose 均无发布者才算收干净：任一还在发说明仿真或定位仍有存活实例
no_pub() { ! topic_has_publisher /scan && ! topic_has_publisher /amcl_pose; }

# 轮询 no_pub，$1 超时秒。分行赋值：同行 $((...)) 会在前面变量生效前展开，set -u 下报未绑定变量
poll_no_pub() {
  local t=${1:-20}
  local d=$((SECONDS + t))
  while [ $SECONDS -lt $d ]; do no_pub && return 0; sleep 0.5; done
  return 1
}

# daemon:缓存，缓存不清理，发布者或者订阅者不会立刻消失
wait_topics_gone() { # 清理缓存来让话题消失
  ros2 daemon stop >/dev/null 2>&1 # 停 daemon 丢缓存
  sleep 1
  ros2 topic list >/dev/null 2>&1 # 预热：等新 daemon 建完首轮图，否则确认窗首轮读到空图
  poll_no_pub "${2:-8}"
}

# 僵尸进程不算存活：其 pgid 仍挂在 ps 里，但父进程（本脚本）退出后即被回收，不构成残留
wait_groups_gone() {
  local timeout=${1:-10} deadline alive pid pgids
  deadline=$((SECONDS + timeout))
  while [ $SECONDS -lt $deadline ]; do
    pgids=$(ps -eo pgid=,stat= 2>/dev/null | awk '$2 !~ /Z/ {print $1}' | tr -d ' ')
    alive=0
    for pid in "$RVIZ_PID" "$PATROL_PID" "$NAV2_PID" "$GAZEBO_PID" "$CAPTURE_PID"; do [ -n "$pid" ] && printf '%s\n' "$pgids" | grep -qx -- "$pid" && alive=1; done
    [ "$alive" -eq 0 ] && return 0
    sleep 0.5
  done
  return 1
}

# 收摊复检：进程组、话题、共享内存三项都干净才算真收干净
teardown_verify() {
  local dirty=""
  # 未启动过任何进程（如早期 fail）时跳过复检，避免把外部残留实例算到本次头上
  if [ -n "$GAZEBO_PID$NAV2_PID$PATROL_PID$CAPTURE_PID$RVIZ_PID" ]; then
    wait_groups_gone 10 || dirty="${dirty}${dirty:+,}proc_group_alive"
    # 进程组还在时跳过话题判定：发布者必然还在，判出来只是把同一根因写成两个脏项
    [ -z "$dirty" ] && { wait_topics_gone 12 || dirty="${dirty}${dirty:+,}topics_published"; }
    compgen -G "/dev/shm/gz*" >/dev/null 2>&1 && dirty="${dirty}${dirty:+,}shm_gz"
    compgen -G "/dev/shm/rmw*" >/dev/null 2>&1 && dirty="${dirty}${dirty:+,}shm_rmw"
  fi
  [ -z "$dirty" ] && { log "cleanup verify: clean (procs gone, topics gone, shm clear)"; return 0; }
  TEARDOWN_DIRTY=$dirty
  log "cleanup verify: DIRTY ($dirty)"
  echo "[DIRTY] teardown:$dirty" >> "$FAIL_LOG"
  return 1
}

# 只认命令行含本工作区指纹的进程：world/params 路径与包名均为本仓库独有，比纯进程名精确，避免误杀别的工作区
residual_pids() {
  pgrep -f -- "robocup_home\.world|nav2_bringup|patrol_mission|image_capture_node|patrol_node|capture_truth_pose" 2>/dev/null \
    | grep -vx -- "$$" || true # 排除脚本自身，防匹配到自己的命令行
}

print_residual() { local p has=0; for p in $(residual_pids); do has=1; ps -o pid=,ppid=,pgid=,stat=,lstart=,cmd= -p "$p" 2>/dev/null | head -1; done; [ "$has" -eq 1 ]; }

# 用真实 pgid 而非 $p：残留进程未必是组首，用 $p 会杀不到同组兄弟
pkill_pgid() {
  [ -n "$1" ] || return 0
  local pgid; pgid=$(ps -o pgid= -p "$1" 2>/dev/null | tr -d ' ')
  if [ -n "$pgid" ]; then kill -"$2" -- "-$pgid" 2>/dev/null; else kill -"$2" "$1" 2>/dev/null; fi
}

recover_stale() {
  local pids p deadline
  pids=$(residual_pids)
  [ -n "$pids" ] || return 1
  for p in $pids; do pkill_pgid "$p" TERM; done # 先 TERM 给优雅退出机会
  sleep 5
  for p in $pids; do pkill_pgid "$p" KILL; done # 再 KILL 兜底
  rm -rf /dev/shm/gz* /dev/shm/rmw* 2>/dev/null
  # 复检：wait_groups_gone 依据本脚本记录的 PID，此刻为空，故按残留指纹单独轮询
  deadline=$((SECONDS + 10))
  while [ $SECONDS -lt $deadline ] && [ -n "$(residual_pids)" ]; do sleep 0.5; done
  [ -z "$(residual_pids)" ] || return 1
  # 首轮 12 s 与 teardown_verify 同值：场景同类（上次被硬杀、daemon 缓存仍留着已死参与者），预算取小会让「连着跑第二次」在清理环节假失败
  wait_topics_gone 12
}

teardown() {
  [ "$TEARDOWN_DONE" -eq 1 ] && return 0
  TEARDOWN_DONE=1
  trap - EXIT INT TERM
  # 一个进程都没启动（--clean-only 正常结束、S2 早期失败）：无物可收，也避免把外部实例算到本次
  [ -n "$GAZEBO_PID$NAV2_PID$PATROL_PID$CAPTURE_PID$RVIZ_PID" ] || { log "teardown: nothing started by this run, skip"; return 0; }
  log "teardown: TERM rviz -> patrol -> nav2 -> gazebo"
  for pid in "$RVIZ_PID" "$PATROL_PID" "$NAV2_PID" "$GAZEBO_PID" "$CAPTURE_PID"; do signal_pid "$pid" TERM; done # rviz 排首位：避免它订阅着正在消亡的话题刷一堆错误
  # 保留二次确认：只有「停 daemon 重建图后仍报发布者」才打转 KILL 日志，避免把缓存未剔除误写成 TERM 失效
  wait_topics_gone || log "teardown: TERM 后 20s + daemon 重建确认仍报发布者，转 KILL"
  for pid in "$RVIZ_PID" "$PATROL_PID" "$NAV2_PID" "$GAZEBO_PID" "$CAPTURE_PID"; do signal_pid "$pid" KILL; done
  rm -rf /dev/shm/gz* /dev/shm/rmw* 2>/dev/null
  teardown_verify # 收摊后复检，结果记入 TEARDOWN_DIRTY
  log "cleanup done"
}
trap teardown EXIT
trap 'teardown; exit 130' INT
trap 'teardown; exit 143' TERM

# 话题/动作就绪轮询共用：$1 为 topic|action 子命令，$2 名称，$3 超时秒
wait_ready() {
  local cmd=$1 name=$2 timeout=${3:-60} elapsed=0
  while [ $elapsed -lt "$timeout" ]; do
    ros2 $cmd list 2>/dev/null | grep -q -- "$name" && { log "$cmd ready: $name (${elapsed}s)"; return 0; }
    sleep 1; elapsed=$((elapsed + 1))
  done
  return 1
}

csv_rows() { [ -f "$1" ] && wc -l < "$1" | tr -d ' ' || echo 0; }

##----------S2 启动仿真与导航（exit 2）----------
cd "$WS" || fail S2 "workspace_missing" 2
set +u # setup.bash 内部裸引用 COLCON_TRACE，set -u 下会直接退出
source install/setup.bash || fail S2 "setup_bash_failed" 2
# gzserver 加载 -s libgazebo_ros_init.so 靠 GAZEBO_PLUGIN_PATH 定位；install/setup.bash 与
# /opt/ros/humble/setup.bash 都不设置它，/usr/share/gazebo/setup.sh 只补 gazebo 自带插件目录
# /usr/lib/x86_64-linux-gnu/gazebo-11/plugins，仍不含 ROS 插件目录 /opt/ros/humble/lib。
# 漏掉会让 libgazebo_ros_init.so 加载失败 -> Gazebo 的 ROS 接口(含 /clock)不发布 -> S2 超时 fail。
# 放 set +u 区间内：setup.sh 里 export GAZEBO_RESOURCE_PATH=${GAZEBO_RESOURCE_PATH} 在 set -u 下会报 unbound。
source /usr/share/gazebo/setup.sh 2>/dev/null
export GAZEBO_PLUGIN_PATH=$GAZEBO_PLUGIN_PATH:/opt/ros/humble/lib
set -u
[ -f "$MAP" ] || fail S2 "map_missing:$MAP" 2
[ -f "$NAV2_PARAMS" ] || fail S2 "nav2_params_missing:$NAV2_PARAMS" 2
[ -f "$CAPTURE" ] || fail S2 "capture_script_missing:$CAPTURE" 2
INST_WORLD=$WS/install/patrol_simulation/share/patrol_simulation/worlds/robocup_home.world
grep -q "gazebo_ros_state" "$INST_WORLD" || fail S2 "install_stale:world_plugin_missing" 2
# Python 包在 --symlink-install 下不落实体文件（只有 egg-link 指向 build/），故按运行时真实导入路径解析
INST_NODE=$(python3 -c "import patrol_mission,os;print(os.path.join(os.path.dirname(patrol_mission.__file__),'patrol_node.py'))" 2>/dev/null)
[ -n "$INST_NODE" ] && [ -f "$INST_NODE" ] || INST_NODE=$WS/src/patrol_mission/patrol_mission/patrol_node.py
log "patrol_node source: $INST_NODE"
grep -q "need_nl" "$INST_NODE" || fail S2 "install_stale:newline_guard_missing" 2

# ----------残留实例检查（exit 5）----------
# 仅订阅者会让话题出现在列表但无发布者（如采集脚本/监控工具），不算残留
if topic_has_publisher /scan || topic_has_publisher /amcl_pose; then
  log "检测到残留：scan_or_amcl_published"
  print_residual || log "stale source: 命令行指纹不匹配本工作区，仅报告不清"
  if [ "$CLEAN_ONLY" -eq 1 ] || [ "$RECOVER" -eq 1 ]; then
    log "recover: 清理本工作区残留"
    recover_stale && log "recover: 成功，继续" \
      || { print_residual; fail S2 "stale_unrecoverable" 5; } # 清了还脏：残留不归我们或杀不掉，需人工介入
  else
    log "to clean: bash $WS/scripts/run_one_experiment.sh --clean-only"
    log "to auto-recover: RECOVER=1 bash $WS/scripts/run_one_experiment.sh"
    fail S2 "stale_ros_graph:scan_or_amcl_published" 5
  fi
fi

[ "$CLEAN_ONLY" -eq 1 ] && { log "clean-only done: 无残留"; exit 0; } # 仅清理模式：已确认无残留，不启动任何节点

# ----------gazebo----------
log "launching gazebo"
setsid ros2 launch patrol_simulation gazebo_test.launch.py > "$LOG_DIR/gazebo.log" 2>&1 &
GAZEBO_PID=$!

# Gazebo 就绪等待：固定 sleep 3（对齐 run_one_experiment_copy_2.sh 原始做法），不做 /clock 检测。
#   为什么回退成盲等：本机 gzserver 正常启动、world 加载、实体 spawn 成功后，/clock 话题仍不发布消息，
#   ros2 topic echo 无论默认 reliable 还是 --qos-reliability best_effort 都验证收不到（[2026-12-10] 实测），
#   30s 必超时误报 gazebo_clock_missing。根因记录在脚本末尾「负结果」段，先以可运行为优先。
#   代价：3s 固定等待不保证 Gazebo 真就绪，若机器负载高导致启动超过 3s，后续 Nav2 可能因 /clock
#   未就绪而 start 失败；届时把 3 调大（如 5~10）即可，不必改回检测。
sleep 3

# ----------Nav2----------
log "launching nav2"
setsid ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=True map:="$MAP" params_file:="$NAV2_PARAMS" > "$LOG_DIR/nav2.log" 2>&1 &
NAV2_PID=$!
sleep 2.5 # 等 Nav2 内部组件把 /scan /map /tf 发起来，RViz 才有东西可订阅

# ----------S2.5 RViz2----------
# 必须排在 S3 之前：rviz2 启动瞬间编译 GLSL、上传 202x161 地图 swatch、填 TF 缓存，CPU 有明显峰值；若压在
# patrol 的 init_robot_pose 上，实测会让 scan/TF 积压超过 TF 缓存 10 s 窗口、costmap 整帧丢弃（日志刷
# "timestamp earlier than all the data in the transform cache"），巡逻永久等不到激活。
if [ "$RVIZ" -eq 1 ]; then
  if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    log "rviz: 无图形环境(DISPLAY 未设置)，跳过可视化；如需远程请看日志或改用 RViz 远程连接"
  else
    log "launching rviz2"
    setsid ros2 run rviz2 rviz2 \
      -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz \
      --ros-args -p use_sim_time:=true > "$LOG_DIR/rviz.log" 2>&1 &
    RVIZ_PID=$!
    # 等 /rviz 节点出现在节点列表才算就绪；超时只清空 PID 继续跑，RViz 慢/失败不应阻断实验
    if timeout 30 bash -c 'until ros2 node list 2>/dev/null | grep -qx "/rviz"; do sleep 1; done'; then
      log "rviz2 up: node=/rviz"
    else
      log "rviz2 not ready in 30s, see $LOG_DIR/rviz.log"
      RVIZ_PID=
    fi
  fi
else
  log "rviz: 已按 --no-rviz 关闭可视化"
fi

##----------S3 就绪等待（exit 4）----------
for topic in $READY_TOPICS; do wait_ready topic "$topic" "$READY_TIMEOUT" || fail S3 "topic_missing:$topic" 4; done
# 等 navigate_to_pose 的 action 服务器出现（数量为 1），说明 Nav2 导航栈真正可用
if timeout "$ACTION_TIMEOUT" bash -c 'until ros2 action info /navigate_to_pose 2>/dev/null | grep -q "Action servers: 1"; do sleep 1; done'; then
  log "action ready: navigate_to_pose"
else
  fail S3 "action_missing:navigate_to_pose" 4
fi

##----------S4 起末点采集----------
rows_before=$(csv_rows "$CSV")
log "csv rows before patrol: $rows_before"
# 跑前图片快照：本轮新图 = 跑后 - 跑前，避免历史文件干扰
imgs_before=$(find "$IMG_DIR" -maxdepth 1 -name '*.png' -type f 2>/dev/null | sort)
log "images before patrol: $(printf '%s\n' "$imgs_before" | grep -c '\.png$' || true)"
setsid python3 "$CAPTURE" --watch --json "$LOG_DIR/pose_storage.json" > "$LOG_DIR/pose_watch.log" 2>&1 &
CAPTURE_PID=$!
# 等采集脚本订阅 /amcl_pose 再往下走；节点名必须和 capture_truth_pose.py 里 super().__init__('pose_capture') 一致
timeout 30 bash -c 'until ros2 topic info /amcl_pose --verbose 2>/dev/null | grep -q "pose_capture"; do sleep 1; done' \
  || fail S4 "capture_not_subscribed" 4

##----------S4.5 RViz 预热确认----------
# 判据用日志探针而非固定 sleep：rviz.log 出现 "Trying to create a map" 说明主地图 swatch 已上传，
# GLSL 编译与地图加载两个 CPU 峰值已过。上限 15 s 依据实测 2~6 s（含 GLSL 报错重试）留 2 倍余量；
# 超时仍继续跑：RViz 慢不该阻断实验，只记录告警便于事后归因。
if [ -n "$RVIZ_PID" ]; then
  rviz_deadline=$((SECONDS + RVIZ_WARMUP))
  while [ $SECONDS -lt $rviz_deadline ] && ! grep -q "Trying to create a map" "$LOG_DIR/rviz.log" 2>/dev/null; do sleep 0.5; done
  grep -q "Trying to create a map" "$LOG_DIR/rviz.log" 2>/dev/null && log "rviz warmup done: 主地图已渲染" || log "rviz warmup timeout ${RVIZ_WARMUP}s: 地图未渲染完成，继续跑（RViz 慢不应阻断实验）"
fi

log "launching patrol (rounds=$ROUNDS)"
setsid ros2 launch patrol_mission patrol.launch.py max_rounds:="$ROUNDS" > "$LOG_DIR/patrol.log" 2>&1 &
PATROL_PID=$!

##----------S5 跑一轮巡逻（exit 6）----------
# 以日志终句为准（在 CSV 写入之后、while 循环之外，max_rounds 改几都成立）
PATROL_LOG=$LOG_DIR/patrol.log
patrol_done=0
deadline=$((SECONDS + PATROL_TIMEOUT))
while [ $SECONDS -lt $deadline ]; do
  grep -q "巡逻结束，全程统计" "$PATROL_LOG" 2>/dev/null && { patrol_done=1; break; }
  if ! kill -0 "$PATROL_PID" 2>/dev/null; then
    sleep 1; grep -q "巡逻结束，全程统计" "$PATROL_LOG" 2>/dev/null && patrol_done=1
    [ "$patrol_done" -eq 1 ] || fail S5 "patrol_exited_early" 6
    break
  fi
  sleep 2
done
[ "$patrol_done" -eq 1 ] || fail S5 "patrol_timeout:${PATROL_TIMEOUT}s" 6
# CSV 只做辅助校验，不再决定何时退出
rows_now=$(csv_rows "$CSV")
[ "$rows_now" -gt "$rows_before" ] || fail S5 "csv_no_new_row:rows=$rows_now" 6
log "patrol finished: rows $rows_before -> $rows_now"

# 轮数校验：日志中"第N轮完成"条数应达到指定轮数，防止中途被切断却因终句误判为完成
rounds_done=$(grep -c '轮完成' "$PATROL_LOG" 2>/dev/null || true)
[ "${rounds_done:-0}" -ge "$ROUNDS" ] || fail S5 "rounds_short:done=${rounds_done:-0} want=$ROUNDS" 6

# 图片核验用跑前/跑后快照差集，不用日志计数：record_img 是 call_async 异步调用，末张图的 imwrite
# 与回调都发生在日志终句之后，进程随即退出，"图片保存成功"会少打一条（实测 10 张只打 9 条）
sleep 3 # 等待异步 imwrite 落盘
imgs_after=$(find "$IMG_DIR" -maxdepth 1 -name '*.png' -type f 2>/dev/null | sort)
new_list=$(comm -13 <(printf '%s\n' "$imgs_before") <(printf '%s\n' "$imgs_after") | grep '\.png$' || true)
new_imgs=$(printf '%s\n' "$new_list" | grep -c '\.png$' || true)
# 期望图片数取 CSV 最后一行的 succeeded（第5列）：掉一个巡逻点就该少一张图，不能固定比 10
succ=$(grep -v '^$' "$CSV" | tail -n 1 | awk -F, '{print $5}' | tr -d ' \r')
# 零字节图检查：收尾时整组 TERM 可能把 imwrite 掐断，留下空文件
zero_imgs=$(printf '%s\n' "$new_list" | while read -r f; do [ -n "$f" ] && [ ! -s "$f" ] && echo x; done | wc -l | tr -d ' ')
[ "${zero_imgs:-0}" -eq 0 ] || fail S5 "image_zero_byte:count=$zero_imgs" 6
[ "${new_imgs:-0}" -eq "${succ:-0}" ] || fail S5 "image_count_mismatch:new=$new_imgs succ=$succ" 6
log "images verified: new=$new_imgs succ=$succ zero=$zero_imgs"

##----------S6 采集真值末点（exit 7）----------
# 必须在关仿真前采，否则真值发布者已消失
log "capturing truth pose"
python3 "$CAPTURE" --finalize --json "$LOG_DIR/pose_storage.json" --csv "$TRUTH_CSV" --patrol-csv "$CSV" > "$LOG_DIR/truth.log" 2>&1
rc=$?
[ $rc -eq 0 ] || { cat "$LOG_DIR/truth.log" >> "$FAIL_LOG"; fail S6 "truth_capture_failed:rc=$rc" 7; }
tail -n 1 "$TRUTH_CSV"

##----------S7 收摊与复检（exit 8）----------
# TEARDOWN_DONE 保证 trap 不会重复执行
log "log dir: $LOG_DIR"
log "summary: rounds=$rounds_done images=$new_imgs/$succ csv_rows=$rows_before->$rows_now"
teardown
[ -z "$TEARDOWN_DIRTY" ] || fail S7 "teardown_dirty:$TEARDOWN_DIRTY" 8
log "run_one_experiment done"
exit 0

## =====================================================================
## [备忘] 以下模块我还未通读 / 未亲手写过，重构前按档位逐个消化
## =====================================================================

# ---- 必须懂（重构会动到，直接影响能否跑通）----
# install 过期校验（S2 开头）：grep world 里的 gazebo_ros_state 插件、patrol_node 里的 need_nl。
#   为什么：改了代码/配置却忘了 colcon build，会静默跑旧 install，一轮白跑；这里提前拦住。
# 残留检查分支（S2 残留实例检查段）：启动前查 /scan /amcl_pose 是否还有发布者。
#   为什么：上一轮没收干净就开跑，新老实例互相抢话题、发位姿，数据必脏；有残留走 --clean-only 或 RECOVER=1。
# wait_ready（约 L179）：轮询 /scan /odom /cmd_vel 话题是否就绪。
#   为什么：缺 /scan 巡逻一起步就挂；等就绪再往下走，把"启动慢"和"真起不来"区分开。
# wait_topics_gone（约 L77）：停 daemon 丢缓存 -> 预热重建图 -> 重新轮询发布者是否消失。
#   为什么：进程被 KILL 后 DDS 参与者的租约要一段时间才到期，期间 ros2 topic info 仍报 Publisher>=1，
#   这是"假残留"；只有停 daemon 丢缓存再查，报的才是真实发布者。本次 S2 残留误报就是靠它定位的。
# teardown（约 L160）：按 rviz->patrol->nav2->gazebo 顺序 TERM，二次确认后 KILL，清 /dev/shm，再复检。
#   为什么：rviz 排首位避免它订阅着正在消亡的话题刷一堆错误；TERM 给优雅退出机会，KILL 兜底。

# ---- 建议懂（批量连跑才会踩到）----
# topic_has_publisher（约 L51）：判断话题有无"发布者"（仅订阅者不算）。
#   为什么：残留判定和收摊复检都靠它；订阅者会让话题出现在列表，必须按发布者计数才算数。
# residual_pids / print_residual（约 L117-L122）：按本工作区指纹匹配残留进程。
#   为什么：只认命令行含 world 路径/包名的进程，避免误杀别的工作区实例。
# recover_stale（约 L146）：TERM -> 等 5s -> KILL -> 清 shm -> 复检。
#   为什么：优雅清理残留，先给机会退出再强杀，最后确认干净。
# teardown_verify（约 L103）：三项复检（进程组/话题发布者/shm）。
#   为什么：都干净才算真收干净，任一脏项记入 TEARDOWN_DIRTY，S7 据此返回非 0。
# csv_rows（约 L188）：数 CSV 行数。
#   为什么：S4 跑前跑后对比，判断本轮到底落了几行数据。
# S5 零字节图检查：统计新图里空文件数量。
#   为什么：收尾整组 TERM 可能把异步 imwrite 掐断留空文件，这里兜底。

# ---- 可跳过（出问题再回来查，平时不用懂）----
# collect_tree（约 L57）：递归收集子进程。
# signal_pid（约 L60）：按进程组/会话整组发信号（setsid 生效时按 -PID 发）。
# pkill_pgid（约 L139）：按真实 pgid 杀残留（残留未必是组首）。
# no_pub / poll_no_pub（约 L70）：轮询"发布者消失"的底层循环。
# wait_groups_gone（约 L92）：进程组消失确认，僵尸进程不算存活。
# 运行开关区（约 L32-L39）：TEARDOWN_DONE / TEARDOWN_DIRTY / RECOVER / CLEAN_ONLY / RVIZ_WARMUP。
# S4.5 RViz 预热确认：等 rviz.log 出现 "Trying to create a map" 才起巡逻。

## =====================================================================
## [负结果] Gazebo /clock 不发布问题（2026-12-10 记录）
## =====================================================================
# 现象：gzserver 正常启动、加载 robocup_home.world、spawn 实体、宣告 odom，但 /clock 话题收不到任何消息。
# 验证：ros2 topic echo /clock --once 默认 reliable 超时收不到；加 --qos-reliability best_effort 仍超时收不到。
#   两条都收不到 -> 排除「QoS 不匹配是唯一根因」，发布者要么没建起来、要么确实没发消息。
# 影响：任何依赖 /clock 消息的就绪检测（echo / hz）都会误判；Nav2 use_sim_time:=True 理论上也依赖 /clock，
#   但 copy_2 用 sleep 3 盲等仍能跑通实验，说明本机 Nav2 在 /clock 缺失下仍能走（或 /clock 稍后才出现）。
# 待查方向（按可能性排序，下次复现时优先执行）：
#   1) world 是否 paused：gazebo_ros_init 在 paused 下不发 /clock。先 `gz world -p` 查状态、`gz world -p false`
#      显式取消暂停再验证；同时查 gazebo_test.launch.py 是否显式 pause。
#   2) [Wrn] [gazebo_ros_init.cpp:178] 警告含义未确认，可能正是 /clock 发布者初始化失败的报错点，需读源码对应行。
#   3) /clock 话题是否存在：先 `ros2 topic list | grep clock`，若列表里都没有，则发布者根本没建（不是 paused 问题）。
# 处理：回退 sleep 3 盲等，保证可运行优先。若后续 Nav2 因缺 /clock 卡在 start，再回来按上述方向排查。