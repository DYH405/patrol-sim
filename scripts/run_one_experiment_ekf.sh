#!/bin/bash
# 单次端到端实验（B 组 EKF 变体）：重启Gazebo -> 等就绪 -> 跑一轮巡逻 -> 落CSV -> 采真值末点 -> 关仿真
#
# 本文件是 run_one_experiment.sh 的同构副本。下面按「差异类别」逐条列出每一处改动的理由，
# 不写「一共几处」：处数会随注释整理而变，写死的数字过几天就与 diff 对不上，而「同构」的
# 全部价值就在于 diff 可被逐行审计——清单对不上，审计就失去意义。这里要保证的是：
# diff 里出现的任何一行都能在下面找到归属与理由；反之，出现清单以外的差异即为改动错误。
# 审计命令：diff -u scripts/run_one_experiment.sh scripts/run_one_experiment_ekf.sh
#
# 【一、改变实验口径：A/B 两组的定义性差异】
#   F1) S2 启动仿真那一行改用 ekf_test.launch.py。这是 B 组的全部定义：EKF 接管
#       odom -> base_footprint 这条 TF（xacro 传 publish_odom_tf:=false），差速插件不再发。
#   F2) 新增 S2.3 relay 启动自检。A 组没有 relay 节点，无对应步骤可做。
#       为什么必须插在 nav2 之前判：relay 的 on_exit 挂了 Shutdown，标定失败会连带 gzserver
#       一起退出；若等 S3 才发现，脚本会先以 topic_missing:/scan 报错，把根因伪装成话题缺失。
#   F3) 新增 S4.7 定位就绪确认（初始位姿补偿 + 快速失败）。事故来源见该段注释：
#       2026-11-29 15:13 轮，patrol_node 发出 "Publishing Initial Pose" 后 AMCL 始终未收到，
#       阻塞在 waitUntilNav2Active()，脚本静默空转满 900 s 才超时报废。
#       A 组不加大段：A 组三轮基线由旧脚本跑出，改动即破坏可复算前提。
#       公平性声明：若 A 组后续复现同类故障，应给基线脚本加同一补丁并重跑基线，
#       不能只让 B 组单方面享受补偿。
#
# 【二、改变收摊耗时：不改变被测指标，但会改变每轮墙钟时长】
#   这一组不能归进「不改变任何行为」——被测指标确实不变，可是每轮总耗时会被抬高，
#   跨轮比较耗时（或按耗时反推是否触发补丁）时必须把这两项算进去。
#   T1) teardown() 内插入 ros2 daemon stop + sleep 0.5，并置于 rm -rf /dev/shm 之前。
#       原顺序是反的：wait_topics_gone 为重建图刚把 daemon 拉起来，紧接着就删
#       /dev/shm/rmw*，等于把活着的 daemon 脚下的共享内存段删掉，它此后长期返回空图，
#       下一轮 ros2 node list / topic echo 全部读空（171938、171959 两轮 relay_count:0
#       即此故，标定其实早已成功）。代价：每轮收摊多一次 ros2 CLI 进程启停加 0.5 s 定长等待。
#   T2) recover_stale() 内同一处修复（同样的顺序问题、同一条注释链）。只在 --clean-only
#       或 RECOVER=1 真正执行清理时出现，影响范围同样只是这段清理的耗时。
#   影响范围界定：两处都在巡逻结束、CSV 与真值末点落盘之后执行，故被测指标不受影响；
#   但「收摊/清理耗时」确实变了，不属于可以忽略的等价改写。
#
# 【三、只改日志与提示：不动执行路径】
#   L1) 标题行的「（B 组 EKF 变体）」与本段文件头说明（基线无此段）。
#   L2) LOG_DIR 前缀 run_one_ -> run_one_ekf_。只改日志落盘路径；
#       为什么必须改：A/B 两组的目录时间戳可能落在同一秒，同前缀会写进同一目录，
#       后跑的 gazebo.log 覆盖先跑的，事后无法分辨哪份属于哪组。
#   L3) log() 追加 tee -a "$LOG_DIR/run.log"。
#       为什么必须改：S4.7 的判定结果（amcl ready / 重发初始位姿）此前只打到终端，
#       跑完只留下一屏滚动的输出，事后无法复核补丁是否触发。2026-11-29 16:31 那轮
#       就因此无法判断，只能凭耗时推测。落盘后每一轮的判定链可回看，不改变任何行为。
#   L4) 日志文案改写（语义等价，只为可分辨、可 grep）：
#       - S2 残留提示 检测到残留：scan_or_amcl_published -> stale detected: scan_or_amcl_published，
#         与 fail 的 reason key 同语言，便于 grep 和对照 fail.log。
#       - S2 启动行 launching gazebo -> launching gazebo (ekf variant)（配合 F1）。
#       - S7 结尾 run_one_experiment done -> run_one_experiment_ekf done。
#       - S2 stale 分支两行提示里的脚本名（提示用户该敲哪个脚本做清理），共两处。
#
# 【四、删除与注释整理：不含任何逻辑变更】
#   D1) 删除 wait_for_lifecycle_active() 整个函数。基线里只定义、从未调用（grep 可证），
#       是死代码；留着反而让人以为某处在等 lifecycle，而 S3 本就只查 action server 存在。
#   D2) 删除全文的 ##----------xxx---------- 横幅及若干分节注释（路径命名 / PID组 / 运行开关 /
#       S2 / S3 / S4 / S4.5 / S5 / S6 / S7 / RViz2 / S2.5），职责改由段落首行注释承担。
#       理由：插入 S2.3、S4.7 之后，原横幅里的步骤编号与 exit 码标注已不再与代码顺序对应，
#       逐条改编号只会多出一批与实验无关的 diff；且横幅内容与紧随其后的注释重复。
#   D3) 删除 S3 中「这里只查 action server 存在，不能等 lifecycle…」两行。该结论已在 S4.7
#       的事故记录里完整展开（patrol 等 /amcl_pose、AMCL 等初始位姿的互等链），两处说明
#       重叠，合并到一处以免日后只改一边。
#   D4) 删除 recover_stale() 中「复检：wait_groups_gone 依据本脚本记录的 PID…」一行。
#       这段说明并入 T2 的注释块；residual_pids 轮询逻辑原样保留，代码未变。
#
# 为什么坚持同构而不是给基线脚本加环境变量开关（如 LAUNCH_FILE=）：A 组基线三轮
#   （run_one_20261128_102926 / 103349 / 103818）之所以能作为对照，前提是它们由
#   同一份代码跑出来。任何改动基线脚本执行路径的做法都会让这个前提失效。
#   故另建副本，让 A/B 的差异可以被 diff 直接审计：若两份脚本出现上述清单以外的差异，
#   一律视为改动错误，必须先修正再跑实验。做法沿用 gazebo_ekf.sh 已有的「同构便于 diff 审计」约定。
#
# 为什么不传 headless:=true（gazebo_ekf.sh 传了）：gazebo_test.launch.py 与
#   ekf_test.launch.py 都只起 gzserver、不起 gzclient（已逐行核对两份 launch 的
#   gazebo_node，cmd 均为 gzserver --verbose ... -s libgazebo_ros_init.so
#   -s libgazebo_ros_factory.so，且都未声明 headless 参数），GUI 行为本就一致；
#   基线脚本调用 gazebo_test.launch.py 时也没传该参数。传了会凭空多出一处差异，
#   破坏上面那份可审计清单。
set -u

WS=/home/robot/ros2_ws
CSV=$WS/experiment_logs/patrol_runs.csv
TRUTH_CSV=$WS/experiment_logs/truth_last_pose.csv
MAP=$WS/src/patrol_simulation/maps/my_map.yaml
NAV2_PARAMS=$WS/src/patrol_simulation/config/nav2_params_hybrid.yaml
CAPTURE=$WS/scripts/capture_truth_pose.py

RUN_TS=$(date +%Y%m%d_%H%M%S)
LOG_DIR=$WS/experiment_logs/run_one_ekf_$RUN_TS
mkdir -p "$LOG_DIR"
FAIL_LOG=$LOG_DIR/fail.log

READY_TIMEOUT=${READY_TIMEOUT:-60}
ACTION_TIMEOUT=${ACTION_TIMEOUT:-120}
PATROL_TIMEOUT=${PATROL_TIMEOUT:-900}
READY_TOPICS=${READY_TOPICS:-"/scan /odom /cmd_vel"}
ROUNDS=${ROUNDS:-1} # 巡逻轮数，透传给 launch 的 max_rounds，决定日志终句何时出现
IMG_DIR=$WS/patrol_images # 图片落盘目录，与 launch 中 image_capture_node 的 img_save_path 一致
export PATROL_IMG_DIR=$IMG_DIR # 透传给 patrol.launch.py，不设的话 image_capture_node 只报错不落盘

GAZEBO_PID=
NAV2_PID=
PATROL_PID=
CAPTURE_PID=
RVIZ_PID=
TEARDOWN_DONE=0
TEARDOWN_DIRTY= # 收摊复检结果，非空表示仍有残留，S7 据此返回非 0
RECOVER=${RECOVER:-0} # 1=发现本工作区残留时自动清理后再跑；0=只报告并退出（默认，避免误清手动实例）
CLEAN_ONLY=0 # 1=只做清理+复检后退出，不启动任何节点（--clean-only 触发）
RVIZ=${RVIZ:-1} # 1=启动 RViz2 可视化（默认，与 gazebo.sh 一致）；0=不启动
RVIZ_WARMUP=${RVIZ_WARMUP:-15} # 起巡逻前等 RViz 渲染就绪的上限秒数，见 S4 预热段注释

log() { echo "[INFO] $*" | tee -a "$LOG_DIR/run.log"; } # 同时落盘：S4.7 等关键判据只在终端出现过一次，事后无法复核
fail() { # $1 步骤 $2 原因 $3 退出码
  echo "[FAIL] step=$1 reason=$2 exit=$3" | tee -a "$FAIL_LOG"
  exit "$3"
}

log "log dir: $LOG_DIR" # 一开始就给出日志位置，便于另开终端 tail -f 观察进度

topics_present() { # $1 话题名（精确匹配）
  ros2 topic list 2>/dev/null | grep -qx -- "$1"
}

# 参数解析：--no-rviz 沿用 gazebo.sh/gazebo_ekf.sh 既有约定；--clean-only 为恢复入口
for arg in "$@"; do
  case $arg in
    --no-rviz) RVIZ=0 ;; # 显式关闭可视化
    --clean-only) CLEAN_ONLY=1 ;; # 只清不跑
    *) log "warning: 未知参数已忽略: $arg" ;; # 不致命，仅提示，避免拼错参数被静默吞掉
  esac
done

topic_has_publisher() { # $1 话题名；仅订阅者也会让话题出现在列表，故按发布者计数判定
  local n
  n=$(ros2 topic info "$1" 2>/dev/null | awk '/^Publisher count:/{print $3}')
  [ "${n:-0}" -gt 0 ] 2>/dev/null
}

collect_tree() { # 递归打印 PID 及其所有子孙
  local p=$1 c
  echo "$p"
  for c in $(pgrep -P "$p" 2>/dev/null); do
    collect_tree "$c"
  done
}

same_group() { # 记录的 PID 是否自成会话/进程组（setsid 生效）
  local pid=$1 pgid sid
  pgid=$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ')
  sid=$(ps -o sid= -p "$pid" 2>/dev/null | tr -d ' ')
  [ -n "$pgid" ] && [ "$pgid" = "$pid" ] && [ "$sid" = "$pid" ]
}

signal_pid() { # $1 PID $2 TERM|KILL
  local pid=$1 sig=$2 p
  [ -n "$pid" ] || return 0
  # 同组：按进程组整组发；不同组：退化为按进程树逐个发
  if same_group "$pid" || ps -eo pgid= 2>/dev/null | tr -d ' ' | grep -qx -- "$pid"; then
    kill -"$sig" -- "-$pid" 2>/dev/null
  else
    for p in $(collect_tree "$pid"); do
      kill -"$sig" "$p" 2>/dev/null
    done
  fi
}

wait_topics_gone() { # $1 首轮超时秒(默认 5) $2 二次确认秒(默认 8，0=不做二次确认)
  # 必须分行赋值：local 同一行多个赋值时，后面 $((...)) 展开发生在前面变量生效之前，
  # 配合 set -u 会报「timeout: 未绑定的变量」
  local timeout=${1:-5}
  local confirm=${2:-8}
  local deadline
  deadline=$((SECONDS + timeout))
  while [ $SECONDS -lt $deadline ]; do
    if ! topic_has_publisher /scan && ! topic_has_publisher /amcl_pose; then
      return 0
    fi
    sleep 0.5
  done
  # 首轮超时不等于脏，必须二次确认后才允许判脏。[2026-11-28 A 组] 依据连续两次实跑实测：
  #   run_one_20261128_004741 收摊报 DIRTY(topics_published) 退出 8；
  #   run_one_20261128_005242 开跑时 S2 的 stale 检查（同样调 topic_has_publisher）
  #   没有报 scan_or_amcl_published，收摊复检也 clean。同一套环境在约 30 s 内从
  #   「有发布者」变成「无发布者」，中间没有任何进程被重新拉起 —— 只能是缓存剔除，不是残留。
  # 机制（为什么不采信首轮结果）：
  #   1) topic_has_publisher 读的是 ros2 daemon 的图缓存。进程被 KILL 后，DDS 参与者要等
  #      租约到期才会从缓存里剔除，这段时间 ros2 topic info 仍报 Publisher count >= 1；
  #   2) 每次 ros2 topic info 都要新起一个 CLI 进程（实测约 1 s），首轮 5 s 的预算
  #      实际只采到 2~3 个样本，采样窗口比缓存剔除时间还短。
  # 二次确认的做法：ros2 daemon stop 丢掉缓存，下一次 ros2 调用会自启一个空图的新 daemon，
  #   此时再报发布者就只可能是真的还有进程在发。
  # 为什么不是 --no-daemon：Humble 的 ros2topic 动词没有该选项，只能停 daemon 重建。
  # 为什么不是把首轮超时从 5 s 加长到 20 s：剔除时间取决于租约，不可控；加长只是把误报
  #   挪后，遇到租约更长仍误报，且每次收摊都白等。
  # 代价（必须知道的副作用）：确认窗口内新 daemon 若还没建完图，可能把真实发布者漏判成 0。
  #   兜底在 S2：下一次开跑先查 scan_or_amcl_published，那时 daemon 已热，真实残留照样被拦住。
  [ "$confirm" -gt 0 ] || return 1
  ros2 daemon stop >/dev/null 2>&1
  sleep 1
  # 预热一次：这条调用会等新 daemon 起来并建完首轮图。缺这一步时，确认窗第一轮很可能
  #   拿到「还没发现任何参与者」的空图，把真实发布者读成 0，等于用假阴性换掉了假阳性。
  ros2 topic list >/dev/null 2>&1
  deadline=$((SECONDS + confirm))
  while [ $SECONDS -lt $deadline ]; do
    if ! topic_has_publisher /scan && ! topic_has_publisher /amcl_pose; then
      return 0
    fi
    sleep 0.5
  done
  return 1
}

wait_groups_gone() { # $1 超时秒，默认 10；四个进程组内均无存活成员则返回 0
  # 僵尸进程不算存活：其 pgid 仍挂在 ps 里，但父进程(本脚本)退出后即被回收，不构成残留
  # 分行赋值原因同 wait_topics_gone，避免 set -u 下未绑定变量
  local timeout=${1:-10}
  local deadline=$((SECONDS + timeout))
  local alive pid pgids
  while [ $SECONDS -lt $deadline ]; do
    pgids=$(ps -eo pgid=,stat= 2>/dev/null | awk '$2 !~ /Z/ {print $1}' | tr -d ' ')
    alive=0
    for pid in "$RVIZ_PID" "$PATROL_PID" "$NAV2_PID" "$GAZEBO_PID" "$CAPTURE_PID"; do
      [ -n "$pid" ] || continue
      printf '%s\n' "$pgids" | grep -qx -- "$pid" && alive=1
    done
    [ "$alive" -eq 0 ] && return 0
    sleep 0.5
  done
  return 1
}

teardown_verify() { # 收摊复检：进程组、话题、共享内存三项都干净才算真收干净
  local dirty=""
  # 未启动过任何进程（如早期 fail）时无需复检，避免把外部残留实例算到本次头上
  if [ -n "$GAZEBO_PID$NAV2_PID$PATROL_PID$CAPTURE_PID$RVIZ_PID" ]; then
    wait_groups_gone 10 || dirty="${dirty}${dirty:+,}proc_group_alive"
    # 进程组还在时跳过话题判定：发布者必然还在，判出来只是把同一个根因写成两个脏项，
    #   让人误以为有两个独立故障，实际处置动作只有「再杀一次」这一个。
    #   进程组已清空才查话题，此时仍报发布者才是真需要人看的情况（别的实例占了同一组话题）。
    # 首轮预算 12 s 而不是 5 s 的依据：每次 ros2 topic info 新起 CLI 约 1 s，
    #   wait_topics_gone 每轮要查 /scan 与 /amcl_pose 两个话题，5 s 只够 2~3 个样本；
    #   12 s 约 6 个样本，覆盖 KILL 后正常退出（非缓存）的那一小段抖动。
    #   超出后不再延长首轮，改由 wait_topics_gone 内部的 daemon 重建做二次确认，见该函数注释。
    if [ -z "$dirty" ]; then
      wait_topics_gone 12 || dirty="${dirty}${dirty:+,}topics_published"
    fi
    compgen -G "/dev/shm/gz*" >/dev/null 2>&1 && dirty="${dirty}${dirty:+,}shm_gz"
    compgen -G "/dev/shm/rmw*" >/dev/null 2>&1 && dirty="${dirty}${dirty:+,}shm_rmw"
  fi
  if [ -n "$dirty" ]; then
    TEARDOWN_DIRTY=$dirty
    log "cleanup verify: DIRTY ($dirty)"
    echo "[DIRTY] teardown:$dirty" >> "$FAIL_LOG"
    return 1
  fi
  log "cleanup verify: clean (procs gone, topics gone, shm clear)"
  return 0
}

residual_pids() { # 只认命令行含本工作区指纹的进程，避免误杀别的工作区实例
  # 指纹取 world 路径/params 路径/包名：均为本仓库独有，比纯进程名(gzserver)精确
  pgrep -f -- "robocup_home\.world|nav2_bringup|patrol_mission|image_capture_node|patrol_node|capture_truth_pose" 2>/dev/null \
    | grep -vx -- "$$" || true # 排除脚本自身，防匹配到自己的命令行
}

print_residual() { # 打印残留进程详情，便于远程判断归属；有残留返回 0
  local p has=0
  for p in $(residual_pids); do
    has=1
    ps -o pid=,ppid=,pgid=,stat=,lstart=,cmd= -p "$p" 2>/dev/null | head -1
  done
  [ "$has" -eq 1 ]
}

pkill_pgid() { # $1 PID $2 TERM|KILL；按该进程的真实 pgid 整组发信号
  local p=$1 sig=$2 pgid
  [ -n "$p" ] || return 0
  pgid=$(ps -o pgid= -p "$p" 2>/dev/null | tr -d ' ')
  # 用真实 pgid 而非 $p：残留进程未必是组首，用 $p 会杀不到同组兄弟
  if [ -n "$pgid" ]; then
    kill -"$sig" -- "-$pgid" 2>/dev/null
  else
    kill -"$sig" "$p" 2>/dev/null
  fi
}

recover_stale() { # 清理本工作区残留并复检；成功返回 0
  local pids p deadline
  pids=$(residual_pids)
  [ -n "$pids" ] || return 1
  for p in $pids; do pkill_pgid "$p" TERM; done # 先 TERM 给优雅退出机会
  sleep 5
  for p in $pids; do pkill_pgid "$p" KILL; done # 再 KILL 兜底
  # [2026-11-29 18:55] 与 teardown 同一处根因：清 /dev/shm 前必须先停 daemon，
  #   否则会把一个正在运行的 daemon 的共享内存段删掉，它此后长期返回空图。
  ros2 daemon stop >/dev/null 2>&1 || true
  sleep 0.5
  rm -rf /dev/shm/gz* /dev/shm/rmw* 2>/dev/null
  deadline=$((SECONDS + 10))
  while [ $SECONDS -lt $deadline ]; do
    [ -z "$(residual_pids)" ] && break
    sleep 0.5
  done
  [ -z "$(residual_pids)" ] || return 1
  # 首轮 12 s 与 teardown_verify 取同一个值：这里的调用场景（上一次被硬杀、daemon 缓存里
  #   还留着已死参与者）与收摊复检完全同类，预算取小会让「连着跑第二次」在清理环节假失败。
  #   超时后由 wait_topics_gone 内部停 daemon 重建图再确认，见该函数注释。
  wait_topics_gone 12 || return 1
  return 0
}

teardown() {
  [ "$TEARDOWN_DONE" -eq 1 ] && return 0
  TEARDOWN_DONE=1
  trap - EXIT INT TERM
  # 本脚本一个进程都没启动（如 --clean-only 正常结束、S2 早期失败）：无物可收，直接返回，
  # 避免打出误导性的 TERM 日志，也避免把外部实例误算到本次
  if [ -z "$GAZEBO_PID$NAV2_PID$PATROL_PID$CAPTURE_PID$RVIZ_PID" ]; then
    log "teardown: nothing started by this run, skip"
    return 0
  fi
  log "teardown: TERM rviz -> patrol -> nav2 -> gazebo"
  signal_pid "$RVIZ_PID" TERM # 先关可视化：避免它订阅着正在消亡的话题刷一堆错误
  signal_pid "$PATROL_PID" TERM
  signal_pid "$NAV2_PID" TERM
  signal_pid "$GAZEBO_PID" TERM
  signal_pid "$CAPTURE_PID" TERM
  # 这里刻意保留二次确认（默认 8 s）：只有「停 daemon 重建图后仍报发布者」才打转 KILL 日志，
  #   否则这句话会把「缓存还没剔除」误写成「TERM 没生效」，掩盖真实原因。
  # 代价：TERM 真没生效时多花约 10 s（2 s 停 daemon + 8 s 确认窗），只在慢路径上出现。
  wait_topics_gone || log "teardown: TERM 后 5s + daemon 重建确认仍报发布者，转 KILL"
  for pid in "$RVIZ_PID" "$PATROL_PID" "$NAV2_PID" "$GAZEBO_PID" "$CAPTURE_PID"; do
    signal_pid "$pid" KILL
  done
  # [2026-11-29 18:55 根因修复：先停 daemon，再清 /dev/shm]
  #   原来的顺序是反的，会造出一个「活着但传输已断」的 daemon：
  #   wait_topics_gone 为重建图刚把 daemon 拉起来，紧接着下面 rm /dev/shm/rmw*
  #   就把它脚下的共享内存段删了。该 daemon 之后一直返回空图，
  #   于是下一轮的 ros2 node list / topic echo 全部读空
  #   —— 171938、171959 两轮 relay_count:0 就是这么来的（标定其实早已成功）。
  #   顺序调整后，收摊结束时不存在 daemon，下一轮 CLI 会自己起一个干净的。
  ros2 daemon stop >/dev/null 2>&1 || true
  sleep 0.5
  rm -rf /dev/shm/gz* /dev/shm/rmw* 2>/dev/null
  teardown_verify # 收摊后复检，结果记入 TEARDOWN_DIRTY
  log "cleanup done"
}
trap teardown EXIT
trap 'teardown; exit 130' INT
trap 'teardown; exit 143' TERM

wait_for_topic() { # $1 话题 $2 超时秒
  local topic=$1 timeout=${2:-60} elapsed=0
  while [ $elapsed -lt "$timeout" ]; do
    if ros2 topic list 2>/dev/null | grep -q -- "$topic"; then
      log "topic ready: $topic (${elapsed}s)"
      return 0
    fi
    sleep 1
    elapsed=$((elapsed + 1))
  done
  return 1
}

wait_for_action() { # $1 action名 $2 超时秒
  local name=$1 timeout=${2:-120} elapsed=0
  while [ $elapsed -lt "$timeout" ]; do
    if ros2 action list 2>/dev/null | grep -q -- "$name"; then
      log "action ready: $name (${elapsed}s)"
      return 0
    fi
    sleep 1
    elapsed=$((elapsed + 1))
  done
  return 1
}

csv_rows() { # 统计行数，文件不存在按0
  if [ -f "$1" ]; then wc -l < "$1" | tr -d ' '; else echo 0; fi
}

# S2 启动仿真与导航
cd "$WS" || fail S2 "workspace_missing" 2
set +u # setup.bash 内部裸引用 COLCON_TRACE，set -u 下会直接退出
source install/setup.bash || fail S2 "setup_bash_failed" 2
set -u
[ -f "$MAP" ] || fail S2 "map_missing:$MAP" 2
[ -f "$NAV2_PARAMS" ] || fail S2 "nav2_params_missing:$NAV2_PARAMS" 2
[ -f "$CAPTURE" ] || fail S2 "capture_script_missing:$CAPTURE" 2
INST_WORLD=$WS/install/patrol_simulation/share/patrol_simulation/worlds/robocup_home.world
grep -q "gazebo_ros_state" "$INST_WORLD" || fail S2 "install_stale:world_plugin_missing" 2
# Python 包在 --symlink-install 下不落实体文件（只有 egg-link 指向 build/），
# 故按运行时真实导入路径解析，取不到再兜底到源码目录
INST_NODE=$(python3 -c "import patrol_mission,os;print(os.path.join(os.path.dirname(patrol_mission.__file__),'patrol_node.py'))" 2>/dev/null)
[ -n "$INST_NODE" ] && [ -f "$INST_NODE" ] || INST_NODE=$WS/src/patrol_mission/patrol_mission/patrol_node.py
log "patrol_node source: $INST_NODE"
grep -q "need_nl" "$INST_NODE" || fail S2 "install_stale:newline_guard_missing" 2

# 前置检查：已有发布者说明有残留或别的实例
# （仅订阅者会让话题出现在列表但无发布者，如采集脚本/监控工具，不算残留）
if topic_has_publisher /scan || topic_has_publisher /amcl_pose; then
  log "stale detected: scan_or_amcl_published"
  # 无论清不清，先打印残留详情：远程看一眼就知道是什么、什么时候起的
  print_residual || log "stale source: 命令行指纹不匹配本工作区，仅报告不清"
  if [ "$CLEAN_ONLY" -eq 1 ] || [ "$RECOVER" -eq 1 ]; then
    log "recover: 清理本工作区残留"
    if recover_stale; then
      log "recover: 成功，继续"
    else
      print_residual
      fail S2 "stale_unrecoverable" 5 # 清了还脏：残留不归我们或杀不掉，需人工介入
    fi
  else
    log "to clean: bash $WS/scripts/run_one_experiment_ekf.sh --clean-only"
    log "to auto-recover: RECOVER=1 bash $WS/scripts/run_one_experiment_ekf.sh"
    fail S2 "stale_ros_graph:scan_or_amcl_published" 5
  fi
fi

if [ "$CLEAN_ONLY" -eq 1 ]; then # 仅清理模式：已确认无残留，不启动任何节点
  log "clean-only done: 无残留"
  exit 0
fi

log "launching gazebo (ekf variant)"
setsid ros2 launch patrol_simulation ekf_test.launch.py > "$LOG_DIR/gazebo.log" 2>&1 &
GAZEBO_PID=$!

##----------阻塞等待Gazebo就绪----------
# 使用话题/clock存在验证，超时时间30秒
stdbuf -oL timeout 30 ros2 topic hz /clock 2>/dev/null | grep -qm1 "average rate" \
  || { printf '检测时钟失败：'; fail S2 "gazebo_clock_missing" 2; }
log "收到 /clock"

# S2.3 IMU relay 启动自检（15:02 裁决的「唯一不可省项」，属数据有效性判据而非调优）
#
# 为什么插在 nav2 启动之前，而不是等 S3 之后统一检查：
#   relay 与 gzserver 同在一个 launch，且 relay 的 on_exit 挂了 Shutdown —— 标定失败时
#   整个 launch（含 gzserver）一起退出。若等到 S3 才发现，脚本会先卡在等 /scan，
#   60 s 超时后报 topic_missing:/scan，把根因（标定失败）伪装成话题缺失，排查方向完全错。
#   故必须在最靠近 launch 的位置、nav2 起来之前判定。
#
# 判据为什么不用「日志出现 OK 行」做主依据（这是对初版实现的修正，原写法有误判风险）：
#   节点的 screen 输出经 launch 转发后重定向进 gazebo.log，转发层与文件写入都可能缓冲；
#   「日志行何时真正落盘」在本环境从未实测过。若缓冲延迟超过等待窗口，标定其实已成功，
#   脚本却读不到 OK 行，会把有效轮次判成 relay_calib_timeout —— 误判的代价是整轮报废，
#   比漏判更贵，故不能把未验证的假设放在关键路径上。
#   改用物理等价判据：imu_covariance_fix.py 在 _calib_state == 'pending' 时直接 return，
#   既不构造也不发布 /imu/fixed（见该文件 _on_imu 的 pending 分支）。因此
#   「/imu/fixed 上收到第一条消息」与「标定已 done」互为充要条件，且完全不依赖日志刷盘时机。
#   日志保留两个辅助用途：捕获 FAILED 以给出具体原因（如窗口 stdev 超限），
#   以及成功后读回 bias_z 供记录——但读取失败不判该轮无效。
#
# 上限取 50 s 的算法：标称 8 s 仿真时间（calib_start_delay 5 s + calib_window 3 s），
#   实测从 launch 起到 OK 约 12~13 s 墙钟。每轮探测需新起一个 ros2 CLI 进程（约 1 s 启动）
#   加最多 5 s 等消息，故 50 s 内约可探测 8 次；标定在 12~13 s 完成时第 2~3 次即命中。
#   仿真若以 RTF<1 运行，8 s 仿真时间对应墙钟更长，50 s 仍覆盖到 RTF 约 0.25；
#   低于该值说明仿真本身已异常，继续等无收益。
# [2026-11-29 18:30 判据修订：改为「日志 OK 或 /imu/fixed 有消息」任一命中]
#   事故：B′ 组连跑三轮时第 2、3 轮（171108 / 171204）都在此处失败，
#   fail.log 为 relay_calib_timeout:50s，但 gazebo.log 里明明已有
#   "zero-bias calibration OK: bias_z=1.75e-02 ..."，即标定 9 s 就成功了。
#   说明失败的不是标定，而是「用 ros2 topic echo 探测」这一步。
#   机理（未完全取证，按最可能记）：上一轮收摊时会重建 ros2 daemon，紧接着
#   新起的 CLI 可能拿到空/陈旧图，于是 `topic echo` 收不到本已存在的消息，
#   连续 50 s 探测全部落空。首轮成功、第 2/3 轮失败，与该时序吻合。
#   原判据把「CLI 能否收到」当成「节点是否已发布」，这是一层多余的间接依赖：
#   标定是否完成，节点自己写在日志里，直接读日志才是第一手证据。
#   故改为：日志出现 OK 即通过；日志尚未刷出时才退回 echo 探测（保留容错，
#   避免因日志缓冲把这轮误杀）。两者任一命中即视为标定完成。
deadline=$((SECONDS + 50))
calib_ok=0
while [ $SECONDS -lt $deadline ]; do
  if grep -q "zero-bias calibration FAILED" "$LOG_DIR/gazebo.log" 2>/dev/null; then
    tail -n 20 "$LOG_DIR/gazebo.log" >> "$FAIL_LOG" 2>/dev/null
    fail S2.3 "relay_calib_failed" 9
  fi
  if grep -q "zero-bias calibration OK" "$LOG_DIR/gazebo.log" 2>/dev/null; then
    calib_ok=1
    break
  fi
  # 后备判据：日志尚未刷出时，用 /imu/fixed 是否已有消息来判断。
  # 不加 --field：该选项与 --once 的组合未在本环境验证过，加错会稳定返回非 0
  # 并被误读成「没有消息」。整条消息丢弃即可，输出量不影响判定。
  if timeout 5 ros2 topic echo /imu/fixed --once >/dev/null 2>&1; then
    calib_ok=1
    break
  fi
  kill -0 "$GAZEBO_PID" 2>/dev/null || fail S2.3 "gazebo_exited_during_calib" 9
done
if [ "$calib_ok" -ne 1 ]; then
  tail -n 20 "$LOG_DIR/gazebo.log" >> "$FAIL_LOG" 2>/dev/null
  fail S2.3 "relay_calib_timeout:50s" 9
fi
bias_line=$(grep "zero-bias calibration OK" "$LOG_DIR/gazebo.log" 2>/dev/null | tail -n 1)
log "relay calib done: ${bias_line:-<日志尚未刷出，已以 /imu/fixed 实有消息判定>}"

# [2026-11-29 18:50 二次修订：先停 daemon，强制直连发现]
#   18:30 那次只加了「重试 3 次」，没解决问题：171938 / 171959 两轮仍报
#   relay_count:0，而同一份 gazebo.log 里标定几秒前就已 OK——节点活着，
#   只是 CLI 看不见它。这说明病根不是「等得不够久」，而是 ros2 daemon
#   本身坏了：收摊时清 /dev/shm 会把 daemon 手里的 FastDDS 参与者打死，
#   此后它长期返回空图，重试多少次都是 0。
#   改法：判定前先 `ros2 daemon stop`，让 CLI 走直连发现（自己起临时节点，
#   不经过 daemon）。代价是每次判定多 1~3 s，换来「CLI 看到的就是真实图」。
#   这也解释了为什么 170633 首轮能过、后面几轮全挂：只有首轮处在 daemon
#   尚未被 /dev/shm 清理波及的窗口内。
ros2 daemon stop >/dev/null 2>&1 || true
sleep 1

# 节点数必须恰为 1。为什么这是个真故障而不是苛求：
#   2 个说明 relay 被重复启动（实测两个实例同时发布会让 /imu/fixed 变成 99.8 Hz，
#   即 2 倍上游频率），EKF 收到交错的双份消息，该轮数据不可用；
#   0 个说明 relay 已退出，此时 EKF 会退化为只用 /odom，而实验标签仍写着「已接 IMU」。
relay_n=0
for _try in 1 2 3; do
  relay_n=$(ros2 node list 2>/dev/null | grep -c imu_covariance_fix)
  [ "${relay_n:-0}" -eq 1 ] && break
  sleep 2
done
if [ "${relay_n:-0}" -ne 1 ]; then
  # 判死前留下现场：这四份输出决定下次是「修环境」还是「修判据」，
  # 比再跑一轮两分钟的实验便宜得多。
  {
    echo "--- ros2 node list ---"
    ros2 node list 2>&1 | head -n 40
    echo "--- ros2 topic info /imu/fixed -v ---"
    ros2 topic info /imu/fixed -v 2>&1 | head -n 30
    echo "--- process scan ---"
    ps -ef | grep '[i]mu_covariance'
    echo "--- daemon status ---"
    ros2 daemon status 2>&1
  } >> "$FAIL_LOG" 2>&1
  fail S2.3 "relay_count:${relay_n:-0}" 9
fi

# /imu/fixed 速率须约 50 Hz（等于 xacro 里 imu 插件的 update_rate）。
# 判据取 45~55 而不是 49~51 的算法：ros2 topic hz 默认窗口 100 帧，50 Hz 下约 2 s
#   出第一条 average rate；仿真启动阶段的调度抖动实测使该值在 49.8~50.1 之间，
#   取 ±10% 是为了不因一次抖动把有效轮次判死，同时仍能拦住 2 倍频率（99.8）与 0。
# stdbuf -oL 不可省：ros2 topic hz 的输出经管道进 awk 时会被全缓冲，
#   timeout 杀掉进程后管道里一行 average rate 都读不到，会把正常情况读成 0 Hz 并误判失败。
# [2026-11-29 18:30] 改为最多测 3 次：同样是为了扛住 daemon 冷启动导致的一次读空。
#   读不到数字（hz 为空）才重试；读到数字就交给下方 45~55 判定，不再重来——
#   否则 2 倍频率这种真故障会被重试掩盖成「第 3 次终于读到 99.8」，白等 24 s。
hz=""
for _try in 1 2 3; do
  hz=$(stdbuf -oL timeout 8 ros2 topic hz /imu/fixed 2>/dev/null | awk '/average rate/{print $3; exit}')
  [ -n "$hz" ] && break
  sleep 1
done
awk -v h="${hz:-0}" 'BEGIN{exit !(h > 45 && h < 55)}' || fail S2.3 "imu_fixed_hz:${hz:-none}" 9
log "relay self-check ok: calib=OK relay_count=$relay_n imu_fixed_hz=$hz"

log "launching nav2"
setsid ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=True \
  map:="$MAP" \
  params_file:="$NAV2_PARAMS" > "$LOG_DIR/nav2.log" 2>&1 &
NAV2_PID=$!
sleep 2.5 # 对齐 gazebo.sh：等 Nav2 内部组件把 /scan /map /tf 发布起来，RViz 才有东西可订阅

# S2.5 启动可视化：刻意排在 S3 就绪检查之前，顺序与 gazebo.sh 一致
#   （gazebo.sh 为 gazebo -> sleep3 -> nav2 -> sleep2.5 -> rviz -> 最后才起巡逻）
# 为什么必须提前，而不是放在巡逻启动前几秒：
#   rviz2 启动瞬间要做三件重活——编译 GLSL 着色器、上传 202x161 地图 swatch、填满 TF 缓存，
#   CPU 会有一个明显峰值。若这个峰值正好压在 patrol 的 init_robot_pose 上
#   （waitUntilNav2Active 要连续查 TF 与 costmap），实测会让 scan/TF 消息积压超过
#   TF 缓存 10 s 窗口，costmap 整帧丢弃（日志刷 "timestamp earlier than all the data
#   in the transform cache"），巡逻永久等不到激活，表现为「半天不开始巡航」。
#   提前到 S3 之前，让 RViz 的初始化与 S3 的就绪等待重叠，巡逻启动时它已稳定。
if [ "$RVIZ" -eq 1 ]; then
  if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    log "rviz: 无图形环境(DISPLAY 未设置)，跳过可视化；如需远程请看日志或改用 RViz 远程连接"
  else
    log "launching rviz2"
    setsid ros2 run rviz2 rviz2 \
      -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz \
      --ros-args -p use_sim_time:=true > "$LOG_DIR/rviz.log" 2>&1 &
    RVIZ_PID=$!
    sleep 2.5
    # 启动失败要立刻说出来，而不是留一个死进程让人以为在看画面
    if kill -0 "$RVIZ_PID" 2>/dev/null; then
      log "rviz2 up: pid=$RVIZ_PID"
    else
      log "rviz2 exited early, see $LOG_DIR/rviz.log"
      RVIZ_PID=
    fi
  fi
else
  log "rviz: 已按 --no-rviz 关闭可视化"
fi

# S3 就绪等待
for topic in $READY_TOPICS; do
  wait_for_topic "$topic" "$READY_TIMEOUT" || fail S3 "topic_missing:$topic" 4
done
wait_for_action navigate_to_pose "$ACTION_TIMEOUT" || fail S3 "action_missing:navigate_to_pose" 4

# S4 先起末点采集（缓存/amcl_pose），再跑一轮巡逻
rows_before=$(csv_rows "$CSV")
log "csv rows before patrol: $rows_before"
# 跑前图片快照：本轮新图 = 跑后 - 跑前，避免历史 487 个文件干扰
imgs_before=$(find "$IMG_DIR" -maxdepth 1 -name '*.png' -type f 2>/dev/null | sort)
log "images before patrol: $(printf '%s\n' "$imgs_before" | grep -c '\.png$' || true)"
setsid python3 "$CAPTURE" --watch --json "$LOG_DIR/pose_storage.json" > "$LOG_DIR/pose_watch.log" 2>&1 &
CAPTURE_PID=$!
sleep 2

# S4.5 RViz 预热确认：等主地图渲染完成再起巡逻
# 判据用日志探针而非固定 sleep：rviz.log 出现 "Trying to create a map" 说明主地图 swatch
#   已上传，GLSL 编译与地图加载这两个 CPU 峰值已过；此时起巡逻不会与它抢资源。
# 为什么设上限而非无限等：RViz 慢不该阻断实验，超时仍继续，只记录告警便于事后归因。
# 为什么上限取 15 s：实测 RViz 从启动到打出该行约 2~6 s（含 GLSL 报错重试），
#   15 s 留 2 倍余量；再长说明 RViz 异常，继续等也无意义。
if [ -n "$RVIZ_PID" ]; then
  rviz_deadline=$((SECONDS + RVIZ_WARMUP))
  while [ $SECONDS -lt $rviz_deadline ]; do
    grep -q "Trying to create a map" "$LOG_DIR/rviz.log" 2>/dev/null && break
    sleep 0.5
  done
  if grep -q "Trying to create a map" "$LOG_DIR/rviz.log" 2>/dev/null; then
    log "rviz warmup done: 主地图已渲染"
  else
    log "rviz warmup timeout ${RVIZ_WARMUP}s: 地图未渲染完成，继续跑（RViz 慢不应阻断实验）"
  fi
fi

log "launching patrol (rounds=$ROUNDS)"
setsid ros2 launch patrol_mission patrol.launch.py max_rounds:="$ROUNDS" > "$LOG_DIR/patrol.log" 2>&1 &
PATROL_PID=$!

# S4.7 定位就绪确认：初始位姿补偿 + 快速失败（B 组专有，见文件头 F3）
#
# 事故（2026-11-29 15:13 轮，run_one_ekf_20261129_151341）：
#   patrol_node 于 15:14:12 打印 "Publishing Initial Pose" 之后不再有任何输出；
#   同一时段 nav2.log 里 amcl 持续告警 "AMCL cannot publish a pose or update the
#   transform. Please set the initial pose..."，直到 900 s 超时；全日志
#   "Received a 2D initial pose" 计数为 0。结论：那条初始位姿消息在 AMCL 侧没有落地，
#   并非参数错误（同一份配置此前跑通过）。
#   而 patrol_node 发完位姿的下一步是 waitUntilNav2Active()，它等的是 /amcl_pose；
#   AMCL 没有初始位姿就不发 /amcl_pose —— 两侧互等，谁也不会先动，直到超时。
#
# 为什么不改 patrol_node：它是 A/B 共用节点，改它会同时改变 A 组行为，
#   而 A 组三轮基线由旧代码跑出，改动即破坏对照前提。
# 为什么先补偿再判失败：启动期单次消息丢失属竞态，重发一次即可恢复；
#   直接判死等于白扔一整轮。
# 为什么重发后仍要快速失败：若重发无效，说明不是单次丢失，继续等 900 s
#   只会得到同样结论，还把真实原因埋在静默里。
amcl_pose_ready() { # $1=等待秒数；收到一条 /amcl_pose 即返回 0
  local d=$((SECONDS + $1))
  while [ $SECONDS -lt $d ]; do
    if timeout 5 ros2 topic echo /amcl_pose --once >/dev/null 2>&1; then
      return 0
    fi
    sleep 1
  done
  return 1
}

if amcl_pose_ready 15; then
  log "amcl ready: /amcl_pose 已出现"
else
  log "amcl pose missing after 15s: 重发初始位姿（补偿）"
  # 位姿取自 patrol_node 自己的参数，避免脚本与配置各存一份而日后漂移
  ip=$(ros2 param get /patrol_node initial_point 2>/dev/null | sed -n 's/.*\[\([^]]*\)\].*/\1/p')
  ipx=$(printf '%s' "$ip" | awk -F, '{gsub(/ /,"",$1); print ($1==""?0:$1)}')
  ipy=$(printf '%s' "$ip" | awk -F, '{gsub(/ /,"",$2); print ($2==""?0:$2)}')
  ipyaw=$(printf '%s' "$ip" | awk -F, '{gsub(/ /,"",$3); print ($3==""?0:$3)}')
  ipx=${ipx:-0}; ipy=${ipy:-0}; ipyaw=${ipyaw:-0}
  qz=$(awk -v y="$ipyaw" 'BEGIN{printf "%.9f", sin(y/2)}')
  qw=$(awk -v y="$ipyaw" 'BEGIN{printf "%.9f", cos(y/2)}')
  log "republish initial pose: x=$ipx y=$ipy yaw=$ipyaw qz=$qz qw=$qw"
  # 协方差取 Nav2 官方示例的同一组值（0.25 m²、0.25 m²、0.0685 rad²），
  # 目的只是给 AMCL 一个量级合理的初始不确定度，不参与任何被测指标。
  timeout 10 ros2 topic pub --once /initialpose \
    geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: 'map'}, pose: {pose: {position: {x: $ipx, y: $ipy, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: $qz, w: $qw}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}" \
    >/dev/null 2>&1 || log "warning: 初始位姿重发命令返回非 0（不据此判失败，以 /amcl_pose 是否出现为准）"
  if ! amcl_pose_ready 15; then
    amcl_warn=$(grep -c "cannot publish a pose" "$LOG_DIR/nav2.log" 2>/dev/null || true)
    tail -n 20 "$LOG_DIR/nav2.log" >> "$FAIL_LOG" 2>/dev/null
    fail S4.7 "localization_not_ready:amcl_warn=${amcl_warn:-0}" 7
  fi
  log "amcl ready: 重发后 /amcl_pose 出现"
fi

# S5 等待巡逻结束：以日志终句为准（在 CSV 写入之后、while 循环之外，max_rounds 改几都成立）
PATROL_LOG=$LOG_DIR/patrol.log
patrol_done=0
deadline=$((SECONDS + PATROL_TIMEOUT))
while [ $SECONDS -lt $deadline ]; do
  if grep -q "巡逻结束，全程统计" "$PATROL_LOG" 2>/dev/null; then
    patrol_done=1
    break
  fi
  if ! kill -0 "$PATROL_PID" 2>/dev/null; then
    sleep 1
    grep -q "巡逻结束，全程统计" "$PATROL_LOG" 2>/dev/null && patrol_done=1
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

# 图片核验：用跑前/跑后快照差集，不用日志"图片保存成功"计数
# 原因：record_img 是 call_async 异步调用，末张图的 imwrite 与回调都发生在日志终句之后，
#       进程随即退出，导致"图片保存成功"少打一条（实测 10 张图只打 9 条），按日志核会误报
sleep 3 # 等待异步 imwrite 落盘
imgs_after=$(find "$IMG_DIR" -maxdepth 1 -name '*.png' -type f 2>/dev/null | sort)
new_imgs=$(comm -13 <(printf '%s\n' "$imgs_before") <(printf '%s\n' "$imgs_after") | grep -c '\.png$' || true)
# 期望图片数取 CSV 最后一行的 succeeded（第5列）：掉一个巡逻点就该少一张图，不能固定比 10
succ=$(grep -v '^$' "$CSV" | tail -n 1 | awk -F, '{print $5}' | tr -d ' \r')
# 零字节图检查：收尾时整组 TERM 可能把 imwrite 掐断，留下空文件
zero_imgs=$(comm -13 <(printf '%s\n' "$imgs_before") <(printf '%s\n' "$imgs_after") \
  | grep '\.png$' | while read -r f; do [ -s "$f" ] || echo x; done | wc -l | tr -d ' ')
[ "${zero_imgs:-0}" -eq 0 ] || fail S5 "image_zero_byte:count=$zero_imgs" 6
[ "${new_imgs:-0}" -eq "${succ:-0}" ] || fail S5 "image_count_mismatch:new=$new_imgs succ=$succ" 6
log "images verified: new=$new_imgs succ=$succ zero=$zero_imgs"

# S6 采集真值末点与AMCL末点（必须在关仿真前）
log "capturing truth pose"
python3 "$CAPTURE" --finalize \
  --json "$LOG_DIR/pose_storage.json" \
  --csv "$TRUTH_CSV" \
  --patrol-csv "$CSV" > "$LOG_DIR/truth.log" 2>&1
rc=$?
if [ $rc -ne 0 ]; then
  cat "$LOG_DIR/truth.log" >> "$FAIL_LOG"
  fail S6 "truth_capture_failed:rc=$rc" 7
fi
tail -n 1 "$TRUTH_CSV"

# S7 结束：显式收摊并复检，收不干净则返回非 0（TEARDOWN_DONE 保证 trap 不会重复执行）
log "log dir: $LOG_DIR"
log "summary: rounds=$rounds_done images=$new_imgs/$succ csv_rows=$rows_before->$rows_now"
teardown
[ -z "$TEARDOWN_DIRTY" ] || fail S7 "teardown_dirty:$TEARDOWN_DIRTY" 8
log "run_one_experiment_ekf done"
exit 0