#!/usr/bin/env bash
# 全流程总脚本：按阶段串接，任一阶段非 0 立即停止并透传退出码。
# 退出码：0=PASS、2=FAIL、3=SKIP。
set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "== stage s1_smoke =="
bash "$HERE/s1_smoke/run.sh"
rc=$?
echo "== s1_smoke exit=$rc =="
if [ "$rc" -ne 0 ]; then
    exit "$rc"
fi

# 后续阶段占位（本轮不实现，只说明接法）：
#   s2_nav    : 起 Nav2 后查 /amcl_pose、costmap、bt_navigator 激活，再发一个短目标点；
#   s3_mission: 跑 patrol 单轮（max_rounds:1），核对 CSV 落盘与航点是否全部到达；
#   s4_vision : 调 CaptureImage 服务，核对图片落盘与命名；
#   s5_data   : 核对 experiment_logs 新行、pose_trace 行数与 truth 末端。
# 每个阶段各写一个 run.sh，内部同样返回 0/2/3，在此按
#   bash "$HERE/s2_nav/run.sh" || exit $?
# 依次串接；全部通过后再 exit 0。

exit 0
