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

echo "== stage s2_localization =="
bash "$HERE/s2_localization/run.sh"
rc=$?
echo "== s2_localization exit=$rc =="
if [ "$rc" -ne 0 ]; then
    exit "$rc"
fi

# 阶段3 s3_nav_single 是旁路式：需要人工另开终端起 stimulus/nav_single.py，
# 因此不在这里自动串；单独运行：
#   bash "$HERE/s3_nav_single/run.sh"
# 后续阶段占位：
#   s4_vision : 调 CaptureImage 服务，核对图片落盘与命名；
#   s5_data   : 核对 experiment_logs 新行、pose_trace 行数与 truth 末端。
# 每个阶段各写一个 run.sh，内部同样返回 0/2/3；可像上面 s1、s2 那样串接。

exit 0
