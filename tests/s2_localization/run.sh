#!/usr/bin/env bash
# 阶段2 定位与建图：系统预检 → 段1..段5 顺序执行 → 汇总。
# 退出码：0=PASS、2=FAIL、3=SKIP（系统未启动）、130=中断（results 标记 INTERRUPTED）。
# 段5（ate）是可选段：无真值时 SKIP，不把整阶段拉成 SKIP。
set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TESTS="$(cd "$HERE/.." && pwd)"
STAGE="s2_localization"
CHECKS="pose_init initialpose_subs tf_map_odom amcl_pose ate"
CHECKS_CSV="pose_init,initialpose_subs,tf_map_odom,amcl_pose,ate"
OPTIONAL="ate"
CHECK_TIMEOUT=120

SESSION="$TESTS/results/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"

current=""
child=""

on_interrupt() {
    trap - INT TERM
    echo ""
    echo "INTERRUPTED  当前检查: ${current:-无}"
    if [ -n "$child" ]; then
        kill -TERM "$child" 2>/dev/null
        pkill -TERM -P "$child" 2>/dev/null
        sleep 0.3
        pkill -KILL -P "$child" 2>/dev/null
        kill -KILL "$child" 2>/dev/null
        wait "$child" 2>/dev/null
    fi
    python3 "$TESTS/lib/record.py" interrupt --session "$SESSION" --stage "$STAGE" \
        --check "${current}" --checks "$CHECKS_CSV" >/dev/null 2>&1
    exit 130
}
trap on_interrupt INT TERM

# 系统预检：/clock 与 /odom 都收不到帧时，整阶段判 SKIP。
python3 "$TESTS/lib/precheck.py"
pre=$?
if [ "$pre" -eq 130 ]; then
    on_interrupt
fi
if [ "$pre" -eq 3 ]; then
    echo "SKIP  s2_localization：系统未启动：先起 Gazebo 和主程序，再跑本阶段"
    for check in $CHECKS; do
        python3 "$TESTS/lib/record.py" emit --session "$SESSION" --stage "$STAGE" \
            --check "$check" --expected "见 $check.py" \
            --actual "系统未启动：先起 Gazebo 和主程序，再跑本阶段" \
            --elapsed 0 --verdict SKIP --log "" >/dev/null
    done
    python3 "$TESTS/lib/record.py" finalize --session "$SESSION" --stage "$STAGE" \
        --checks "$CHECKS_CSV" --optional "$OPTIONAL"
    exit 3
fi
if [ "$pre" -ne 0 ]; then
    echo "WARN  预检异常退出码 $pre，继续逐项检查"
fi

overall=0
for check in $CHECKS; do
    current="$check"
    log="$SESSION/$check.log"
    timeout "$CHECK_TIMEOUT" python3 "$HERE/checks/$check.py" --session "$SESSION" >"$log" 2>&1 &
    child=$!
    wait "$child"
    rc=$?
    child=""

    if [ "$rc" -eq 130 ]; then
        on_interrupt
    fi
    if [ "$rc" -eq 124 ]; then
        python3 "$TESTS/lib/record.py" emit --session "$SESSION" --stage "$STAGE" \
            --check "$check" --expected "见 $check.py" \
            --actual "外部超时 ${CHECK_TIMEOUT}s 被终止，详见 $check.log" \
            --elapsed "$CHECK_TIMEOUT" --verdict FAIL --log "$check.log" >/dev/null
        rc=2
    fi

    case "$rc" in
        0|2|3)
            python3 "$TESTS/lib/record.py" show --session "$SESSION" --check "$check" \
                || echo "MISSING $check（见 $check.log）"
            ;;
        *)
            python3 "$TESTS/lib/record.py" emit --session "$SESSION" --stage "$STAGE" \
                --check "$check" --expected "见 $check.py" \
                --actual "非预期退出码 $rc，详见 $check.log" \
                --elapsed 0 --verdict FAIL --log "$check.log" >/dev/null
            echo "FAIL  $check (exit $rc)"
            rc=2
            ;;
    esac

    if [ "$rc" -eq 2 ]; then
        overall=2
    fi
    if [ "$rc" -eq 3 ] && [ "$check" != "$OPTIONAL" ] && [ "$overall" -eq 0 ]; then
        overall=3
    fi
done
current=""

record_count=$(ls -1 "$SESSION"/result-*.json 2>/dev/null | wc -l)
if [ "$record_count" -ne 5 ]; then
    echo "ERROR  结果条数 ${record_count} != 5（见 $SESSION）"
    overall=2
fi

python3 "$TESTS/lib/record.py" finalize --session "$SESSION" --stage "$STAGE" \
    --checks "$CHECKS_CSV" --optional "$OPTIONAL"
fin=$?
if [ "$fin" -ne 0 ]; then
    echo "ERROR  汇总失败（exit $fin，重复项会被拒绝），见 $SESSION"
    overall=2
fi
exit "$overall"
