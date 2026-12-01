#!/usr/bin/env bash
# 阶段3 单目标导航（旁路式）：本脚本不发送任何目标，只并行启动三个观察探针。
# 目标由用户自己的 stimulus/nav_single.py 在观察窗口内发出。
# 退出码：0=PASS、2=FAIL、3=SKIP（系统未启动）、130=中断（results 标记 INTERRUPTED）。
set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TESTS="$(cd "$HERE/.." && pwd)"
STAGE="s3_nav_single"
CHECKS="action_status feedback plan_path"
CHECKS_CSV="action_status,feedback,plan_path"
TIMEOUT="${S3_TIMEOUT:-120}"

SESSION="$TESTS/results/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"

pids=""

on_interrupt() {
    trap - INT TERM
    echo ""
    echo "INTERRUPTED  阶段3 旁路观察"
    for pid in $pids; do
        kill -TERM "$pid" 2>/dev/null
        pkill -TERM -P "$pid" 2>/dev/null
    done
    sleep 0.3
    for pid in $pids; do
        pkill -KILL -P "$pid" 2>/dev/null
        kill -KILL "$pid" 2>/dev/null
    done
    wait 2>/dev/null
    python3 "$TESTS/lib/record.py" interrupt --session "$SESSION" --stage "$STAGE" \
        --check "旁路观察" --checks "$CHECKS_CSV" >/dev/null 2>&1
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
    echo "SKIP  s3_nav_single：系统未启动：先起 Gazebo 和主程序，再跑本阶段"
    for check in $CHECKS; do
        python3 "$TESTS/lib/record.py" emit --session "$SESSION" --stage "$STAGE" \
            --check "$check" --expected "见 $check.py" \
            --actual "系统未启动：先起 Gazebo 和主程序，再跑本阶段" \
            --elapsed 0 --verdict SKIP --log "" >/dev/null
    done
    python3 "$TESTS/lib/record.py" finalize --session "$SESSION" --stage "$STAGE" \
        --checks "$CHECKS_CSV"
    exit 3
fi
if [ "$pre" -ne 0 ]; then
    echo "WARN  预检异常退出码 $pre，继续逐项检查"
fi

echo "旁路式：本阶段不发送目标。"
echo "请现在另开终端运行你的 stimulus/nav_single.py；观察窗口 ${TIMEOUT} 秒。"

# 三个观察探针必须并行：同一次目标 run 要同时被 action/feedback/plan 看到。
for check in $CHECKS; do
    timeout "$((TIMEOUT + 15))" python3 "$HERE/observe/$check.py" --session "$SESSION" \
        >"$SESSION/$check.log" 2>&1 &
    eval "pid_$check=$!"
    pids="$pids $!"
done

overall=0
for check in $CHECKS; do
    eval "pid=\$pid_$check"
    wait "$pid"
    rc=$?

    if [ "$rc" -eq 130 ]; then
        on_interrupt
    fi
    if [ "$rc" -eq 124 ]; then
        python3 "$TESTS/lib/record.py" emit --session "$SESSION" --stage "$STAGE" \
            --check "$check" --expected "见 $check.py" \
            --actual "外部超时 $((TIMEOUT + 15))s 被终止，详见 $check.log" \
            --elapsed "$((TIMEOUT + 15))" --verdict FAIL --log "$check.log" >/dev/null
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
    if [ "$rc" -eq 3 ] && [ "$overall" -eq 0 ]; then
        overall=3
    fi
done

record_count=$(ls -1 "$SESSION"/result-*.json 2>/dev/null | wc -l)
if [ "$record_count" -ne 3 ]; then
    echo "ERROR  结果条数 ${record_count} != 3（见 $SESSION）"
    overall=2
fi

python3 "$TESTS/lib/record.py" finalize --session "$SESSION" --stage "$STAGE" \
    --checks "$CHECKS_CSV"
fin=$?
if [ "$fin" -ne 0 ]; then
    echo "ERROR  汇总失败（exit $fin，重复项会被拒绝），见 $SESSION"
    overall=2
fi
exit "$overall"
