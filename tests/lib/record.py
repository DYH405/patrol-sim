#!/usr/bin/env python3
"""测试结果记录。

schema 只在此文件定义：字段 = FIELDS，判定 = VERDICT_EXIT。
探针通过 make_entry()/write_check() 写单项结果；
run.sh 通过命令行 emit 补写被外部超时杀掉的项，
最后 finalize() 汇总成 runs/<ts>/results.json 并同步 results/current.json。
"""

import argparse
import json
import os
import sys
from datetime import datetime

FIELDS = ('stage', 'check', 'expected', 'actual', 'elapsed', 'verdict', 'log')
VERDICT_EXIT = {'PASS': 0, 'FAIL': 2, 'SKIP': 3}
CHECK_ORDER = ('clock', 'model', 'topics', 'tf', 'cmd_vel')
DEFAULT_STAGE = 's1_smoke'


def make_entry(stage, check, expected, actual, elapsed, verdict, log=''):
    if verdict not in VERDICT_EXIT:
        raise ValueError('未知 verdict: %s' % verdict)
    entry = {
        'stage': stage,
        'check': check,
        'expected': expected,
        'actual': actual,
        'elapsed': round(float(elapsed), 3),
        'verdict': verdict,
        'log': log,
    }
    if tuple(entry.keys()) != FIELDS:
        raise ValueError('schema 字段与 FIELDS 不一致')
    return entry


def exit_code(verdict):
    return VERDICT_EXIT[verdict]


def write_check(session, entry):
    os.makedirs(session, exist_ok=True)
    path = os.path.join(session, 'result-%s.json' % entry['check'])
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(entry, handle, ensure_ascii=False, indent=2)
        handle.write('\n')
    return path


def _load_entries(session, checks=None):
    entries = []
    for check in (checks or CHECK_ORDER):
        path = os.path.join(session, 'result-%s.json' % check)
        if os.path.isfile(path):
            with open(path, encoding='utf-8') as handle:
                entries.append(json.load(handle))
    return entries


def _parse_checks(value):
    """--checks a,b,c → ('a','b','c')；空字符串表示用默认阶段的 CHECK_ORDER。"""
    if not value:
        return None
    return tuple(name.strip() for name in value.split(',') if name.strip())


def _write_summary(session, result):
    run_path = os.path.join(session, 'results.json')
    with open(run_path, 'w', encoding='utf-8') as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write('\n')
    results_dir = os.path.dirname(os.path.dirname(os.path.abspath(session)))
    current_path = os.path.join(results_dir, 'current.json')
    with open(current_path, 'w', encoding='utf-8') as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write('\n')


def finalize(session, stage=DEFAULT_STAGE, checks=None, optional=()):
    entries = _load_entries(session, checks)
    names = [item['check'] for item in entries]
    duplicates = sorted({name for name in names if names.count(name) > 1})
    if duplicates:
        print('ERROR  汇总发现重复 check: %s（拒绝静默去重）' % ','.join(duplicates),
              file=sys.stderr)
        return 4
    skips = [item for item in entries
             if item['verdict'] == 'SKIP' and item['check'] not in optional]
    if any(item['verdict'] == 'FAIL' for item in entries):
        overall = 'FAIL'
    elif skips:
        overall = 'SKIP'
    else:
        overall = 'PASS'
    result = {
        'stage': stage,
        'verdict': overall,
        'generated_at': datetime.now().astimezone().isoformat(timespec='seconds'),
        'checks': entries,
    }
    _write_summary(session, result)
    # 单项已在 run.sh 里逐条打印过，这里只给整体结论，避免同一批结果打印两遍。
    print('stage=%s verdict=%s checks=%d' % (stage, overall, len(entries)))
    return 0


def mark_interrupted(session, stage=DEFAULT_STAGE, check='', checks=None):
    """Ctrl-C 时写中断状态：整体 verdict=INTERRUPTED，不算 PASS/FAIL。"""
    result = {
        'stage': stage,
        'verdict': 'INTERRUPTED',
        'interrupted_check': check,
        'generated_at': datetime.now().astimezone().isoformat(timespec='seconds'),
        'checks': _load_entries(session, checks),
    }
    _write_summary(session, result)
    print('stage=%s verdict=INTERRUPTED interrupted_check=%s' % (stage, check or '(none)'))
    return 130


def show(session, check):
    path = os.path.join(session, 'result-%s.json' % check)
    if not os.path.isfile(path):
        print('MISSING %s（无结果 JSON）' % check)
        return 2
    with open(path, encoding='utf-8') as handle:
        item = json.load(handle)
    print('%-6s %-8s %s' % (item['verdict'], item['check'], item['actual']))
    return 0


def _cmd_emit(args):
    entry = make_entry(args.stage, args.check, args.expected, args.actual,
                       args.elapsed, args.verdict, args.log)
    write_check(args.session, entry)
    return 0


def _cmd_finalize(args):
    return finalize(args.session, args.stage, _parse_checks(args.checks),
                    _parse_checks(args.optional) or ())


def _cmd_interrupt(args):
    return mark_interrupted(args.session, args.stage, args.check,
                            _parse_checks(args.checks))


def _cmd_show(args):
    return show(args.session, args.check)


def main():
    parser = argparse.ArgumentParser(description='测试结果记录（schema 唯一定义处）')
    sub = parser.add_subparsers(dest='cmd', required=True)

    emit = sub.add_parser('emit', help='补写单项结果（探针被外部超时杀掉时使用）')
    emit.add_argument('--session', required=True)
    emit.add_argument('--stage', default=DEFAULT_STAGE)
    emit.add_argument('--check', required=True)
    emit.add_argument('--expected', required=True)
    emit.add_argument('--actual', required=True)
    emit.add_argument('--elapsed', type=float, default=0.0)
    emit.add_argument('--verdict', required=True, choices=sorted(VERDICT_EXIT))
    emit.add_argument('--log', default='')
    emit.set_defaults(func=_cmd_emit)

    fin = sub.add_parser('finalize', help='汇总 runs/<ts>/results.json 与 current.json')
    fin.add_argument('--session', required=True)
    fin.add_argument('--stage', default=DEFAULT_STAGE)
    fin.add_argument('--checks', default='',
                     help='逗号分隔的 check 名；留空用默认阶段（s1）')
    fin.add_argument('--optional', default='',
                     help='逗号分隔的可选 check 名；其 SKIP 不影响整体 SKIP')
    fin.set_defaults(func=_cmd_finalize)

    intr = sub.add_parser('interrupt', help='Ctrl-C 中断：整体 verdict 写 INTERRUPTED')
    intr.add_argument('--session', required=True)
    intr.add_argument('--stage', default=DEFAULT_STAGE)
    intr.add_argument('--check', default='')
    intr.add_argument('--checks', default='',
                      help='逗号分隔的 check 名；留空用默认阶段（s1）')
    intr.set_defaults(func=_cmd_interrupt)

    sho = sub.add_parser('show', help='打印单项 verdict 与 actual')
    sho.add_argument('--session', required=True)
    sho.add_argument('--check', required=True)
    sho.set_defaults(func=_cmd_show)

    args = parser.parse_args()
    sys.exit(args.func(args))


if __name__ == '__main__':
    main()
