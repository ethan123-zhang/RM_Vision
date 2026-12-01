#!/usr/bin/env python3
"""可信的仿真 RTF 测量：按 gz stats 的 sim_time/real_time 自己算，不采信 real_time_factor 字段。

为什么需要它（2026-12-01 实测）：gz 的 `WorldStatistics.real_time_factor` 在亚秒发布间隔下会给出
自相矛盾的读数——同一时刻相邻两个统计块可以一个报 0.02、下一个报 0.95，而同窗口 sim_time 实际推进
0.04–0.06 s（≈0.4–0.6 RTF）。把单点当真会得出"每 N 秒卡死一次"的错误结论。

做法：连续订阅 `/world/<world>/stats`，用每条消息里的 `sim_time` 与 `real_time` 做差分，
在 1 s 滑窗上算 Δsim/Δreal；输出中位/p10/p90/min，并按需落 CSV 供作图。

用法：
  python3 tools/measure_rtf.py --world rmul2027_3v3 --seconds 40
  python3 tools/measure_rtf.py --seconds 40 --csv /tmp/rtf.csv --json /tmp/rtf.json
  # --stall-threshold 0.15：低于它就算"停过"，报告最差窗口；默认只报告不判定
"""
import argparse
import json
import subprocess
import sys
import time

DEFAULT_WORLD = 'rmul2027_3v3'


def parse_blocks(stream, deadline, t0):
    """把 gz topic 的多行文本块解析成 (wall, sim, real) 序列。"""
    sect, cur, out = None, {}, []
    for line in stream:
        wall = time.monotonic() - t0
        txt = line.strip()
        if txt.startswith('sim_time'):
            if 'sim_sec' in cur and 'real_sec' in cur:
                out.append((cur['wall'],
                            cur['sim_sec'] + cur.get('sim_nsec', 0) * 1e-9,
                            cur['real_sec'] + cur.get('real_nsec', 0) * 1e-9))
            cur, sect = {'wall': wall}, 'sim'
        elif txt.startswith('real_time {') or txt.startswith('real_time:'):
            sect = 'real'
        elif txt.startswith('step_size'):
            sect = 'skip'
        elif txt.startswith('sec:'):
            cur['sim_sec' if sect == 'sim' else 'real_sec' if sect == 'real' else 'x'] = \
                int(txt.split(':')[1].strip().rstrip(','))
        elif txt.startswith('nsec:'):
            cur['sim_nsec' if sect == 'sim' else 'real_nsec' if sect == 'real' else 'x'] = \
                int(txt.split(':')[1].strip().rstrip(','))
        if wall > deadline:
            break
    if 'sim_sec' in cur and 'real_sec' in cur:
        out.append((cur['wall'], cur['sim_sec'] + cur.get('sim_nsec', 0) * 1e-9,
                    cur['real_sec'] + cur.get('real_nsec', 0) * 1e-9))
    return out


def windows(samples, width=1.0, tolerance=0.9):
    """每个样本向前找 width 秒的窗口，算 Δsim/Δreal。返回 [(wall_start, rtf)]。"""
    res, j = [], 0
    for i in range(len(samples)):
        while samples[i][0] - samples[j][0] > width:
            j += 1
        if samples[i][0] - samples[j][0] >= tolerance:
            ds = samples[i][1] - samples[j][1]
            dw = samples[i][2] - samples[j][2]
            if dw > 0:
                res.append((samples[j][0], ds / dw))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default=DEFAULT_WORLD, help='世界名，拼成 /world/<world>/stats')
    ap.add_argument('--topic', default='', help='直接给 stats 话题名（优先于 --world）')
    ap.add_argument('--seconds', type=float, default=40.0)
    ap.add_argument('--csv', default='')
    ap.add_argument('--json', default='')
    ap.add_argument('--stall-threshold', type=float, default=0.0,
                    help='>0 时把低于该值的窗口算作停顿并列出')
    args = ap.parse_args()

    topic = args.topic or f'/world/{args.world}/stats'
    proc = subprocess.Popen(['stdbuf', '-oL', 'gz', 'topic', '-e', '-t', topic],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    t0 = time.monotonic()
    try:
        samples = parse_blocks(proc.stdout, args.seconds + 2.0, t0)
    finally:
        proc.kill()

    if len(samples) < 20:
        print(f'FAIL: 只收到 {len(samples)} 个 stats 块（话题 {topic} 对吗？）', file=sys.stderr)
        return 2

    wins = windows(samples)
    if not wins:
        print('FAIL: 采样窗口不足 1 s', file=sys.stderr)
        return 2
    vals = sorted(v for _, v in wins)
    n = len(vals)
    span_sim = samples[-1][1] - samples[0][1]
    span_real = samples[-1][2] - samples[0][2]
    summary = {
        'topic': topic,
        'blocks': len(samples),
        'span_sim_s': round(span_sim, 2),
        'span_real_s': round(span_real, 2),
        'rtf_global': round(span_sim / span_real, 3),
        'rtf_median': round(vals[n // 2], 3),
        'rtf_p10': round(vals[int(n * 0.1)], 3),
        'rtf_p90': round(vals[int(n * 0.9)], 3),
        'rtf_min': round(vals[0], 3),
        'worst_window_at_s': round(min(wins, key=lambda x: x[1])[0], 2),
        'windows': n,
    }
    if args.stall_threshold > 0:
        stalls = [(w, v) for w, v in wins if v < args.stall_threshold]
        summary['stalls_below_threshold'] = len(stalls)
        summary['stall_threshold'] = args.stall_threshold
        if stalls:
            summary['stall_samples'] = [(round(w, 2), round(v, 3)) for w, v in stalls[:10]]

    if args.csv:
        with open(args.csv, 'w') as f:
            f.write('wall,sim,real\n')
            for w, s, r in samples:
                f.write(f'{w:.3f},{s:.6f},{r:.6f}\n')
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(summary, f, indent=2, ensure_ascii=False)

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())