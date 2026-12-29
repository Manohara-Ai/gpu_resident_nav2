"""Statistics and terminal formatting shared by run_benchmark and compare_results.

Colours are used only when stdout is a terminal and NO_COLOR is unset; `set_color(False)` forces them off.
"""
import os
import re
import statistics
import sys

_ANSI = re.compile(r'\x1b\[[0-9;]*m')


class _Style:
    on = sys.stdout.isatty() and 'NO_COLOR' not in os.environ


def set_color(enabled):
    _Style.on = bool(enabled)


def _c(code, text):
    return f'\x1b[{code}m{text}\x1b[0m' if _Style.on else str(text)


def bold(s): return _c('1', s)
def dim(s): return _c('2', s)
def red(s): return _c('31', s)
def green(s): return _c('32', s)
def yellow(s): return _c('33', s)
def cyan(s): return _c('36', s)


def info(msg): return cyan('▸ ') + msg
def ok(msg): return green('✓ ') + msg
def fail(msg): return red('✗ ') + msg


# layout
def vlen(s):
    """Visible length (ignores colour codes)."""
    return len(_ANSI.sub('', str(s)))


def _pad(s, width, align):
    gap = width - vlen(s)
    if align == 'r':
        return ' ' * gap + s
    if align == 'c':
        left = gap // 2
        return ' ' * left + s + ' ' * (gap - left)
    return s + ' ' * gap


def table(headers, rows, aligns=None, title=None):
    n = len(headers)
    aligns = aligns or ['l'] * n
    cells = [[str(c) for c in r] for r in rows]
    widths = [max([vlen(headers[i])] + [vlen(r[i]) for r in cells]) for i in range(n)]

    def rule(left, mid, right):
        return left + mid.join('─' * (w + 2) for w in widths) + right

    out = []
    if title:
        out.append(bold(title))
    out.append(rule('╭', '┬', '╮'))
    out.append('│' + '│'.join(' ' + _pad(bold(h), w, 'c') + ' '
                              for h, w in zip(headers, widths)) + '│')
    out.append(rule('├', '┼', '┤'))
    for r in cells:
        out.append('│' + '│'.join(' ' + _pad(c, w, a) + ' '
                                  for c, w, a in zip(r, widths, aligns)) + '│')
    out.append(rule('╰', '┴', '╯'))
    return '\n'.join(out)


def box(title, lines):
    width = max([vlen(l) for l in lines] + [vlen(title) + 1])
    top = '╭─ ' + bold(title) + ' ' + '─' * (width + 2 - vlen(title) - 3) + '╮'
    body = ['│ ' + _pad(l, width, 'l') + ' │' for l in lines]
    return '\n'.join([top] + body + ['╰' + '─' * (width + 2) + '╯'])


def kv(key, value, key_width=11):
    return dim(f'{key:<{key_width}}') + str(value)


def num(v, spec='.1f'):
    return dim('–') if v is None else format(v, spec)


# statistics
def _percentile(sorted_vals, p):
    k = min(len(sorted_vals) - 1, int(round(p / 100.0 * (len(sorted_vals) - 1))))
    return sorted_vals[k]


def period_stats(intervals, nominal_s=None):
    """Statistics of cmd_vel_nav periods.

    late_pct counts periods longer than 1.5x the NOMINAL period (1/controller_frequency),
    so a loop that is uniformly too slow is reported as late, not hidden by its own median.
    """
    if not intervals:
        return {'n': 0}
    s = sorted(intervals)
    mean = statistics.fmean(s)
    med = statistics.median(s)
    ref = nominal_s or med
    return {
        'n': len(s),
        'mean_ms': 1000 * mean,
        'median_ms': 1000 * med,
        'p95_ms': 1000 * _percentile(s, 95),
        'p99_ms': 1000 * _percentile(s, 99),
        'max_ms': 1000 * s[-1],
        'late_pct': 100.0 * sum(1 for v in s if v > 1.5 * ref) / len(s),
        'hz': 1.0 / mean,
    }


def verdict_level(hz, late_pct, nominal_hz):
    """'ok' | 'marginal' | 'slow' | None"""
    if hz is None or not nominal_hz:
        return None
    if hz >= 0.95 * nominal_hz and late_pct < 2:
        return 'ok'
    if hz >= 0.90 * nominal_hz and late_pct < 10:
        return 'marginal'
    return 'slow'


def verdict_text(level, nominal_hz):
    if level == 'ok':
        return green(f'✓ sustains {nominal_hz:.0f} Hz')
    if level == 'marginal':
        return yellow(f'~ marginal at {nominal_hz:.0f} Hz')
    if level == 'slow':
        return red(f'✗ cannot sustain {nominal_hz:.0f} Hz')
    return dim('–')


def verdict_short(level):
    return {'ok': green('✓ ok'), 'marginal': yellow('~ marginal'),
            'slow': red('✗ too slow')}.get(level, dim('–'))


def _mean(vals):
    vals = [v for v in vals if v is not None]
    return statistics.fmean(vals) if vals else None


def aggregate(results, nominal_s):
    """Group per-run results by goal name (loops are pooled)."""
    groups = {}
    for r in results:
        groups.setdefault(r['name'], []).append(r)
    out = []
    for name, rs in groups.items():
        intervals = [v for r in rs for v in r['_intervals']]
        out.append({
            'name': name,
            'runs': len(rs),
            'succeeded': sum(1 for r in rs if r['result'] == 'SUCCEEDED'),
            'other_results': sorted({r['result'] for r in rs if r['result'] != 'SUCCEEDED'}),
            'time_s': _mean([r['sim_time_s'] for r in rs]),
            'path_m': _mean([r['path_len_m'] for r in rs]),
            'recoveries': sum(r['recoveries'] for r in rs),
            'period': period_stats(intervals, nominal_s),
            'cpu_pct': _mean([r['controller_cpu_pct_of_1core'] for r in rs]),
            'rtf': _mean([r['rtf'] for r in rs]),
        })
    return out


# run report
def _success_cell(ok_n, runs):
    t = f'{ok_n}/{runs}'
    if ok_n == runs:
        return green('✓ ' + t)
    if ok_n == 0:
        return red('✗ ' + t)
    return yellow('~ ' + t)


def _period_cell(v, nominal_ms, warn, bad):
    if v is None:
        return dim('–')
    s = f'{v:.1f}'
    if v > bad * nominal_ms:
        return red(s)
    if v > warn * nominal_ms:
        return yellow(s)
    return s


def _late_cell(v):
    if v is None:
        return dim('–')
    s = f'{v:.1f}'
    return red(s) if v > 10 else yellow(s) if v > 2 else s


def run_header(label, plugin, batch, nominal_ms, n_goals, loops, goals_name, pid):
    hz = 1000.0 / nominal_ms if nominal_ms else None
    return box('Nav2 controller benchmark', [
        kv('Run', bold(label)),
        kv('Controller', plugin),
        kv('batch_size', f"{batch if batch else '–'}"
                         f"      target {num(hz, '.0f')} Hz ({num(nominal_ms, '.0f')} ms)"),
        kv('Goals', f'{n_goals} × {loops} loop{"s" if loops != 1 else ""}   ({goals_name})'),
        kv('Process', f'controller_server pid {pid}' if pid else 'controller_server not found '
                                                                  '(CPU not measured)'),
    ])


def goal_table(per_goal, nominal_ms):
    rows = []
    for g in per_goal:
        p = g['period']
        rows.append([
            g['name'],
            _success_cell(g['succeeded'], g['runs']),
            num(g['time_s']),
            num(g['path_m'], '.2f'),
            str(g['recoveries']),
            _period_cell(p.get('median_ms'), nominal_ms, 1.05, 1.2),
            _period_cell(p.get('p95_ms'), nominal_ms, 1.2, 1.5),
            _period_cell(p.get('max_ms'), nominal_ms, 1.5, 2.0),
            _late_cell(p.get('late_pct')),
            num(g['cpu_pct'], '.0f'),
        ])
    return table(
        ['Goal', 'Success', 'Time [s]', 'Path [m]', 'Recov.', 'p50 [ms]', 'p95 [ms]',
         'max [ms]', 'Late [%]', 'CPU [%]'],
        rows, ['l', 'l', 'r', 'r', 'r', 'r', 'r', 'r', 'r', 'r'],
        title='Per goal (loops pooled)  ·  period = time between cmd_vel_nav messages')


def summary_box(results, overall, per_goal, nominal_ms):
    n_ok = sum(1 for r in results if r['result'] == 'SUCCEEDED')
    nominal_hz = 1000.0 / nominal_ms if nominal_ms else None
    level = verdict_level(overall.get('hz'), overall.get('late_pct', 100), nominal_hz)
    times = [r['sim_time_s'] for r in results if r['result'] == 'SUCCEEDED']
    cpu = _mean([g['cpu_pct'] for g in per_goal])
    lines = [
        kv('Success', f'{n_ok}/{len(results)} goals'
                      f'      mean goal time {num(_mean(times))} s'),
        kv('Control', f"{num(overall.get('hz'))} Hz   p50 {num(overall.get('median_ms'))} · "
                      f"p95 {num(overall.get('p95_ms'))} · p99 {num(overall.get('p99_ms'))} · "
                      f"max {num(overall.get('max_ms'))} ms   late {num(overall.get('late_pct'))} %"),
        kv('CPU', f'{num(cpu, ".0f")} % of one core   (controller_server: costmap + controller)'),
        kv('Verdict', verdict_text(level, nominal_hz)),
    ]
    notes = sorted({x for g in per_goal for x in g['other_results']})
    if notes:
        lines.append(kv('Issues', ', '.join(notes)))
    return box('Summary', lines)


# comparison
def compare_table(runs):
    rows, legacy = [], False
    for r in runs:
        goals = r['goals']
        ok_n = sum(1 for g in goals if g['result'] == 'SUCCEEDED')
        times = [g['sim_time_s'] for g in goals if g['result'] == 'SUCCEEDED']
        cpu = _mean([g.get('controller_cpu_pct_of_1core') for g in goals])
        c = r.get('overall_cmd_period', {})
        nominal_ms = r.get('nominal_period_ms')
        if nominal_ms is None:
            nominal_ms, legacy_run = 50.0, True
        else:
            legacy_run = False
        legacy = legacy or legacy_run
        hz = c.get('hz') or (1000.0 / c['mean_ms'] if c.get('mean_ms') else None)
        late = c.get('late_pct')
        level = verdict_level(hz, late if late is not None else 100, 1000.0 / nominal_ms)
        late_s = _late_cell(late) + ('*' if legacy_run and late is not None else '')
        rows.append([
            r['label'], str(r.get('batch_size') or '–'),
            str(r.get('time_steps') or '–'), str(r.get('iteration_count') or '–'),
            _success_cell(ok_n, len(goals)),
            num(hz), _period_cell(c.get('median_ms'), nominal_ms, 1.05, 1.2),
            _period_cell(c.get('p95_ms'), nominal_ms, 1.2, 1.5),
            _period_cell(c.get('max_ms'), nominal_ms, 1.5, 2.0),
            late_s, num(cpu, '.0f'), num(_mean(times)), verdict_short(level),
        ])
    out = table(
        ['Run', 'Batch', 'Steps', 'Iter', 'Goals', 'Rate [Hz]', 'p50 [ms]', 'p95 [ms]', 'max [ms]',
         'Late [%]', 'CPU [%]', 'Goal [s]', 'Verdict'],
        rows, ['l', 'r', 'r', 'r', 'l', 'r', 'r', 'r', 'r', 'r', 'r', 'r', 'l'],
        title='Controller comparison')
    foot = [dim('Period = time between cmd_vel_nav messages (target 50 ms at 20 Hz). '
                'CPU = controller_server, % of one core.'),
            dim('Verdict: ✓ ≥95 % of target rate and <2 % late · ~ ≥90 % and <10 % · ✗ otherwise.')]
    if legacy:
        foot.append(dim('* run saved before late % used the nominal period (it used 1.5× median).'))
    return out + '\n' + '\n'.join(foot)
