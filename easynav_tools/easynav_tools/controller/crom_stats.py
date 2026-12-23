# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""How EasyNav runs, as CROM counts it: what each step took, and each component."""

import json
import os
import shutil
import subprocess


def of_namespace(name: str, namespace: str) -> bool:
    """Tell whether the component or span `name` is in `namespace` ('/' for all)."""
    return name.startswith(namespace.rstrip('/') + '/')


# ---------- Time stats, from the trace CROM keeps of every step and span ----------

def _crom_program() -> str | None:
    """Find the `crom` command: in the PATH, or next to the packages of the environment."""
    found = shutil.which('crom')
    if found:
        return found
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        candidate = os.path.join(prefix, 'bin', 'crom')
        if prefix and os.access(candidate, os.X_OK):
            return candidate
    return None


class TraceStats:
    """
    Tell what each step and span of EasyNav took, as `crom trace stats --json` says.

    CROM traces every step of every component and the spans inside them (each plugin's
    update, each costmap filter). Over the last `window` seconds, only the spans of the
    components in `namespace` (all of them for '/'). The library of CROM does not give
    these figures: they are asked to its program.
    """

    def __init__(self, namespace: str = '/', window: float = 2.0):
        self.namespace = namespace
        self.window = window
        self.program = _crom_program()
        self.error: str | None = None

    def poll(self) -> list:
        """Ask `crom` now; an empty list, and `error`, if it cannot tell."""
        if not self.program:
            self.error = 'crom not found: source the workspace of CROM'
            return []
        try:
            done = subprocess.run(
                [self.program, 'trace', 'stats', '--json', '--seconds', str(self.window)],
                capture_output=True, text=True, timeout=5.0)
        except (OSError, subprocess.SubprocessError) as e:
            self.error = f'crom trace stats: {e}'
            return []
        if done.returncode != 0:
            self.error = (done.stderr or done.stdout).strip() or 'crom trace stats failed'
            return []
        try:
            spans = self.spans_of(json.loads(done.stdout))
        except ValueError as e:
            self.error = f'crom trace stats: not JSON ({e})'
            return []
        self.error = None
        return sorted(
            (s for s in spans if of_namespace(s['span'], self.namespace)),
            key=lambda s: s['span'])

    @staticmethod
    def spans_of(answer):
        """Give the spans of what `crom trace stats --json` says: {"version", "spans"}."""
        if isinstance(answer, dict):
            spans = answer.get('spans')
        else:
            spans = answer  # Before the answers of crom had a version: the list itself.
        if not isinstance(spans, list) or not all(
                isinstance(s, dict) and 'span' in s for s in spans):
            raise ValueError('no list of spans in it')
        return spans

    @staticmethod
    def rows2text(rows, error: str | None = None) -> str:
        """Make a table of the spans: rate, time taken, shortest-longest period, lateness."""
        def ms(value):
            return '-' if value is None else f'{value / 1e6:.3f}'

        headers = ['span', 'Hz', 'time avg (ms)', 'max', 'p99', 'period (ms)', 'late max (ms)']
        data = []
        for r in rows or []:
            low, high = r.get('period_min_ns'), r.get('period_max_ns')
            period = '-' if low is None or high is None else f'{ms(low)}-{ms(high)}'
            data.append([
                r['span'],
                '-' if r.get('hz') is None else f"{r['hz']:.1f}",
                ms(r.get('time_avg_ns')), ms(r.get('time_max_ns')), ms(r.get('time_p99_ns')),
                period, ms(r.get('late_max_ns')),
            ])
        widths = [max(len(str(c)) for c in col) for col in zip(*([headers] + data))]

        def fmt_row(cells):
            return ' | '.join(str(c).ljust(w) for c, w in zip(cells, widths))

        lines = [fmt_row(headers), '-+-'.join('-' * w for w in widths)]
        lines += [fmt_row(row) for row in data]
        if error:
            lines.append(error)
        elif not data:
            lines.append('Nothing traced yet')
        return '\n'.join(lines)


# ---------- How each component runs: `crom ps` ----------

def _for_people(seconds: float) -> str:
    """Write a short time as `crom` does: 850 ns, 12.5 us, 3.2 ms, 1.5 s."""
    for unit, size in (('s', 1.0), ('ms', 1e-3), ('us', 1e-6)):
        if seconds >= size:
            break
    else:
        unit, size = 'ns', 1e-9
    return f'{seconds / size:.1f}'.removesuffix('.0') + f' {unit}'


def _cycle2text(cycle: dict | None) -> str:
    """Say how a cycle goes: its rate, its steps, those held, late or skipped, their time."""
    if cycle is None:
        return '-'
    hz = 1.0 / cycle['period'] if cycle['period'] else 0.0
    cause = f" ({cycle['cause']})" if cycle['cause'] else ''
    rt = f" rt{cycle['rt_priority']}" if cycle['rt_priority'] else ''
    text = (
        f"{cycle['state']}{cause}{rt}: {hz:.{0 if hz >= 10 else 1}f} Hz, "
        f"{cycle['steps']} steps, {cycle['held']} held, {cycle['deadline_misses']} late, "
        f"{cycle['skipped']} skipped, step {_for_people(cycle['last_step'])} "
        f"(max {_for_people(cycle['max_step'])})")
    if cycle['lock_waits'] or cycle['lock_max_hold']:
        text += (
            f", guarded: {cycle['lock_waits']} waits (max {_for_people(cycle['lock_max_wait'])}), "
            f"held max {_for_people(cycle['lock_max_hold'])}")
    if cycle['allocations'] is not None:
        text += f", allocated in steps: {cycle['allocations']}"
    if cycle['role']:
        text += f" [{cycle['role']}]"
    return text


def ps2text(answer: dict, namespace: str = '/') -> str:
    """
    Make the table of `crom ps` with what `crom.system_view('ps')` says.

    One line per component and per cycle of it, only those in `namespace` ('/' for all).
    """
    rows = [('COMPONENT', 'WHERE', 'PID', 'STATE', 'IN', 'OUT', 'SRV', 'RETRY', 'CYCLE')]
    for n in answer['nodes']:
        if of_namespace(n['node'], namespace):
            rows.append((
                n['node'], n['where'], str(n['pid'] or '-'), 'alive' if n['alive'] else 'dead',
                str(n['inputs']), str(n['outputs']), str(n['services']), str(n['retries']),
                _cycle2text(n['cycle'])))
    if len(rows) == 1:
        return 'Nothing runs yet'
    widths = [max(map(len, column)) for column in zip(*rows)]
    lines = ['  '.join(c.ljust(w) for c, w in zip(row, widths)).rstrip() for row in rows]
    lines += [f"crom@{s['host']}: no answer ({s['why']})" for s in answer['silent']]
    if not answer['daemon']:
        lines.append(
            '(cromd is not running: only this machine is shown, and ROS 2 does not see it)')
    return '\n'.join(lines)
