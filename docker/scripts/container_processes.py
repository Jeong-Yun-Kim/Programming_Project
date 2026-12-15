#!/usr/bin/env python3
"""List or SIGINT project processes inside the container (never the host).

``active``: every process except init (PID 1), its ``sleep infinity`` child
and this command's own exec tree.

``interrupt``: emulate Ctrl-C per job. Each other ``docker exec`` root
(PPID 0 inside the container) and its descendants that share the root's
process group receive one SIGINT. Children that a runner moved to their own
session (CARLA server, stack, observer) are left to that runner's cleanup,
exactly as with Ctrl-C in its terminal.
"""

import os
from pathlib import Path
import signal
import sys


def table():
    rows = {}
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            stat = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
            argv = (proc / 'cmdline').read_bytes().decode(errors='replace').replace('\0', ' ').strip()
        except (OSError, IndexError):
            continue
        rows[int(proc.name)] = {'ppid': int(stat[1]), 'pgid': int(stat[2]), 'argv': argv}
    return rows


def descendants(rows, root):
    found, frontier = {root}, [root]
    while frontier:
        parent = frontier.pop()
        for pid, row in rows.items():
            if row['ppid'] == parent and pid not in found:
                found.add(pid)
                frontier.append(pid)
    return found


def own_tree(rows):
    pid = os.getpid()
    while pid in rows and rows[pid]['ppid'] not in (0, 1):
        pid = rows[pid]['ppid']
    return descendants(rows, pid)


def inside_project_container():
    return Path('/.dockerenv').exists() and Path('/opt/project/docker/entrypoint.sh').is_file()


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'active'
    if not inside_project_container():
        print('refusing: not inside the project container', file=sys.stderr)
        return 3
    rows = table()
    skip = own_tree(rows) | {1}
    skip |= {pid for pid, row in rows.items() if row['ppid'] == 1 and row['argv'] == 'sleep infinity'}
    active = {pid: row for pid, row in rows.items() if pid not in skip and row['argv']}
    if mode == 'active':
        for pid in sorted(active):
            print(pid, active[pid]['pgid'], active[pid]['argv'][:200])
        return 0
    if mode != 'interrupt':
        print('usage: container_processes.py active|interrupt', file=sys.stderr)
        return 2
    for root in sorted(pid for pid, row in active.items() if row['ppid'] == 0):
        group = rows[root]['pgid']
        for pid in sorted(descendants(rows, root)):
            if pid in active and rows[pid]['pgid'] == group:
                try:
                    os.kill(pid, signal.SIGINT)
                    print('SIGINT', pid, rows[pid]['argv'][:120])
                except ProcessLookupError:
                    pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
