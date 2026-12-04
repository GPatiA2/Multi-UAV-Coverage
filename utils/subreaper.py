#!/usr/bin/env python3
"""subreaper.py -- run a command as a child subreaper and reap the orphans it leaves.

The emlanding container's PID 1 is `tail -f /dev/null`, which never reaps, so every
node orphaned by a stack shutdown stays a zombie (~30 per run) until the container's
pid limit is hit. Orphans of the wrapped command reparent here instead and are reaped.

    python3 utils/subreaper.py <cmd> [args...]     # exits with the command's code
"""

import ctypes
import os
import signal
import subprocess
import sys

PR_SET_CHILD_SUBREAPER = 36


def main() -> int:
    ctypes.CDLL(None, use_errno=True).prctl(PR_SET_CHILD_SUBREAPER, 1, 0, 0, 0)
    child = subprocess.Popen(sys.argv[1:])
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda s, _f: child.send_signal(s))
    while True:
        try:
            pid, status = os.wait()
        except ChildProcessError:
            return 0
        except InterruptedError:
            continue
        if pid == child.pid:
            code = os.waitstatus_to_exitcode(status)
            # keep reaping whatever the command left behind, then exit with its code
            while True:
                try:
                    os.wait()
                except ChildProcessError:
                    return code


if __name__ == '__main__':
    sys.exit(main())
