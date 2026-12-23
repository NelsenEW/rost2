#!/usr/bin/env python3
"""run_for.py SECONDS CMD...: run CMD, press Ctrl-C (SIGINT) after SECONDS.

`timeout -s INT` in a background job starts CMD with SIGINT ignored.
"""
import signal
import subprocess
import sys

p = subprocess.Popen(sys.argv[2:], preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
for wait, sig in ((float(sys.argv[1]), signal.SIGINT), (6, signal.SIGKILL)):
    try:
        sys.exit(p.wait(wait))
    except subprocess.TimeoutExpired:
        p.send_signal(sig)
        if sig == signal.SIGKILL:
            print('run_for: killed', sys.argv[2:], file=sys.stderr)
p.wait()
