#!/bin/sh
# Dumps every thread's call stack from a running (possibly frozen)
# roboSoccer process without killing or pausing it for long - for
# answering "where is it actually stuck" instead of guessing. Run this
# BEFORE killing a hung process; the stack trace is gone once it's dead.
#
# Usage: tools/trace_freeze.sh
set -e
PID=$(pgrep -o roboSoccer || true)
if [ -z "$PID" ]; then
    echo "No running roboSoccer process found." >&2
    exit 1
fi
echo "Attaching to PID $PID..."
gdb -p "$PID" -batch -ex "thread apply all bt" -ex detach -ex quit
