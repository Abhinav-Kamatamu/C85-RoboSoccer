#!/bin/sh
# Build and run the encoder speed test.  Args: [wheel_diameter_cm=5.6] [seconds=1.5] [power=100] [gear=1.8]
cd "$(dirname "$0")/.." || exit 1
gcc -O2 -Wall tools/speed_test.c API/btcomm.c API/ev3_motor_ext.c -lbluetooth -lm -o tools/speed_test || exit 1
exec tools/speed_test "$@"
