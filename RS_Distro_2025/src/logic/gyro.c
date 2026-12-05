#include "gyro.h"
#include "drive.h" // drive_bt_read_gyro
#include "../roboAI.h" // GYRO_PORT
#include <stdio.h>

// Implausible for this robot even in a violent spin/collision.
// Guards against the documented garbage-read pattern on this sensor/library.
#define GYRO_RATE_SANITY_LIMIT_DEGS 2000.0

int gyro_read_rate(double* angle_s, double *rate_deg_s) {
    int angle = 0, rate = 0;
    // Was a direct BT_read_gyro() call - a real, pre-existing bug, found
    // 2026-12-01: that's a blocking BT socket call made from the main
    // thread (this is only reached from perception.c's vision-dropout
    // fallback), racing bt_thread_fn's drive commands on the same socket.
    // See drive.c's BTCommand.gyro_pending comment for the full story.
    if (drive_bt_read_gyro(GYRO_PORT, 0, &angle, &rate) != 1)
        return 0;
    if (rate > GYRO_RATE_SANITY_LIMIT_DEGS || rate < -GYRO_RATE_SANITY_LIMIT_DEGS) {
        // Silent before 2026-12-03 - this is a DIFFERENT failure than
        // drive_bt_read_gyro()'s own "no reply" case (that one prints its
        // own message) and was impossible to tell apart from "working
        // fine" without this.
        fprintf(stderr, "gyro_read_rate(): rejected implausible rate=%d deg/s (angle=%d) - sensor misconfigured/wrong mode?\n", rate, angle);
        return 0;
    }
    *angle_s = (double) angle;
    *rate_deg_s = (double)rate;
    return 1;
}

void gyro_zero(void) {
    int angle = 0, rate = 0;
    drive_bt_read_gyro(GYRO_PORT, 1, &angle, &rate);
}
