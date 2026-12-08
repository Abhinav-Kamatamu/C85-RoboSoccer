// checks that a blob is a believable ball or jersey

#ifndef LOGIC_BLOBGATE_H
#define LOGIC_BLOBGATE_H

#include <math.h>

static inline int ball_blob_plausible(double size, int w, int h, double px_per_cm, double ball_r_cm) {
    if (w < 1 || h < 1 || px_per_cm <= 0)
        return 0;

    double expected_area = M_PI * ball_r_cm * ball_r_cm * px_per_cm * px_per_cm;
    if (size < 0.25 * expected_area || size > 3.2 * expected_area)
        return 0;

    double aspect_ratio = (double)w / (double)h;
    if (aspect_ratio < 0.55 || aspect_ratio > 1.8)
        return 0;

    if (size / ((double)w * h) < 0.40)
        return 0;
    return 1;
}

static inline int bot_blob_bright_enough(double blob_v, double min_v) { return blob_v >= min_v; }

#endif
