// Plausibility gates for blobs (header-only, unit-testable).
#ifndef LOGIC_BLOBGATE_H
#define LOGIC_BLOBGATE_H

#include <math.h>

// The ball is a ~7 cm sphere, so its blob must have about the right area, be
// roughly round and fill most of its bounding box. Found in the logs: 5 % of
// logged "ball" blobs were < 570 px (fragments) and 5 % > 8800 px (merged with
// something), while the real ball is ~1100-2000 px.
//
//   size:      blob area (px)
//   w, h:      bounding-box width / height (px)
//   px_per_cm: image pixels per cm (isotropic: logged balls are round in pixels, median w/h 1.03)
//   ball_r_cm: ball radius
//
// Tuned on 76,879 logged ball blobs (Dec 3): accepts ~86 %, rejects merged /
// oversized blobs (6 %), tiny fragments (3 %) and elongated / ragged ones.
static inline int ball_blob_plausible(double size, int w, int h, double px_per_cm, double ball_r_cm) {
    if (w < 1 || h < 1 || px_per_cm <= 0) return 0;

    double expected_area = M_PI * ball_r_cm * ball_r_cm * px_per_cm * px_per_cm;
    if (size < 0.25 * expected_area || size > 3.2 * expected_area) return 0;   // fragment / merged blob

    double aspect_ratio = (double)w / (double)h;
    if (aspect_ratio < 0.55 || aspect_ratio > 1.8) return 0;                   // elongated: not a ball

    if (size / ((double)w * h) < 0.40) return 0;   // ragged / hollow (a disc fills 0.785 of its box)
    return 1;
}

// Bot jerseys are bright (logged: blue bot V 0.72-0.76, red 0.62-0.72).
// 2026-12-04 run: the dark parts of our OWN robot (black wheels, dark brick)
// were read as a blue "opponent" (5000-8000 px blobs at V 0.22-0.26, 7-10 cm
// from our robot) and fired the avoid-the-opponent reflexes. A blob this dark
// is not a jersey.
static inline int bot_blob_bright_enough(double blob_v, double min_v) { return blob_v >= min_v; }

#endif
