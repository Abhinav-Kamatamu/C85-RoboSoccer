/***************************************************
 CSC C85 RoboSoccer - priority wheel mixer (LLM item M3-6)

 Pure function, no hardware/BT dependencies, so it can be unit-tested offline
 (.local/new/tests/test_mixer.c).

 Problem it fixes: pl = translate + rotate, pr = translate - rotate. When
 max(|pl|,|pr|) > MAX_POWER the old code scaled BOTH wheels by MAX/peak. That
 keeps the pl:pr ratio but shrinks the wheel DIFFERENCE (= the turn authority)
 by the same factor, e.g. forward 90 + rotate 25 -> (115, 65) -> (100, 56.5):
 difference 50 -> 43.5. Turn authority is the scarce resource on this plant
 (yaw is only ~0.03 rad/s per unit), forward speed is not, so under clipping
 the DIFFERENCE has priority and the common-mode (translate) part gives way:
 both wheels are shifted down by the same amount -> (100, 50), difference kept.

 If the difference alone exceeds what the wheels can do (|pl-pr| > 2*MAX) the
 pair becomes a pure +-MAX spin: translate is sacrificed completely.
***************************************************/
#ifndef LOGIC_MIXER_H
#define LOGIC_MIXER_H

#include <math.h>

static inline void mixer_priority_clip(double *pl, double *pr, double max_power) {
    double t = 0.5 * (*pl + *pr);  // common mode  (translate)
    double r = 0.5 * (*pl - *pr);  // differential (rotate), has priority
    if (r >  max_power) r =  max_power;
    if (r < -max_power) r = -max_power;
    double room = max_power - fabs(r);  // what is left for the common mode
    if (t >  room) t =  room;
    if (t < -room) t = -room;
    *pl = t + r;
    *pr = t - r;
}

#endif
