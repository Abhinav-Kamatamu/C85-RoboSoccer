// when a wheel would go past full power we keep the turn and give up some speed

#ifndef LOGIC_MIXER_H
#define LOGIC_MIXER_H

#include <math.h>

static inline void mixer_priority_clip(double *pl, double *pr, double max_power) {
    double t = 0.5 * (*pl + *pr);
    double r = 0.5 * (*pl - *pr);
    if (r > max_power)
        r = max_power;
    if (r < -max_power)
        r = -max_power;
    double room = max_power - fabs(r);
    if (t > room)
        t = room;
    if (t < -room)
        t = -room;
    *pl = t + r;
    *pr = t - r;
}

#endif
