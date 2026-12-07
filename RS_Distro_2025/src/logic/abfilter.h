/***************************************************
 CSC C85 RoboSoccer - alpha-beta tracker for the ball and the opponent (position + velocity)

 Vision gives a position per frame; the velocity perception.c reports is the
 1-frame difference, so it is noisy (a stationary ball reads 5-15 cm/s, with
 single-frame spikes of 50-100 cm/s). This is a constant-velocity alpha-beta
 filter with
   * gains that grow with the innovation (a strike or a bounce changes the
     velocity abruptly: a fixed small gain would lag 0.1 s behind it),
   * a glitch gate (an innovation of AB_JUMP_CM or more is ignored unless the
     next frame confirms it, then it restarts: ball picked up and put down),
   * a restart after AB_GAP_S without a sighting.

 Header-only and pure so .local/new/tests/test_abfilter.c can replay it on the real logs.
***************************************************/
#ifndef LOGIC_ABFILTER_H
#define LOGIC_ABFILTER_H

#include "world.h"
#include "config.h"
#include <math.h>

typedef struct {
    int initialized;
    double last_t;          // time of the last update
    Vec2 pos, vel;          // filtered state

    int jump_pending;       // a large jump was seen last frame and is waiting for confirmation
    Vec2 jump_pos;          // where that jump went

    // The last three sightings (median-of-3 glitch removal)
    Vec2 recent_pos[3];
    double recent_t[3];
    int recent_count;
} AbFilter;

static inline void ab_reset(AbFilter *f) {
    f->initialized = 0;
    f->jump_pending = 0;
    f->vel = (Vec2){0, 0};
    f->recent_count = 0;
}

// valid = a sighting `meas` at time `now`. Returns the filtered velocity (and the position through *p_out).
// With no sighting it returns the last velocity (the caller decides what a lost object means).
static inline Vec2 ab_core(AbFilter *f, double now, int valid, Vec2 meas, Vec2 *p_out) {
    if (!valid) {
        if (f->initialized && now - f->last_t > AB_GAP_S) ab_reset(f);
        if (p_out) *p_out = f->pos;
        return f->vel;
    }

    // First sighting, or after a long gap / time going backwards: restart at the measurement
    if (!f->initialized || now - f->last_t > AB_GAP_S || now <= f->last_t) {
        f->initialized = 1;
        f->last_t = now;
        f->pos = meas;
        f->vel = (Vec2){0, 0};
        f->jump_pending = 0;
        if (p_out) *p_out = meas;
        return f->vel;
    }

    double dt = now - f->last_t;
    if (dt > 0.2) dt = 0.2;
    Vec2 predicted = {f->pos.x + f->vel.x * dt, f->pos.y + f->vel.y * dt};
    Vec2 innovation = {meas.x - predicted.x, meas.y - predicted.y};
    double innovation_len = hypot(innovation.x, innovation.y);

    if (innovation_len > AB_JUMP_CM) {
        if (f->jump_pending > 0 && hypot(meas.x - f->jump_pos.x, meas.y - f->jump_pos.y) < 6.0) {
            // Confirmed by a second frame: restart here
            f->pos = meas;
            f->vel = (Vec2){0, 0};
            f->last_t = now;
            f->jump_pending = 0;
            if (p_out) *p_out = meas;
            return f->vel;
        }
        // Probably a glitch: coast on the prediction and remember the jump
        f->jump_pending = 1;
        f->jump_pos = meas;
        f->last_t = now;
        f->pos = predicted;
        if (p_out) *p_out = predicted;
        return f->vel;
    }
    f->jump_pending = 0;

    // Blend between the calm gains and the manoeuvre gains by how large the innovation is
    double blend = (innovation_len - AB_GATE_LO_CM) / (AB_GATE_HI_CM - AB_GATE_LO_CM);
    blend = blend < 0 ? 0 : (blend > 1 ? 1 : blend);
    double alpha = AB_ALPHA + blend * (AB_ALPHA_MAN - AB_ALPHA);
    // Beta is a per-frame gain: the velocity correction is beta * innovation / dt. (It used to be
    // beta * 30, which is only right at 30 fps: at the ~12 fps the camera really delivers the manoeuvre
    // gain became > 2 per frame, unstable, and the ball velocity flipped sign by +-150 cm/s every frame.)
    double beta = (AB_BETA + blend * (AB_BETA_MAN - AB_BETA)) / (dt > 0.01 ? dt : 0.01);

    f->pos.x = predicted.x + alpha * innovation.x;
    f->pos.y = predicted.y + alpha * innovation.y;
    f->vel.x += beta * innovation.x;
    f->vel.y += beta * innovation.y;
    f->last_t = now;
    if (p_out) *p_out = f->pos;
    return f->vel;
}

static inline double ab_median3(double a, double b, double c) {
    double lo = a < b ? a : b, hi = a < b ? b : a;
    return c < lo ? lo : (c > hi ? hi : c);
}

// The public entry. A median of the last three sightings removes the
// single-frame glitches (3-4 cm spikes in the real logs) BEFORE the filter, at
// the price of one frame (33 ms) of delay, which is extrapolated away with the
// filtered velocity. Real strikes persist for many frames, so they pass the
// median unchanged and the filter can use aggressive gains on them.
static inline Vec2 ab_update(AbFilter *f, double now, int valid, Vec2 meas, Vec2 *p_out) {
    if (!valid) return ab_core(f, now, 0, meas, p_out);

    if (f->recent_count > 0 && now - f->recent_t[f->recent_count - 1] > AB_GAP_S) {
        ab_reset(f);
    }

    // Shift the window of the last three sightings
    if (f->recent_count == 3) {
        f->recent_pos[0] = f->recent_pos[1];
        f->recent_pos[1] = f->recent_pos[2];
        f->recent_t[0] = f->recent_t[1];
        f->recent_t[1] = f->recent_t[2];
        f->recent_count = 2;
    }
    f->recent_pos[f->recent_count] = meas;
    f->recent_t[f->recent_count] = now;
    f->recent_count++;

    // Not enough history for a median yet: raw position, no velocity claim
    if (f->recent_count < 3) {
        if (p_out) *p_out = meas;
        return (Vec2){0, 0};
    }

    Vec2 median = {ab_median3(f->recent_pos[0].x, f->recent_pos[1].x, f->recent_pos[2].x),
                   ab_median3(f->recent_pos[0].y, f->recent_pos[1].y, f->recent_pos[2].y)};
    double median_t = f->recent_t[1];

    Vec2 filtered_pos;
    Vec2 vel = ab_core(f, median_t, 1, median, &filtered_pos);
    if (p_out) {
        *p_out = (Vec2){filtered_pos.x + vel.x * (now - median_t), filtered_pos.y + vel.y * (now - median_t)};
    }
    return vel;
}

#endif
