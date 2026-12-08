// smooths the velocity of the ball and the opponent, one frame differences were far too noisy

#ifndef LOGIC_ABFILTER_H
#define LOGIC_ABFILTER_H

#include "world.h"
#include "ai_config.h"
#include <math.h>

typedef struct {
    int initialized;
    double last_t;
    Vec2 pos, vel;

    int jump_pending;
    Vec2 jump_pos;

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

static inline Vec2 ab_core(AbFilter *f, double now, int valid, Vec2 meas, Vec2 *p_out) {
    if (!valid) {
        if (f->initialized && now - f->last_t > AB_GAP_S)
            ab_reset(f);
        if (p_out)
            *p_out = f->pos;
        return f->vel;
    }

    if (!f->initialized || now - f->last_t > AB_GAP_S || now <= f->last_t) {
        f->initialized = 1;
        f->last_t = now;
        f->pos = meas;
        f->vel = (Vec2){0, 0};
        f->jump_pending = 0;
        if (p_out)
            *p_out = meas;
        return f->vel;
    }

    double dt = now - f->last_t;
    if (dt > 0.2)
        dt = 0.2;
    Vec2 predicted = {f->pos.x + f->vel.x * dt, f->pos.y + f->vel.y * dt};
    Vec2 innovation = {meas.x - predicted.x, meas.y - predicted.y};
    double innovation_len = hypot(innovation.x, innovation.y);

    if (innovation_len > AB_JUMP_CM) {
        if (f->jump_pending > 0 && hypot(meas.x - f->jump_pos.x, meas.y - f->jump_pos.y) < 6.0) {

            f->pos = meas;
            f->vel = (Vec2){0, 0};
            f->last_t = now;
            f->jump_pending = 0;
            if (p_out)
                *p_out = meas;
            return f->vel;
        }

        f->jump_pending = 1;
        f->jump_pos = meas;
        f->last_t = now;
        f->pos = predicted;
        if (p_out)
            *p_out = predicted;
        return f->vel;
    }
    f->jump_pending = 0;

    double blend = (innovation_len - AB_GATE_LO_CM) / (AB_GATE_HI_CM - AB_GATE_LO_CM);
    blend = blend < 0 ? 0 : (blend > 1 ? 1 : blend);
    double alpha = AB_ALPHA + blend * (AB_ALPHA_MAN - AB_ALPHA);

    double beta = (AB_BETA + blend * (AB_BETA_MAN - AB_BETA)) / (dt > 0.01 ? dt : 0.01);

    f->pos.x = predicted.x + alpha * innovation.x;
    f->pos.y = predicted.y + alpha * innovation.y;
    f->vel.x += beta * innovation.x;
    f->vel.y += beta * innovation.y;
    f->last_t = now;
    if (p_out)
        *p_out = f->pos;
    return f->vel;
}

static inline double ab_median3(double a, double b, double c) {
    double lo = a < b ? a : b, hi = a < b ? b : a;
    return c < lo ? lo : (c > hi ? hi : c);
}

static inline Vec2 ab_update(AbFilter *f, double now, int valid, Vec2 meas, Vec2 *p_out) {
    if (!valid)
        return ab_core(f, now, 0, meas, p_out);

    if (f->recent_count > 0 && now - f->recent_t[f->recent_count - 1] > AB_GAP_S) {
        ab_reset(f);
    }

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

    if (f->recent_count < 3) {
        if (p_out)
            *p_out = meas;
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
