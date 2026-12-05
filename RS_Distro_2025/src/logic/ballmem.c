#include "ballmem.h"
#include "config.h"
#include "vec2.h"
#include <math.h>

static double sp(Vec2 v) { return hypot(v.x, v.y); }

Vec2 ball_roll(const Field *f, Vec2 p, Vec2 v, double t, Vec2 *v_out) {
    double dt = 0.01, lo_x = f->min.x + f->depth + BALL_RADIUS_CM, hi_x = f->max.x - f->depth - BALL_RADIUS_CM;
    double lo_y = f->min.y + BALL_RADIUS_CM, hi_y = f->max.y - BALL_RADIUS_CM;
    for (double s = 0; s < t; s += dt) {
        double v0 = sp(v);
        if (v0 < 0.5) { v.x = v.y = 0; break; }
        double nv = fmax(0.0, v0 - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * v0) * dt);
        v.x *= nv / v0; v.y *= nv / v0;
        p.x += v.x * dt; p.y += v.y * dt;
        int in_mouth = fabs(p.y - f->mid_y) < f->goal_hw;            // the ball may roll into a mouth (a goal) instead of bouncing
        if (p.x < lo_x && !in_mouth) { p.x = lo_x; v.x = -WALL_RESTITUTION * v.x; }
        if (p.x > hi_x && !in_mouth) { p.x = hi_x; v.x = -WALL_RESTITUTION * v.x; }
        if (p.y < lo_y) { p.y = lo_y; v.y = -WALL_RESTITUTION * v.y; }
        if (p.y > hi_y) { p.y = hi_y; v.y = -WALL_RESTITUTION * v.y; }
    }
    if (v_out) *v_out = v;
    return p;
}

void ballmem_init(BallMem *m) { *m = (BallMem){0}; m->state = BALL_FREE; m->p_free = 1; }

void ballmem_update(BallMem *m, const Field *f, double now, int ball_valid, Vec2 ball_pos, Vec2 ball_vel,
                    Vec2 self_pos, Vec2 self_heading, int opp_valid, Vec2 opp_pos) {
    if (ball_valid) {
        m->have = 1; m->last_pos = ball_pos; m->last_vel = ball_vel; m->last_t = now;
        m->self_at_loss = self_pos; m->opp_at_loss = opp_pos; m->opp_valid_at_loss = opp_valid;   // snapshot of the neighbourhood while it was still visible
        m->state = BALL_VISIBLE; m->est = ball_pos; m->sigma = 1.0; m->age = 0; m->p_free = 1; m->p_us = m->p_opp = 0;
        return;
    }
    if (!m->have) { m->state = BALL_FREE; m->est = (Vec2){0.5 * (f->min.x + f->max.x), f->mid_y}; m->sigma = 60; m->age = 0; return; }
    m->age = now - m->last_t;
    // hypothesis weights from where the ball was relative to us / the opponent when last seen
    double d_us = hypot(m->last_pos.x - m->self_at_loss.x, m->last_pos.y - m->self_at_loss.y);
    double d_opp = m->opp_valid_at_loss ? hypot(m->last_pos.x - m->opp_at_loss.x, m->last_pos.y - m->opp_at_loss.y) : 1e9;
    double speed = sp(m->last_vel);
    double w_us = (d_us < 28.0 && speed < 25.0) ? exp(-d_us / 18.0) : 0.0;     // very close to us and not flying away: our own body hides it
    double w_opp = (d_opp < 32.0 && speed < 25.0) ? exp(-d_opp / 20.0) : 0.0;
    double w_free = 0.35 + (speed >= 25.0 ? 1.0 : 0.0);                          // always possible; certain if it was rolling
    double z = w_us + w_opp + w_free;
    m->p_us = w_us / z; m->p_opp = w_opp / z; m->p_free = w_free / z;
    if (m->p_free >= m->p_us && m->p_free >= m->p_opp) m->state = BALL_FREE;
    else m->state = (m->p_us >= m->p_opp) ? BALL_UNDER_US : BALL_OPP_HAS;
    if (m->state == BALL_FREE) {
        Vec2 v; m->est = ball_roll(f, m->last_pos, m->last_vel, m->age, &v);
        m->sigma = 4.0 + 0.25 * speed * fmin(m->age, 4.0) * (sp(v) > 0.5 ? 1.0 : 0.3) + 2.0 * m->age;     // rolling = more uncertain; grows slowly at rest
    } else if (m->state == BALL_UNDER_US) {
        double ex = self_heading.x * 18.0, ey = self_heading.y * 18.0;                // just in front of the funnel
        m->est = (Vec2){self_pos.x + ex, self_pos.y + ey}; m->sigma = 10.0;
    } else {   // opponent has it: wherever the opponent is now
        m->est = opp_valid ? opp_pos : m->opp_at_loss; m->sigma = 12.0 + 2.0 * m->age;
    }
    if (m->sigma > 80) m->sigma = 80;
}
