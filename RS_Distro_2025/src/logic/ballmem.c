#include "ballmem.h"
#include "config.h"
#include "vec2.h"
#include <math.h>

static double magnitude_of(Vec2 v) { return hypot(v.x, v.y); }

Vec2 ball_roll(const Field *f, Vec2 p, Vec2 v, double t, Vec2 *v_out) {
    double dt = 0.01;

    // Limits for the ball CENTRE (walls pulled in by the ball radius)
    double min_x = f->min.x + f->depth + BALL_RADIUS_CM;
    double max_x = f->max.x - f->depth - BALL_RADIUS_CM;
    double min_y = f->min.y + BALL_RADIUS_CM;
    double max_y = f->max.y - BALL_RADIUS_CM;

    for (double elapsed = 0; elapsed < t; elapsed += dt) {
        double speed = magnitude_of(v);
        if (speed < 0.5) {
            v.x = v.y = 0;
            break;
        }

        // Rolling friction: constant + speed-proportional deceleration
        double new_speed = fmax(0.0, speed - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * speed) * dt);
        v.x *= new_speed / speed;
        v.y *= new_speed / speed;
        p.x += v.x * dt;
        p.y += v.y * dt;

        // The ball may roll into a mouth (a goal) instead of bouncing off the end wall
        int in_mouth = fabs(p.y - f->mid_y) < f->goal_half_width;
        if (p.x < min_x && !in_mouth) { p.x = min_x; v.x = -WALL_RESTITUTION * v.x; }
        if (p.x > max_x && !in_mouth) { p.x = max_x; v.x = -WALL_RESTITUTION * v.x; }
        if (p.y < min_y)              { p.y = min_y; v.y = -WALL_RESTITUTION * v.y; }
        if (p.y > max_y)              { p.y = max_y; v.y = -WALL_RESTITUTION * v.y; }
    }

    if (v_out) *v_out = v;
    return p;
}

void ballmem_init(BallMem *m) {
    *m = (BallMem){0};
    m->state = BALL_FREE;
    m->p_free = 1;
}

void ballmem_update(BallMem *m, const Field *f, double now, int ball_valid, Vec2 ball_pos, Vec2 ball_vel,
                    Vec2 self_pos, Vec2 self_heading, int opp_valid, Vec2 opp_pos) {
    if (ball_valid) {
        m->have = 1;
        m->last_pos = ball_pos;
        m->last_vel = ball_vel;
        m->last_t = now;

        // Snapshot of the neighbourhood while the ball is still visible
        m->self_at_loss = self_pos;
        m->opp_at_loss = opp_pos;
        m->opp_valid_at_loss = opp_valid;

        m->state = BALL_VISIBLE;
        m->est = ball_pos;
        m->sigma = 1.0;
        m->age = 0;
        m->p_free = 1;
        m->p_us = m->p_opp = 0;
        return;
    }

    if (!m->have) {
        // Never seen: assume the centre of the board, very uncertain
        m->state = BALL_FREE;
        m->est = (Vec2){0.5 * (f->min.x + f->max.x), f->mid_y};
        m->sigma = 60;
        m->age = 0;
        return;
    }

    m->age = now - m->last_t;

    // Hypothesis weights from where the ball was relative to us / the opponent when last seen
    double dist_to_us = hypot(m->last_pos.x - m->self_at_loss.x, m->last_pos.y - m->self_at_loss.y);
    double dist_to_opp = m->opp_valid_at_loss
                         ? hypot(m->last_pos.x - m->opp_at_loss.x, m->last_pos.y - m->opp_at_loss.y)
                         : 1e9;
    double speed = magnitude_of(m->last_vel);

    // Very close to us and not flying away: our own body hides it
    double weight_us = (dist_to_us < 28.0 && speed < 25.0) ? exp(-dist_to_us / 18.0) : 0.0;
    double weight_opp = (dist_to_opp < 32.0 && speed < 25.0) ? exp(-dist_to_opp / 20.0) : 0.0;
    // Always possible; certain if it was rolling
    double weight_free = 0.35 + (speed >= 25.0 ? 1.0 : 0.0);

    double total = weight_us + weight_opp + weight_free;
    m->p_us = weight_us / total;
    m->p_opp = weight_opp / total;
    m->p_free = weight_free / total;

    if (m->p_free >= m->p_us && m->p_free >= m->p_opp) m->state = BALL_FREE;
    else m->state = (m->p_us >= m->p_opp) ? BALL_UNDER_US : BALL_OPP_HAS;

    if (m->state == BALL_FREE) {
        Vec2 vel_now;
        m->est = ball_roll(f, m->last_pos, m->last_vel, m->age, &vel_now);
        // Rolling = more uncertain; the uncertainty grows slowly once at rest
        m->sigma = 4.0 + 0.25 * speed * fmin(m->age, 4.0) * (magnitude_of(vel_now) > 0.5 ? 1.0 : 0.3) + 2.0 * m->age;
    } else if (m->state == BALL_UNDER_US) {
        // Just in front of the funnel
        double ahead_x = self_heading.x * 18.0, ahead_y = self_heading.y * 18.0;
        m->est = (Vec2){self_pos.x + ahead_x, self_pos.y + ahead_y};
        m->sigma = 10.0;
    } else {
        // Opponent has it: wherever the opponent is now
        m->est = opp_valid ? opp_pos : m->opp_at_loss;
        m->sigma = 12.0 + 2.0 * m->age;
    }

    if (m->sigma > 80) m->sigma = 80;
}
