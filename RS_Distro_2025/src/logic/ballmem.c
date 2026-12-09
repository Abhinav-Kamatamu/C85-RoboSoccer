// remembers where the ball probably is while we cannot see it

#include "ballmem.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>

// length of a velocity
static double magnitude_of(Vec2 v) { return hypot(v.x, v.y); }

// roll the ball forward with friction
Vec2 ball_roll(const Field *field, Vec2 p, Vec2 v, double t, Vec2 *v_out) {
    double dt = 0.01;

    double min_x = field->min.x + field->depth + BALL_RADIUS_CM;
    double max_x = field->max.x - field->depth - BALL_RADIUS_CM;
    double min_y = field->min.y + BALL_RADIUS_CM;
    double max_y = field->max.y - BALL_RADIUS_CM;

    for (double elapsed = 0; elapsed < t; elapsed += dt) {
        double speed = magnitude_of(v);
        if (speed < 0.5) {
            v.x = v.y = 0;
            break;
        }

        double new_speed = fmax(0.0, speed - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * speed) * dt);
        v.x *= new_speed / speed;
        v.y *= new_speed / speed;
        p.x += v.x * dt;
        p.y += v.y * dt;

        // bounce off the walls but not across the goal mouth
        int in_mouth = fabs(p.y - field->mid_y) < field->goal_half_width;
        if (p.x < min_x && !in_mouth) {
            p.x = min_x;
            v.x = -WALL_RESTITUTION * v.x;
        }
        if (p.x > max_x && !in_mouth) {
            p.x = max_x;
            v.x = -WALL_RESTITUTION * v.x;
        }
        if (p.y < min_y) {
            p.y = min_y;
            v.y = -WALL_RESTITUTION * v.y;
        }
        if (p.y > max_y) {
            p.y = max_y;
            v.y = -WALL_RESTITUTION * v.y;
        }
    }

    if (v_out)
        *v_out = v;
    return p;
}

// start with no idea where the ball is
void ballmem_init(BallMem *mem) {
    *mem = (BallMem){0};
    mem->state = BALL_FREE;
    mem->p_free = 1;
}

// trust the camera, otherwise guess from the last motion and who was near
void ballmem_update(BallMem *mem, const Field *field, double now, int ball_valid, Vec2 ball_pos,
                    Vec2 ball_vel, Vec2 self_pos, Vec2 self_heading, int opp_valid, Vec2 opp_pos) {
    // seen, just remember it and what was around
    if (ball_valid) {
        mem->have = 1;
        mem->last_pos = ball_pos;
        mem->last_vel = ball_vel;
        mem->last_t = now;

        mem->self_at_loss = self_pos;
        mem->opp_at_loss = opp_pos;
        mem->opp_valid_at_loss = opp_valid;

        mem->state = BALL_VISIBLE;
        mem->est = ball_pos;
        mem->sigma = 1.0;
        mem->age = 0;
        mem->p_free = 1;
        mem->p_us = mem->p_opp = 0;
        return;
    }

    // never seen it, guess the middle
    if (!mem->have) {
        mem->state = BALL_FREE;
        mem->est = (Vec2){0.5 * (field->min.x + field->max.x), field->mid_y};
        mem->sigma = 60;
        mem->age = 0;
        return;
    }

    mem->age = now - mem->last_t;

    // was it by us, by them, or rolling free when it vanished
    double dist_to_us = hypot(mem->last_pos.x - mem->self_at_loss.x, mem->last_pos.y - mem->self_at_loss.y);
    double dist_to_opp = mem->opp_valid_at_loss ? hypot(mem->last_pos.x - mem->opp_at_loss.x,
                                                        mem->last_pos.y - mem->opp_at_loss.y)
                                                : 1e9;
    double speed = magnitude_of(mem->last_vel);

    double weight_us = (dist_to_us < 28.0 && speed < 25.0) ? exp(-dist_to_us / 18.0) : 0.0;
    double weight_opp = (dist_to_opp < 32.0 && speed < 25.0) ? exp(-dist_to_opp / 20.0) : 0.0;

    double weight_free = 0.35 + (speed >= 25.0 ? 1.0 : 0.0);

    double total = weight_us + weight_opp + weight_free;
    mem->p_us = weight_us / total;
    mem->p_opp = weight_opp / total;
    mem->p_free = weight_free / total;

    if (mem->p_free >= mem->p_us && mem->p_free >= mem->p_opp)
        mem->state = BALL_FREE;
    else
        mem->state = (mem->p_us >= mem->p_opp) ? BALL_UNDER_US : BALL_OPP_HAS;

    // estimate it according to the most likely case
    if (mem->state == BALL_FREE) {
        Vec2 vel_now;
        mem->est = ball_roll(field, mem->last_pos, mem->last_vel, mem->age, &vel_now);

        mem->sigma = 4.0 + 0.25 * speed * fmin(mem->age, 4.0) * (magnitude_of(vel_now) > 0.5 ? 1.0 : 0.3) +
                     2.0 * mem->age;
    } else if (mem->state == BALL_UNDER_US) {
        double ahead_x = self_heading.x * 18.0, ahead_y = self_heading.y * 18.0;
        mem->est = (Vec2){self_pos.x + ahead_x, self_pos.y + ahead_y};
        mem->sigma = 10.0;
    } else {
        mem->est = opp_valid ? opp_pos : mem->opp_at_loss;
        mem->sigma = 12.0 + 2.0 * mem->age;
    }

    if (mem->sigma > 80)
        mem->sigma = 80;
}
