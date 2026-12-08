// ball memory

#ifndef LOGIC_BALLMEM_H
#define LOGIC_BALLMEM_H

#include "geometry.h"

typedef enum { BALL_VISIBLE = 0, BALL_FREE, BALL_UNDER_US, BALL_OPP_HAS } BallState;

typedef struct {
    int have; // seen at least once

    Vec2 last_pos, last_vel;
    double last_t;

    Vec2 self_at_loss, opp_at_loss;
    int opp_valid_at_loss;

    BallState state;
    Vec2 est;     // best guess of where it is
    double sigma; // how unsure we are in cm
    double age;   // seconds since we saw it

    double p_free, p_us, p_opp; // chance it is rolling free, under us or with them
} BallMem;

void ballmem_init(BallMem *mem);

// trust the camera, otherwise guess from the last motion and who was near
void ballmem_update(BallMem *mem, const Field *field, double now, int ball_valid, Vec2 ball_pos,
                    Vec2 ball_vel, Vec2 self_pos, Vec2 self_heading, int opp_valid, Vec2 opp_pos);

Vec2 ball_roll(const Field *field, Vec2 p, Vec2 v, double t, Vec2 *v_out);

#endif
