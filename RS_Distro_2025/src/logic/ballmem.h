/***************************************************
 CSC C85 RoboSoccer - lost-ball memory (NewPlan)

 The old soccer mode idled (zero wheel power) in ~22 % of its time whenever the ball or robot blob dropped for >1 s. This keeps a belief about
 where the ball is while it is NOT visible, per the notes: "either a bot is blocking it or someone has it; keep history of positions and velocity;
 if it was very close to us assume we are hiding it; if very close to the opponent assume they have it and defend; it is possible they don't, so
 defend but be able to take advantage if the ball comes back".
 Pure logic (friction roll-out with wall bounces + a 3-way hypothesis), no I/O.
***************************************************/
#ifndef LOGIC_BALLMEM_H
#define LOGIC_BALLMEM_H

#include "field.h"

typedef enum { BALL_VISIBLE = 0, BALL_FREE, BALL_UNDER_US, BALL_OPP_HAS } BallState;

typedef struct {
    int have;                  // ever seen
    Vec2 last_pos, last_vel; double last_t;
    Vec2 self_at_loss, opp_at_loss; int opp_valid_at_loss;
    BallState state;
    Vec2 est; double sigma;    // current best guess (cm) and 1-sigma uncertainty
    double age;                // seconds since the ball was last seen
    double p_free, p_us, p_opp;
} BallMem;

void ballmem_init(BallMem *m);
// Call every frame. self_heading is a unit vector. ball_vel only matters when ball_valid.
void ballmem_update(BallMem *m, const Field *f, double now, int ball_valid, Vec2 ball_pos, Vec2 ball_vel,
                    Vec2 self_pos, Vec2 self_heading, int opp_valid, Vec2 opp_pos);
// Roll a ball from p with velocity v for t seconds with friction and wall bounces (exported for tests / planning).
Vec2 ball_roll(const Field *f, Vec2 p, Vec2 v, double t, Vec2 *v_out);

#endif
