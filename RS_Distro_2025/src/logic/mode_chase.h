// RoboSoccer chase the ball, states 201 to 299

#ifndef LOGIC_MODE_CHASE_H
#define LOGIC_MODE_CHASE_H

#include "mode_soccer.h"

// same last two digits as the soccer state that does the same thing
enum ChaseState {
    C_READY = 201,          // first frame
    C_ATTACK_STAGE = 210,   // get behind the ball
    C_ATTACK_RUN = 215,     // smooth attack straight in
    C_ATTACK_ALIGN = 220,   // turn to face the shot
    C_ATTACK_STRIKE = 230,  // push or swing the ball
    C_FOLLOW_THROUGH = 240, // short pause then plan again
    C_RECOVER = 250,        // no plan, work the ball loose
    C_LEAVE_GOAL = 260,     // get out of a goal area
    C_UNSTICK = 270,        // stalled, back away
    C_HOLD_BLOCK = 281,     // wait on a spot behind the ball
    C_SEARCH = 291,         // look where the ball probably is
    C_LOST = 295,           // cannot see ourselves
};

// Called by AI_main() for states 201 to 299
void mode_chase_step(struct RoboAI *ai, struct blob *blobs);

// One frame of chasing, returns the next state
int mode_chase_fsm_step(Soccer *soccer, World *world, int state, Motion *out_motion, SoccerInfo *info);

#endif
