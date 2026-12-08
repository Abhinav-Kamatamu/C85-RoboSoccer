// RoboSoccer penalty shot, states 101 to 199

#ifndef LOGIC_MODE_PENALTY_H
#define LOGIC_MODE_PENALTY_H

#include "mode_soccer.h"

// same last two digits as the soccer state that does the same thing
enum PenaltyState {
    P_READY = 101,          // wait until we see ourselves and the ball
    P_ATTACK_STAGE = 110,   // get behind the ball
    P_ATTACK_RUN = 115,     // smooth attack straight in
    P_ATTACK_ALIGN = 120,   // turn to face the shot
    P_ATTACK_STRIKE = 130,  // push or swing the ball
    P_FOLLOW_THROUGH = 140, // short pause then plan again
    P_RECOVER = 150,        // no plan, work the ball loose
    P_LEAVE_GOAL = 160,     // get out of a goal area
    P_UNSTICK = 170,        // stalled, back away
    P_HOLD_BLOCK = 181,     // wait on a spot behind the ball
    P_SHOT_DONE = 190,      // it is in, stay put
    P_SEARCH = 191,         // look where the ball probably is
    P_LOST = 195,           // cannot see ourselves
};

// Called by AI_main() for states 101 to 199
void mode_penalty_step(struct RoboAI *ai, struct blob *blobs);

// One frame of the penalty, returns the next state
int mode_penalty_fsm_step(Soccer *soccer, World *world, int state, Motion *out_motion, SoccerInfo *info);

#endif
