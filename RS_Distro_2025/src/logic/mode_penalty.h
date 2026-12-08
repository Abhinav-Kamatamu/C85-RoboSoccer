// RoboSoccer penalty shot, states 101 to 199

#ifndef LOGIC_MODE_PENALTY_H
#define LOGIC_MODE_PENALTY_H

#include "world.h"
#include "skill_kick.h"

// same last two digits as the soccer state that does the same thing
enum PenaltyState {
    P_READY = 101,      // wait until we see ourselves and the ball
    P_STAGE = 110,      // drive behind the ball
    P_ALIGN = 120,      // turn to face the shot
    P_STRIKE = 130,     // hit it once, swinger included
    P_REPOSITION = 150, // back off and try the approach again
    P_LEAVE_GOAL = 160, // get out of a goal area
    P_SHOT_DONE = 190,  // the shot is taken, stay put
    P_LOST = 195,       // cannot see ourselves
};

struct RoboAI;
struct blob;

// Called by AI_main() for states 101 to 199
void mode_penalty_step(struct RoboAI *ai, struct blob *blobs);

// forget everything before a new shot
void mode_penalty_reset(void);
// One frame of the penalty, returns the next state
int mode_penalty_fsm_step(World *world, int state, Motion *out);
Kick *mode_penalty_kick(void);

#endif
