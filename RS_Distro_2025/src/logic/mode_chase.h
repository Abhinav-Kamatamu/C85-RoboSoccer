// RoboSoccer chase the ball, states 201 to 299

#ifndef LOGIC_MODE_CHASE_H
#define LOGIC_MODE_CHASE_H

#include "world.h"
#include "skill_kick.h"

// same last two digits as the soccer state that does the same thing
enum ChaseState {
    C_READY = 201,          // wait until we see ourselves and the ball
    C_STAGE = 210,          // drive behind the ball
    C_ALIGN = 220,          // turn to face the kick
    C_STRIKE = 230,         // hit it, swinger included
    C_FOLLOW_THROUGH = 240, // let it roll and see where it goes
    C_REPOSITION = 250,     // back off and try the approach again
    C_LEAVE_GOAL = 260,     // get out of a goal area
    C_SEARCH = 291,         // go where we last saw it
    C_LOST = 295,           // cannot see ourselves
};

struct RoboAI;
struct blob;

// Called by AI_main() for states 201 to 299
void mode_chase_step(struct RoboAI *ai, struct blob *blobs);

void mode_chase_reset(void);
// One frame of chasing, returns the next state
int mode_chase_fsm_step(World *world, int state, Motion *out);
Kick *mode_chase_kick(void);

#endif
