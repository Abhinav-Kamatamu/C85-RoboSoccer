/***************************************************
 CSC C85 RoboSoccer wall recovery planning

 The wall stuck trigger and how skill_leave_wall() gets off the wall once it
 fires. The trigger decides what kind of stuck it is (corner or north south
 wall) and keeps that for the plan. No Motion out, the skill in skills.c runs
 whatever this picks.
***************************************************/

#ifndef LOGIC_WALL_RECOVER_H
#define LOGIC_WALL_RECOVER_H

#include "world.h"

// Call every frame the trigger is allowed. Returns 1 once we are touching a
// wall, driving into it, and have not moved for WALL_STALL_S. On that frame it
// also saves whether it is a corner or a north south wall for the plan, and
// starts its timer over.
int wall_stuck_update(const World *w, double cmd_v);

// Call on frames the trigger is not allowed, so its timer starts fresh
void wall_stuck_reset(void);

// How the current wall recovery gets off the wall, picked once on entry
enum {
    WR_LEGACY,  // tail or side on the wall, drive straight out
    WR_PIVOT,   // straight wall, one wheel pivot until parallel
    WR_TURN,    // corner or end wall with the ball, turn in place with creep
    WR_BACKUP   // corner without the ball, or nowhere to turn, back out
};

// How much is left to turn from hdg to target going in direction s, in [0, 2pi)
double turn_left_rad(double target, double hdg, double s);

// Picks the recovery move and, for the turning ones, which way (*sign) and
// what heading to stop at (*target).
int plan_wall_recover(
    const World *w, int carry, double *sign, double *target
);

#endif
