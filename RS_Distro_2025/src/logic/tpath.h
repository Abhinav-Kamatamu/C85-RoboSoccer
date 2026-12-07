/***************************************************
 CSC C85 RoboSoccer - time-optimal approach path (no pivots)

 Given a start pose and a "ready to shoot" end pose, search (A*) over driving arcs for the fastest
 way there. Every primitive has v != 0, so the path never contains a turn on the spot; it may use
 reverse (a change of gear costs a little). Obstacles: walls, the ball (except the straight corridor
 behind it along the shot line) and the opponent. Replanned every frame from the current pose; only
 the first command is used. Pure functions, no I/O.
***************************************************/
#ifndef LOGIC_TPATH_H
#define LOGIC_TPATH_H

#include "field.h"
#include "vec2.h"
#include "world.h"

#define TPATH_MAX_PTS 80

typedef struct {
    Field f;
    Vec2 ball;
    Vec2 shot_dir;    // unit vector the ball should leave in
    int opp_valid;
    Vec2 opp;
    int straight_arcs; // the path must END with this many straight (no turning), forward arcs of 0.2 s each: the robot is lined up and settled when it gets there
    double goal_rad;  // heading tolerance at the end of the path (0 = TPATH_GOAL_RAD)
    int first_gear;   // 0 = no preference; +1 / -1 = the gear we are committed to: starting the other way costs TPATH_SWITCH_PENALTY_S extra (so replanning cannot flip it every frame)
} TpathIn;

typedef struct {
    int ok;
    Motion first;              // command to send now
    double time_s;             // estimated time to the goal pose
    int n;                     // points on the path (for logging / drawing)
    Vec2 pts[TPATH_MAX_PTS];
    int expanded;
} TpathOut;

// start = robot axle pose; goal = axle pose (goal_psi is the heading to arrive with, driving forward). prev = last command (small bonus for not flip-flopping).
int tpath_plan(const TpathIn *in, Vec2 start, double psi, Vec2 goal, double goal_psi, Motion prev, TpathOut *out);

#endif
