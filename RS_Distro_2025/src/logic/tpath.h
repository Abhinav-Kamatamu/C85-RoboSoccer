// arc path search

#ifndef LOGIC_TPATH_H
#define LOGIC_TPATH_H

#include "geometry.h"
#include "world.h"

#define TPATH_MAX_PTS 80

typedef struct {
    Field field;
    Vec2 ball;
    Vec2 shot_dir; // way the ball should leave
    int opp_valid;
    Vec2 opp;
    int straight_arcs; // how many straight arcs the path must end with
    double goal_rad;   // heading tolerance at the end, 0 uses the default
    int first_gear;    // direction we are already committed to, 0 for none
} TpathIn;

typedef struct {
    int ok;
    Motion first;  // move to send now
    double time_s; // time to get there
    int n;
    Vec2 pts[TPATH_MAX_PTS];
    int expanded;
} TpathOut;

int tpath_plan(const TpathIn *in, Vec2 start, double heading, Vec2 goal, double goal_heading, Motion prev,
               TpathOut *out);

#endif
