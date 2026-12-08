// arc path search

#ifndef LOGIC_TPATH_H
#define LOGIC_TPATH_H

#include "geometry.h"
#include "world.h"

#define TPATH_MAX_PTS 80

typedef struct {
    Field field;
    Vec2 ball;
    Vec2 shot_dir;
    int opp_valid;
    Vec2 opp;
    int straight_arcs;
    double goal_rad;
    int first_gear;
} TpathIn;

typedef struct {
    int ok;
    Motion first;
    double time_s;
    int n;
    Vec2 pts[TPATH_MAX_PTS];
    int expanded;
} TpathOut;

int tpath_plan(const TpathIn *in, Vec2 start, double heading, Vec2 goal, double goal_heading, Motion prev,
               TpathOut *out);

#endif
