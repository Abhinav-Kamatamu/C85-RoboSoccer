// defence

#ifndef LOGIC_SKILL_DEFEND_H
#define LOGIC_SKILL_DEFEND_H

#include "world.h"
#include "geometry.h"

typedef enum { DEFEND_OFF = 0, DEFEND_BLOCK, DEFEND_KEEPER, DEFEND_INTERCEPT, DEFEND_CHALLENGE } DefendState;

typedef struct {
    int state;
    double since;
    int gear; // which way we are driving
    double opp_angle;
    int opp_angle_ok;
    int conceded;
    int ball_in_ours;
    double still_since; // when the ball last moved
    Vec2 still_ref;
    double release_until; // attack instead until this time
    double t_us, t_them;  // time for each robot to reach the ball
    double opp_speed_seen;
    Vec2 opp_ref;
    double opp_ref_t, opp_seen_t;
    double opp_still_s;
    int engaged;
    double flip_t;
    double gear_t;
    int care; // keeping off a ball near our own goal
    double care_since, care_off_until;
    Vec2 care_ball;
} Defend;

typedef struct {
    Field field;
    double now;
    Vec2 self; // predicted axle position
    double heading;
    double v;
    int ball_valid;
    Vec2 ball;
    Vec2 ball_vel;
    int opp_valid;
    Vec2 opp;
    Vec2 opp_vel;
    Vec2 opp_heading;
    double opp_speed; // their top speed so far
} DefendIn;

void defend_init(Defend *defend);

int defend_step(Defend *defend, const DefendIn *in, Motion *out, Vec2 *target);

#endif
