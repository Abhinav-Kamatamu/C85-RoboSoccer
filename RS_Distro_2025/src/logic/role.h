/***************************************************
 CSC C85 RoboSoccer - zones and roles (NewPlan)

 S0..S4 zones from the notes (S0 = far from our goal, S4 = at our goal), hysteresis so they do not flicker, and a role per frame:
   ROLE_SEARCH  ball not visible: follow the lost-ball belief (never idle)
   ROLE_ATTACK  run the shot planner and execute the plan
   ROLE_CONTEST race for the ball / steal it without leaving the goal open
   ROLE_BLOCK   hold the ball-goal line in FRONT of the protrusion (accept being pushed; never intentionally in it)
   ROLE_CLEAR   ball is at our goal and we can reach it first: push it away from the goal
 Must attack: defence-first, never passive: if we have not attacked for ATTACK_QUOTA_S and it is safe (zone <= S2), the quota forces ATTACK/CONTEST.
 Pure logic; the caller supplies time-to-ball estimates (from plan.c) and the opponent speed assumption.
***************************************************/
#ifndef LOGIC_ROLE_H
#define LOGIC_ROLE_H

#include "field.h"

typedef enum { ROLE_SEARCH = 0, ROLE_ATTACK, ROLE_CONTEST, ROLE_BLOCK, ROLE_CLEAR } Role;

typedef struct {
    int zone;                    // 0..4 with hysteresis
    Role role;
    double role_since, last_attack_t, zone_since;
    int inited;
} RoleState;

typedef struct {
    Field f; double now;
    int ball_valid; Vec2 ball;              // if not valid, `ball` should be the lost-ball estimate (ballmem)
    int ball_confident;                     // 1 if the estimate is a real sighting or a tight belief
    Vec2 self; int opp_valid; Vec2 opp;
    double t_us;                            // our time to reach the strike pose / the ball (s)
    double opp_speed;                       // assumed opponent speed (cm/s)
} RoleIn;

void role_init(RoleState *s);
int  zone_raw(const Field *f, Vec2 ball);            // 0 (far) .. 4 (at our goal), no hysteresis
Role role_step(RoleState *s, const RoleIn *in, Vec2 *block_target);   // block_target is always filled (valid for BLOCK/CLEAR/CONTEST use)
Vec2 block_point(const Field *f, Vec2 ball, int zone);               // on the ball-goal line, in front of the protrusion, inside the robot box

#endif
