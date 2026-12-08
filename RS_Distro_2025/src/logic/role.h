// attack or defend choice

#ifndef LOGIC_ROLE_H
#define LOGIC_ROLE_H

#include "geometry.h"

typedef enum { ROLE_SEARCH = 0, ROLE_ATTACK, ROLE_CONTEST, ROLE_BLOCK, ROLE_CLEAR } Role;

typedef struct {
    int zone; // 0 deep in their half to 4 by our goal
    Role role;
    double role_since, last_attack_t, zone_since;
    int inited;
} RoleState;

typedef struct {
    Field field;
    double now;
    int ball_valid;
    Vec2 ball;
    int ball_confident;
    Vec2 self;
    int opp_valid;
    Vec2 opp;
    double t_us;      // time for us to reach the ball
    double opp_speed; // how fast we assume they are
} RoleIn;

void role_init(RoleState *state);
int zone_raw(const Field *field, Vec2 ball);
Role role_step(RoleState *state, const RoleIn *in, Vec2 *block_target);
Vec2 block_point(const Field *field, Vec2 ball, int zone);

#endif
