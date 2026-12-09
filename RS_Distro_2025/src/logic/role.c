// decides if we attack, block or search

#include "role.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>
#include <stdlib.h>

// 0 at our goal line and 1 at theirs
static double norm_dist_from_own(const Field *field, Vec2 p) {
    double x_own = field_inner_x(field, 1), x_their = field_inner_x(field, 0);
    double fraction = (p.x - x_own) / (x_their - x_own);
    return fraction < 0 ? 0 : (fraction > 1 ? 1 : fraction);
}

// zone 0 is deep in their half, 4 is right by our goal
int zone_raw(const Field *field, Vec2 ball) {
    double fraction = norm_dist_from_own(field, ball);
    return fraction < ZONE_S4_MAX   ? 4
           : fraction < ZONE_S3_MAX ? 3
           : fraction < ZONE_S2_MAX ? 2
           : fraction < ZONE_S1_MAX ? 1
                                    : 0;
}

// start by searching
void role_init(RoleState *state) {
    *state = (RoleState){0};
    state->zone = 0;
    state->role = ROLE_SEARCH;
    state->inited = 0;
}

// a point between the ball and our goal
Vec2 block_point(const Field *field, Vec2 ball, int zone) {
    Vec2 goal = field_goal_mouth_centre(field, 1);
    Vec2 goal_to_ball = {ball.x - goal.x, ball.y - goal.y};
    double ball_dist = hypot(goal_to_ball.x, goal_to_ball.y);
    Vec2 dir = ball_dist > 1e-6 ? (Vec2){goal_to_ball.x / ball_dist, goal_to_ball.y / ball_dist}
                                : (Vec2){(field->own_at_low_x ? 1 : -1), 0};

    double stand_off = 0.35 * ball_dist;
    double min_stand_off = 28.0;
    double max_stand_off = (zone >= 4 ? 40.0 : zone == 3 ? 55.0 : 75.0);
    stand_off =
        stand_off < min_stand_off ? min_stand_off : (stand_off > max_stand_off ? max_stand_off : stand_off);
    Vec2 p = {goal.x + dir.x * stand_off, goal.y + dir.y * stand_off};

    double min_x = field->min.x + field->depth + 12.0, max_x = field->max.x - field->depth - 12.0;
    double min_y = field->min.y + 12.0, max_y = field->max.y - 12.0;
    p.x = p.x < min_x ? min_x : (p.x > max_x ? max_x : p.x);
    p.y = p.y < min_y ? min_y : (p.y > max_y ? max_y : p.y);
    return p;
}

// attack when we get there first, block when they do
Role role_step(RoleState *state, const RoleIn *in, Vec2 *block_target) {
    const Field *field = &in->field;
    int raw_zone = zone_raw(field, in->ball);
    if (!state->inited) {
        state->inited = 1;
        state->zone = raw_zone;
        state->role = ROLE_SEARCH;
        state->role_since = in->now;
        state->zone_since = in->now;
        state->last_attack_t = in->now;
    }

    // only change zone once the ball is clearly past the line
    double fraction = norm_dist_from_own(field, in->ball);

    static const double boundary[4] = {ZONE_S4_MAX, ZONE_S3_MAX, ZONE_S2_MAX, ZONE_S1_MAX};
    int zone = state->zone;
    if (zone > 0 && fraction > boundary[4 - zone] + ZONE_HYST)
        zone--;
    else if (zone < 4 && fraction < boundary[3 - zone] - ZONE_HYST)
        zone++;

    if (raw_zone == zone || abs(raw_zone - zone) >= 2)
        zone = raw_zone;
    if (zone != state->zone) {
        state->zone = zone;
        state->zone_since = in->now;
    }
    if (block_target)
        *block_target = block_point(field, in->ball, state->zone);

    // who gets to the ball first decides it, more cautiously near our goal
    Role wanted;
    if (!in->ball_valid && !in->ball_confident) {
        wanted = ROLE_SEARCH;
    } else {
        double opp_time = in->opp_valid ? fmax(0.0, hypot(in->opp.x - in->ball.x, in->opp.y - in->ball.y) -
                                                        OPP_RADIUS_CM - BALL_RADIUS_CM) /
                                              fmax(in->opp_speed, 1.0)
                                        : 1e9;
        int we_are_first = in->t_us < opp_time;
        int clearly_first = in->t_us + 0.5 < opp_time;

        if (state->zone == 0)
            wanted = ROLE_ATTACK;
        else if (state->zone == 1)
            wanted = (we_are_first || !in->opp_valid) ? ROLE_ATTACK : ROLE_CONTEST;
        else if (state->zone == 2)
            wanted = we_are_first ? ROLE_ATTACK : ROLE_BLOCK;
        else
            wanted = clearly_first ? ROLE_CLEAR : ROLE_BLOCK;

        // do not sit back forever
        if (wanted != ROLE_ATTACK && state->zone <= 2 && in->now - state->last_attack_t > ATTACK_QUOTA_S)
            wanted = we_are_first ? ROLE_ATTACK : ROLE_CONTEST;
    }

    // hold a role for a moment so we do not flicker, unless it is urgent
    int emergency = (wanted == ROLE_BLOCK || wanted == ROLE_CLEAR) && state->zone >= 3;
    if (wanted != state->role && in->now - state->role_since < ROLE_MIN_DWELL_S && !emergency &&
        wanted != ROLE_SEARCH && state->role != ROLE_SEARCH)
        wanted = state->role;

    if (wanted != state->role) {
        state->role = wanted;
        state->role_since = in->now;
    }
    if (state->role == ROLE_ATTACK)
        state->last_attack_t = in->now;
    return state->role;
}
