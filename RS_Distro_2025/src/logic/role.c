#include "role.h"
#include "config.h"
#include "vec2.h"
#include <math.h>
#include <stdlib.h>

// How far the point is from our goal line toward theirs, normalised to 0 (our wall) .. 1 (their wall).
static double norm_dist_from_own(const Field *f, Vec2 p) {
    double x_own = field_inner_x(f, 1), x_their = field_inner_x(f, 0);
    double fraction = (p.x - x_own) / (x_their - x_own);
    return fraction < 0 ? 0 : (fraction > 1 ? 1 : fraction);
}

int zone_raw(const Field *f, Vec2 ball) {
    double fraction = norm_dist_from_own(f, ball);
    return fraction < ZONE_S4_MAX ? 4
         : fraction < ZONE_S3_MAX ? 3
         : fraction < ZONE_S2_MAX ? 2
         : fraction < ZONE_S1_MAX ? 1
         : 0;
}

void role_init(RoleState *s) {
    *s = (RoleState){0};
    s->zone = 0;
    s->role = ROLE_SEARCH;
    s->inited = 0;
}

Vec2 block_point(const Field *f, Vec2 ball, int zone) {
    Vec2 goal = field_goal_mouth_centre(f, 1);
    Vec2 goal_to_ball = {ball.x - goal.x, ball.y - goal.y};
    double ball_dist = hypot(goal_to_ball.x, goal_to_ball.y);
    Vec2 dir = ball_dist > 1e-6
               ? (Vec2){goal_to_ball.x / ball_dist, goal_to_ball.y / ball_dist}
               : (Vec2){(f->own_at_low_x ? 1 : -1), 0};

    // Stand 35 % of the way from the goal to the ball, clamped; deeper zones stay closer to the goal
    double stand_off = 0.35 * ball_dist;
    double min_stand_off = 28.0;
    double max_stand_off = (zone >= 4 ? 40.0 : zone == 3 ? 55.0 : 75.0);
    stand_off = stand_off < min_stand_off ? min_stand_off : (stand_off > max_stand_off ? max_stand_off : stand_off);
    Vec2 p = {goal.x + dir.x * stand_off, goal.y + dir.y * stand_off};

    // Keep inside the robot box (this also keeps it out of the protrusion) and not deeper than the mouth line + margin
    double min_x = f->min.x + f->depth + 12.0, max_x = f->max.x - f->depth - 12.0;
    double min_y = f->min.y + 12.0, max_y = f->max.y - 12.0;
    p.x = p.x < min_x ? min_x : (p.x > max_x ? max_x : p.x);
    p.y = p.y < min_y ? min_y : (p.y > max_y ? max_y : p.y);
    return p;
}

// Seconds without attacking before an attack is forced. env ROBO_ATTACK_QUOTA=<s> overrides.
static double attack_quota(void) {
    static double quota = -1;
    if (quota < 0) {
        const char *env = getenv("ROBO_ATTACK_QUOTA");
        quota = env && atof(env) > 0 ? atof(env) : ATTACK_QUOTA_S;
    }
    return quota;
}

Role role_step(RoleState *s, const RoleIn *in, Vec2 *block_target) {
    const Field *f = &in->f;
    int raw_zone = zone_raw(f, in->ball);
    if (!s->inited) {
        s->inited = 1;
        s->zone = raw_zone;
        s->role = ROLE_SEARCH;
        s->role_since = in->now;
        s->zone_since = in->now;
        s->last_attack_t = in->now;
    }

    // Zone hysteresis: move only when the normalised distance is ZONE_HYST past the boundary
    double fraction = norm_dist_from_own(f, in->ball);
    // Boundary between zone 4|3, 3|2, 2|1, 1|0
    static const double boundary[4] = {ZONE_S4_MAX, ZONE_S3_MAX, ZONE_S2_MAX, ZONE_S1_MAX};
    int zone = s->zone;
    if (zone > 0 && fraction > boundary[4 - zone] + ZONE_HYST) zone--;        // ball moved away from our goal
    else if (zone < 4 && fraction < boundary[3 - zone] - ZONE_HYST) zone++;   // toward our goal
    // Big jump (teleport / first frames): trust the raw zone
    if (raw_zone == zone || abs(raw_zone - zone) >= 2) zone = raw_zone;
    if (zone != s->zone) {
        s->zone = zone;
        s->zone_since = in->now;
    }
    if (block_target) *block_target = block_point(f, in->ball, s->zone);

    Role wanted;
    if (!in->ball_valid && !in->ball_confident) {
        wanted = ROLE_SEARCH;
    } else {
        // Opponent's time to reach the ball (surface to surface)
        double opp_time = in->opp_valid
            ? fmax(0.0, hypot(in->opp.x - in->ball.x, in->opp.y - in->ball.y) - OPP_RADIUS_CM - BALL_RADIUS_CM)
                  / fmax(in->opp_speed, 1.0)
            : 1e9;
        int we_are_first = in->t_us < opp_time;
        int clearly_first = in->t_us + 0.5 < opp_time;

        switch (s->zone) {
        case 0:   // S0: no need to think about defence, just attack
            wanted = ROLE_ATTACK;
            break;
        case 1:   // attack but be careful
            wanted = (we_are_first || !in->opp_valid) ? ROLE_ATTACK : ROLE_CONTEST;
            break;
        case 2:   // ball on our side: defensive mechanisms
            wanted = we_are_first ? ROLE_ATTACK : ROLE_BLOCK;
            break;
        case 3:   // lock down between ball and goal
            wanted = clearly_first ? ROLE_CLEAR : ROLE_BLOCK;
            break;
        default:  // S4: hold the line in front of the goal
            wanted = clearly_first ? ROLE_CLEAR : ROLE_BLOCK;
            break;
        }

        // MUST ATTACK: never play purely passively. Safe = ball not in our danger zones.
        if (wanted != ROLE_ATTACK && s->zone <= 2 && in->now - s->last_attack_t > attack_quota())
            wanted = we_are_first ? ROLE_ATTACK : ROLE_CONTEST;
    }

    // Minimum dwell (a role can always be left for SEARCH-in/out or a defensive emergency)
    int emergency = (wanted == ROLE_BLOCK || wanted == ROLE_CLEAR) && s->zone >= 3;
    if (wanted != s->role && in->now - s->role_since < ROLE_MIN_DWELL_S && !emergency
        && wanted != ROLE_SEARCH && s->role != ROLE_SEARCH)
        wanted = s->role;

    if (wanted != s->role) {
        s->role = wanted;
        s->role_since = in->now;
    }
    if (s->role == ROLE_ATTACK) s->last_attack_t = in->now;
    return s->role;
}
