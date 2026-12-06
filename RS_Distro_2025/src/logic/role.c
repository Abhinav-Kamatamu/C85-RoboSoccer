#include "role.h"
#include "config.h"
#include "vec2.h"
#include <math.h>
#include <stdlib.h>

static double norm_dist_from_own(const Field *f, Vec2 p) {
    double x_own = field_inner_x(f, 1), x_their = field_inner_x(f, 0);
    double t = (p.x - x_own) / (x_their - x_own);
    return t < 0 ? 0 : (t > 1 ? 1 : t);
}

int zone_raw(const Field *f, Vec2 ball) {
    double t = norm_dist_from_own(f, ball);
    return t < ZONE_S4_MAX ? 4 : t < ZONE_S3_MAX ? 3 : t < ZONE_S2_MAX ? 2 : t < ZONE_S1_MAX ? 1 : 0;
}

void role_init(RoleState *s) { *s = (RoleState){0}; s->zone = 0; s->role = ROLE_SEARCH; s->inited = 0; }

Vec2 block_point(const Field *f, Vec2 ball, int zone) {
    Vec2 g = field_goal_mouth_centre(f, 1);
    Vec2 d = {ball.x - g.x, ball.y - g.y}; double L = hypot(d.x, d.y);
    Vec2 u = L > 1e-6 ? (Vec2){d.x / L, d.y / L} : (Vec2){(f->own_at_low_x ? 1 : -1), 0};
    double dd = 0.35 * L; double lo = 28.0, hi = (zone >= 4 ? 40.0 : zone == 3 ? 55.0 : 75.0);
    dd = dd < lo ? lo : (dd > hi ? hi : dd);
    Vec2 p = {g.x + u.x * dd, g.y + u.y * dd};
    // keep inside the robot box (this also keeps it out of the protrusion) and not deeper than the mouth line + margin
    double lx = f->min.x + f->depth + 12.0, hx = f->max.x - f->depth - 12.0, ly = f->min.y + 12.0, hy = f->max.y - 12.0;
    p.x = p.x < lx ? lx : (p.x > hx ? hx : p.x); p.y = p.y < ly ? ly : (p.y > hy ? hy : p.y);
    return p;
}

static double attack_quota(void) { static double q = -1; if (q < 0) { const char *e = getenv("ROBO_ATTACK_QUOTA"); q = e && atof(e) > 0 ? atof(e) : ATTACK_QUOTA_S; } return q; }   // env ROBO_ATTACK_QUOTA=<s>
Role role_step(RoleState *s, const RoleIn *in, Vec2 *block_target) {
    const Field *f = &in->f;
    int zr = zone_raw(f, in->ball);
    if (!s->inited) { s->inited = 1; s->zone = zr; s->role = ROLE_SEARCH; s->role_since = in->now; s->zone_since = in->now; s->last_attack_t = in->now; }
    // zone hysteresis: move only when the normalised distance is ZONE_HYST past the boundary
    double t = norm_dist_from_own(f, in->ball);
    static const double bound[4] = {ZONE_S4_MAX, ZONE_S3_MAX, ZONE_S2_MAX, ZONE_S1_MAX};   // boundary between zone 4|3, 3|2, 2|1, 1|0
    int z = s->zone;
    if (z > 0 && t > bound[4 - z] + ZONE_HYST) z--;                  // ball moved away from our goal
    else if (z < 4 && t < bound[3 - z] - ZONE_HYST) z++;             // toward our goal
    if (zr == z || abs(zr - z) >= 2) z = zr;                         // big jump (teleport/first frames): trust the raw zone
    if (z != s->zone) { s->zone = z; s->zone_since = in->now; }
    if (block_target) *block_target = block_point(f, in->ball, s->zone);

    Role want;
    if (!in->ball_valid && !in->ball_confident) want = ROLE_SEARCH;
    else {
        double t_opp = in->opp_valid ? fmax(0.0, hypot(in->opp.x - in->ball.x, in->opp.y - in->ball.y) - OPP_RADIUS_CM - BALL_RADIUS_CM) / fmax(in->opp_speed, 1.0) : 1e9;
        int first = in->t_us < t_opp;                       // we get there first
        int clearly_first = in->t_us + 0.5 < t_opp;
        switch (s->zone) {
        case 0: want = ROLE_ATTACK; break;                  // S0: no need to think about defence, just attack
        case 1: want = (first || !in->opp_valid) ? ROLE_ATTACK : ROLE_CONTEST; break;                      // attack but be careful
        case 2: want = first ? ROLE_ATTACK : ROLE_BLOCK; break;                                            // ball on our side: defensive mechanisms
        case 3: want = clearly_first ? ROLE_CLEAR : ROLE_BLOCK; break;                                     // lock down between ball and goal
        default: want = clearly_first ? ROLE_CLEAR : ROLE_BLOCK; break;                                    // S4: hold the line in front of the goal
        }
        // MUST ATTACK: never play purely passively. Safe = ball not in our danger zones.
        if (want != ROLE_ATTACK && s->zone <= 2 && in->now - s->last_attack_t > attack_quota()) want = first ? ROLE_ATTACK : ROLE_CONTEST;
    }
    // minimum dwell (a role can always be left for SEARCH-in/out or a defensive emergency)
    int emergency = (want == ROLE_BLOCK || want == ROLE_CLEAR) && s->zone >= 3;
    if (want != s->role && in->now - s->role_since < ROLE_MIN_DWELL_S && !emergency && want != ROLE_SEARCH && s->role != ROLE_SEARCH) want = s->role;
    if (want != s->role) { s->role = want; s->role_since = in->now; }
    if (s->role == ROLE_ATTACK) s->last_attack_t = in->now;
    return s->role;
}
