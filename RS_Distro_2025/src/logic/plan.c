#include "plan.h"
#include "config.h"
#include "vec2.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define WALL_MARGIN_CM 12.0
#define MAX_NODES 40
#define INF 1e18

static double wrap_pi(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

// ---- wall restitution for bank shots (env overrides, read once) ----

// Normal restitution. env ROBO_BANK_EN overrides.
static double bank_restitution_normal(void) {
    static double e = -1;
    if (e < 0) {
        const char *env = getenv("ROBO_BANK_EN");
        e = env && atof(env) > 0 ? atof(env) : BANK_E_NORMAL;
    }
    return e;
}

// Tangential restitution. env ROBO_BANK_ET overrides.
static double bank_restitution_tangent(void) {
    static double e = -1;
    if (e < 0) {
        const char *env = getenv("ROBO_BANK_ET");
        e = env && atof(env) > 0 ? atof(env) : BANK_E_TANGENT;
    }
    return e;
}

// Geometry: the ball leaves at tan(out) = (e_n / e_t) * tan(in); env ROBO_BANK_E=1 is the perfect mirror
static double bank_e(void) {
    static double e = -1;
    if (e < 0) {
        const char *env = getenv("ROBO_BANK_E");
        e = env && atof(env) > 0 ? atof(env) : bank_restitution_normal() / bank_restitution_tangent();
    }
    return e;
}

// (Speed after the wall / speed before)^2 for a ball whose NORMAL fraction of the speed is vn.
// (env ROBO_BANK_E=1: perfect mirror)
static double bank_speed_ratio2(double vn) {
    double e_normal = bank_restitution_normal(), e_tangent = bank_restitution_tangent();
    if (getenv("ROBO_BANK_E")) {
        e_normal = bank_e();
        e_tangent = 1.0;
    }
    return e_tangent * e_tangent * (1.0 - vn * vn) + e_normal * e_normal * vn * vn;
}

// Half width of the part of the goal that COUNTS (the innermost slot), never wider than the physical mouth. env ROBO_GOAL_SCORE_CM=<full width> (40 = the old "whole mouth" assumption)
static double score_half_width(const Field *f) {
    static double width = -1;
    if (width < 0) {
        const char *env = getenv("ROBO_GOAL_SCORE_CM");
        width = env && atof(env) > 1.0 ? atof(env) : GOAL_SCORE_WIDTH_CM;
    }
    return fmin(f->goal_half_width, 0.5 * width);
}
static double sigmoid(double x) { return 1.0 / (1.0 + exp(-x)); }
static double dist(Vec2 a, Vec2 b) { return hypot(a.x - b.x, a.y - b.y); }

// Ball rolling with the MEASURED drag dv/dt = -(c0 + c1 v) (run D): speed after rolling d cm from
// speed v (0 = stopped on the way), and the total rolling range. The old range formula v^2/(2 c0)
// left out c1 and was ~25% too long at 50 cm/s (123 cm vs the true 98 cm), so shots the ball could
// not finish were judged fine. dv/dx = -(c0 + c1 v)/v, integrated in 1 cm steps.
static double roll_speed_after(double v, double d) {
    for (; d > 0 && v > 0; d -= 1.0) {
        double step = d < 1.0 ? d : 1.0;
        double v_sq = v * v - 2.0 * (ROLL_C0_CMPS2 + ROLL_C1_PER_S * v) * step;
        v = v_sq > 4.0 ? sqrt(v_sq) : 0.0;
    }
    return v;
}

static double roll_range(double v) {
    double x = 0;
    for (; v > 2.0 && x < 600.0; x += 1.0) v = roll_speed_after(v, 1.0);
    return x;
}

// Closest point on segment a-b to p; returns the parameter t in [0,1]
static double seg_t(Vec2 a, Vec2 b, Vec2 p) {
    Vec2 ab = {b.x - a.x, b.y - a.y};
    double len_sq = ab.x * ab.x + ab.y * ab.y;
    if (len_sq < 1e-12) return 0;
    double t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / len_sq;
    return t < 0 ? 0 : (t > 1 ? 1 : t);
}

static double seg_dist(Vec2 a, Vec2 b, Vec2 p) {
    double t = seg_t(a, b, p);
    Vec2 closest = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
    return dist(closest, p);
}

PlanIn plan_defaults(const World *w) {
    PlanIn in;
    memset(&in, 0, sizeof in);
    in.f = field_from_world(w);
    in.self_pos = w->self.pos;
    in.self_heading = w->self.heading;
    in.ball_pos = w->ball.pos;
    in.opp_valid = w->opp.valid;
    in.opp_pos = w->opp.pos;
    in.opp_vel = w->opp.vel;
    in.opp_speed = PLAN_OPP_SPEED_CMPS;
    in.v_nom = PLAN_V_NOM_CMPS;
    in.w_nom = PLAN_W_NOM_RADPS;
    in.ball_launch = PLAN_BALL_LAUNCH_CMPS;
    return in;
}

// Is the straight segment a->b free of the obstacles? A start point already inside an obstacle may only move AWAY from its centre.
static int seg_free(Vec2 a, Vec2 b, const PlanCircle *obs, int nobs) {
    for (int i = 0; i < nobs; i++) {
        double start_dist = dist(a, obs[i].c);
        if (start_dist < obs[i].r - 1e-6) {
            Vec2 dir = {b.x - a.x, b.y - a.y}, from_centre = {a.x - obs[i].c.x, a.y - obs[i].c.y};
            if (dir.x * from_centre.x + dir.y * from_centre.y < 0) return 0;   // heading deeper in
            if (seg_dist(a, b, obs[i].c) < start_dist - 1e-6) return 0;        // closest approach not at the start
            continue;
        }
        if (seg_dist(a, b, obs[i].c) < obs[i].r - 1e-6) return 0;
    }
    return 1;
}

// Dijkstra over a visibility graph: start, goal, and 8 points around each obstacle circle.
int plan_path(const Field *f, Vec2 from, Vec2 to, const PlanCircle *obs, int nobs, double wall_margin,
              Vec2 *wp, int max_wp, double *len) {
    Vec2 node[MAX_NODES];
    int n = 0, usable[MAX_NODES];
    node[n++] = from;   // node 0
    node[n++] = to;     // node 1
    for (int i = 0; i < nobs && n + 8 <= MAX_NODES; i++) {
        for (int k = 0; k < 8; k++) {
            double angle = k * M_PI / 4 + 0.19, r = obs[i].r * 1.08 + 1.0;
            node[n++] = (Vec2){obs[i].c.x + r * cos(angle), obs[i].c.y + r * sin(angle)};
        }
    }
    for (int i = 0; i < n; i++) usable[i] = (i < 2) || field_robot_ok(f, node[i], wall_margin);

    // The destination must itself be allowed (inside the robot box, outside every obstacle)
    if (!field_robot_ok(f, to, wall_margin)) return 0;
    for (int i = 0; i < nobs; i++) {
        if (dist(to, obs[i].c) < obs[i].r - 1e-6) return 0;
    }

    double best[MAX_NODES];
    int prev[MAX_NODES], done[MAX_NODES];
    for (int i = 0; i < n; i++) {
        best[i] = INF;
        prev[i] = -1;
        done[i] = 0;
    }
    best[0] = 0;
    for (int iter = 0; iter < n; iter++) {
        int u = -1;
        for (int i = 0; i < n; i++) {
            if (!done[i] && usable[i] && (u < 0 || best[i] < best[u])) u = i;
        }
        if (u < 0 || best[u] >= INF) break;
        done[u] = 1;
        if (u == 1) break;
        for (int v = 0; v < n; v++) {
            if (done[v] || !usable[v] || v == u) continue;
            if (!seg_free(node[u], node[v], obs, nobs)) continue;
            double candidate = best[u] + dist(node[u], node[v]);
            if (candidate < best[v]) {
                best[v] = candidate;
                prev[v] = u;
            }
        }
    }
    if (best[1] >= INF) return 0;

    // Walk back from the goal, then reverse
    Vec2 reversed[MAX_NODES];
    int m = 0;
    for (int v = 1; v != 0 && m < MAX_NODES; v = prev[v]) reversed[m++] = node[v];
    if (m > max_wp) return 0;
    for (int i = 0; i < m; i++) wp[i] = reversed[m - 1 - i];
    if (len) *len = best[1];
    return m;
}

double plan_time(Vec2 pos, double heading, const Vec2 *wp, int nwp, double final_heading, double v, double w) {
    double t = 0, psi = heading;
    Vec2 p = pos;
    for (int i = 0; i < nwp; i++) {
        double leg = dist(p, wp[i]);
        if (leg < 1e-6) continue;
        double bearing = atan2(wp[i].y - p.y, wp[i].x - p.x);
        double turn_fwd = fabs(wrap_pi(bearing - psi)), turn_rev = fabs(wrap_pi(bearing + M_PI - psi));
        // Reverse legs are slower and less trusted
        double cost_fwd = turn_fwd / w + leg / v, cost_rev = (turn_rev / w) * 1.0 + 1.2 * leg / v;
        if (cost_fwd <= cost_rev) {
            t += cost_fwd;
            psi = bearing;
        } else {
            t += cost_rev;
            psi = wrap_pi(bearing + M_PI);
        }
        p = wp[i];
    }
    t += fabs(wrap_pi(final_heading - psi)) / w;
    return t;
}

typedef struct { Vec2 a, b; } Seg;

// Set while the UNSTICK candidates are being scored (consider() copies them into the plan)
static int g_unstick = 0;
static Vec2 g_line_off = {0, 0}, g_carry = {0, 0};

// Probability the opponent reaches some point of the ball's polyline before the ball does.
// *slack = the worst (ball time - opponent time) along the path.
static double intercept_prob(const PlanIn *in, const Seg *segs, int n_segs, double *slack) {
    if (slack) *slack = -3.0;
    if (!in->opp_valid) return 0;
    double worst = -1e9, travelled = 0;
    for (int i = 0; i < n_segs; i++) {
        double seg_len = dist(segs[i].a, segs[i].b);
        int steps = (int)(seg_len / 4.0) + 1;
        for (int k = 0; k <= steps; k++) {
            double s = seg_len * k / steps, t = seg_len > 1e-9 ? s / seg_len : 0;
            Vec2 q = {segs[i].a.x + t * (segs[i].b.x - segs[i].a.x), segs[i].a.y + t * (segs[i].b.y - segs[i].a.y)};
            double ball_t = (travelled + s) / in->ball_launch;
            double opp_t = fmax(0.0, dist(in->opp_pos, q) - (OPP_RADIUS_CM + BALL_RADIUS_CM)) / fmax(in->opp_speed, 1.0);
            if (ball_t - opp_t > worst) worst = ball_t - opp_t;
        }
        travelled += seg_len;
    }
    if (slack) *slack = worst;
    return sigmoid(worst / 0.25);
}

// Score one candidate shot (direction u, ball path `segs`) and keep it in *best if it is the cheapest so far.
// Tries both standoffs unless the strike pose is given in S_override.
static void consider(const PlanIn *in, PlanKind kind, int reverse, Vec2 u, Vec2 aim, Vec2 bounce, const Seg *segs, int n_segs,
                     double aim_off01, const PlanCircle *obs, int nobs, Plan *best, int *n_feas, const Vec2 *S_override) {
    static const double standoffs[2] = {PLAN_STANDOFF_CM, PLAN_STANDOFF_MIN_CM};
    for (int si = 0; si < (S_override ? 1 : 2); si++) {
        Vec2 strike = S_override ? *S_override
                                 : (Vec2){in->ball_pos.x - u.x * standoffs[si], in->ball_pos.y - u.y * standoffs[si]};
        Vec2 wp[PLAN_MAX_WP];
        double path_len;
        int nwp = plan_path(&in->f, in->self_pos, strike, obs, nobs, WALL_MARGIN_CM, wp, PLAN_MAX_WP, &path_len);
        if (!nwp) continue;

        // The strike pose and the contact pose must be reachable inside the robot box (the safety filter
        // in soccer.c holds the axle PLAN_STRIKE_WALL_MARGIN_CM off the walls during a strike): a ball
        // this close to a wall cannot be struck toward the wall from behind. Without this check the robot
        // parked still at the wall band for the whole match (found in the closed-loop sim).
        if (kind != PLAN_WALL_PUSH && kind != PLAN_WALL_TRAP) {
            // Axle -> ball centre at contact; the robot is BEHIND the ball (opposite the push direction) for forward AND reverse strikes
            double contact_dist = reverse ? BOT_REAR_CM + BOT_PLATE_OVERHANG_CM + BALL_RADIUS_CM : 16.0;
            Vec2 contact = {in->ball_pos.x - u.x * contact_dist, in->ball_pos.y - u.y * contact_dist};
            if (!field_robot_ok(&in->f, strike, PLAN_STRIKE_WALL_MARGIN_CM + 0.5)
                || !field_robot_ok(&in->f, contact, PLAN_STRIKE_WALL_MARGIN_CM + 0.5))
                continue;
        }

        double final_heading = atan2(u.y, u.x) + (reverse ? M_PI : 0);
        double psi0 = atan2(in->self_heading.y, in->self_heading.x);
        double t_us = plan_time(in->self_pos, psi0, wp, nwp, final_heading, in->v_nom, in->w_nom);

        // Launch speed from the REAL run-up: the robot starts from rest at the strike pose and the comb
        // meets the ball PLAN_COMB_REACH_CM earlier, so a short standoff means a slow ball (log
        // 2026-12-04: 30 cm standoff -> only ~18 cm of run-up -> ball left at 33 cm/s, not 45, and
        // stopped 18 cm short of the goal).
        double run_up = fmax(0.0, dist(strike, in->ball_pos) - PLAN_COMB_REACH_CM), launch_v = 0;
        {
            // Speed reached after `run_up` cm of first-order acceleration (after the command delay)
            double v_max = CTRL_V_STRIKE, x = 0, t = PLAN_CMD_DELAY_S;
            launch_v = 0;
            while (t < 3.0) {
                double v = v_max * (1.0 - exp(-(t - PLAN_CMD_DELAY_S) / PLAN_ACCEL_TAU_S));
                x = v_max * ((t - PLAN_CMD_DELAY_S) - PLAN_ACCEL_TAU_S * (1.0 - exp(-(t - PLAN_CMD_DELAY_S) / PLAN_ACCEL_TAU_S)));
                if (x >= run_up) {
                    launch_v = v;
                    break;
                }
                t += 0.005;
                if (t >= 3.0) launch_v = v_max;
            }
        }
        {
            // Swinger shot: launches at ~50 cm/s from a standstill whatever the run-up
            static int swing_on = -1;
            if (swing_on < 0) {
                const char *env = getenv("ROBO_SWING");
                swing_on = env ? (env[0] != '0') : CTRL_SWING;
            }
            if (swing_on && !reverse) {
                double swing_launch = kind == PLAN_DIRECT ? SWING_LAUNCH_DIRECT_CMPS : (kind == PLAN_BANK ? SWING_LAUNCH_BANK_CMPS : 0.0);
                if (launch_v < swing_launch) launch_v = swing_launch;
            }
        }
        if (launch_v < 8.0) launch_v = 8.0;

        PlanIn launch_in = *in;
        launch_in.ball_launch = launch_v;
        double slack;
        double p_int = intercept_prob(&launch_in, segs, n_segs, &slack);

        // Clearance of our path to the opponent
        double clearance = 1e9;
        if (in->opp_valid) {
            Vec2 p = in->self_pos;
            for (int i = 0; i < nwp; i++) {
                double d = seg_dist(p, wp[i], in->opp_pos) - (OPP_RADIUS_CM + BOT_RADIUS_CM);
                if (d < clearance) clearance = d;
                p = wp[i];
            }
        }
        double risk = in->opp_valid ? fmax(0.0, 25.0 - clearance) / 25.0 : 0.0;

        if (in->opp_valid && kind != PLAN_BANK) {
            // Contact pose: where the robot axle is when the funnel touches the ball (~16 cm behind the
            // ball centre). Too close to the opponent = a body-to-body collision (head-to-side contact can
            // be penalised): reject outright below the body-overlap distance, penalise when merely close.
            double contact_dist = reverse ? BOT_REAR_CM + BOT_PLATE_OVERHANG_CM + BALL_RADIUS_CM : 16.0;
            Vec2 contact = {in->ball_pos.x - u.x * contact_dist, in->ball_pos.y - u.y * contact_dist};
            double contact_to_opp = dist(contact, in->opp_pos);
            if (contact_to_opp < OPP_RADIUS_CM + BOT_RADIUS_CM - 2.0 && kind != PLAN_WALL_TRAP) continue;
            risk += fmax(0.0, (OPP_RADIUS_CM + BOT_RADIUS_CM + 12.0) - contact_to_opp) / 14.0;
        }

        double t_opp_ball = in->opp_valid
            ? fmax(0.0, dist(in->opp_pos, in->ball_pos) - OPP_RADIUS_CM - BALL_RADIUS_CM) / fmax(in->opp_speed, 1.0)
            : 1e9;
        double p_lose = in->opp_valid ? sigmoid((t_us - t_opp_ball) / 0.5) : 0.0;

        // The interception term uses the unsaturated time margin (clamped) so the least-bad lane still wins when every lane could be intercepted
        double cost = t_us
                    + 5.0 * fmax(-1.0, fmin(3.0, slack))
                    + 2.0 * risk
                    + 2.0 * p_lose
                    + (kind == PLAN_BANK ? 4.0 : 0.0)
                    + (kind == PLAN_WALL_PUSH ? 3.0 : 0.0)
                    + (reverse ? 1.5 : 0.0)
                    + 0.6 * aim_off01;

        // Accuracy: the ball leaves with an angular scatter of ~PLAN_AIM_SIGMA_RAD (measured push runs:
        // ~10 deg std), so the sideways spread at the goal grows with the shot length. p_in = probability
        // the ball crosses the mouth line between the posts; a miss costs about PLAN_MISS_COST_S (the
        // ball goes back into play). Reverse strikes (no funnel) scatter more.
        if (kind != PLAN_WALL_PUSH && kind != PLAN_WALL_TRAP) {
            double total_len = 0;
            for (int i = 0; i < n_segs; i++) total_len += dist(segs[i].a, segs[i].b);
            double bank_extra_sigma = 0;
            if (kind == PLAN_BANK && n_segs == 2) {
                // The wall costs speed (normal component x e) and its restitution is only known to ~+-0.1:
                // the second leg is "longer" for the range check and adds angular scatter
                double len1 = dist(segs[0].a, segs[0].b), len2 = dist(segs[1].a, segs[1].b);
                double vn = len1 > 1e-6 ? fabs(segs[0].b.y - segs[0].a.y) / len1 : 0.0;
                double vt_sq = 1.0 - vn * vn;
                double speed_ratio_sq = bank_speed_ratio2(vn);
                (void)vt_sq;
                total_len = len1 + len2 / fmax(speed_ratio_sq, 0.05);
                bank_extra_sigma = 0.08 * len2;
            }
            double sigma = (reverse ? PLAN_AIM_SIGMA_REV_RAD : PLAN_AIM_SIGMA_RAD) * fmax(total_len, 10.0) + 1.0 + bank_extra_sigma;
            double half_width_eff = fmax(score_half_width(&in->f) - BALL_RADIUS_CM - 1.0, 1.0), aim_offset = aim.y - in->f.mid_y;
            double p_in = 0.5 * (erf((half_width_eff - aim_offset) / (sigma * 1.41421356))
                               - erf((-half_width_eff - aim_offset) / (sigma * 1.41421356)));
            cost += PLAN_MISS_COST_S * (1.0 - p_in);

            // How far short of the goal line does the ball stop?
            double short_cm;
            if (kind == PLAN_BANK && n_segs == 2) {
                // Roll leg 1, lose speed at the wall (normal component x e), roll leg 2
                double len1 = dist(segs[0].a, segs[0].b), len2 = dist(segs[1].a, segs[1].b);
                double v_at_wall = roll_speed_after(launch_v, len1);
                double vn = len1 > 1e-6 ? fabs(segs[0].b.y - segs[0].a.y) / len1 : 0.0;
                short_cm = v_at_wall <= 0 ? (len1 - roll_range(launch_v)) + len2 + 8.0
                                          : (len2 + 8.0) - roll_range(v_at_wall * sqrt(bank_speed_ratio2(vn)));
            } else {
                short_cm = total_len + 8.0 - roll_range(launch_v);
            }
            {
                // env ROBO_RANGE_OLD: the old drag-free range formula
                static int old_range = -1;
                if (old_range < 0) old_range = getenv("ROBO_RANGE_OLD") != NULL;
                if (old_range) short_cm = total_len + 8.0 - launch_v * launch_v / (2.0 * ROLL_C0_CMPS2);
            }
            if (short_cm > 0) cost += PLAN_SHORT_COST_PER_CM * short_cm;
        }

#ifdef PLAN_DEBUG
        fprintf(stderr, "cand kind=%d rev=%d u=(%.2f,%.2f) aim=(%.1f,%.1f) t_us=%.2f slack=%.2f p_int=%.2f risk=%.2f p_lose=%.2f cost=%.2f\n",
                kind, reverse, u.x, u.y, aim.x, aim.y, t_us, slack, p_int, risk, p_lose, cost);
#endif

        (*n_feas)++;
        if (best->kind == PLAN_NONE || cost < best->cost) {
            best->kind = kind;
            best->reverse = reverse;
            best->unstick = g_unstick;
            best->line_off = g_unstick ? g_line_off : (Vec2){0, 0};
            best->carry_dir = g_unstick ? g_carry : (Vec2){0, 0};
            best->v_strike = g_unstick ? UNSTICK_V_CMPS : 0.0;
            best->strike_pos = strike;
            best->push_dir = u;
            best->approach_heading = wrap_pi(final_heading);
            memcpy(best->wp, wp, sizeof(Vec2) * nwp);
            best->nwp = nwp;
            best->aim_point = aim;
            best->bounce_point = bounce;
            best->t_us = t_us;
            best->p_intercept = p_int;
            best->opp_early_s = slack;
            best->p_lose_ball = p_lose;
            best->min_opp_clear = clearance;
            best->cost = cost;
            best->launch_v = launch_v;
        }

        {
            // env ROBO_STANDOFF_COST=0: the old rule - the first standoff that gives a path wins.
            // Default: score BOTH standoffs (40 and 24 cm) and keep the cheaper: a short standoff saves
            // the drive back and the run-up, a long one gives launch speed
            static int score_both = -1;
            if (score_both < 0) {
                const char *env = getenv("ROBO_STANDOFF_COST");
                score_both = env ? (env[0] != '0') : 1;
            }
            if (!score_both) return;
        }
    }
}

// Where does a ball pushed from p with velocity dir*v0 come to rest (walls bounce it with
// UNSTICK_RESTITUTION, the goal mouths let it through)?
// *scored: 1 = it reached their goal, -1 = ours, 0 = neither.
static Vec2 ball_rest(const Field *f, Vec2 p, Vec2 dir, double v0, int *scored, int their_at_high_x) {
    Vec2 vel = {dir.x * v0, dir.y * v0};
    const double dt = 0.02;
    *scored = 0;
    double min_x = f->min.x + f->depth + BALL_RADIUS_CM, max_x = f->max.x - f->depth - BALL_RADIUS_CM;
    for (int i = 0; i < 400; i++) {
        double speed = hypot(vel.x, vel.y);
        if (speed < 4.0) break;
        double new_speed = fmax(0.0, speed - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * speed) * dt);
        vel.x *= new_speed / speed;
        vel.y *= new_speed / speed;
        p.x += vel.x * dt;
        p.y += vel.y * dt;

        int in_mouth = fabs(p.y - f->mid_y) < f->goal_half_width - 2.0;
        if (p.x < min_x && !in_mouth) { p.x = min_x; vel.x = -UNSTICK_RESTITUTION * vel.x; }
        if (p.x > max_x && !in_mouth) { p.x = max_x; vel.x = -UNSTICK_RESTITUTION * vel.x; }
        if (p.y < f->min.y + BALL_RADIUS_CM) { p.y = f->min.y + BALL_RADIUS_CM; vel.y = -UNSTICK_RESTITUTION * vel.y; }
        if (p.y > f->max.y - BALL_RADIUS_CM) { p.y = f->max.y - BALL_RADIUS_CM; vel.y = -UNSTICK_RESTITUTION * vel.y; }
        if (in_mouth && p.x < f->min.x + f->depth - 1.0) {
            *scored = their_at_high_x ? -1 : 1;
            break;
        }
        if (in_mouth && p.x > f->max.x - f->depth + 1.0) {
            *scored = their_at_high_x ? 1 : -1;
            break;
        }
    }
    return p;
}

// Extra planner cost (s) of leaving the ball at rest point `rest`: away from walls, not toward our
// goal, toward theirs; a goal is the best outcome. `their_mouth` = their goal mouth centre.
static double rest_cost(const Field *f, Vec2 rest, int scored, Vec2 their_mouth) {
    double extra = 0.02 * hypot(rest.x - their_mouth.x, rest.y - their_mouth.y);
    if (scored == 1) return extra - 6.0;
    if (scored == -1) return extra + 12.0;
    if (field_wall_dist(f, rest) < 12.0) extra += 6.0;
    if (fabs(rest.x - field_inner_x(f, 1)) < 40.0) extra += 2.0;
    return extra;
}

int plan_shot(const PlanIn *in, Plan *out) {
    memset(out, 0, sizeof *out);

    // Obstacles: the ball, and the opponent 0.4 s ahead
    PlanCircle obs[2];
    int nobs = 0;
    obs[nobs++] = (PlanCircle){in->ball_pos, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (in->opp_valid) {
        double opp_speed = hypot(in->opp_vel.x, in->opp_vel.y);
        double look_ahead = opp_speed > 1e-6 ? fmin(0.4, 0.4 * in->opp_speed / opp_speed) : 0.0;
        Vec2 opp_centre = {in->opp_pos.x + in->opp_vel.x * look_ahead, in->opp_pos.y + in->opp_vel.y * look_ahead};
        obs[nobs++] = (PlanCircle){opp_centre, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    }

    const Field *f = &in->f;
    double their_wall_x = field_inner_x(f, 0);
    double aim_half_width = fmax(score_half_width(f) - BALL_RADIUS_CM - 2.0, 0.0);
    // Direct shots aim at the BACK of the protrusion (where the goal counts), not at the mouth line: from an angle the ball keeps drifting sideways over the last `depth` cm
    double their_back_x = their_wall_x + (their_wall_x < 0.5 * (f->min.x + f->max.x) ? -f->depth : f->depth);
    static const double aim_fractions[7] = {-0.85, -0.55, -0.25, 0.0, 0.25, 0.55, 0.85};
    int n_feasible = 0, n_cand = 0;

    // Bank test mode (lab): ROBO_FORCE_BANK=1 only considers bank shots; ROBO_BANK_WALL_Y=<y of the
    // wall's surface, cm> puts the bounce line there instead of the field edge (a loose wall on the
    // board); ROBO_BANK_WALL_X=<centre x, cm> [ROBO_BANK_WALL_LEN=<cm, default 40>] only accepts bounce
    // points that land on that wall.
    static int force_bank = -1;
    static double wall_y = -1e9, wall_x = -1e9, wall_len = 40.0;
    if (force_bank < 0) {
        const char *force_env = getenv("ROBO_FORCE_BANK");
        force_bank = force_env && force_env[0] == '1';
        const char *y_env = getenv("ROBO_BANK_WALL_Y"), *x_env = getenv("ROBO_BANK_WALL_X"), *len_env = getenv("ROBO_BANK_WALL_LEN");
        if (y_env) wall_y = atof(y_env);
        if (x_env) wall_x = atof(x_env);
        if (len_env && atof(len_env) > 1) wall_len = atof(len_env);
    }

    // ---- wall trap: ball on a N/S wall, or on an E/W wall between the corner and the goal ----
    {
        double dist_north = in->ball_pos.y - f->min.y, dist_south = f->max.y - in->ball_pos.y;
        {
            int their_low = !f->own_at_low_x;
            double dist_their = their_low ? in->ball_pos.x - (f->min.x + f->depth) : (f->max.x - f->depth) - in->ball_pos.x;
            double wall_len = (f->max.x - f->depth) - (f->min.x + f->depth), height = f->max.y - f->min.y, hb = 0.5 * BOT_FULL_WIDTH_CM + WALL_TRAP_CORNER_PAD_CM;
            double y_frac = (in->ball_pos.y - f->min.y) / height, their_x = field_inner_x(f, 0);
            Vec2 to_their = {their_low ? -1.0 : 1.0, 0};
            if (!force_bank && dist_their < WALL_TRAP_END_FRAC * wall_len && fmin(dist_north, dist_south) < WALL_TRAP_EW_CORNER_FRAC * height) {
                double ny = dist_north < dist_south ? 1.0 : -1.0, y_line = (ny > 0 ? f->min.y : f->max.y) + ny * hb;
                Vec2 S = {in->ball_pos.x - to_their.x * PLAN_STANDOFF_MIN_CM, y_line}, R = {their_x, in->ball_pos.y};
                Seg seg = {in->ball_pos, R};
                n_cand++;
                consider(in, PLAN_WALL_TRAP, 0, to_their, R, R, &seg, 1, 0.0, obs, nobs, out, &n_feasible, &S);
                if (out->kind == PLAN_WALL_TRAP) {
                    out->line_off = (Vec2){0, y_line - in->ball_pos.y};
                    out->trap_corner = 1;
                    out->trap_kind = TRAP_CORNER;
                    out->n_cand = n_cand;
                    out->n_feasible = n_feasible;
                    return 1;
                }
            }
            int scoop_zone = (y_frac >= WALL_TRAP_EW_CORNER_FRAC && y_frac <= WALL_TRAP_EW_GOAL_FRAC)
                          || (y_frac >= 1.0 - WALL_TRAP_EW_GOAL_FRAC && y_frac <= 1.0 - WALL_TRAP_EW_CORNER_FRAC);
            if (!force_bank && dist_their < WALL_TRAP_BAND_CM && scoop_zone) {
                double uy = in->ball_pos.y < f->mid_y ? 1.0 : -1.0, x_line = their_x - to_their.x * hb;
                double run = uy > 0 ? in->ball_pos.y - (f->min.y + hb) : (f->max.y - hb) - in->ball_pos.y;
                Vec2 a = {to_their.x * sin(WALL_TRAP_SCOOP_ENTRY_RAD), uy * cos(WALL_TRAP_SCOOP_ENTRY_RAD)};
                Vec2 catch_pt = {x_line, in->ball_pos.y - uy * WALL_TRAP_SCOOP_CATCH_CM};
                Vec2 S = {catch_pt.x - a.x * WALL_TRAP_SCOOP_LEAD_CM, catch_pt.y - a.y * WALL_TRAP_SCOOP_LEAD_CM};
                if (run >= WALL_TRAP_SCOOP_MIN_RUN_CM && field_robot_ok(f, S, WALL_TRAP_SCOOP_MARGIN_CM)) {
                    Vec2 u = {0, uy}, R = {in->ball_pos.x, f->mid_y};
                    Seg seg = {in->ball_pos, R};
                    n_cand++;
                    consider(in, PLAN_WALL_TRAP, 0, u, R, R, &seg, 1, 0.0, obs, nobs, out, &n_feasible, &S);
                    if (out->kind == PLAN_WALL_TRAP) {
                        out->approach_heading = atan2(a.y, a.x);
                        out->line_off = (Vec2){x_line - in->ball_pos.x, 0};
                        out->trap_nudge = 1;
                        out->trap_kind = TRAP_SCOOP;
                        out->n_cand = n_cand;
                        out->n_feasible = n_feasible;
                        return 1;
                    }
                }
            }
        }
        if (!force_bank && fmin(dist_north, dist_south) < WALL_TRAP_BAND_CM
            && in->ball_pos.x > f->min.x + f->depth && in->ball_pos.x < f->max.x - f->depth) {
            Vec2 inward = {0, dist_north < dist_south ? 1.0 : -1.0}, u = {0, -inward.y};
            Vec2 rest = {in->ball_pos.x, in->ball_pos.y + inward.y * 20.0};
            Seg seg = {in->ball_pos, rest};
            n_cand++;
            consider(in, PLAN_WALL_TRAP, 0, u, rest, rest, &seg, 1, 0.0, obs, nobs, out, &n_feasible, NULL);
            if (out->kind == PLAN_WALL_TRAP) {
                out->n_cand = n_cand;
                out->n_feasible = n_feasible;
                return 1;
            }
        }

        double dist_west = in->ball_pos.x - (f->min.x + f->depth), dist_east = (f->max.x - f->depth) - in->ball_pos.x;
        double y_frac = (in->ball_pos.y - f->min.y) / (f->max.y - f->min.y);
        int in_end_wall_zone = (y_frac >= WALL_TRAP_EW_CORNER_FRAC && y_frac <= WALL_TRAP_EW_GOAL_FRAC)
                            || (y_frac >= 1.0 - WALL_TRAP_EW_GOAL_FRAC && y_frac <= 1.0 - WALL_TRAP_EW_CORNER_FRAC);
        if (!force_bank && fmin(dist_west, dist_east) < WALL_TRAP_BAND_CM && in_end_wall_zone) {
            Vec2 inward = {dist_west < dist_east ? 1.0 : -1.0, 0}, u = {-inward.x, 0};
            Vec2 rest = {in->ball_pos.x + inward.x * 20.0, in->ball_pos.y};
            Seg seg = {in->ball_pos, rest};
            n_cand++;
            consider(in, PLAN_WALL_TRAP, 0, u, rest, rest, &seg, 1, 0.0, obs, nobs, out, &n_feasible, NULL);
            if (out->kind == PLAN_WALL_TRAP) {
                out->trap_nudge = (dist_west < dist_east) != f->own_at_low_x;
                out->trap_kind = TRAP_EW;
                out->n_cand = n_cand;
                out->n_feasible = n_feasible;
                return 1;
            }
        }
        // Corner case
        if (!force_bank && fmin(dist_west, dist_east) < WALL_TRAP_BAND_CM && (y_frac < WALL_TRAP_EW_CORNER_FRAC || y_frac > 1.0 - WALL_TRAP_EW_CORNER_FRAC)) {
            int low = dist_west < dist_east; double hb = 0.5 * BOT_FULL_WIDTH_CM + WALL_TRAP_CORNER_PAD_CM; Vec2 n, off, S;
            if (low == f->own_at_low_x) {
                double yc = fmin(fmax(in->ball_pos.y, f->min.y + hb), f->max.y - hb);
                n = (Vec2){low ? 1.0 : -1.0, 0}; off = (Vec2){0, yc - in->ball_pos.y}; S = (Vec2){in->ball_pos.x + n.x * PLAN_STANDOFF_MIN_CM, yc};
            } else {
                double xc = fmin(fmax(in->ball_pos.x, f->min.x + f->depth + hb), f->max.x - f->depth - hb);
                n = (Vec2){0, y_frac < 0.5 ? 1.0 : -1.0}; off = (Vec2){xc - in->ball_pos.x, 0}; S = (Vec2){xc, in->ball_pos.y + n.y * PLAN_STANDOFF_MIN_CM};
            }
            Vec2 u = {-n.x, -n.y}, R = {in->ball_pos.x + n.x * 20.0, in->ball_pos.y + n.y * 20.0}; Seg sg = {in->ball_pos, R};
            n_cand++; consider(in, PLAN_WALL_TRAP, 0, u, R, R, &sg, 1, 0.0, obs, nobs, out, &n_feasible, &S);
            if (out->kind == PLAN_WALL_TRAP) { out->line_off = off; out->trap_corner = 1; out->trap_kind = TRAP_EW; out->n_cand = n_cand; out->n_feasible = n_feasible; return 1; }
        }
    }

    // ---- direct shots, forward and reverse strikes ----
    for (int k = 0; k < 7 && !force_bank; k++) {
        Vec2 aim = {their_back_x, f->mid_y + aim_fractions[k] * aim_half_width};
        Vec2 to_aim = {aim.x - in->ball_pos.x, aim.y - in->ball_pos.y};
        double length = hypot(to_aim.x, to_aim.y);
        if (length < 1.0) continue;
        Vec2 u = {to_aim.x / length, to_aim.y / length};
        Seg seg = {in->ball_pos, aim};
        for (int rev = 0; rev < 2; rev++) {
            n_cand++;
            consider(in, rev ? PLAN_REVERSE_DIRECT : PLAN_DIRECT, rev, u, aim, aim, &seg, 1, fabs(aim_fractions[k]),
                     obs, nobs, out, &n_feasible, NULL);
        }
    }

    // ---- bank shots off the two side walls (last resort: extra cost) ----
    static const double bank_aim_fractions[3] = {-0.5, 0.0, 0.5};
    double bounce_y[2] = {f->min.y + BALL_RADIUS_CM, f->max.y - BALL_RADIUS_CM};
    if (wall_y > -1e8) {
        // Loose wall: reflect about its surface, on the ball's side
        double side = in->ball_pos.y >= wall_y ? 1.0 : -1.0;
        bounce_y[0] = wall_y + side * BALL_RADIUS_CM;
        bounce_y[1] = bounce_y[0];
    }
    // LAST RESORT only (user rule 2026-12-07; the wall absorbs most of the bounce): none when a direct shot exists, unless the opponent sits in its lane, and none close to their goal.
    // env ROBO_BANK_ALWAYS=1 = old behaviour (banks compete on cost).
    int banks_allowed = 1;
    if (!force_bank && !(getenv("ROBO_BANK_ALWAYS") && getenv("ROBO_BANK_ALWAYS")[0] != '0') && out->kind != PLAN_NONE) {
        int blocked = in->opp_valid && seg_dist(in->ball_pos, out->aim_point, in->opp_pos) < OPP_RADIUS_CM + BALL_RADIUS_CM + 2.0;
        if (!blocked || fabs(their_back_x - in->ball_pos.x) < BANK_MIN_DIST_CM) banks_allowed = 0;
    }
    for (int w = 0; banks_allowed && w < (wall_y > -1e8 ? 1 : 2); w++) {
        for (int k = 0; k < 3; k++) {
            Vec2 aim = {their_wall_x, f->mid_y + bank_aim_fractions[k] * aim_half_width};
            // Rebound geometry. A perfect mirror (equal angles) is only right for restitution 1. The wall
            // removes part of the NORMAL speed (measured e = 0.55-0.6, run D) and keeps the tangential
            // speed, so the ball leaves FLATTER than it arrived: with a = ball-to-wall and b = wall-to-aim
            // distances (across the field) and D the length along the wall, the bounce point is at
            // D * a / (a + b/e) from the ball (e = 1 gives the mirror), and the speed after the bounce is
            // sqrt(vt^2 + e^2 vn^2). env ROBO_BANK_E=1 restores the mirror for A/B.
            double e_bank = bank_e();
            double ball_to_wall = fabs(bounce_y[w] - in->ball_pos.y), wall_to_aim = fabs(bounce_y[w] - aim.y);
            if (ball_to_wall < 1e-6) continue;
            double along_wall = aim.x - in->ball_pos.x;
            double bounce_frac = ball_to_wall / (ball_to_wall + wall_to_aim / e_bank);
            if (bounce_frac < 0.12 || bounce_frac > 0.88) continue;

            Vec2 bounce = {in->ball_pos.x + along_wall * bounce_frac, bounce_y[w]};
            Vec2 to_bounce = {bounce.x - in->ball_pos.x, bounce.y - in->ball_pos.y};
            if (!field_ball_in_play(f, bounce, 0.0) && !(bounce.x >= f->min.x + f->depth && bounce.x <= f->max.x - f->depth)) continue;
            // The bounce must land on the loose wall (3 cm margin for its ends)
            if (wall_x > -1e8 && fabs(bounce.x - wall_x) > 0.5 * wall_len - 3.0) continue;

            double length = hypot(to_bounce.x, to_bounce.y);
            Vec2 u = {to_bounce.x / length, to_bounce.y / length};
            Seg segs[2] = {{in->ball_pos, bounce}, {bounce, aim}};
            n_cand++;
            consider(in, PLAN_BANK, 0, u, aim, bounce, segs, 2, fabs(bank_aim_fractions[k]), obs, nobs, out, &n_feasible, NULL);
        }
    }

    // ---- UNSTICK (currently disabled): the ball is pinned against a wall / in a corner (outside the
    // goal mouth). The robot cannot get behind it (21.6 cm wide, the wall is in the way), so push it at a
    // glancing angle from the field side and let the wall bounce it back out: every direction whose
    // contact pose (axle 16 cm behind the ball) and strike pose fit in the robot box is a candidate; the
    // ball's rest point after the bounce is predicted and scored (away from walls, not into our goal,
    // toward theirs; a goal is best). ----
    /*
    {
        double ball_wall_dist = field_wall_dist(f, in->ball_pos);
        int in_strip = fabs(in->ball_pos.y - f->mid_y) < f->goal_half_width + 4.0
                    && (in->ball_pos.x < f->min.x + f->depth + 14.0 || in->ball_pos.x > f->max.x - f->depth - 14.0);
        // env ROBO_UNSTICK=0 switches the wall-unstick candidates off (A/B on the robot)
        static int unstick_on = -1;
        if (unstick_on < 0) { const char *e = getenv("ROBO_UNSTICK"); unstick_on = e ? (e[0] != '0') : 1; }
        if (unstick_on && !force_bank && ball_wall_dist < UNSTICK_BAND_CM && !in_strip) {
            int their_hi = !f->own_at_low_x;
            Vec2 their_mouth = field_goal_mouth_centre(f, 0);
            g_unstick = 1;
            {
                // SCOOP: drive along the wall (either way) with the centre line UNSTICK_CENTRE_CM from it;
                // the ball, 3.5-8 cm from the wall, is on the wall-side prong of the funnel, which turns it
                // toward the middle of the funnel as the robot advances: the ball ends up in front of the
                // comb, ~12 cm from the wall, moving with us. The nearest wall gives the normal.
                double wall_dists[4] = {in->ball_pos.y - f->min.y, f->max.y - in->ball_pos.y,
                                        in->ball_pos.x - (f->min.x + f->depth), (f->max.x - f->depth) - in->ball_pos.x};
                Vec2 inward_normals[4] = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}};
                int nearest = 0;
                for (int q = 1; q < 4; q++) if (wall_dists[q] < wall_dists[nearest]) nearest = q;
                double lateral = fmax(0.0, UNSTICK_CENTRE_CM - wall_dists[nearest]);
                Vec2 off = {inward_normals[nearest].x * lateral, inward_normals[nearest].y * lateral};
                Vec2 tangent = {-inward_normals[nearest].y, inward_normals[nearest].x};
                for (int dir_sign = 0; dir_sign < 2; dir_sign++) {
                    Vec2 u = {tangent.x * (dir_sign ? -1 : 1), tangent.y * (dir_sign ? -1 : 1)};
                    Vec2 contact = {in->ball_pos.x + off.x - u.x * 16.0, in->ball_pos.y + off.y - u.y * 16.0};
                    if (!field_robot_ok(&in->f, contact, 10.9)) continue;
                    // Where the ball ends up (in front of us, off the wall)
                    Vec2 rest = {in->ball_pos.x + off.x + u.x * 30.0, in->ball_pos.y + off.y + u.y * 30.0};
                    double extra = 0.02 * hypot(rest.x - their_mouth.x, rest.y - their_mouth.y)
                                 - (u.x * (their_mouth.x - in->ball_pos.x) + u.y * (their_mouth.y - in->ball_pos.y) > 0 ? 1.0 : 0.0);
                    static const double standoffs[3] = {34.0, 28.0, 24.0};
                    for (int si = 0; si < 3; si++) {
                        Vec2 strike = {in->ball_pos.x + off.x - u.x * standoffs[si], in->ball_pos.y + off.y - u.y * standoffs[si]};
                        if (!field_robot_ok(&in->f, strike, 10.9)) continue;
                        Seg seg = {in->ball_pos, rest};
                        n_cand++;
                        g_line_off = off;
                        {
                            double carry_angle = UNSTICK_CARRY_DEG * M_PI / 180.0;
                            g_carry = (Vec2){u.x * cos(carry_angle) + inward_normals[nearest].x * sin(carry_angle),
                                             u.y * cos(carry_angle) + inward_normals[nearest].y * sin(carry_angle)};
                        }
                        // -3 s cancels the generic WALL_PUSH surcharge: the scoop is the preferred unstick
                        consider(in, PLAN_WALL_PUSH, 0, u, rest, rest, &seg, 1, extra / 0.6 - 3.0 / 0.6 + 0.0, obs, nobs, out, &n_feasible, &strike);
                        break;
                    }
                }
                g_line_off = (Vec2){0, 0};
                g_carry = (Vec2){0, 0};
            }
            for (int k = 0; k < 24; k++) {
                double angle = k * M_PI / 12;
                Vec2 u = {cos(angle), sin(angle)};
                Vec2 contact = {in->ball_pos.x - u.x * 16.0, in->ball_pos.y - u.y * 16.0};
                if (!field_robot_ok(&in->f, contact, UNSTICK_CONTACT_MARGIN_CM)) continue;
                int scored;
                Vec2 rest = ball_rest(f, in->ball_pos, u, UNSTICK_V_CMPS, &scored, their_hi);
                double extra = rest_cost(f, rest, scored, their_mouth) + 2.0;   // angled bounce: the fallback when no scoop fits (ball near a corner)
                static const double standoffs[3] = {34.0, 28.0, 24.0};
                for (int si = 0; si < 3; si++) {
                    Vec2 strike = {in->ball_pos.x - u.x * standoffs[si], in->ball_pos.y - u.y * standoffs[si]};
                    if (!field_robot_ok(&in->f, strike, 10.5)) continue;
                    Seg seg = {in->ball_pos, rest};
                    n_cand++;
                    consider(in, PLAN_WALL_PUSH, 0, u, rest, rest, &seg, 1, extra / 0.6, obs, nobs, out, &n_feasible, &strike);
                    break;
                }
            }
            g_unstick = 0;
        }
    }
    */

    // ---- FREE_BALL: ball hugging a wall, or nothing else feasible (e.g. the opponent camps beside the
    // ball): push it along one of 8 directions, striking from the side where we do not have to touch the
    // opponent. Prefers directions toward their goal / away from ours and from the opponent. ----
    double ball_wall_dist = field_wall_dist(f, in->ball_pos);
    if (ball_wall_dist < 16.0 || n_feasible == 0) {
        Vec2 their_mouth = field_goal_mouth_centre(f, 0), own_mouth = field_goal_mouth_centre(f, 1);
        for (int k = 0; k < 8; k++) {
            Vec2 wanted_dir = {cos(k * M_PI / 4), sin(k * M_PI / 4)};
            for (int si = 0; si < 2; si++) {
                double standoff = si ? PLAN_STANDOFF_MIN_CM : PLAN_STANDOFF_CM;
                Vec2 strike = {in->ball_pos.x - wanted_dir.x * standoff, in->ball_pos.y - wanted_dir.y * standoff};

                // Pull the strike pose into the robot box (an offset toward the field side); the real push direction is then strike -> ball
                double min_x = f->min.x + f->depth + WALL_MARGIN_CM, max_x = f->max.x - f->depth - WALL_MARGIN_CM;
                double min_y = f->min.y + WALL_MARGIN_CM, max_y = f->max.y - WALL_MARGIN_CM;
                strike.x = strike.x < min_x ? min_x : (strike.x > max_x ? max_x : strike.x);
                strike.y = strike.y < min_y ? min_y : (strike.y > max_y ? max_y : strike.y);

                Vec2 to_ball = {in->ball_pos.x - strike.x, in->ball_pos.y - strike.y};
                double length = hypot(to_ball.x, to_ball.y);
                if (length < PLAN_STANDOFF_MIN_CM - 1e-6 || length > standoff + 8.0) continue;
                Vec2 u = {to_ball.x / length, to_ball.y / length};
                // Must still push roughly along the chosen direction (<~25 deg off)
                if (u.x * wanted_dir.x + u.y * wanted_dir.y < 0.9) continue;
                // Room for the ball to move
                Vec2 ahead = {in->ball_pos.x + u.x * 18.0, in->ball_pos.y + u.y * 18.0};
                if (!field_ball_in_play(f, ahead, 0.0)) continue;
                // Never push the ball into the opponent
                Vec2 target = {in->ball_pos.x + u.x * 40.0, in->ball_pos.y + u.y * 40.0};
                if (in->opp_valid && seg_dist(in->ball_pos, target, in->opp_pos) < OPP_RADIUS_CM + BALL_RADIUS_CM + 8.0) continue;

                Seg seg = {in->ball_pos, target};
                double toward_theirs = u.x * (their_mouth.x - in->ball_pos.x) + u.y * (their_mouth.y - in->ball_pos.y);
                double toward_ours = u.x * (own_mouth.x - in->ball_pos.x) + u.y * (own_mouth.y - in->ball_pos.y);
                double aim_penalty = (toward_theirs > 0 ? 0.0 : 1.0) + (toward_ours > 0 ? 1.5 : 0.0);
                {
                    // Where does the pushed ball end up? (not pinned again in a corner)
                    int scored;
                    Vec2 rest = ball_rest(f, in->ball_pos, u, 35.0, &scored, !f->own_at_low_x);
                    aim_penalty += rest_cost(f, rest, scored, their_mouth) / 0.6 * 0.6;
                }
                n_cand++;
                consider(in, PLAN_WALL_PUSH, 0, u, target, target, &seg, 1, aim_penalty, obs, nobs, out, &n_feasible, &strike);
                break;
            }
        }
    }

    out->n_cand = n_cand;
    out->n_feasible = n_feasible;
    return out->kind != PLAN_NONE;
}
