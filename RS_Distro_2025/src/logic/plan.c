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

static double wrap_pi(double a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
static double bank_en(void) { static double e = -1; if (e < 0) { const char *x = getenv("ROBO_BANK_EN"); e = x && atof(x) > 0 ? atof(x) : BANK_E_NORMAL; } return e; }
static double bank_et(void) { static double e = -1; if (e < 0) { const char *x = getenv("ROBO_BANK_ET"); e = x && atof(x) > 0 ? atof(x) : BANK_E_TANGENT; } return e; }
// geometry: the ball leaves at tan(out) = (e_n / e_t) * tan(in); env ROBO_BANK_E=1 is the perfect mirror
static double bank_e(void) { static double e = -1; if (e < 0) { const char *x = getenv("ROBO_BANK_E"); e = x && atof(x) > 0 ? atof(x) : bank_en() / bank_et(); } return e; }
// ratio (speed after the wall / speed before)^2 for a ball whose NORMAL fraction of the speed is vn
static double bank_speed_ratio2(double vn) { double en = bank_en(), et = bank_et(); if (getenv("ROBO_BANK_E")) { en = bank_e(); et = 1.0; } return et * et * (1.0 - vn * vn) + en * en * vn * vn; }   // wall restitution used for bank geometry/range (env ROBO_BANK_E=1: perfect mirror)
static double sigm(double x) { return 1.0 / (1.0 + exp(-x)); }
static double len2(Vec2 a, Vec2 b) { return hypot(a.x - b.x, a.y - b.y); }
// Ball rolling with the MEASURED drag dv/dt = -(c0 + c1 v) (run D): v after rolling d cm from speed v (0 = stopped on the way), and the total rolling range. The old range formula v^2/(2 c0) left out c1
// and was ~25% too long at 50 cm/s (123 cm vs the true 98 cm), so shots the ball could not finish were judged fine. dv/dx = -(c0 + c1 v)/v, integrated in 1 cm steps.
static double roll_speed_after(double v, double d) {
    for (; d > 0 && v > 0; d -= 1.0) { double dx = d < 1.0 ? d : 1.0, v2 = v * v - 2.0 * (ROLL_C0_CMPS2 + ROLL_C1_PER_S * v) * dx; v = v2 > 4.0 ? sqrt(v2) : 0.0; }
    return v;
}
static double roll_range(double v) { double x = 0; for (; v > 2.0 && x < 600.0; x += 1.0) v = roll_speed_after(v, 1.0); return x; }

// closest point on segment a-b to p; returns parameter t in [0,1]
static double seg_t(Vec2 a, Vec2 b, Vec2 p) {
    Vec2 ab = {b.x - a.x, b.y - a.y}; double l2 = ab.x * ab.x + ab.y * ab.y;
    if (l2 < 1e-12) return 0;
    double t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / l2;
    return t < 0 ? 0 : (t > 1 ? 1 : t);
}
static double seg_dist(Vec2 a, Vec2 b, Vec2 p) {
    double t = seg_t(a, b, p); Vec2 q = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
    return len2(q, p);
}

PlanIn plan_defaults(const World *w) {
    PlanIn in; memset(&in, 0, sizeof in);
    in.f = field_from_world(w);
    in.self_pos = w->self.pos; in.self_heading = w->self.heading;
    in.ball_pos = w->ball.pos;
    in.opp_valid = w->opp.valid; in.opp_pos = w->opp.pos; in.opp_vel = w->opp.vel;
    in.opp_speed = PLAN_OPP_SPEED_CMPS; in.v_nom = PLAN_V_NOM_CMPS; in.w_nom = PLAN_W_NOM_RADPS; in.ball_launch = PLAN_BALL_LAUNCH_CMPS;
    return in;
}

// is the straight segment a->b free of the obstacles? A start point already inside an obstacle may only move AWAY from its centre.
static int seg_free(Vec2 a, Vec2 b, const PlanCircle *obs, int nobs) {
    for (int i = 0; i < nobs; i++) {
        double da = len2(a, obs[i].c);
        if (da < obs[i].r - 1e-6) {
            Vec2 d = {b.x - a.x, b.y - a.y}, ra = {a.x - obs[i].c.x, a.y - obs[i].c.y};
            if (d.x * ra.x + d.y * ra.y < 0) return 0;                    // heading deeper in
            if (seg_dist(a, b, obs[i].c) < da - 1e-6) return 0;            // closest approach not at the start
            continue;
        }
        if (seg_dist(a, b, obs[i].c) < obs[i].r - 1e-6) return 0;
    }
    return 1;
}

int plan_path(const Field *f, Vec2 from, Vec2 to, const PlanCircle *obs, int nobs, double wall_margin, Vec2 *wp, int max_wp, double *len) {
    Vec2 node[MAX_NODES]; int n = 0, ok[MAX_NODES];
    node[n++] = from; node[n++] = to;
    for (int i = 0; i < nobs && n + 8 <= MAX_NODES; i++)
        for (int k = 0; k < 8; k++) {
            double a = k * M_PI / 4 + 0.19, r = obs[i].r * 1.08 + 1.0;
            node[n++] = (Vec2){obs[i].c.x + r * cos(a), obs[i].c.y + r * sin(a)};
        }
    for (int i = 0; i < n; i++) ok[i] = (i < 2) || field_robot_ok(f, node[i], wall_margin);
    // the destination must itself be allowed (inside the robot box, outside every obstacle)
    if (!field_robot_ok(f, to, wall_margin)) return 0;
    for (int i = 0; i < nobs; i++) if (len2(to, obs[i].c) < obs[i].r - 1e-6) return 0;
    double dist[MAX_NODES]; int prev[MAX_NODES], done[MAX_NODES];
    for (int i = 0; i < n; i++) { dist[i] = INF; prev[i] = -1; done[i] = 0; }
    dist[0] = 0;
    for (int it = 0; it < n; it++) {
        int u = -1; for (int i = 0; i < n; i++) if (!done[i] && ok[i] && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0 || dist[u] >= INF) break;
        done[u] = 1; if (u == 1) break;
        for (int v = 0; v < n; v++) {
            if (done[v] || !ok[v] || v == u) continue;
            if (!seg_free(node[u], node[v], obs, nobs)) continue;
            double nd = dist[u] + len2(node[u], node[v]);
            if (nd < dist[v]) { dist[v] = nd; prev[v] = u; }
        }
    }
    if (dist[1] >= INF) return 0;
    Vec2 rev[MAX_NODES]; int m = 0;
    for (int v = 1; v != 0 && m < MAX_NODES; v = prev[v]) rev[m++] = node[v];
    if (m > max_wp) return 0;
    for (int i = 0; i < m; i++) wp[i] = rev[m - 1 - i];
    if (len) *len = dist[1];
    return m;
}

double plan_time(Vec2 pos, double heading, const Vec2 *wp, int nwp, double final_heading, double v, double w) {
    double t = 0, psi = heading;
    Vec2 p = pos;
    for (int i = 0; i < nwp; i++) {
        double d = len2(p, wp[i]); if (d < 1e-6) continue;
        double th = atan2(wp[i].y - p.y, wp[i].x - p.x);
        double tf = fabs(wrap_pi(th - psi)), tr = fabs(wrap_pi(th + M_PI - psi));
        double cf = tf / w + d / v, cr = (tr / w) * 1.0 + 1.2 * d / v;   // reverse legs are slower and less trusted
        if (cf <= cr) { t += cf; psi = th; } else { t += cr; psi = wrap_pi(th + M_PI); }
        p = wp[i];
    }
    t += fabs(wrap_pi(final_heading - psi)) / w;
    return t;
}

typedef struct { Vec2 a, b; } Seg;
static int g_unstick = 0; static Vec2 g_line_off = {0, 0}, g_carry = {0, 0};   // set while the UNSTICK candidates are being scored (consider() copies it into the plan)

// probability the opponent reaches some point of the ball's polyline before the ball does
static double intercept_prob(const PlanIn *in, const Seg *segs, int ns, double *slack) {
    if (slack) *slack = -3.0;
    if (!in->opp_valid) return 0;
    double worst = -1e9, cum = 0;
    for (int i = 0; i < ns; i++) {
        double L = len2(segs[i].a, segs[i].b); int steps = (int)(L / 4.0) + 1;
        for (int k = 0; k <= steps; k++) {
            double s = L * k / steps, t = L > 1e-9 ? s / L : 0;
            Vec2 q = {segs[i].a.x + t * (segs[i].b.x - segs[i].a.x), segs[i].a.y + t * (segs[i].b.y - segs[i].a.y)};
            double tb = (cum + s) / in->ball_launch;
            double to = fmax(0.0, len2(in->opp_pos, q) - (OPP_RADIUS_CM + BALL_RADIUS_CM)) / fmax(in->opp_speed, 1.0);
            if (tb - to > worst) worst = tb - to;
        }
        cum += L;
    }
    if (slack) *slack = worst;
    return sigm(worst / 0.25);
}

static void consider(const PlanIn *in, PlanKind kind, int reverse, Vec2 u, Vec2 aim, Vec2 bounce, const Seg *segs, int ns,
                     double aim_off01, const PlanCircle *obs, int nobs, Plan *best, int *n_feas, const Vec2 *S_override) {
    static const double standoffs[2] = {PLAN_STANDOFF_CM, PLAN_STANDOFF_MIN_CM};
    for (int si = 0; si < (S_override ? 1 : 2); si++) {
        Vec2 S = S_override ? *S_override : (Vec2){in->ball_pos.x - u.x * standoffs[si], in->ball_pos.y - u.y * standoffs[si]};
        Vec2 wp[PLAN_MAX_WP]; double plen;
        int nwp = plan_path(&in->f, in->self_pos, S, obs, nobs, WALL_MARGIN_CM, wp, PLAN_MAX_WP, &plen);
        if (!nwp) continue;
        // the strike pose and the contact pose must be reachable inside the robot box (the safety filter in soccer.c holds the axle PLAN_STRIKE_WALL_MARGIN_CM off the walls during a strike):
        // a ball this close to a wall cannot be struck toward the wall from behind. Without this check the robot parked still at the wall band for the whole match (found in the closed-loop sim).
        if (kind != PLAN_WALL_PUSH && kind != PLAN_WALL_TRAP) {
            double dcon = reverse ? BOT_REAR_CM + BOT_PLATE_OVERHANG_CM + BALL_RADIUS_CM : 16.0;   // axle -> ball centre at contact; the robot is BEHIND the ball (opposite the push direction) for forward AND reverse strikes
            Vec2 Cc = {in->ball_pos.x - u.x * dcon, in->ball_pos.y - u.y * dcon};
            if (!field_robot_ok(&in->f, S, PLAN_STRIKE_WALL_MARGIN_CM + 0.5) || !field_robot_ok(&in->f, Cc, PLAN_STRIKE_WALL_MARGIN_CM + 0.5)) continue;
        }
        double fh = atan2(u.y, u.x) + (reverse ? M_PI : 0);
        double psi0 = atan2(in->self_heading.y, in->self_heading.x);
        double t_us = plan_time(in->self_pos, psi0, wp, nwp, fh, in->v_nom, in->w_nom);
        // Launch speed from the REAL run-up: the robot starts from rest at the strike pose and the comb meets the ball PLAN_COMB_REACH_CM earlier, so a short standoff means a slow ball
        // (log 2026-12-04: 30 cm standoff -> only ~18 cm of run-up -> ball left at 33 cm/s, not 45, and stopped 18 cm short of the goal).
        double run = fmax(0.0, len2(S, in->ball_pos) - PLAN_COMB_REACH_CM), vl = 0;
        { double vm = CTRL_V_STRIKE, x = 0, t = PLAN_CMD_DELAY_S; vl = 0;
          while (t < 3.0) { double v = vm * (1.0 - exp(-(t - PLAN_CMD_DELAY_S) / PLAN_ACCEL_TAU_S)); x = vm * ((t - PLAN_CMD_DELAY_S) - PLAN_ACCEL_TAU_S * (1.0 - exp(-(t - PLAN_CMD_DELAY_S) / PLAN_ACCEL_TAU_S))); if (x >= run) { vl = v; break; } t += 0.005; if (t >= 3.0) vl = vm; } }
        { static int sw = -1; if (sw < 0) { const char *e = getenv("ROBO_SWING"); sw = e ? (e[0] != '0') : CTRL_SWING; } if (sw && !reverse) { double fl = kind == PLAN_DIRECT ? SWING_LAUNCH_DIRECT_CMPS : (kind == PLAN_BANK ? SWING_LAUNCH_BANK_CMPS : 0.0); if (vl < fl) vl = fl; } }   // swinger shot: launches at ~50 cm/s from a standstill whatever the run-up
        if (vl < 8.0) vl = 8.0;
        PlanIn lin = *in; lin.ball_launch = vl;
        double slack; double p_int = intercept_prob(&lin, segs, ns, &slack);
        double clear = 1e9;
        if (in->opp_valid) {
            Vec2 p = in->self_pos;
            for (int i = 0; i < nwp; i++) { double d = seg_dist(p, wp[i], in->opp_pos) - (OPP_RADIUS_CM + BOT_RADIUS_CM); if (d < clear) clear = d; p = wp[i]; }
        }
        double risk = in->opp_valid ? fmax(0.0, 25.0 - clear) / 25.0 : 0.0;
        if (in->opp_valid && kind != PLAN_BANK) {
            // contact pose: where the robot axle is when the funnel touches the ball (~16 cm behind the ball centre). Too close to the opponent = a body-to-body
            // collision (head-to-side contact can be penalised): reject outright below the body-overlap distance, penalise when merely close.
            double dcon2 = reverse ? BOT_REAR_CM + BOT_PLATE_OVERHANG_CM + BALL_RADIUS_CM : 16.0;
            Vec2 C = {in->ball_pos.x - u.x * dcon2, in->ball_pos.y - u.y * dcon2};
            double dc = len2(C, in->opp_pos);
            if (dc < OPP_RADIUS_CM + BOT_RADIUS_CM - 2.0 && kind != PLAN_WALL_TRAP) continue;
            risk += fmax(0.0, (OPP_RADIUS_CM + BOT_RADIUS_CM + 12.0) - dc) / 14.0;
        }
        double t_opp_ball = in->opp_valid ? fmax(0.0, len2(in->opp_pos, in->ball_pos) - OPP_RADIUS_CM - BALL_RADIUS_CM) / fmax(in->opp_speed, 1.0) : 1e9;
        double p_lose = in->opp_valid ? sigm((t_us - t_opp_ball) / 0.5) : 0.0;
        // the interception term uses the unsaturated time margin (clamped) so the least-bad lane still wins when every lane could be intercepted
        double cost = t_us + 5.0 * fmax(-1.0, fmin(3.0, slack)) + 2.0 * risk + 2.0 * p_lose + (kind == PLAN_BANK ? 4.0 : 0.0) + (kind == PLAN_WALL_PUSH ? 3.0 : 0.0) + (reverse ? 1.5 : 0.0) + 0.6 * aim_off01;
        // Accuracy: the ball leaves with an angular scatter of ~PLAN_AIM_SIGMA_RAD (measured push runs: ~10 deg std), so the sideways spread at the goal grows with the shot length.
        // p_in = probability the ball crosses the mouth line between the posts; a miss costs about PLAN_MISS_COST_S (the ball goes back into play). Reverse strikes (no funnel) scatter more.
        if (kind != PLAN_WALL_PUSH && kind != PLAN_WALL_TRAP) {
            double Ltot = 0; for (int i = 0; i < ns; i++) Ltot += len2(segs[i].a, segs[i].b);
            double bank_extra_sig = 0;
            if (kind == PLAN_BANK && ns == 2) {   // the wall costs speed (normal component x e) and its restitution is only known to ~+-0.1: the second leg is "longer" for the range check and adds angular scatter
                double l1 = len2(segs[0].a, segs[0].b), l2 = len2(segs[1].a, segs[1].b), vn = l1 > 1e-6 ? fabs(segs[0].b.y - segs[0].a.y) / l1 : 0.0, vt2 = 1.0 - vn * vn;
                double fsp2 = bank_speed_ratio2(vn); (void)vt2; Ltot = l1 + l2 / fmax(fsp2, 0.05); bank_extra_sig = 0.08 * l2;
            }
            double sig = (reverse ? PLAN_AIM_SIGMA_REV_RAD : PLAN_AIM_SIGMA_RAD) * fmax(Ltot, 10.0) + 1.0 + bank_extra_sig;
            double hwe = in->f.goal_hw - BALL_RADIUS_CM - 1.0, off = aim.y - in->f.mid_y;
            double p_in = 0.5 * (erf((hwe - off) / (sig * 1.41421356)) - erf((-hwe - off) / (sig * 1.41421356)));
            cost += PLAN_MISS_COST_S * (1.0 - p_in);
            double short_cm;
            if (kind == PLAN_BANK && ns == 2) {   // roll leg 1, lose speed at the wall (normal component x e), roll leg 2: how far short of the goal line does the ball stop?
                double l1 = len2(segs[0].a, segs[0].b), l2 = len2(segs[1].a, segs[1].b), v1 = roll_speed_after(vl, l1);
                double vn = l1 > 1e-6 ? fabs(segs[0].b.y - segs[0].a.y) / l1 : 0.0;
                short_cm = v1 <= 0 ? (l1 - roll_range(vl)) + l2 + 8.0 : (l2 + 8.0) - roll_range(v1 * sqrt(bank_speed_ratio2(vn)));
            } else short_cm = Ltot + 8.0 - roll_range(vl);
            { static int old_ = -1; if (old_ < 0) old_ = getenv("ROBO_RANGE_OLD") != NULL; if (old_) short_cm = Ltot + 8.0 - vl * vl / (2.0 * ROLL_C0_CMPS2); }
            if (short_cm > 0) cost += PLAN_SHORT_COST_PER_CM * short_cm;
        }
#ifdef PLAN_DEBUG
        fprintf(stderr, "cand kind=%d rev=%d u=(%.2f,%.2f) aim=(%.1f,%.1f) t_us=%.2f slack=%.2f p_int=%.2f risk=%.2f p_lose=%.2f cost=%.2f\n", kind, reverse, u.x, u.y, aim.x, aim.y, t_us, slack, p_int, risk, p_lose, cost);
#endif
        (*n_feas)++;
        if (best->kind == PLAN_NONE || cost < best->cost) {
            best->kind = kind; best->reverse = reverse; best->unstick = g_unstick; best->line_off = g_unstick ? g_line_off : (Vec2){0, 0}; best->carry_dir = g_unstick ? g_carry : (Vec2){0, 0}; best->v_strike = g_unstick ? UNSTICK_V_CMPS : 0.0; best->strike_pos = S; best->push_dir = u; best->approach_heading = wrap_pi(fh);
            memcpy(best->wp, wp, sizeof(Vec2) * nwp); best->nwp = nwp;
            best->aim_point = aim; best->bounce_point = bounce; best->t_us = t_us; best->p_intercept = p_int; best->opp_early_s = slack; best->p_lose_ball = p_lose;
            best->min_opp_clear = clear; best->cost = cost; best->launch_v = vl;
        }
        { static int both = -1; if (both < 0) { const char *e = getenv("ROBO_STANDOFF_COST"); both = e ? (e[0] != '0') : 1; }
          if (!both) return; }   // env ROBO_STANDOFF_COST=0: the old rule - the first standoff that gives a path wins. Default: score BOTH standoffs (40 and 24 cm) and keep the cheaper: a short standoff saves the drive back and the run-up, a long one gives launch speed
    }
}

// where does a ball pushed from p with velocity dir*v0 come to rest (walls bounce it with UNSTICK_RESTITUTION, the goal mouths let it through)? *scored: 1 = it reached a goal (+1 their mouth, -1 ours)
static Vec2 ball_rest(const Field *f, Vec2 p, Vec2 dir, double v0, int *scored, int their_at_high_x) {
    Vec2 vel = {dir.x * v0, dir.y * v0}; const double dt = 0.02; *scored = 0;
    double lo_x = f->min.x + f->depth + BALL_RADIUS_CM, hi_x = f->max.x - f->depth - BALL_RADIUS_CM;
    for (int i = 0; i < 400; i++) {
        double sp = hypot(vel.x, vel.y); if (sp < 4.0) break;
        double ns = fmax(0.0, sp - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * sp) * dt); vel.x *= ns / sp; vel.y *= ns / sp;
        p.x += vel.x * dt; p.y += vel.y * dt;
        int in_mouth = fabs(p.y - f->mid_y) < f->goal_hw - 2.0;
        if (p.x < lo_x && !in_mouth) { p.x = lo_x; vel.x = -UNSTICK_RESTITUTION * vel.x; }
        if (p.x > hi_x && !in_mouth) { p.x = hi_x; vel.x = -UNSTICK_RESTITUTION * vel.x; }
        if (p.y < f->min.y + BALL_RADIUS_CM) { p.y = f->min.y + BALL_RADIUS_CM; vel.y = -UNSTICK_RESTITUTION * vel.y; }
        if (p.y > f->max.y - BALL_RADIUS_CM) { p.y = f->max.y - BALL_RADIUS_CM; vel.y = -UNSTICK_RESTITUTION * vel.y; }
        if (in_mouth && p.x < f->min.x + f->depth - 1.0) { *scored = their_at_high_x ? -1 : 1; break; }
        if (in_mouth && p.x > f->max.x - f->depth + 1.0) { *scored = their_at_high_x ? 1 : -1; break; }
    }
    return p;
}

// extra planner cost (s) of leaving the ball at rest point R: away from walls, not toward our goal, toward theirs; a goal is the best outcome
static double rest_cost(const Field *f, Vec2 R, int sc, Vec2 gm) {
    double extra = 0.02 * hypot(R.x - gm.x, R.y - gm.y);
    if (sc == 1) return extra - 6.0;
    if (sc == -1) return extra + 12.0;
    if (field_wall_dist(f, R) < 12.0) extra += 6.0;
    if (fabs(R.x - field_inner_x(f, 1)) < 40.0) extra += 2.0;
    return extra;
}

int plan_shot(const PlanIn *in, Plan *out) {
    memset(out, 0, sizeof *out);
    PlanCircle obs[2]; int nobs = 0;
    obs[nobs++] = (PlanCircle){in->ball_pos, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (in->opp_valid) {
        double sp = hypot(in->opp_vel.x, in->opp_vel.y); double k = sp > 1e-6 ? fmin(0.4, 0.4 * in->opp_speed / sp) : 0.0;   // 0.4 s look-ahead
        Vec2 pc = {in->opp_pos.x + in->opp_vel.x * k, in->opp_pos.y + in->opp_vel.y * k};
        obs[nobs++] = (PlanCircle){pc, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    }
    const Field *f = &in->f;
    double xin = field_inner_x(f, 0);
    double hw = f->goal_hw - BALL_RADIUS_CM - 2.0;
    static const double frac[7] = {-0.85, -0.55, -0.25, 0.0, 0.25, 0.55, 0.85};
    int nfeas = 0, ncand = 0;
    // bank test mode (lab): ROBO_FORCE_BANK=1 only considers bank shots; ROBO_BANK_WALL_Y=<y of the wall's surface, cm> puts the bounce line there instead of the field edge (a loose wall on the board);
    // ROBO_BANK_WALL_X=<centre x, cm> [ROBO_BANK_WALL_LEN=<cm, default 40>] only accepts bounce points that land on that wall.
    static int force_bank = -1; static double wall_y = -1e9, wall_x = -1e9, wall_len = 40.0;
    if (force_bank < 0) { const char *e = getenv("ROBO_FORCE_BANK"); force_bank = e && e[0] == '1'; const char *y = getenv("ROBO_BANK_WALL_Y"), *x = getenv("ROBO_BANK_WALL_X"), *l = getenv("ROBO_BANK_WALL_LEN"); if (y) wall_y = atof(y); if (x) wall_x = atof(x); if (l && atof(l) > 1) wall_len = atof(l); }
    // ---- wall trap: ball on a N/S wall, or on an E/W wall between the corner and the goal ----
    {
        double dn = in->ball_pos.y - f->min.y, ds = f->max.y - in->ball_pos.y;
        if (!force_bank && fmin(dn, ds) < WALL_TRAP_BAND_CM && in->ball_pos.x > f->min.x + f->depth && in->ball_pos.x < f->max.x - f->depth) {
            Vec2 n = {0, dn < ds ? 1.0 : -1.0}, u = {0, -n.y};
            Vec2 R = {in->ball_pos.x, in->ball_pos.y + n.y * 20.0}; Seg sg = {in->ball_pos, R};
            ncand++; consider(in, PLAN_WALL_TRAP, 0, u, R, R, &sg, 1, 0.0, obs, nobs, out, &nfeas, NULL);
            if (out->kind == PLAN_WALL_TRAP) { out->n_cand = ncand; out->n_feasible = nfeas; return 1; }
        }
        double dw = in->ball_pos.x - (f->min.x + f->depth), de = (f->max.x - f->depth) - in->ball_pos.x, qy = (in->ball_pos.y - f->min.y) / (f->max.y - f->min.y);
        int ew_zone = (qy >= WALL_TRAP_EW_CORNER_FRAC && qy <= WALL_TRAP_EW_GOAL_FRAC) || (qy >= 1.0 - WALL_TRAP_EW_GOAL_FRAC && qy <= 1.0 - WALL_TRAP_EW_CORNER_FRAC);
        if (!force_bank && fmin(dw, de) < WALL_TRAP_BAND_CM && ew_zone) {
            Vec2 n = {dw < de ? 1.0 : -1.0, 0}, u = {-n.x, 0};
            Vec2 R = {in->ball_pos.x + n.x * 20.0, in->ball_pos.y}; Seg sg = {in->ball_pos, R};
            ncand++; consider(in, PLAN_WALL_TRAP, 0, u, R, R, &sg, 1, 0.0, obs, nobs, out, &nfeas, NULL);
            if (out->kind == PLAN_WALL_TRAP) { out->n_cand = ncand; out->n_feasible = nfeas; return 1; }
        }
        // Corner case
        if (!force_bank && fmin(dw, de) < WALL_TRAP_BAND_CM && (qy < WALL_TRAP_EW_CORNER_FRAC || qy > 1.0 - WALL_TRAP_EW_CORNER_FRAC)) {
            int low = dw < de; double hb = 0.5 * BOT_FULL_WIDTH_CM + WALL_TRAP_CORNER_PAD_CM; Vec2 n, off, S;
            if (low == f->own_at_low_x) {
                double yc = fmin(fmax(in->ball_pos.y, f->min.y + hb), f->max.y - hb);
                n = (Vec2){low ? 1.0 : -1.0, 0}; off = (Vec2){0, yc - in->ball_pos.y}; S = (Vec2){in->ball_pos.x + n.x * PLAN_STANDOFF_MIN_CM, yc};
            } else {
                double xc = fmin(fmax(in->ball_pos.x, f->min.x + f->depth + hb), f->max.x - f->depth - hb);
                n = (Vec2){0, qy < 0.5 ? 1.0 : -1.0}; off = (Vec2){xc - in->ball_pos.x, 0}; S = (Vec2){xc, in->ball_pos.y + n.y * PLAN_STANDOFF_MIN_CM};
            }
            Vec2 u = {-n.x, -n.y}, R = {in->ball_pos.x + n.x * 20.0, in->ball_pos.y + n.y * 20.0}; Seg sg = {in->ball_pos, R};
            ncand++; consider(in, PLAN_WALL_TRAP, 0, u, R, R, &sg, 1, 0.0, obs, nobs, out, &nfeas, &S);
            if (out->kind == PLAN_WALL_TRAP) { out->line_off = off; out->trap_corner = 1; out->n_cand = ncand; out->n_feasible = nfeas; return 1; }
        }
    }
    // ---- direct shots, forward and reverse strikes ----
    for (int k = 0; k < 7 && !force_bank; k++) {
        Vec2 aim = {xin, f->mid_y + frac[k] * hw};
        Vec2 d = {aim.x - in->ball_pos.x, aim.y - in->ball_pos.y}; double L = hypot(d.x, d.y);
        if (L < 1.0) continue;
        Vec2 u = {d.x / L, d.y / L};
        Seg s = {in->ball_pos, aim};
        for (int rv = 0; rv < 2; rv++) { ncand++; consider(in, rv ? PLAN_REVERSE_DIRECT : PLAN_DIRECT, rv, u, aim, aim, &s, 1, fabs(frac[k]), obs, nobs, out, &nfeas, NULL); }
    }
    // ---- bank shots off the two side walls (last resort: extra cost) ----
    static const double bfrac[3] = {-0.5, 0.0, 0.5};
    double yw[2] = {f->min.y + BALL_RADIUS_CM, f->max.y - BALL_RADIUS_CM};
    if (wall_y > -1e8) { double side = in->ball_pos.y >= wall_y ? 1.0 : -1.0; yw[0] = wall_y + side * BALL_RADIUS_CM; yw[1] = yw[0]; }   // loose wall: reflect about its surface, on the ball's side
    for (int w = 0; w < (wall_y > -1e8 ? 1 : 2); w++)
        for (int k = 0; k < 3; k++) {
            Vec2 aim = {xin, f->mid_y + bfrac[k] * hw};
            // Rebound geometry. A perfect mirror (equal angles) is only right for restitution 1. The wall removes part of the NORMAL speed (measured e = 0.55-0.6, run D) and keeps the tangential speed, so
            // the ball leaves FLATTER than it arrived: with a = ball-to-wall and b = wall-to-aim distances (across the field) and D the length along the wall, the bounce point is at
            // D * a / (a + b/e) from the ball (e = 1 gives the mirror), and the speed after the bounce is sqrt(vt^2 + e^2 vn^2). env ROBO_BANK_E=1 restores the mirror for A/B.
            double ebank = bank_e();
            double a_ = fabs(yw[w] - in->ball_pos.y), b_ = fabs(yw[w] - aim.y); if (a_ < 1e-6) continue;
            double D_ = aim.x - in->ball_pos.x, frac = a_ / (a_ + b_ / ebank), t = frac;
            if (t < 0.12 || t > 0.88) continue;
            Vec2 bounce = {in->ball_pos.x + D_ * frac, yw[w]};
            Vec2 d = {bounce.x - in->ball_pos.x, bounce.y - in->ball_pos.y};
            if (!field_ball_in_play(f, bounce, 0.0) && !(bounce.x >= f->min.x + f->depth && bounce.x <= f->max.x - f->depth)) continue;
            if (wall_x > -1e8 && fabs(bounce.x - wall_x) > 0.5 * wall_len - 3.0) continue;   // the bounce must land on the loose wall (3 cm margin for its ends)
            double L = hypot(d.x, d.y); Vec2 u = {d.x / L, d.y / L};
            Seg s[2] = {{in->ball_pos, bounce}, {bounce, aim}};
            ncand++; consider(in, PLAN_BANK, 0, u, aim, bounce, s, 2, fabs(bfrac[k]), obs, nobs, out, &nfeas, NULL);
        }
    // ---- UNSTICK: the ball is pinned against a wall / in a corner (outside the goal mouth). The robot cannot get behind it (21.6 cm wide, the wall is in the way), so push it at a glancing angle
    // from the field side and let the wall bounce it back out: every direction whose contact pose (axle 16 cm behind the ball) and strike pose fit in the robot box is a candidate; the ball's
    // rest point after the bounce is predicted and scored (away from walls, not into our goal, toward theirs; a goal is best). ----
    /*
    {
        double bwd = field_wall_dist(f, in->ball_pos); int in_strip = fabs(in->ball_pos.y - f->mid_y) < f->goal_hw + 4.0 && (in->ball_pos.x < f->min.x + f->depth + 14.0 || in->ball_pos.x > f->max.x - f->depth - 14.0);
        static int un_on = -1; if (un_on < 0) { const char *e = getenv("ROBO_UNSTICK"); un_on = e ? (e[0] != '0') : 1; }   // env ROBO_UNSTICK=0 switches the wall-unstick candidates off (A/B on the robot)
        if (un_on && !force_bank && bwd < UNSTICK_BAND_CM && !in_strip) {
            int their_hi = !f->own_at_low_x; Vec2 gm = field_goal_mouth_centre(f, 0);
            g_unstick = 1;
            {   // SCOOP: drive along the wall (either way) with the centre line UNSTICK_CENTRE_CM from it; the ball, 3.5-8 cm from the wall, is on the wall-side prong of the funnel, which turns it toward the
                // middle of the funnel as the robot advances: the ball ends up in front of the comb, ~12 cm from the wall, moving with us. The nearest wall gives the normal.
                double dwall[4] = {in->ball_pos.y - f->min.y, f->max.y - in->ball_pos.y, in->ball_pos.x - (f->min.x + f->depth), (f->max.x - f->depth) - in->ball_pos.x};
                Vec2 nin[4] = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}}; int wi = 0; for (int q = 1; q < 4; q++) if (dwall[q] < dwall[wi]) wi = q;
                double lat = fmax(0.0, UNSTICK_CENTRE_CM - dwall[wi]); Vec2 off = {nin[wi].x * lat, nin[wi].y * lat}; Vec2 tan1 = {-nin[wi].y, nin[wi].x};
                for (int sg2 = 0; sg2 < 2; sg2++) {
                    Vec2 u = {tan1.x * (sg2 ? -1 : 1), tan1.y * (sg2 ? -1 : 1)};
                    Vec2 C = {in->ball_pos.x + off.x - u.x * 16.0, in->ball_pos.y + off.y - u.y * 16.0};
                    if (!field_robot_ok(&in->f, C, 10.9)) continue;
                    Vec2 R = {in->ball_pos.x + off.x + u.x * 30.0, in->ball_pos.y + off.y + u.y * 30.0};   // where the ball ends up (in front of us, off the wall)
                    double extra = 0.02 * hypot(R.x - gm.x, R.y - gm.y) - (u.x * (gm.x - in->ball_pos.x) + u.y * (gm.y - in->ball_pos.y) > 0 ? 1.0 : 0.0);
                    static const double Ls[3] = {34.0, 28.0, 24.0};
                    for (int si = 0; si < 3; si++) {
                        Vec2 S = {in->ball_pos.x + off.x - u.x * Ls[si], in->ball_pos.y + off.y - u.y * Ls[si]};
                        if (!field_robot_ok(&in->f, S, 10.9)) continue;
                        Seg sg = {in->ball_pos, R}; ncand++; g_line_off = off;
                        { double b2 = UNSTICK_CARRY_DEG * M_PI / 180.0; g_carry = (Vec2){u.x * cos(b2) + nin[wi].x * sin(b2), u.y * cos(b2) + nin[wi].y * sin(b2)}; }
                        consider(in, PLAN_WALL_PUSH, 0, u, R, R, &sg, 1, extra / 0.6 - 3.0 / 0.6 + 0.0, obs, nobs, out, &nfeas, &S);   // -3 s cancels the generic WALL_PUSH surcharge: the scoop is the preferred unstick
                        break;
                    }
                }
                g_line_off = (Vec2){0, 0}; g_carry = (Vec2){0, 0};
            }
            for (int k = 0; k < 24; k++) {
                double ang = k * M_PI / 12; Vec2 u = {cos(ang), sin(ang)};
                Vec2 C = {in->ball_pos.x - u.x * 16.0, in->ball_pos.y - u.y * 16.0};
                if (!field_robot_ok(&in->f, C, UNSTICK_CONTACT_MARGIN_CM)) continue;
                int sc; Vec2 R = ball_rest(f, in->ball_pos, u, UNSTICK_V_CMPS, &sc, their_hi);
                double extra = rest_cost(f, R, sc, gm) + 2.0;   // angled bounce: the fallback when no scoop fits (ball near a corner)
                static const double Ls[3] = {34.0, 28.0, 24.0};
                for (int si = 0; si < 3; si++) {
                    Vec2 S = {in->ball_pos.x - u.x * Ls[si], in->ball_pos.y - u.y * Ls[si]};
                    if (!field_robot_ok(&in->f, S, 10.5)) continue;
                    Seg sg = {in->ball_pos, R}; ncand++;
                    consider(in, PLAN_WALL_PUSH, 0, u, R, R, &sg, 1, extra / 0.6, obs, nobs, out, &nfeas, &S);
                    break;
                }
            }
            g_unstick = 0;
        }
    }
    */
    // ---- FREE_BALL: ball hugging a wall, or nothing else feasible (e.g. the opponent camps beside the ball): push it along one of 8 directions, striking from
    // the side where we do not have to touch the opponent. Prefers directions toward their goal / away from ours and from the opponent. ----
    double bw = field_wall_dist(f, in->ball_pos);
    if (bw < 16.0 || nfeas == 0) {
        Vec2 gm = field_goal_mouth_centre(f, 0), own = field_goal_mouth_centre(f, 1);
        for (int k = 0; k < 8; k++) {
            Vec2 u0 = {cos(k * M_PI / 4), sin(k * M_PI / 4)};
            for (int si = 0; si < 2; si++) {
                double dd = si ? PLAN_STANDOFF_MIN_CM : PLAN_STANDOFF_CM;
                Vec2 S = {in->ball_pos.x - u0.x * dd, in->ball_pos.y - u0.y * dd};
                // pull the strike pose into the robot box (an offset toward the field side); the real push direction is then S -> ball
                double lx = f->min.x + f->depth + WALL_MARGIN_CM, hx = f->max.x - f->depth - WALL_MARGIN_CM, ly = f->min.y + WALL_MARGIN_CM, hy = f->max.y - WALL_MARGIN_CM;
                S.x = S.x < lx ? lx : (S.x > hx ? hx : S.x); S.y = S.y < ly ? ly : (S.y > hy ? hy : S.y);
                Vec2 d = {in->ball_pos.x - S.x, in->ball_pos.y - S.y}; double L = hypot(d.x, d.y);
                if (L < PLAN_STANDOFF_MIN_CM - 1e-6 || L > dd + 8.0) continue;
                Vec2 u = {d.x / L, d.y / L};
                if (u.x * u0.x + u.y * u0.y < 0.9) continue;                      // must still push roughly along the chosen direction (<~25 deg off)
                Vec2 ahead = {in->ball_pos.x + u.x * 18.0, in->ball_pos.y + u.y * 18.0};
                if (!field_ball_in_play(f, ahead, 0.0)) continue;                 // room for the ball to move
                Vec2 target = {in->ball_pos.x + u.x * 40.0, in->ball_pos.y + u.y * 40.0};
                if (in->opp_valid && seg_dist(in->ball_pos, target, in->opp_pos) < OPP_RADIUS_CM + BALL_RADIUS_CM + 8.0) continue;   // never push the ball into the opponent
                Seg sg = {in->ball_pos, target};
                double toward = u.x * (gm.x - in->ball_pos.x) + u.y * (gm.y - in->ball_pos.y);
                double to_own = u.x * (own.x - in->ball_pos.x) + u.y * (own.y - in->ball_pos.y);
                double aoff = (toward > 0 ? 0.0 : 1.0) + (to_own > 0 ? 1.5 : 0.0);
                { int sc2; Vec2 R2 = ball_rest(f, in->ball_pos, u, 35.0, &sc2, !f->own_at_low_x); aoff += rest_cost(f, R2, sc2, gm) / 0.6 * 0.6; }   // where does the pushed ball end up? (not pinned again in a corner)
                ncand++;
                consider(in, PLAN_WALL_PUSH, 0, u, target, target, &sg, 1, aoff, obs, nobs, out, &nfeas, &S);
                break;
            }
        }
    }
    out->n_cand = ncand; out->n_feasible = nfeas;
    return out->kind != PLAN_NONE;
}
