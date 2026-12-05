#include "mpc.h"
#include "config.h"
#include "vec2.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#ifndef MPC_DT
#define MPC_DT 0.1            // rollout step (s)
#endif
#define MPC_STEPS 60          // horizon = 6 s (the base policy drives everything after the first segment)
#define MPC_SEG1_STEPS 4      // candidate first command held for 0.4 s
#define INF_ 1e18

static double wrap(double a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
static double mp_clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static double hyp(double x, double y) { return sqrt(x * x + y * y); }

// ============================================================================ Dubins (forward only)
static double mod2pi(double a) { a = fmod(a, 2 * M_PI); if (a < 0) a += 2 * M_PI; return a; }
// returns the best word (0 LSL, 1 RSR, 2 LSR, 3 RSL) and its normalised segment lengths; the length is t+p+q (times r)
static double dubins_word(double x0, double y0, double th0, double x1, double y1, double th1, double r, int *word, double *seg) {
    double dx = x1 - x0, dy = y1 - y0, D = hyp(dx, dy), d = D / r, th = D > 1e-9 ? atan2(dy, dx) : 0.0;
    double al = mod2pi(th0 - th), be = mod2pi(th1 - th);
    double sa = sin(al), ca = cos(al), sb = sin(be), cb = cos(be), cab = cos(al - be), best = INF_;
    int bw = -1; double bs[3] = {0, 0, 0};
    for (int w = 0; w < 6; w++) {
        double p2, tmp, t, p, q;
        switch (w) {
        case 0: p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb); if (p2 < -1e-9) continue; p = sqrt(fmax(p2, 0.0)); if (p < 1e-6) { t = 0; q = mod2pi(be - al); break; } tmp = atan2(cb - ca, d + sa - sb); t = mod2pi(-al + tmp); q = mod2pi(be - tmp); break;
        case 1: p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa); if (p2 < -1e-9) continue; p = sqrt(fmax(p2, 0.0)); if (p < 1e-6) { t = 0; q = mod2pi(al - be); break; } tmp = atan2(ca - cb, d - sa + sb); t = mod2pi(al - tmp); q = mod2pi(-be + tmp); break;
        case 2: p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb); if (p2 < 0) continue; p = sqrt(p2); tmp = atan2(-ca - cb, d + sa + sb) - atan2(-2.0, p); t = mod2pi(-al + tmp); q = mod2pi(-be + tmp); break;
        case 4: { double t0 = (6.0 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8.0; if (fabs(t0) > 1) continue; double phi = atan2(ca - cb, d - sa + sb);
                  p = mod2pi(2 * M_PI - acos(t0)); t = mod2pi(al - phi + mod2pi(p / 2)); q = mod2pi(al - be - t + mod2pi(p)); break; }
        case 5: { double t0 = (6.0 - d * d + 2 * cab + 2 * d * (-sa + sb)) / 8.0; if (fabs(t0) > 1) continue; double phi = atan2(ca - cb, d + sa - sb);
                  p = mod2pi(2 * M_PI - acos(t0)); t = mod2pi(-al - phi + p / 2); q = mod2pi(mod2pi(be) - al - t + mod2pi(p)); break; }
        default: p2 = -2 + d * d + 2 * cab - 2 * d * (sa + sb); if (p2 < 0) continue; p = sqrt(p2); tmp = atan2(ca + cb, d - sa - sb) - atan2(2.0, p); t = mod2pi(al - tmp); q = mod2pi(be - tmp); break;
        }
        double L = t + p + q;
        if (L < best) { best = L; bw = w; bs[0] = t; bs[1] = p; bs[2] = q; }
    }
    if (word) *word = bw;
    if (seg) { seg[0] = bs[0]; seg[1] = bs[1]; seg[2] = bs[2]; }
    return best >= INF_ ? INF_ : best * r;
}
double mpc_dubins_len(double x0, double y0, double th0, double x1, double y1, double th1, double r) { return dubins_word(x0, y0, th0, x1, y1, th1, r, NULL, NULL); }

// point at path-distance `ahead` along the shortest Dubins path (clamped to the end); also returns the end pose reached by full integration (unit test) when end != NULL
int mpc_dubins_point(double x0, double y0, double th0, double x1, double y1, double th1, double r, double ahead, double *px, double *py, double *pth, double *total) {
    int word; double sg[3]; double L = dubins_word(x0, y0, th0, x1, y1, th1, r, &word, sg);
    if (word < 0 || L >= INF_) return 0;
    static const int kind[6][3] = {{1, 0, 1}, {-1, 0, -1}, {1, 0, -1}, {-1, 0, 1}, {-1, 1, -1}, {1, -1, 1}};   // +1 left turn, -1 right turn, 0 straight
    double x = x0, y = y0, th = th0, left = ahead < 0 ? 0 : ahead;
    for (int k = 0; k < 3; k++) {
        double len = sg[k] * r; int ty = kind[word][k];
        if (word < 4 && k == 1) ty = 0;                 // the middle segment of the CSC words is straight
        double use = fmin(len, left); left -= use;
        if (ty == 0) { x += use * cos(th); y += use * sin(th); }
        else { double phi = use / r; x += ty * r * (sin(th + ty * phi) - sin(th)); y -= ty * r * (cos(th + ty * phi) - cos(th)); th += ty * phi; }
        if (left <= 1e-12 && use < len) break;
        if (left <= 1e-12) { /* consumed exactly: later segments contribute nothing */ left = 0; }
    }
    if (px) *px = x; if (py) *py = y; if (pth) *pth = th; if (total) *total = L;
    return 1;
}

// ============================================================================ plant model
#define MODEL_H (1.0 / 60.0)
static double cmd_at(const MpcState *s, double tau, Motion *m) {   // the command that is taking effect at time tau (sent at tau - delay); zero before anything was sent
    double want = tau - PLAN_CMD_DELAY_S; int best = -1; double bt = -1e18;
    for (int i = 0; i < s->cn; i++) if (s->cmd_t[i] <= want + 1e-9 && s->cmd_t[i] > bt) { bt = s->cmd_t[i]; best = i; }
    if (best < 0) { m->v = 0; m->w = 0; return 0; }
    *m = s->cmd[best]; return bt;
}
static void model_advance(MpcState *s, double to) {
    if (!s->inited) return;
    double a = 1.0 - exp(-MODEL_H / MPC_TAU_S);
    for (double t = s->t_prev; t < to - 1e-9; t += MODEL_H) { Motion m; cmd_at(s, t + 0.5 * MODEL_H, &m); s->v += (m.v - s->v) * a; s->w += (m.w - s->w) * a; }
    if (to > s->t_prev) s->t_prev = to;
}
void mpc_reset(MpcState *s) { memset(s, 0, sizeof *s); }
void mpc_observe(MpcState *s, double now, Motion ex, Vec2 pos, double psi) {
    static Vec2 pp; static double pt = -1;   // NOTE: single-robot pose history for the measured-speed correction
    if (!s->inited || now - s->t_prev > 0.5) { mpc_reset(s); s->inited = 1; s->t_prev = now; pt = -1; }
    model_advance(s, now);
    if (pt > 0 && now - pt > 0.02 && now - pt < 0.2) {
        double dt = now - pt, vm = ((pos.x - pp.x) * cos(psi) + (pos.y - pp.y) * sin(psi)) / dt, wm = s->have_psi ? wrap(psi - s->psi_prev) / dt : s->w;
        s->v += MPC_MEAS_GAIN * (vm - s->v); s->w += MPC_MEAS_GAIN * (mp_clamp(wm, -6, 6) - s->w);
    }
    pp = pos; pt = now; s->psi_prev = psi; s->have_psi = 1;
    int i = s->ci; s->cmd_t[i] = now; s->cmd[i] = ex; s->ci = (i + 1) % MPC_RING; if (s->cn < MPC_RING) s->cn++;
}

// ============================================================================ scoring
// POLICY ROLLOUT: every candidate first command is held for MPC_SEG1_STEPS, then a BASE POLICY (waypoint pursuit + merge onto the shot line, no stopping) drives the rest of the simulated
// approach until the strike-ready state is reached (or the horizon ends). The cost of a candidate is the simulated time to ready plus penalties; the candidate "follow the base policy"
// gets a small bonus, so the controller behaves like the base policy except where a deviation is clearly better (clearance, speed, a moving opponent).
typedef struct {
    const Field *f; Vec2 ball, ball_v, u; double thu; Vec2 S; double Ls;
    int opp; Vec2 opp_p, opp_v; double ball_tmax;
    int ng; Vec2 g[PLAN_MAX_WP + 1]; double rest[PLAN_MAX_WP + 1];   // route waypoints (last = strike pose); polyline length from each waypoint to the end
} Ctx;
typedef struct { double v, w; } Cmd;

static double vmax_for_w(double w) { double d = 5.4 + fabs(w) / 0.08; double v = 0.628 * (100.0 - d - 10.5); return fmin(v, CTRL_V_STRIKE); }   // wheel-power budget: translate + |differential| <= 100

static int is_ready(const Ctx *c, Vec2 p, double psi, double v, double *lat, double *eh, double *s_al) {
    double rx = p.x - c->ball.x, ry = p.y - c->ball.y;
    double s = rx * c->u.x + ry * c->u.y, e = -rx * c->u.y + ry * c->u.x, h = wrap(psi - c->thu);
    if (lat) *lat = e; if (eh) *eh = h; if (s_al) *s_al = s;
    return fabs(e) <= MPC_READY_LAT_CM && fabs(h) <= MPC_READY_HEAD_RAD && s <= -fmax(c->Ls - MPC_READY_NEAR_CM, 24.0) && s >= -(c->Ls + MPC_READY_FAR_EXTRA_CM) && v >= MPC_READY_V_CMPS;
}

// the base policy: where to aim and how to steer (no phases: speed falls with the heading error, a big error turns on the spot only as a last resort)
static Cmd base_policy(const Ctx *c, Vec2 p, double psi, int *k) {
    while (*k < c->ng - 1 && hyp(c->g[*k].x - p.x, c->g[*k].y - p.y) < MPC_SWITCH_CM) (*k)++;
    Vec2 aim; double tot = 0;
    if (*k < c->ng - 1) aim = c->g[*k];
    else {   // last leg: follow the shortest curvature-bounded (Dubins) path to the strike pose, ending on the shot line pointing along it, with a carrot a little way ahead
        double px, py, pth;
        if (hyp(c->S.x - p.x, c->S.y - p.y) > 4.0 && mpc_dubins_point(p.x, p.y, psi, c->S.x, c->S.y, c->thu, MPC_DUBINS_R_CM, MPC_CARROT_CM, &px, &py, &pth, &tot)) aim = (Vec2){px, py};
        else aim = (Vec2){c->S.x + c->u.x * 20.0, c->S.y + c->u.y * 20.0};
        if (tot < MPC_CARROT_CM) aim = (Vec2){c->S.x + c->u.x * (MPC_CARROT_CM - tot), c->S.y + c->u.y * (MPC_CARROT_CM - tot)};   // path nearly over: carry on along the shot line
    }
    double e = wrap(atan2(aim.y - p.y, aim.x - p.x) - psi);
    Cmd m;
    if (fabs(e) > MPC_PIVOT_RAD) { m.v = 0; m.w = e > 0 ? 2.2 : -2.2; return m; }
    double cs = cos(e); m.v = fmin(CTRL_V_TRANSIT * cs * cs, vmax_for_w(2.2 * e)); if (m.v < 14.0) m.v = 14.0;
    m.w = fmax(-2.2, fmin(2.2, CTRL_K_HEAD * e));
    return m;
}

static int g_trace = 0;
static double rollout(const Ctx *c, double x, double y, double psi, double v, double w, Cmd c1, int seg1, double *t_ready_out, int *got_ready) {
    const double dt = MPC_DT, a = 1.0 - exp(-dt / MPC_TAU_S);
    double J = 0, t = 0; int k = 0; *got_ready = 0;
    const double rb = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0, ro = OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0;
    for (int n = 0; n < MPC_STEPS; n++) {
        Cmd cm = n < seg1 ? c1 : base_policy(c, (Vec2){x, y}, psi, &k);
        v += (cm.v - v) * a; w += (cm.w - w) * a;
        double pm = psi + 0.5 * w * dt; psi += w * dt;
        x += v * cos(pm) * dt; y += v * sin(pm) * dt; t += dt;
        Vec2 p = {x, y};
        if (g_trace && n % 4 == 0) fprintf(stderr, "       n=%2d k=%d pos=(%.0f,%.0f) psi=%.0f v=%.0f cmd(%.0f,%.1f) J=%.2f dBall=%.0f\n", n, k, x, y, psi * 57.3, v, cm.v, cm.w, J, hyp(x - c->ball.x, y - c->ball.y));
        double tb = fmin(t, c->ball_tmax), bf = c->ball_tmax > 0 ? tb - 0.5 * ROLL_C0_CMPS2 * tb * tb / fmax(hyp(c->ball_v.x, c->ball_v.y), 1e-9) : 0.0;
        double bx = c->ball.x + c->ball_v.x * bf, by = c->ball.y + c->ball_v.y * bf;
        double db = hyp(x - bx, y - by); if (db < rb) J += MPC_PEN_BALL * (rb - db) / 10.0 + (db < MPC_BALL_HARD_CM ? MPC_PEN_BALL_HARD : 0.0);
        if (c->opp) { double tt = fmin(t + PLAN_CMD_DELAY_S, 0.8); double ox = c->opp_p.x + c->opp_v.x * tt, oy = c->opp_p.y + c->opp_v.y * tt, d = hyp(x - ox, y - oy); if (d < ro) J += MPC_PEN_OPP * (ro - d) / 10.0 + (d < OPP_RADIUS_CM + 15.0 ? MPC_PEN_BALL_HARD : 0.0); }
        { double wd = field_wall_dist(c->f, p); if (wd < MPC_WALL_MARGIN_CM) J += MPC_PEN_WALL * (MPC_WALL_MARGIN_CM - wd) / 6.0; if (!field_robot_ok(c->f, p, 5.0)) J += MPC_PEN_BALL_HARD; }
        if (is_ready(c, p, psi, v, NULL, NULL, NULL)) { *got_ready = 1; *t_ready_out = t; return J + t; }
    }
    // not ready within the horizon: time so far + the route still to go at nominal speed + a penalty for not being there
    double d0 = hyp(c->g[k].x - x, c->g[k].y - y);
    return J + t + (d0 + c->rest[k]) / PLAN_V_NOM_CMPS + 1.0;
}

static int filter_blocks(const MpcIn *in, double ws, double v) {
    if (v <= 1.0 || ws > MPC_FILTER_BAND_CM + 0.5) return 0;
    Vec2 ah = {in->self.x + cos(in->psi) * v * 0.35, in->self.y + sin(in->psi) * v * 0.35};
    return field_wall_dist(&in->f, ah) < ws;
}

Motion mpc_step(MpcState *s, const MpcIn *in, double now, MpcOut *out) {
    Motion zero = {0, 0}; MpcOut o; memset(&o, 0, sizeof o); if (out) *out = o;
    Ctx c; memset(&c, 0, sizeof c);
    c.f = &in->f; c.ball = in->ball; c.u = in->push_dir; c.thu = atan2(c.u.y, c.u.x); c.S = in->strike_pos; c.Ls = hyp(c.S.x - c.ball.x, c.S.y - c.ball.y);
    { double bs = hyp(in->ball_vel.x, in->ball_vel.y); if (bs > 12.0) { c.ball_v = in->ball_vel; c.ball_tmax = bs / ROLL_C0_CMPS2; } }
    c.opp = in->opp_valid; c.opp_p = in->opp_pos; c.opp_v = in->opp_vel;
    { double sp = hyp(c.opp_v.x, c.opp_v.y); if (sp > 60.0) { c.opp_v.x *= 60.0 / sp; c.opp_v.y *= 60.0 / sp; } }
    // route: the visibility-graph path to the strike pose round the ball and the opponent (recomputed every frame, so a moving opponent re-routes it)
    { PlanCircle ob[2]; int no = 0;
      ob[no++] = (PlanCircle){in->ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
      if (in->opp_valid) ob[no++] = (PlanCircle){in->opp_pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
      Vec2 wp[PLAN_MAX_WP]; double len;
      int nw = plan_path(&in->f, in->self, in->strike_pos, ob, no, 12.0, wp, PLAN_MAX_WP, &len);
      if (nw <= 0) return zero;   // the strike pose is not routable (box / obstacle): the caller uses the legacy controller
      c.ng = nw; for (int i = 0; i < nw; i++) c.g[i] = wp[i];
      c.rest[nw - 1] = 0; for (int i = nw - 2; i >= 0; i--) c.rest[i] = c.rest[i + 1] + hyp(c.g[i + 1].x - c.g[i].x, c.g[i + 1].y - c.g[i].y);
      o.n_guide = nw; o.guide = c.g[0]; }
    o.ok = 1;
    // current modelled speed, then predict the pose one command-delay ahead (the commands already sent are still in flight)
    MpcState m = *s; model_advance(&m, now);
    o.ready = is_ready(&c, in->self, in->psi, m.v > 0 ? m.v : 0.0, &o.lat_cm, &o.head_rad, &o.along_cm);
    double x = in->self.x, y = in->self.y, psi = in->psi, v = m.v, w = m.w;
    { double a = 1.0 - exp(-MODEL_H / MPC_TAU_S);
      for (double t = now; t < now + PLAN_CMD_DELAY_S - 1e-9; t += MODEL_H) { Motion cm; cmd_at(&m, t + 0.5 * MODEL_H, &cm); v += (cm.v - v) * a; w += (cm.w - w) * a; psi += w * MODEL_H; x += v * cos(psi) * MODEL_H; y += v * sin(psi) * MODEL_H; } }
    // candidates: the base policy's own action, and a grid of arcs / spins / reverse
    static const double VS[] = {14.0, 24.0, 34.0, 44.0, 50.0}, WS[] = {-2.2, -1.2, -0.5, 0.0, 0.5, 1.2, 2.2};
    Cmd cand[64]; int nc = 0, k0 = 0;
    cand[nc++] = base_policy(&c, (Vec2){x, y}, psi, &k0);                      // index 0 = follow the base policy
    cand[nc++] = (Cmd){0.0, -2.2}; cand[nc++] = (Cmd){0.0, -1.5}; cand[nc++] = (Cmd){0.0, 1.5}; cand[nc++] = (Cmd){0.0, 2.2};
    for (unsigned i = 0; i < sizeof VS / sizeof *VS; i++) for (unsigned j = 0; j < sizeof WS / sizeof *WS; j++) { double vm = vmax_for_w(WS[j]); cand[nc++] = (Cmd){fmin(VS[i], vm), WS[j]}; }
    cand[nc++] = (Cmd){-28.0, -1.2}; cand[nc++] = (Cmd){-28.0, 0.0}; cand[nc++] = (Cmd){-28.0, 1.2};
    double best = INF_; Cmd bc = cand[0]; double tr;
    double ws = field_wall_dist(&in->f, in->self);
    const char *dbg_t = getenv("MPC_DBG_T"); int dbg = dbg_t && fabs(now - atof(dbg_t)) < 0.02;
    if (dbg) fprintf(stderr, "MPC t=%.2f self=(%.1f,%.1f) psi=%.0f model v=%.1f w=%.2f pred=(%.1f,%.1f,%.0f) ball=(%.1f,%.1f) S=(%.1f,%.1f) ng=%d g0=(%.1f,%.1f) ready=%d lat=%.1f head=%.2f along=%.1f\n", now, in->self.x, in->self.y, in->psi * 57.3, v, w, x, y, psi * 57.3, in->ball.x, in->ball.y, in->strike_pos.x, in->strike_pos.y, c.ng, c.g[0].x, c.g[0].y, o.ready, o.lat_cm, o.head_rad, o.along_cm);
    int base_only = getenv("MPC_BASEONLY") != NULL;
    for (int i = 0; i < nc; i++) {
        if (base_only && i > 0) break;
        if (filter_blocks(in, ws, cand[i].v)) continue;
        int got; double J = rollout(&c, x, y, psi, v, w, cand[i], MPC_SEG1_STEPS, &tr, &got);
        J += MPC_CHATTER_S * (fabs(cand[i].v - s->last.v) / 40.0 + fabs(cand[i].w - s->last.w) / 2.0);
        if (cand[i].w * s->last.w < 0 && fabs(cand[i].w) > 0.4 && fabs(s->last.w) > 0.4) J += MPC_FLIP_S;
        if (cand[i].v < 0) J += MPC_REV_S;
        if (i == 0) J -= MPC_POLICY_BONUS_S;
        if (dbg && i == 0) { g_trace = 1; double t2; int g2; rollout(&c, x, y, psi, v, w, cand[i], MPC_SEG1_STEPS, &t2, &g2); g_trace = 0; }
        if (dbg) fprintf(stderr, "   cand %2d (v=%5.1f w=%5.2f) J=%.2f%s\n", i, cand[i].v, cand[i].w, J, got ? " ready" : "");
        if (J < best) { best = J; bc = cand[i]; }
    }
    if (best >= INF_) { if (out) out->ok = 0; return zero; }
    s->last = (Motion){bc.v, bc.w}; o.cost = best; o.v_cmd = bc.v;
    if (out) *out = o;
    return (Motion){bc.v, bc.w};
}

// Pose the robot will have when a command sent NOW starts to act (now + command delay): the measured pose advanced through the commands already in flight, with the modelled speed / turn-rate lag.
// Steering from this pose instead of the measured one is what makes a P(D) law behave through the delay (the turn-rate term it contains is the derivative action).
void mpc_predict_pose(const MpcState *s, double now, Vec2 pos, double psi, Vec2 *pos_out, double *psi_out, double *w_out) {
    if (w_out) *w_out = 0;
    if (!s->inited) { *pos_out = pos; *psi_out = psi; return; }
    MpcState m = *s; model_advance(&m, now);
    double x = pos.x, y = pos.y, v = m.v, w = m.w, a = 1.0 - exp(-MODEL_H / MPC_TAU_S);
    for (double t = now; t < now + PLAN_CMD_DELAY_S - 1e-9; t += MODEL_H) { Motion cm; cmd_at(&m, t + 0.5 * MODEL_H, &cm); v += (cm.v - v) * a; w += (cm.w - w) * a; psi += w * MODEL_H; x += v * cos(psi) * MODEL_H; y += v * sin(psi) * MODEL_H; }
    pos_out->x = x; pos_out->y = y; *psi_out = psi; if (w_out) *w_out = w;
}
