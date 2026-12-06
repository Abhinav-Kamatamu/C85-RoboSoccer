#include "soccer.h"
#include "config.h"
#include "vec2.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

static double env_d(const char *name, double dflt);
static double align_tol(void);
static double wrap(double a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
static double dist(Vec2 a, Vec2 b) { return hypot(a.x - b.x, a.y - b.y); }
static double clampd2(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

void brain_init(Brain *b) {
    memset(b, 0, sizeof *b);
    role_init(&b->role); ballmem_init(&b->mem);
    b->gear = 1; b->opp_speed = PLAN_OPP_SPEED_CMPS; b->opp_vmax = OPP_SPEED_INIT_CMPS; b->last_self_t = -1;
    b->kv = 1.0; b->kw = 1.0; b->adapt_on = 0;   // online gain adaptation is OFF by default since 2026-12-04: the measured plant is good to ~15 % and on the real robot the adaptation ran to its floor (ROBO_ADAPT=1 enables)
}

// turn to heading error e (rad, + = heading angle must increase): bang-bang-ish P with a minimum rate; zero inside the tolerance
static Motion pivot(double e, double tol) {
    Motion m = {0, 0};
    if (fabs(e) <= tol) return m;
    double w = CTRL_K_HEAD * e;
    double mag = clampd2(fabs(w), CTRL_W_FLOOR, CTRL_W_MAX);
    m.w = e > 0 ? mag : -mag;
    return m;
}

// drive toward a point; gear = +1 forward, -1 reverse (the rear leads), 0 = choose by heading error (with hysteresis, *gear_state keeps it)
static Motion steer_to_point(Vec2 pos, double psi, Vec2 target, int *gear_state, int lock_gear, double v_max, double stop_r, int *arrived) {
    Motion m = {0, 0}; double d = dist(pos, target);
    if (arrived) *arrived = d < stop_r;
    if (d < stop_r) return m;
    double th = atan2(target.y - pos.y, target.x - pos.x);
    double ef = wrap(th - psi), er = wrap(th + M_PI - psi);
    if (lock_gear) *gear_state = lock_gear;
    else if (*gear_state >= 0 && fabs(er) < fabs(ef) - 0.35) *gear_state = -1;
    else if (*gear_state < 0 && fabs(ef) < fabs(er) - 0.35) *gear_state = 1;
    double e = *gear_state > 0 ? ef : er;
    if (fabs(e) > CTRL_PIVOT_ERR_RAD) return pivot(e, align_tol());
    double slow = clampd2(d / 25.0, 0.35, 1.0);                         // ease off near the target
    double c = cos(e); c = c < 0 ? 0 : c;
    m.v = *gear_state * v_max * slow * c * c;
    m.w = clampd2(CTRL_K_HEAD * e, -CTRL_W_MAX, CTRL_W_MAX);
    if (fabs(m.v) < 1.0 && fabs(e) <= align_tol()) m.w = 0;
    return m;
}


// drive to `target` around the opponent (and optionally the ball) via the visibility-graph path; straight line if no path exists
static Motion go_around(Brain *b, const Field *f, const World *w, Vec2 self, double psi, Vec2 target, Vec2 ball, int avoid_ball, double stop_r, int *arrived, Vec2 *dbg_t) {
    PlanCircle oc[2]; int no = 0;
    if (avoid_ball) oc[no++] = (PlanCircle){ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (w->opp.valid) oc[no++] = (PlanCircle){w->opp.pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    Vec2 wp[PLAN_MAX_WP]; double plen; int nw = plan_path(f, self, target, oc, no, 12.0, wp, PLAN_MAX_WP, &plen);
    Vec2 tgt = nw > 0 ? wp[0] : target; int last = (nw <= 1);
    if (dbg_t) *dbg_t = tgt;
    int arr = 0; int g = b->gear;
    Motion m = steer_to_point(self, psi, tgt, &g, 0, CTRL_V_TRANSIT, last ? stop_r : 3.0, &arr); b->gear = g;
    if (arrived) *arrived = arr && last;
    return m;
}


// ---- online gain adaptation -------------------------------------------------------------------------------------------------------------
// Achieved speed / turn rate (central differences over the last 5 frames) are regressed on the lag-filtered physical command (first-order lag, ADAPT_TAU_S, which
// also stands in for the transport delay), through the origin, with exponential forgetting and a prior at k = 1. Only clean frames count: nothing pushing on us, the
// command is big enough to measure, and (for speed) not mid-pivot / (for turn rate) not driving fast. kv, kw then scale every command (divide), clamped.
#define ADAPT_TAU_S 0.4
#define ADAPT_FORGET_S 8.0
#define K_MIN 0.6      // tightened 2026-12-04 (was 0.4..2.5): a reflex/phantom drove kv to the 0.4 floor in a real run and every command became 2.5x; the measured plant (plantmap.h) is good to ~15 %
#define K_MAX 1.7
static void adapt_step(Brain *b, double now, int clean, Vec2 pos, double psi, Motion cmd) {
    if (!b->adapt_on) return;
    // history of (t, pos, unwrapped psi) for central differences
    if (b->h_n > 0 && now - b->h_last_t > 0.25) b->h_n = 0;                 // gap (self lost): restart
    double dtf = b->h_n > 0 ? now - b->h_last_t : 0.0; b->h_last_t = now;
    double psi_u = psi;
    if (b->h_n > 0) { double prev = b->h_psi[b->h_n - 1 < 4 ? b->h_n - 1 : 4]; psi_u = prev + wrap(psi - prev); }
    if (b->h_n < 5) { b->h_t[b->h_n] = now; b->h_p[b->h_n] = pos; b->h_psi[b->h_n] = psi_u; b->h_n++; }
    else { for (int i = 0; i < 4; i++) { b->h_t[i] = b->h_t[i + 1]; b->h_p[i] = b->h_p[i + 1]; b->h_psi[i] = b->h_psi[i + 1]; } b->h_t[4] = now; b->h_p[4] = pos; b->h_psi[4] = psi_u; }
    // filtered command
    double a = dtf > 0 ? 1.0 - exp(-dtf / ADAPT_TAU_S) : 1.0;
    b->v_f += a * (cmd.v - b->v_f); b->w_f += a * (cmd.w - b->w_f);
    if (b->h_n < 5 || !clean) return;
    double dt = b->h_t[4] - b->h_t[0]; if (dt < 0.08 || dt > 0.25) return;
    double v_act = ((b->h_p[4].x - b->h_p[0].x) * cos(psi) + (b->h_p[4].y - b->h_p[0].y) * sin(psi)) / dt;
    double w_act = (b->h_psi[4] - b->h_psi[0]) / dt;
    double lam = exp(-dtf / ADAPT_FORGET_S);
    b->S_vv *= lam; b->S_va *= lam; b->S_ww *= lam; b->S_wa *= lam;
    if (fabs(b->v_f) > 8.0 && fabs(b->w_f) < 0.6) { b->S_vv += b->v_f * b->v_f; b->S_va += b->v_f * v_act; }
    if (fabs(b->w_f) > 0.5 && fabs(b->v_f) < 6.0) { b->S_ww += b->w_f * b->w_f; b->S_wa += b->w_f * w_act; }
    const double P_V = 3000.0, P_W = 12.0;                                   // prior weight ~ a few seconds of data at nominal commands
    b->kv = clampd2((P_V + b->S_va) / (P_V + b->S_vv), K_MIN, K_MAX);
    b->kw = clampd2((P_W + b->S_wa) / (P_W + b->S_ww), K_MIN, K_MAX);
}

static double seg_clear(Vec2 a, Vec2 bb, Vec2 c) {   // distance from point c to segment a-bb
    Vec2 ab = {bb.x - a.x, bb.y - a.y}; double L2 = ab.x * ab.x + ab.y * ab.y; double t = L2 > 1e-9 ? ((c.x - a.x) * ab.x + (c.y - a.y) * ab.y) / L2 : 0; t = t < 0 ? 0 : (t > 1 ? 1 : t);
    return hypot(c.x - (a.x + t * ab.x), c.y - (a.y + t * ab.y));
}
// field-test overrides for the curved approach (env): ROBO_VCURVE = approach speed on the curve (cm/s), ROBO_CURVE_K = Hermite tangent length multiplier (bigger = longer straight final stretch)
static double env_d(const char *name, double dflt) { const char *e = getenv(name); return (e && atof(e) > 0) ? atof(e) : dflt; }
static int swing_enabled(void);
static double align_tol(void) { static double t = -1; if (t < 0) t = env_d("ROBO_ALIGN_TOL", swing_enabled() ? SWING_ALIGN_TOL_RAD : CTRL_ALIGN_TOL_RAD); return t; }   // field-test override: how close (rad) the heading must be before a pivot is "done"
// ---- swinger shot ----
static int swing_enabled(void) { static int sw = -1; if (sw < 0) { const char *e = getenv("ROBO_SWING"); sw = e ? (e[0] != '0') : CTRL_SWING; } return sw; }
static void swing_set(Brain *b, int stage, int power, double now) { b->swing_stage = stage; b->swing_out = power; b->swing_new = 1; b->swing_t = now; }
static void swing_update(Brain *b, double now) {   // runs every frame, also when the robot is lost: the kick -> stop -> return sequence must always finish
    if (!swing_enabled()) return;
    static int homed = 0; if (!homed) { homed = 1; swing_set(b, 3, 25, now); return; }   // first frame: drive the arm home (against its stop) so the first kick starts from home
    if (b->swing_stage == 1 && now - b->swing_t >= env_d("ROBO_SWING_KICK_S", SWING_KICK_S)) swing_set(b, 2, 0, now);
    else if (b->swing_stage == 2 && now - b->swing_t >= 0.05) swing_set(b, 3, 25, now);
    else if (b->swing_stage == 3 && now - b->swing_t >= SWING_RETURN_S) swing_set(b, 0, 0, now);
}
// ---- adaptive swinger aim bias: after every direct kick compare the direction the ball LEFT in with the aim and correct the bias estimate ----
// Lab fit (20 kicks, log 20261205_203541): ball direction error = a + B*heading_error with B = -1.39 (funnel amplification) and a = -6.4 deg; the bias that cancels it is a/B. Per kick:
// a_k = error - B*heading_error_at_fire, bias_k = a_k/B, bias += mu*(bias_k - bias) (clamped). The heading offset moves between sessions (-1..-2.7 deg in the logs), so a fixed constant drifts.
static double swing_bias_deg(Brain *b) {
    if (!b->sb_init) { const char *eb = getenv("ROBO_SWING_BIAS_DEG"); b->sb_deg = eb ? atof(eb) : SWING_AIM_BIAS_DEG; b->sb_init = 1; }
    return b->sb_deg;
}
static void swing_adapt_update(Brain *b, const World *w, double now) {
    if (!b->kk_on) return;
    if (now - b->kk_t > 2.0) { b->kk_on = 0; return; }
    if (!w->ball.valid) return;
    Vec2 bp = w->ball.pos;
    if (!b->kk_have0) {
        if (b->kk_pv && now - b->kk_pt > 0 && now - b->kk_pt < 0.1) { double sp = dist(bp, b->kk_pp) / (now - b->kk_pt); if (sp > 45 && sp < 170) { b->kk_p0 = b->kk_pp; b->kk_t0 = b->kk_pt; b->kk_have0 = 1; } }
        b->kk_pp = bp; b->kk_pt = now; b->kk_pv = 1;
    } else if (now - b->kk_t0 >= 0.3) {
        double dirb = atan2(bp.y - b->kk_p0.y, bp.x - b->kk_p0.x), dira = atan2(b->kk_aim.y - b->kk_p0.y, b->kk_aim.x - b->kk_p0.x), e = wrap(dirb - dira) * 57.29578, he = b->kk_he * 57.29578;
        if (fabs(e) < 25.0 && fabs(he) < 12.0 && dist(bp, b->kk_p0) > 12.0) {   // a clean launch (deflections / pushes are ignored)
            const double B = -1.39; double ak = e - B * he, bk = ak / B; if (bk < -3.0) bk = -3.0; if (bk > 9.0) bk = 9.0;
            double old_b = swing_bias_deg(b); static double mu = -1; if (mu < 0) { const char *em = getenv("ROBO_SWING_ADAPT_MU"); mu = em ? atof(em) : 0.10; }
            if (!getenv("ROBO_SWING_ADAPT") || atof(getenv("ROBO_SWING_ADAPT")) != 0) b->sb_deg = old_b + mu * (bk - old_b);
            fprintf(stderr, "[swing-bias] kick error %+.1f deg at heading error %+.1f deg -> bias %.2f -> %.2f deg\n", e, he, old_b, b->sb_deg);
        }
        b->kk_on = 0;
    }
}
static void swing_fire(Brain *b, double now, int bank) { swing_set(b, 1, -(int)env_d(bank ? "ROBO_SWING_BANK_POWER" : "ROBO_SWING_POWER", bank ? SWING_BANK_POWER : SWING_POWER), now); }

static int curve_enabled(void) { static int c = -1; if (c < 0) { const char *e = getenv("ROBO_CURVE"); c = e ? (e[0] != '0') : CTRL_CURVE; } return c; }
static void new_plan(Brain *b, const PlanIn *pin, Plan np, int ok, double now) {
    static Vec2 last_bank = {-1e9, -1e9};
    if (ok && np.kind == PLAN_BANK && (fabs(np.bounce_point.x - last_bank.x) > 3.0 || fabs(np.bounce_point.y - last_bank.y) > 3.0)) { last_bank = np.bounce_point; fprintf(stderr, "[bank] ball=(%.0f,%.0f): hits the wall at x=%.0f, wall surface y=%.1f (centre a 40 cm wall there), then aims at the mouth at y=%.0f\n", pin->ball_pos.x, pin->ball_pos.y, np.bounce_point.x, np.bounce_point.y + (np.bounce_point.y < pin->f.mid_y ? -BALL_RADIUS_CM : BALL_RADIUS_CM), np.aim_point.y); }
    int old_phase = b->phase, had_plan = b->have_plan; double old_age = now - b->plan_t; (void)old_phase; (void)had_plan; (void)old_age;
    b->plan_cat = 0;
    b->plan_opp = pin->opp_pos; b->plan_opp_valid = pin->opp_valid;
    b->have_plan = ok; b->plan = np; b->plan_ball = pin->ball_pos; b->plan_cost = np.cost; b->plan_t = now;
    b->wp_i = 0; b->gear = 1; b->phase = PH_TRANSIT; b->phase_t = now; b->align_ok = 0; b->contact = 0; b->trap_stage = 0;
    // Smooth approach path: self -> planned waypoints -> GATE (a point on the shot line CURVE_GATE_CM behind the strike pose) -> strike pose. Following it with a leading carrot rounds the corners and
    // arrives on the shot line already moving and aligned, instead of stopping at the pose and pivoting.
    b->npath = 0; b->seg = 0; b->curve_ok = 0; b->orb_sign = 0; b->rev_in = 0; b->rev_from = 0;
    // the curve helps in an open field but costs goals next to a defender (sim, static defender: 288 -> 246 of 600): with the opponent within ROBO_CURVE_OPP_CM of the ball use the plain waypoint driver
    int curve_opp_ok = !pin->opp_valid || hypot(pin->opp_pos.x - pin->ball_pos.x, pin->opp_pos.y - pin->ball_pos.y) > env_d("ROBO_CURVE_OPP_CM", CTRL_CURVE_OPP_CM);
    if (ok && curve_enabled() && curve_opp_ok && !np.reverse && np.kind == PLAN_DIRECT && np.nwp >= 1) {
        b->path[b->npath++] = pin->self_pos;
        for (int i = 0; i < np.nwp - 1; i++) b->path[b->npath++] = np.wp[i];
        Vec2 S = np.wp[np.nwp - 1], u = np.push_dir;
        // MERGE LEGS: the visibility path usually ends with a short hop (a waypoint beside the ball, then the strike pose 5-15 cm further): too short to curve, so the long approach was never smoothed and the robot
        // arrived sideways (sim, corner start + ball in the centre: 'leg too short' with 70-98 deg turns). If the last leg is too short or turns too sharply, drop trailing waypoints and start the curve at an
        // earlier path point instead (the clearance check on the curve samples keeps it off the ball, the walls and the opponent). env ROBO_CURVE_MERGE=0 = last leg only.
        int jb = b->npath - 1;
        { static int mg = -1; if (mg < 0) { const char *e = getenv("ROBO_CURVE_MERGE"); mg = e ? (e[0] != '0') : 1; }
          double ml = env_d("ROBO_CURVE_MINLEG", 15.0), mt = env_d("ROBO_CURVE_MAXTURN", CTRL_CURVE_MAX_TURN_RAD);
          if (mg) for (int jj = b->npath - 1; jj >= 0; jj--) { Vec2 pj = b->path[jj]; double Lj = hypot(S.x - pj.x, S.y - pj.y); if (Lj < 1e-6) continue;
              double tj = acos(clampd2(((S.x - pj.x) * u.x + (S.y - pj.y) * u.y) / Lj, -1.0, 1.0)); if (Lj > fmax(ml, env_d("ROBO_CURVE_R", CTRL_CURVE_R_CM) * tj) && tj < mt) { jb = jj; break; } } }   // the leg must be long enough to TURN tj rad at a radius the robot can drive at curve speed
        Vec2 prev = b->path[jb];
        // (tried 2026-12-05: ending short-leg curves closer to the ball - ROBO_CURVE_ADVANCE - made things much worse: the robot arrives inside the ball's keep-out zone, goals 463 -> 286-419 of 500; removed)
        // Last segment as a cubic Hermite curve prev -> S ending TANGENT to the shot direction u: the robot arrives on the shot line already pointing along it (no stop-and-pivot), from whichever side the path came.
        double L = hypot(S.x - prev.x, S.y - prev.y); Vec2 dir = {L > 1e-9 ? (S.x - prev.x) / L : 1.0, L > 1e-9 ? (S.y - prev.y) / L : 0.0};
        // START tangent = the robot's own heading (when it points roughly at the strike pose): the curve then begins where the robot IS pointing, so driving it is one continuous motion with no turn-first phase.
        Vec2 t0 = dir; { static int ht = -1; if (ht < 0) { const char *e = getenv("ROBO_CURVE_HEADTAN"); ht = e ? (e[0] != '0') : 1; }
          double hl = hypot(pin->self_heading.x, pin->self_heading.y);
          if (jb < b->npath - 1 && jb > 0) { Vec2 nx = {b->path[jb + 1].x - prev.x, b->path[jb + 1].y - prev.y}; double nl = hypot(nx.x, nx.y); if (nl > 1e-6) t0 = (Vec2){nx.x / nl, nx.y / nl}; }   // merged: leave along the original leg
          if (ht && jb == 0 && hl > 0.5) { Vec2 hh = {pin->self_heading.x / hl, pin->self_heading.y / hl}; if (hh.x * dir.x + hh.y * dir.y > cos(env_d("ROBO_CURVE_HEADMAX", 1.75))) t0 = hh; } }
        double turn = acos(clampd2(dir.x * u.x + dir.y * u.y, -1.0, 1.0));
        if (L > env_d("ROBO_CURVE_MINLEG", 15.0) && turn < env_d("ROBO_CURVE_MAXTURN", CTRL_CURVE_MAX_TURN_RAD)) {
            Vec2 smp[CTRL_CURVE_SAMPLES]; int ok_s = 1; double clr = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0, oclr = OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0;
            double k = env_d("ROBO_CURVE_K", CTRL_CURVE_TANGENT_K), kt = fmin(k * L, env_d("ROBO_CURVE_TMAX", CTRL_CURVE_TMAX_CM));   // tangent length, capped: a long leg + a big turn made a loop 100+ cm past the strike pose (off the board)
            for (int q = 1; q <= CTRL_CURVE_SAMPLES; q++) {
                double t = (double)q / CTRL_CURVE_SAMPLES, t2 = t * t, t3 = t2 * t, h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
                Vec2 P = {h00 * prev.x + h10 * kt * t0.x + h01 * S.x + h11 * kt * u.x, h00 * prev.y + h10 * kt * t0.y + h01 * S.y + h11 * kt * u.y};
                if (hypot(P.x - pin->ball_pos.x, P.y - pin->ball_pos.y) < clr || !field_robot_ok(&pin->f, P, 9.0) || (pin->opp_valid && hypot(P.x - pin->opp_pos.x, P.y - pin->opp_pos.y) < oclr)) { ok_s = 0; break; }
                smp[q - 1] = P;
            }
            if (ok_s) { b->npath = jb + 1; for (int q = 0; q < CTRL_CURVE_SAMPLES - 1; q++) b->path[b->npath++] = smp[q]; }
            b->plan_cat = ok_s ? 1 : 4;
            if (getenv("CURVE_DEBUG")) fprintf(stderr, "curve plan: L=%.0f turn=%.0f deg -> %s\n", L, turn * 57.3, ok_s ? "HERMITE" : "samples blocked (ball/wall/opp clearance)");
        } else {
            b->plan_cat = L <= env_d("ROBO_CURVE_MINLEG", 15.0) ? 2 : 3;
            // REVERSE-IN: the last leg runs almost AGAINST the shot direction (the robot is on the goal side of the ball and goes round it to the strike pose): a forward curve would be a U-turn. Back into the
            // strike pose instead: the robot keeps FACING the shot direction the whole way (it drives along -u), so it arrives aligned with nothing left to turn. Hermite whose end tangent is -u.
            static int revin = -1; if (revin < 0) { const char *e = getenv("ROBO_REVIN"); revin = e ? (e[0] != '0') : 1; }
            if (revin && L > env_d("ROBO_CURVE_MINLEG", 15.0) && (M_PI - turn) < env_d("ROBO_REVIN_MAX", 1.2)) {
                Vec2 smp[CTRL_CURVE_SAMPLES]; int ok_s = 1; double clr = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0, oclr = OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0, k = env_d("ROBO_CURVE_K", CTRL_CURVE_TANGENT_K);
                Vec2 t0r = dir, ue = {-u.x, -u.y}; double hl2 = hypot(pin->self_heading.x, pin->self_heading.y);
                if (b->npath == 1 && hl2 > 0.5) { Vec2 bk = {-pin->self_heading.x / hl2, -pin->self_heading.y / hl2}; if (bk.x * dir.x + bk.y * dir.y > cos(1.75)) t0r = bk; }   // the robot's rear points along its start
                for (int q = 1; q <= CTRL_CURVE_SAMPLES && ok_s; q++) {
                    double t = (double)q / CTRL_CURVE_SAMPLES, t2 = t * t, t3 = t2 * t, h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
                    Vec2 P = {h00 * prev.x + h10 * k * L * t0r.x + h01 * S.x + h11 * k * L * ue.x, h00 * prev.y + h10 * k * L * t0r.y + h01 * S.y + h11 * k * L * ue.y};
                    if (hypot(P.x - pin->ball_pos.x, P.y - pin->ball_pos.y) < clr || !field_robot_ok(&pin->f, P, 9.0) || (pin->opp_valid && hypot(P.x - pin->opp_pos.x, P.y - pin->opp_pos.y) < oclr)) ok_s = 0;
                    else smp[q - 1] = P;
                }
                if (ok_s) { b->rev_from = b->npath - 1; for (int q = 0; q < CTRL_CURVE_SAMPLES - 1; q++) b->path[b->npath++] = smp[q]; b->rev_in = 1; b->plan_cat = 5; }
                if (getenv("CURVE_DEBUG")) fprintf(stderr, "curve plan: L=%.0f turn=%.0f deg -> %s\n", L, turn * 57.3, ok_s ? "REVERSE-IN" : "reverse-in blocked");
            } else if (getenv("CURVE_DEBUG")) fprintf(stderr, "curve plan: L=%.0f turn=%.0f deg -> straight (%s)\n", L, turn * 57.3, L <= env_d("ROBO_CURVE_MINLEG", 15.0) ? "leg too short" : "turn too big");
        }
        b->path[b->npath++] = S; b->curve_ok = 1; b->path_ext = 0;
        { double ext = env_d("ROBO_CURVE_EXT", CTRL_CURVE_EXT_CM);   // virtual extension of the path beyond the strike pose along the shot line: with the carrot ahead on it, the robot keeps converging ONTO the line and arrives pointing along it
          if (ext > 0 && !b->rev_in && b->npath < PLAN_MAX_WP + 12) { b->path[b->npath++] = (Vec2){S.x + u.x * ext, S.y + u.y * ext}; b->path_ext = ext; } }
    }
}
// carrot point on the polyline: project pos onto the current segment (advancing segments), then walk `ld` cm further along the path. *remaining = path length left from the projection to the end.
static Vec2 path_carrot(Brain *b, Vec2 pos, double ld, double *remaining) {
    int n = b->npath;
    for (;;) {
        Vec2 a = b->path[b->seg], c = b->path[b->seg + 1]; Vec2 ac = {c.x - a.x, c.y - a.y}; double L2 = ac.x * ac.x + ac.y * ac.y;
        double t = L2 > 1e-9 ? ((pos.x - a.x) * ac.x + (pos.y - a.y) * ac.y) / L2 : 1.0;
        if (t >= 1.0 && b->seg < n - 2) { b->seg++; continue; }
        if (t < 0) t = 0; if (t > 1) t = 1;
        Vec2 q = {a.x + t * ac.x, a.y + t * ac.y}; double rem = hypot(c.x - q.x, c.y - q.y);
        for (int k = b->seg + 1; k < n - 1; k++) rem += hypot(b->path[k + 1].x - b->path[k].x, b->path[k + 1].y - b->path[k].y);
        if (remaining) *remaining = rem;
        double left = ld; Vec2 cur = q;
        for (int k = b->seg + 1; k < n; k++) {
            double sl = hypot(b->path[k].x - cur.x, b->path[k].y - cur.y);
            if (sl >= left && sl > 1e-9) { return (Vec2){cur.x + (b->path[k].x - cur.x) * left / sl, cur.y + (b->path[k].y - cur.y) * left / sl}; }
            left -= sl; cur = b->path[k];
        }
        return b->path[n - 1];
    }
}
// ---- vector field (univector-style) approach to the ball -----------------------------------------------------------------------------------------
// Desired heading at every position, in the frame of the ball and the shot direction u:
//   * BEHIND sector (the robot is within ~50 deg of the point directly behind the ball, on the correct side): follow the shot line - head for a point a look-ahead further along the line, so the
//     robot merges onto it smoothly (Stanley / pure-pursuit behaviour) and arrives pointing along u.
//   * elsewhere (beside or in front of the ball): ORBIT the ball at radius R_orb in the direction that reaches "behind" the shortest way (latched, so it never flip-flops), with a radial term that
//     holds the radius. No stopping, no pivot-in-place: the robot keeps translating while it turns.
//   * far from the ball with a clear straight line to the standoff pose: head straight for it.
// Returns the desired heading; *done = 1 once the robot is on the shot line, aligned and at/inside the standoff distance (the strike can start without stopping).
static int orbit_feasible(const Field *f, Vec2 ball, double a0, int sign, double sweep, double R) {   // does the orbit arc stay inside the robot-playable box?
    for (double q = 0; q <= sweep + 1e-9; q += 0.2) { double a = a0 + sign * q; Vec2 P = {ball.x + R * cos(a), ball.y + R * sin(a)}; if (!field_robot_ok(f, P, 11.0)) return 0; }
    return 1;
}
static double field_heading(Brain *b, const Field *f, Vec2 pos, double psi, Vec2 ball, Vec2 u, int *done, int *orbiting, int *infeasible) {
    Vec2 r = {pos.x - ball.x, pos.y - ball.y}; double rho = hypot(r.x, r.y), alpha = atan2(r.y, r.x), th_u = atan2(u.y, u.x);
    double th_behind = wrap(th_u + M_PI), D = wrap(th_behind - alpha);
    double s = r.x * u.x + r.y * u.y, e = r.x * (-u.y) + r.y * u.x;            // along-line (negative = behind) and signed lateral offset
    double R_orb = CTRL_FIELD_ORBIT_CM, Sd = PLAN_STANDOFF_CM;
    *done = 0; *orbiting = 0; *infeasible = 0;
    if (b->orb_sign == 0) {   // choose the orbit direction: the shorter way round if its arc fits inside the board, else the other way, else give up (the caller uses the planned path)
        double Dp = D >= 0 ? D : D + 2 * M_PI, Dn = 2 * M_PI - Dp; int pref = Dp <= Dn ? 1 : -1;
        double sw_pref = pref == 1 ? Dp : Dn, sw_oth = pref == 1 ? Dn : Dp;
        if (orbit_feasible(f, ball, alpha, pref, sw_pref, R_orb)) b->orb_sign = pref;
        else if (orbit_feasible(f, ball, alpha, -pref, sw_oth, R_orb)) b->orb_sign = -pref;
        else { b->orb_sign = pref; *infeasible = 1; }
    }
    // the shot line corridor: behind the ball (s < -12) and within the sector
    if (fabs(D) < CTRL_FIELD_SECTOR_RAD && s < -12.0) {
        double Lh = clampd2(0.5 * fabs(e) + 16.0, 16.0, 34.0);
        double sq = s + Lh; if (sq > -8.0) sq = -8.0;                          // never aim past the ball
        Vec2 q = {ball.x + u.x * sq, ball.y + u.y * sq};
        double th = atan2(q.y - pos.y, q.x - pos.x);
        if (fabs(e) < CTRL_FIELD_LAT_CM && fabs(wrap(th_u - psi)) < CTRL_FIELD_ALIGN_RAD && rho <= Sd + 14.0) *done = 1;
        b->orb_sign = D >= 0 ? 1 : -1;                                          // re-latch inside the sector
        return th;
    }
    // far away and the straight line to the standoff pose clears the ball: go straight there
    Vec2 S = {ball.x - u.x * Sd, ball.y - u.y * Sd};
    double clr = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0;
    if (rho > CTRL_FIELD_FAR_CM && seg_clear(pos, S, ball) > clr) return atan2(S.y - pos.y, S.x - pos.x);
    // orbit
    { double Dp = D >= 0 ? D : D + 2 * M_PI, Dn = 2 * M_PI - Dp; if (!orbit_feasible(f, ball, alpha, b->orb_sign, b->orb_sign == 1 ? Dp : Dn, R_orb)) { *infeasible = 1; } }
    *orbiting = 1;
    double psi_r = clampd2(1.4 * (R_orb - rho) / R_orb, -1.0, 1.0) * (M_PI / 3.0);
    return alpha + b->orb_sign * (M_PI / 2.0 - psi_r);
}
// like steer_to_point but for a moving carrot: no slow-down by distance, a bigger turn-in-place threshold (arcs are efficient: yaw per power is 1.5x higher while driving)
static Motion steer_curve(Vec2 pos, double psi, Vec2 carrot, double vmax, double pivot_rad) {
    Motion m = {0, 0}; double th = atan2(carrot.y - pos.y, carrot.x - pos.x), e = wrap(th - psi);
    if (fabs(e) > pivot_rad) {
        // a big heading error used to mean a full stop and a spin in place (the 0.2-0.9 s stops seen in the lab). Keep rolling instead: turn at the maximum rate while creeping forward, so the robot swings round on a
        // tight arc and never fully stops. Only for errors up to ROBO_CURVE_ARC_MAX (the carrot is then roughly ahead); beyond that the carrot is behind us and a pivot is still the right move.
        static double arc_v = -1; if (arc_v < 0) { const char *a = getenv("ROBO_CURVE_ARC_V"); arc_v = a ? atof(a) : CTRL_CURVE_ARC_V; }
        if (arc_v > 0 && fabs(e) < env_d("ROBO_CURVE_ARC_MAX", CTRL_CURVE_ARC_MAX_RAD)) { m.v = arc_v; m.w = e > 0 ? CTRL_W_MAX : -CTRL_W_MAX; return m; }
        return pivot(e, align_tol());
    }
    double c = cos(e); c = c < 0 ? 0 : c;
    m.v = vmax * c * c; if (m.v < 12.0) m.v = 12.0;       // never crawl while arcing (the minimum drive power would stall at lower values anyway)
    m.w = clampd2(CTRL_K_HEAD * e, -CTRL_W_MAX, CTRL_W_MAX);
    return m;
}

// Heading-tracking path follower (Stanley-style). Pure pursuit steers at a point ahead on the path, so it cuts the inside of every curve and arrives pointing wherever the last chord points (lab / sim: the curve
// was driven but the robot arrived ~90 deg off the shot line and had to stop and pivot). This one steers the HEADING to the path tangent at the nearest path point, adds a cross-track term that pulls the robot
// back onto the path, and feeds forward the path curvature (otherwise a first-order heading loop lags a turning path by ~1 rad). The extension beyond the strike pose runs along the shot line, so the end
// heading is the shot direction. env ROBO_FOLLOW=0 = old pure pursuit; ROBO_FOLLOW_K = cross-track gain.
static Motion steer_stanley(Brain *b, Vec2 pos, double psi, double vmax) {
    int n = b->npath, sg = b->seg; if (sg > n - 2) sg = n - 2; if (sg < 0) sg = 0;
    Vec2 a = b->path[sg], c = b->path[sg + 1]; double Ls = hypot(c.x - a.x, c.y - a.y); if (Ls < 1e-6) Ls = 1e-6;
    double thT = atan2(c.y - a.y, c.x - a.x), t = ((pos.x - a.x) * (c.x - a.x) + (pos.y - a.y) * (c.y - a.y)) / (Ls * Ls); t = t < 0 ? 0 : (t > 1 ? 1 : t);
    double th = thT, kappa = 0.0;
    if (sg + 2 < n) { Vec2 d = b->path[sg + 2]; double L2 = hypot(d.x - c.x, d.y - c.y); if (L2 > 1e-6) { double thN = atan2(d.y - c.y, d.x - c.x), dth = wrap(thN - thT); th = thT + t * dth; kappa = dth / (0.5 * (Ls + L2)); } }
    Vec2 q = {a.x + t * (c.x - a.x), a.y + t * (c.y - a.y)};
    double ct = -(pos.x - q.x) * sin(thT) + (pos.y - q.y) * cos(thT);                  // offset of the robot along (path direction + 90 deg)
    static double kct = -1; if (kct < 0) kct = env_d("ROBO_FOLLOW_K", 5.0);
    double v0 = fmax(12.0, vmax), thd = th - atan(kct * ct / (0.5 * v0 + 8.0)), e = wrap(thd - psi);
    Motion m = {0, 0}; double cs = cos(e); cs = cs < 0 ? 0 : cs;
    double v = vmax * cs * cs; if (fabs(kappa) > 1e-4) { double vl = 0.8 * CTRL_W_MAX / fabs(kappa); if (v > vl) v = vl; }   // a tight curve needs a lower speed so that the turn rate can follow
    if (v < 12.0) v = 12.0;
    m.v = v; m.w = clampd2(CTRL_K_HEAD * e + v * kappa, -CTRL_W_MAX, CTRL_W_MAX);
    return m;
}
// same as steer_curve but driving BACKWARD toward the carrot (the robot's rear leads; its heading is the carrot direction + pi): used on a reverse-in leg
static Motion steer_curve_rev(Vec2 pos, double psi, Vec2 carrot, double vmax, double pivot_rad) {
    Motion m = {0, 0}; double th = atan2(carrot.y - pos.y, carrot.x - pos.x), e = wrap(th + M_PI - psi);
    if (fabs(e) > pivot_rad) {
        static double arc_v = -1; if (arc_v < 0) { const char *a = getenv("ROBO_CURVE_ARC_V"); arc_v = a ? atof(a) : CTRL_CURVE_ARC_V; }
        if (arc_v > 0 && fabs(e) < env_d("ROBO_CURVE_ARC_MAX", CTRL_CURVE_ARC_MAX_RAD)) { m.v = -arc_v; m.w = e > 0 ? CTRL_W_MAX : -CTRL_W_MAX; return m; }
        return pivot(e, align_tol());
    }
    double c = cos(e); c = c < 0 ? 0 : c;
    m.v = -vmax * c * c; if (m.v > -12.0) m.v = -12.0;
    m.w = clampd2(CTRL_K_HEAD * e, -CTRL_W_MAX, CTRL_W_MAX);
    return m;
}

// the curve follower is forward-only: with the carrot BEHIND the robot it could only spin, drive, spin again (lab 2026-12-05: reversing fell from ~20% to 7% of the attack time once ROBO_CURVE was on).
// Same gear rule as the waypoint driver (steer_to_point): back up toward a carrot that is clearly behind (rear error smaller than the front error by 0.35 rad), drive forward otherwise. env ROBO_CURVE_REVERSE=0 = forward only.
static Motion steer_curve_gear(Brain *b, Vec2 pos, double psi, Vec2 carrot, double vmax, double pivot_rad) {
    if (b->rev_in && b->seg >= b->rev_from) { b->gear = -1; return steer_curve_rev(pos, psi, carrot, 0.85 * vmax, pivot_rad); }   // on a planned reverse-in leg
    static int rev_ok = -1; if (rev_ok < 0) { const char *e = getenv("ROBO_CURVE_REVERSE"); rev_ok = e ? (e[0] != '0') : 1; }
    double th = atan2(carrot.y - pos.y, carrot.x - pos.x), ef = wrap(th - psi), er = wrap(th + M_PI - psi);
    if (!rev_ok) b->gear = 1;
    else if (b->gear >= 0 && fabs(er) < fabs(ef) - 0.35) b->gear = -1;
    else if (b->gear < 0 && fabs(ef) < fabs(er) - 0.35) b->gear = 1;
    if (b->gear < 0) { int g = -1, arr; Motion m = steer_to_point(pos, psi, carrot, &g, -1, vmax, 0.0, &arr); return m; }
    { static int fo = -1; if (fo < 0) { const char *e = getenv("ROBO_FOLLOW"); fo = e ? (e[0] != '0') : CTRL_FOLLOW; }
      if (fo && b->curve_ok && b->npath >= 2 && fabs(ef) < pivot_rad && b->path_rem < env_d("ROBO_FOLLOW_DIST", CTRL_FOLLOW_DIST_CM)) return steer_stanley(b, pos, psi, vmax); }   // heading tracking only for the final stretch: cutting corners earlier is faster
    return steer_curve(pos, psi, carrot, vmax, pivot_rad);
}

// ---- ball-clear filter: a motion that is NOT meant to touch the ball must not sweep the robot's body into it ----
// Body footprint (robot frame, x forward from the axle): the hull of the arm tips (13.5, +-10.8) and the rear (-15.5, +-10.8). Over the next 0.5 s the commanded motion is rolled out (first-order lag)
// and the ball is rolled with its measured velocity and the rolling deceleration; if the body would get closer to the ball than ball-radius + a margin than it is NOW, the offending part of the command
// is removed (rotation first, then translation). Not applied in the strike phase or while the fallback is deliberately pushing. Only motions that bring the body closer are touched, so a robot
// beside the ball can always move away from it. env ROBO_BALLCLEAR=0 switches it off.
static double rect_dist(double f, double l) {   // distance from (f, l) to the robot's footprint: the body behind the comb face, plus the two funnel beams (comb corners (7.4, +-2.85) out to the arm tips (13.5, +-10.8)).
    // The footprint used to be a solid rectangle out to f = 13.5, so a ball sitting in the funnel pocket was INSIDE it (distance 0): nothing could bring the body closer, every motion passed the check, and a full-rate pivot
    // swept the beam into the ball (real log 20261205_165738, t=31.5: ball 11 cm ahead, hidden by the funnel, pushed 20 cm along the wall).
    double cf = BOT_COMB_FRONT_CM, dx = f < -15.5 ? -15.5 - f : (f > cf ? f - cf : 0.0), dy = fabs(l) > 10.8 ? fabs(l) - 10.8 : 0.0, d = hypot(dx, dy);
    for (int sgn = -1; sgn <= 1; sgn += 2) { double e = seg_clear((Vec2){cf, sgn * 2.85}, (Vec2){13.5, sgn * 10.8}, (Vec2){f, l}); if (e < d) d = e; }
    return d;
}
static double body_ball_dist(Vec2 p, double th, Vec2 ball) {
    double dx = ball.x - p.x, dy = ball.y - p.y; return rect_dist(dx * cos(th) + dy * sin(th), -dx * sin(th) + dy * cos(th));
}
static Motion ball_clear(Vec2 self, double psi, Vec2 ball, Vec2 bvel, Motion m) {
    double sp = hypot(bvel.x, bvel.y), now_d = body_ball_dist(self, psi, ball), lim = BALL_RADIUS_CM + 0.5;
    Motion tests[3] = {m, {m.v, 0.0}, {0.0, m.w}};   // as commanded, without rotation, without translation
    for (int k = 0; k < 3; k++) {
        if (k > 0 && ((k == 1 && fabs(m.w) < 1e-6) || (k == 2 && fabs(m.v) < 1e-6))) continue;
        if (k > 0 && fabs(tests[k].v) < 1.0 && fabs(tests[k].w) < 0.05) continue;   // "do nothing" is not an answer: it would freeze the robot beside the ball; back away instead
        double x = self.x, y = self.y, th = psi, worst = 1e9;
        for (int i = 1; i <= 10; i++) {
            double t = 0.05 * i, lag = 1.0 - exp(-0.05 / 0.12), vv = tests[k].v * (1.0 - exp(-t / 0.12)), ww = tests[k].w * (1.0 - exp(-t / 0.12)); (void)lag;
            th += ww * 0.05; x += vv * cos(th) * 0.05; y += vv * sin(th) * 0.05;
            double tb = fmin(t, sp / ROLL_C0_CMPS2), frac = sp > 1e-6 ? (tb - 0.5 * ROLL_C0_CMPS2 * tb * tb / sp) : 0.0;
            Vec2 bp = {ball.x + bvel.x * frac, ball.y + bvel.y * frac};
            double d = body_ball_dist((Vec2){x, y}, th, bp); if (d < worst) worst = d;
        }
        if (worst >= lim || worst >= now_d - 0.3) return tests[k];   // this version stays clear of the ball (or does not bring the body closer than it already is)
    }
    // nothing stays clear: back away from the ball first (reverse if it is ahead, forward if it is behind), the wanted motion becomes possible a moment later
    { double f = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi); return (Motion){f >= 0 ? -25.0 : 25.0, 0.0}; }
}

static void box_corners(Vec2 c, double th, double fwd, double back, double hw, Vec2 *q) {
    double cs = cos(th), sn = sin(th), fl[4][2] = {{fwd, hw}, {fwd, -hw}, {-back, -hw}, {-back, hw}};
    for (int i = 0; i < 4; i++) q[i] = (Vec2){c.x + fl[i][0] * cs - fl[i][1] * sn, c.y + fl[i][0] * sn + fl[i][1] * cs};
}
static int in_box(const Vec2 *q, Vec2 p) {
    int pos = 0, neg = 0;
    for (int i = 0; i < 4; i++) { Vec2 a = q[i], c = q[(i + 1) % 4]; double cr = (c.x - a.x) * (p.y - a.y) - (c.y - a.y) * (p.x - a.x); if (cr > 0) pos = 1; else if (cr < 0) neg = 1; }
    return !(pos && neg);
}
static int seg_cross(Vec2 p, Vec2 q, Vec2 r, Vec2 s) {
    double d1 = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x), d2 = (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x);
    double d3 = (s.x - r.x) * (p.y - r.y) - (s.y - r.y) * (p.x - r.x), d4 = (s.x - r.x) * (q.y - r.y) - (s.y - r.y) * (q.x - r.x);
    return d1 * d2 < 0 && d3 * d4 < 0;
}
static double box_gap(const Vec2 *a, const Vec2 *bq) {
    double g = 1e9;
    for (int i = 0; i < 4; i++) {
        if (in_box(bq, a[i]) || in_box(a, bq[i])) return 0.0;
        for (int j = 0; j < 4; j++) {
            if (seg_cross(a[i], a[(i + 1) % 4], bq[j], bq[(j + 1) % 4])) return 0.0;
            g = fmin(g, fmin(seg_clear(bq[j], bq[(j + 1) % 4], a[i]), seg_clear(a[j], a[(j + 1) % 4], bq[i])));
        }
    }
    return g;
}
static void body_box(Vec2 p, double th, Vec2 *q) { box_corners(p, th, BOT_FRONT_TIP_CM, BOT_REAR_CM, 0.5 * BOT_FULL_WIDTH_CM, q); }
static void pivot_pose(Vec2 p, double th, double s, double ang, Vec2 *po, double *tho) {
    Vec2 c = {p.x + sin(th) * s * 0.5 * BOT_TRACK_CM, p.y - cos(th) * s * 0.5 * BOT_TRACK_CM};
    double a = s * ang, rx = p.x - c.x, ry = p.y - c.y;
    *po = (Vec2){c.x + rx * cos(a) - ry * sin(a), c.y + rx * sin(a) + ry * cos(a)}; *tho = th + a;
}
static double turn_left(double target, double psi, double s) { double r = fmod(s * (target - psi), 2.0 * M_PI); return r < 0 ? r + 2.0 * M_PI : r; }
static double trap_heading(const Field *f, const World *w, Vec2 self, double psi, Vec2 ball, Vec2 u, double *sign, int *mid, int *flick) {
    if (fabs(u.x) > 0.5) {
        Vec2 G = field_goal_mouth_centre(f, 0); double out = ball.y >= f->mid_y ? M_PI / 2 : -M_PI / 2, s = wrap(out - psi) >= 0 ? 1.0 : -1.0;
        double ga = atan2(G.y - self.y, G.x - self.x), fa = ga + M_PI / 4, fb = ga - M_PI / 4, ta = turn_left(fa, psi, s), tb = turn_left(fb, psi, s);
        *mid = 0; *sign = s;
        if (fmin(ta, tb) <= M_PI) { *flick = ta <= tb ? 1 : -1; return ta <= tb ? fa : fb; }
        *flick = 0; return out;
    }
    double x0 = f->min.x + f->depth, x1 = f->max.x - f->depth, q = (ball.x - x0) / (x1 - x0), tg[2];
    for (int k = 0; k < 2; k++) tg[k] = cos(psi + (k ? -1.0 : 1.0) * M_PI / 2) >= 0 ? 0.0 : M_PI;
    *mid = q >= WALL_TRAP_END_FRAC && q <= 1.0 - WALL_TRAP_END_FRAC;
    double want = *mid ? field_inner_x(f, 0) - self.x : (q < 0.5 ? -1.0 : 1.0);
    Vec2 oc[4], bq[4]; double g0 = 1e9;
    if (w->opp.valid) { box_corners(w->opp.pos, atan2(w->opp.heading.y, w->opp.heading.x), 0.5 * OPP_L_CM, 0.5 * OPP_L_CM, 0.5 * OPP_W_CM, oc); body_box(self, psi, bq); g0 = box_gap(bq, oc); }
    {
        Vec2 G = field_goal_mouth_centre(f, 0); double ga = atan2(G.y - self.y, G.x - self.x), fa = ga + M_PI / 4, fb = ga - M_PI / 4;
        double ft = cos(fa) * u.x + sin(fa) * u.y >= cos(fb) * u.x + sin(fb) * u.y ? fa : fb, fs = wrap(ft - psi) >= 0 ? 1.0 : -1.0, turn = turn_left(ft, psi, fs), w0 = 1e9, wmin = 1e9, og = 1e9;
        for (int i = 0; i <= 9; i++) {
            Vec2 pp; double th; pivot_pose(self, psi, fs, turn * i / 9.0, &pp, &th); body_box(pp, th, bq);
            for (int c = 0; c < 4; c++) { double wd = field_wall_dist(f, bq[c]); if (i == 0) w0 = fmin(w0, wd); else wmin = fmin(wmin, wd); }
            if (i > 0 && w->opp.valid) og = fmin(og, box_gap(bq, oc));
        }
        if (wmin >= fmin(w0, WALL_TRAP_WALL_CLEAR_CM) - 1.0 && (g0 >= WALL_TRAP_OPP_GAP_CM || og >= fmin(g0, WALL_TRAP_OPP_CLEAR_CM) - 0.5)) { *flick = ft == fa ? 1 : -1; *sign = fs; return ft; }
    }
    *flick = 0;
    if (*mid && w->opp.valid) {
        if (g0 < WALL_TRAP_OPP_GAP_CM) {
            double gap[2] = {1e9, 1e9}, gend[2] = {0, 0}; int ok[2];
            for (int k = 0; k < 2; k++) {
                double s = k ? -1.0 : 1.0, turn = turn_left(tg[k], psi, s);
                for (int i = 1; i <= 9; i++) { Vec2 pp; double th; pivot_pose(self, psi, s, turn * i / 9.0, &pp, &th); body_box(pp, th, bq); gend[k] = box_gap(bq, oc); gap[k] = fmin(gap[k], gend[k]); }
                ok[k] = gap[k] >= fmin(g0, WALL_TRAP_OPP_CLEAR_CM) - 0.5;
            }
            if (ok[0] != ok[1] || !ok[0]) {
                int k = ok[0] != ok[1] ? (ok[0] ? 0 : 1) : (fabs(gap[0] - gap[1]) > 0.5 ? (gap[0] > gap[1] ? 0 : 1) : (gend[0] >= gend[1] ? 0 : 1));
                *sign = k ? -1.0 : 1.0; return tg[k];
            }
        }
    }
    int k = cos(tg[0]) * want >= cos(tg[1]) * want ? 0 : 1;
    *sign = k ? -1.0 : 1.0; return tg[k];
}

// one non-finite number from vision (a bad homography division, a corrupt blob) must cost one frame, not poison the filters / ball memory for the rest of the match
static int finite2(Vec2 v) { return isfinite(v.x) && isfinite(v.y); }
static void sanitize_agent(Agent *a, int robot) {
    if (!finite2(a->vel)) a->vel = (Vec2){0, 0};
    if (a->valid && (!finite2(a->pos) || (robot && (!finite2(a->heading) || (a->heading.x == 0 && a->heading.y == 0))))) { a->valid = 0; a->lost_frames = a->lost_frames > 0 ? a->lost_frames : 1; }
}
void brain_step(Brain *b, const World *w_in, Motion *out, BrainDbg *dbg) {
    Motion m = {0, 0}; BrainDbg d; memset(&d, 0, sizeof d);
    World w_clean = *w_in; const World *w = &w_clean;
    // only OUR heading is used (the opponent heading may legitimately be (0,0)); NB keep the comment on its OWN line: a trailing comment here once swallowed the ball call below
    sanitize_agent(&w_clean.self, 1); sanitize_agent(&w_clean.opp, 0); sanitize_agent(&w_clean.ball, 0);
    if (!isfinite(w_clean.now)) { w_clean.now = b->have_plan ? b->plan_t : 0.0; }
    double now = w->now;
    swing_update(b, now); swing_adapt_update(b, w, now);
    Field f = field_from_world(w);

    // ---- self lost: hold the last command briefly, then stop (cannot steer without a pose) ----
    if (w->self.valid) b->last_self_t = now;
    if (!w->self.valid) {
        double lost = b->last_self_t >= 0 ? now - b->last_self_t : 0.0;
        if (b->last_self_t >= 0 && lost < 0.3) m = b->last_motion;
        else if (b->have_last_pose && lost < 8.0 && field_wall_dist(&f, b->last_pos) < 25.0) {
            // Lost near the board edge (real log: the jersey half off the rectified image at the boundary = invisible for up to 20 s, and the brain just stood still).
            // Blind recovery: creep toward the board centre (forward or reverse, whichever the last known heading says is inward) 1.2 s on / 0.8 s off until it is seen again.
            double ph = fmod(lost - 0.3, 2.0);
            if (ph < 1.2) {
                double toward = cos(b->last_psi) * (0.5 * (f.min.x + f.max.x) - b->last_pos.x) + sin(b->last_psi) * (f.mid_y - b->last_pos.y);
                m.v = toward >= 0 ? 18.0 : -18.0;
            }
            d.recovering = 1;
        }
        *out = m; if (dbg) *dbg = d; return;
    }
    // Pose correction (measured, config.h): the tracked blob sits BLOB_BEHIND_AXLE_CM behind the axle (the pivot, and the point the planner reasons about) and its axis is HEADING_BIAS_RAD
    // off the drive direction. env ROBO_NOPOSECORR=1 disables (A/B on the robot).
    double psi = atan2(w->self.heading.y, w->self.heading.x);
    if (vec2_len(w->self.heading) < 1e-6) psi = 0;
    static int pc = -1; if (pc < 0) { const char *e = getenv("ROBO_NOPOSECORR"); pc = !(e && e[0] == '1'); }
    if (pc) psi += HEADING_BIAS_RAD;
    Vec2 self = w->self.pos; if (pc) { self.x += BLOB_BEHIND_AXLE_CM * cos(psi); self.y += BLOB_BEHIND_AXLE_CM * sin(psi); }
    b->last_pos = self; b->last_psi = psi; b->have_last_pose = 1;
    Vec2 self_meas = self; double psi_meas = psi;   // what vision says; the delay model (mpc_observe) must see this, not the predicted pose
    { static int pr = -1; if (pr < 0) { const char *e = getenv("ROBO_PREDICT"); pr = e ? (e[0] != '0') : CTRL_PREDICT; }
      if (pr) { Vec2 pp; double ppsi, pw; mpc_predict_pose(&b->mpc, now, self, psi, &pp, &ppsi, &pw); self = pp;
                static double coast = -1; if (coast < 0) { const char *e = getenv("ROBO_COAST_S"); coast = e ? atof(e) : CTRL_PRED_COAST_S; }
                psi = ppsi + pw * coast; } }   // heading used for control = where the robot would stop turning if we commanded "stop" now
    World wc_ = *w; wc_.self.pos = self; wc_.self.heading = (Vec2){cos(psi), sin(psi)};
    // ---- alpha-beta velocity of the ball and the opponent (vision velocity = 1-frame difference: noisy, see abfilter.h); positions stay as measured ----
    { static int ab = -1; if (ab < 0) { const char *e = getenv("ROBO_ABFILTER"); ab = e ? (e[0] != '0') : CTRL_ABFILTER; }
      if (ab) {
          Vec2 pf; Vec2 vb = ab_update(&b->ab_ball, now, w->ball.valid, w->ball.pos, &pf); if (w->ball.valid) wc_.ball.vel = vb;
          Vec2 vo = ab_update(&b->ab_opp, now, w->opp.valid, w->opp.pos, &pf); if (w->opp.valid) wc_.opp.vel = vo;
      } }
    w = &wc_;

    // ---- opponent memory: bridge short dropouts with the last sighting (extrapolated, capped) so a replan never forgets it is there ----
    World wm = *w;
    if (w->opp.valid) { b->opp_last = w->opp.pos; b->opp_last_vel = w->opp.vel; b->opp_last_t = now; b->opp_seen = 1; }
    else if (b->opp_seen && now - b->opp_last_t < 1.0) {
        double age = now - b->opp_last_t, sp = hypot(b->opp_last_vel.x, b->opp_last_vel.y), k = sp > 1e-6 ? fmin(age, 0.5) : 0.0;
        wm.opp.valid = 1; wm.opp.pos = (Vec2){b->opp_last.x + b->opp_last_vel.x * k, b->opp_last.y + b->opp_last_vel.y * k}; wm.opp.vel = b->opp_last_vel;
    }
    w = &wm;

    // ---- opponent speed estimate: how fast has it actually been moving? (median of 3 speeds, each over >= 0.4 s of position change, with a slowly decaying maximum). A parked defender
    // is then no longer assumed to reach the ball at 40 cm/s, so we attack instead of holding the block line; a chaser keeps the high estimate and keeps us careful. ----
    { static int oa = -1; if (oa < 0) { const char *e = getenv("ROBO_OPP_ADAPT"); oa = e ? (e[0] != '0') : CTRL_OPP_ADAPT; }
      if (oa && !b->opp_speed_fixed) {
          double dt_e = b->opp_est_t > 0 ? now - b->opp_est_t : 0.0; b->opp_est_t = now;
          if (dt_e > 0 && dt_e < 1.0) b->opp_vmax *= exp(-dt_e / OPP_SPEED_DECAY_S);
          if (w->opp.valid) {
              if (b->opp_s0t <= 0 || now - b->opp_s0t > 2.0) { b->opp_s0t = now; b->opp_s0p = w->opp.pos; b->opp_nvs = 0; }
              else if (now - b->opp_s0t >= 0.4) {
                  double vs = dist(w->opp.pos, b->opp_s0p) / (now - b->opp_s0t); if (vs > 120.0) vs = 120.0;
                  b->opp_s0t = now; b->opp_s0p = w->opp.pos;
                  if (b->opp_nvs < 3) b->opp_vs[b->opp_nvs++] = vs; else { b->opp_vs[0] = b->opp_vs[1]; b->opp_vs[1] = b->opp_vs[2]; b->opp_vs[2] = vs; }
                  if (b->opp_nvs == 3) { double a = b->opp_vs[0], c = b->opp_vs[1], d3 = b->opp_vs[2], med = fmax(fmin(a, c), fmin(fmax(a, c), d3)); if (med > b->opp_vmax) b->opp_vmax = med; }
              }
          }
          b->opp_speed = clampd2(b->opp_vmax, env_d("ROBO_OPP_MIN", OPP_SPEED_MIN_CMPS), OPP_SPEED_MAX_CMPS);
      } }

    // ---- lost-ball memory -> ball estimate ----
    ballmem_update(&b->mem, &f, now, w->ball.valid, w->ball.pos, w->ball.vel, self, w->self.heading, w->opp.valid, w->opp.pos);
    Vec2 ball = b->mem.est; int confident = (b->mem.state == BALL_VISIBLE) || b->mem.sigma < 25.0;
    d.ball_state = b->mem.state;

    int handled = 0;
    // ---- pushed outside the allowed area (e.g. rammed into a protrusion): leave promptly, nothing else matters ----
    if (!field_robot_ok(&f, self, 6.0)) {
        Vec2 t = {clampd2(self.x, f.min.x + f.depth + 16, f.max.x - f.depth - 16), clampd2(self.y, f.min.y + 16, f.max.y - 16)};
        int arr; int g = b->gear; m = steer_to_point(self, psi, t, &g, 0, 25.0, 3.0, &arr); b->gear = g; d.recovering = 1; b->last_override_t = now; d.target = t;
        handled = 1;
    }

    // ---- stall recovery (commanded to move, did not): back off briefly ----
    if (!handled && now < b->recover_until) { m = (Motion){b->last_motion.v >= 0 ? -25.0 : 25.0, 0}; d.recovering = 1; b->last_override_t = now; handled = 1; }
    if (!handled) {
    if (b->stall_t0 == 0 || now - b->stall_t0 > 1.5) {
        if (b->stall_t0 > 0 && fabs(b->last_motion.v) > 10.0 && dist(self, b->stall_ref) < 2.0 && !(b->have_plan && b->plan.kind == PLAN_WALL_TRAP && b->phase == PH_STRIKE)) { b->recover_until = now + 0.7; b->have_plan = 0; }
        b->stall_t0 = now; b->stall_ref = self;
    }

    // ---- plan (with hysteresis; frozen near the ball) ----
    PlanIn pin = plan_defaults(w); pin.ball_pos = ball; pin.opp_speed = b->opp_speed;
    Plan np; int ok = plan_shot(&pin, &np);
    double d_ball = dist(self, ball);
    int final_phase = (b->phase == PH_ALIGN || b->phase == PH_STRIKE || b->phase == PH_FOLLOW);
    int ball_moved = b->have_plan && dist(ball, b->plan_ball) > (final_phase ? 6.0 : 8.0);
    if (b->phase == PH_STRIKE && b->have_plan) ball_moved = 0;   // the ball moving is the strike working: do not replan mid-carry (the strike phase releases by itself)
    { static int mpc_f = -1; if (mpc_f < 0) { const char *e = getenv("ROBO_MPC"); mpc_f = e ? (e[0] != '0') : CTRL_MPC; }
      if (mpc_f && b->phase == PH_FOLLOW && b->have_plan && now - b->phase_t < 0.25) ball_moved = 0; }   // MPC mode: stand still for the FOLLOW time after a strike (do not push the ball on with the new approach)
    int timer_replan = !final_phase && now - b->plan_t > 1.5 && ok;
    if (timer_replan && b->have_plan && !ball_moved) {   // the 1.5 s refresh rebuilt the approach path from wherever the robot happened to be (and, near the strike pose, from a leg too short to curve): keep the plan while the new one is the same shot
        static int stable = -1; if (stable < 0) { const char *e = getenv("ROBO_PLAN_STABLE"); stable = e ? (e[0] != '0') : 0; }   // default OFF: sim shows it slows the non-curve baseline (9.0 -> 9.6 s) and is noisy against the defender
        double ang = fabs(wrap(atan2(np.push_dir.y, np.push_dir.x) - atan2(b->plan.push_dir.y, b->plan.push_dir.x)));
        int opp_same = (!pin.opp_valid && !b->plan_opp_valid) || (pin.opp_valid && b->plan_opp_valid && dist(pin.opp_pos, b->plan_opp) < 20.0);
        if (stable && np.kind == b->plan.kind && dist(np.strike_pos, b->plan.strike_pos) < 6.0 && ang < 0.10 && opp_same) { b->plan_t = now; timer_replan = 0; }
    }
    if (!b->have_plan || ball_moved || (!final_phase && ok && np.cost < 0.8 * b->plan_cost && np.kind != b->plan.kind) || timer_replan) {
        if (!(final_phase && b->have_plan && !ball_moved)) new_plan(b, &pin, np, ok, now);
    }
    (void)d_ball;

    // ---- role ----
    RoleIn rin; memset(&rin, 0, sizeof rin);
    rin.f = f; rin.now = now; rin.ball_valid = w->ball.valid; rin.ball_confident = confident; rin.ball = ball; rin.self = self;
    rin.opp_valid = w->opp.valid; rin.opp = w->opp.pos; rin.t_us = b->have_plan ? b->plan.t_us : 99.0; rin.opp_speed = b->opp_speed;
    Vec2 block_t; Role role = role_step(&b->role, &rin, &block_t);
    d.role = role; d.zone = b->role.zone; d.phase = b->phase; d.plan_kind = b->have_plan ? b->plan.kind : PLAN_NONE;

    if ((role == ROLE_ATTACK || role == ROLE_CONTEST || role == ROLE_CLEAR || (b->plan.kind == PLAN_WALL_TRAP && b->phase == PH_STRIKE && b->trap_stage == 1)) && b->have_plan && b->plan.kind != PLAN_NONE) {
        Plan *p = &b->plan; int arr;
        switch (b->phase) {
        case PH_TRANSIT: {
            {   // receding-horizon approach (mpc.c): one continuous behaviour from "anywhere" to "on the shot line, aligned, moving" - no waypoint stop, no pivot state
                static int mpc_on = -1; if (mpc_on < 0) { const char *e = getenv("ROBO_MPC"); mpc_on = e ? (e[0] != '0') : CTRL_MPC; }
                if (mpc_on && !p->reverse) {
                    MpcIn mi; memset(&mi, 0, sizeof mi); mi.f = f; mi.self = self; mi.psi = psi; mi.ball = ball; mi.push_dir = p->push_dir; mi.strike_pos = p->strike_pos; mi.ball_vel = w->ball.vel;
                    mi.opp_valid = w->opp.valid; mi.opp_pos = w->opp.pos; mi.opp_vel = w->opp.vel;
                    MpcOut mo; Motion mm = mpc_step(&b->mpc, &mi, now, &mo);
                    if (mo.ok) {
                        d.target = mo.guide; m = mm;
                        if (mo.ready) { b->phase = PH_STRIKE; b->phase_t = now; b->strike_ball0 = ball; b->contact = 0; b->gear = 1; }
                        break;
                    }
                }
            }
            int field_used = 0;
            { static int fld = -1; if (fld < 0) { const char *e = getenv("ROBO_FIELD"); fld = e ? (e[0] != '0') : CTRL_FIELD; }
              int opp_near = w->opp.valid && dist(w->opp.pos, ball) < CTRL_FIELD_OPP_CLEAR_CM;
              if (fld && !p->reverse && p->kind == PLAN_DIRECT && !opp_near) {
                  int done = 0, orbiting = 0, infeas = 0; double th = field_heading(b, &f, self, psi, ball, p->push_dir, &done, &orbiting, &infeas);
                  if (!infeas) {
                      field_used = 1;
                      Vec2 carrot = {self.x + cos(th) * 25.0, self.y + sin(th) * 25.0}; d.target = carrot;
                      if (done) { b->phase = PH_STRIKE; b->phase_t = now; b->strike_ball0 = ball; b->contact = 0; b->gear = 1; m = steer_curve(self, psi, carrot, CTRL_V_STRIKE, CTRL_CURVE_PIVOT_RAD); }
                      else if (!orbiting && dist(self, ball) < PLAN_STANDOFF_CM - 6.0) {   // too close to the ball and not lined up: hand over to the waypoint driver (it can reverse to restore the standoff)
                          field_used = 0;
                      }
                      else m = steer_curve(self, psi, carrot, orbiting ? CTRL_FIELD_ORBIT_V : env_d("ROBO_VCURVE", CTRL_V_CURVE), CTRL_CURVE_PIVOT_RAD);
                  } } }
            if (field_used) break;
            if (b->curve_ok && b->npath >= 2) {
                double rem = 0, ld = clampd2(CTRL_CURVE_LOOK_MIN_CM + 0.4 * fabs(b->last_motion.v), CTRL_CURVE_LOOK_MIN_CM, CTRL_CURVE_LOOK_MAX_CM);
                Vec2 carrot = path_carrot(b, self, ld, &rem); d.target = carrot; b->path_rem = rem;
                if (rem - b->path_ext < env_d("ROBO_CURVE_ARRIVE", CTRL_CURVE_ARRIVE_CM)) {   // at the strike pose: strike straight away if already aligned and on the shot line, else the old stop-and-pivot
                    Vec2 uu = p->push_dir; double lat = fabs((self.x - ball.x) * uu.y - (self.y - ball.y) * uu.x), eh = fabs(wrap(p->approach_heading - psi));
                    if (getenv("CURVE_DEBUG")) fprintf(stderr, "curve arrive[cat=%d]: eh=%.0f deg lat=%.1f cm v=%.1f npath=%d -> %s\n", b->plan_cat, eh * 57.3, lat, b->last_motion.v, b->npath, (eh < env_d("ROBO_CURVE_ALIGN", CTRL_CURVE_ALIGN_RAD) && lat < env_d("ROBO_CURVE_LAT", CTRL_CURVE_LAT_CM)) ? "STRIKE" : "ALIGN");
                    if (eh < (b->rev_in ? env_d("ROBO_REVIN_ALIGN", 0.5) : env_d("ROBO_CURVE_ALIGN", CTRL_CURVE_ALIGN_RAD)) && lat < (b->rev_in ? env_d("ROBO_REVIN_LAT", 6.0) : env_d("ROBO_CURVE_LAT", CTRL_CURVE_LAT_CM))) { b->phase = PH_STRIKE; b->phase_t = now; b->strike_ball0 = ball; b->contact = 0; b->gear = 1; }
                    else { b->phase = PH_ALIGN; b->phase_t = now; b->align_ok = 0; }
                    m = (Motion){0, 0}; if (b->phase == PH_STRIKE) m = steer_curve(self, psi, carrot, CTRL_V_STRIKE, CTRL_CURVE_PIVOT_RAD);
                    break;
                }
                m = steer_curve_gear(b, self, psi, carrot, env_d("ROBO_VCURVE", CTRL_V_CURVE), CTRL_CURVE_PIVOT_RAD);
                break;
            }
            Vec2 tgt = p->wp[b->wp_i]; d.target = tgt;
            if (dist(self, tgt) < CTRL_ARRIVE_CM + (b->wp_i + 1 < p->nwp ? 4.0 : 0.0)) {
                if (b->wp_i + 1 < p->nwp) b->wp_i++;
                else {
                    // Fluid approach (experiment): if we arrive roughly facing the strike direction, go straight into the strike WITHOUT stopping to pivot (the strike's pure pursuit merges onto the push line while moving)
                    static double skip = -1; if (skip < 0) { const char *e = getenv("ROBO_ALIGN_SKIP"); skip = e ? atof(e) : CTRL_ALIGN_SKIP_RAD; }
                    double eh = fabs(wrap(p->approach_heading - psi));
                    if (eh < skip) { b->phase = PH_STRIKE; b->phase_t = now; b->strike_ball0 = ball; b->contact = 0; b->gear = p->reverse ? -1 : 1; }
                    else { b->phase = PH_ALIGN; b->phase_t = now; b->align_ok = 0; }
                }
                tgt = p->wp[b->wp_i];
            }
            m = steer_to_point(self, psi, tgt, &b->gear, 0, CTRL_V_TRANSIT, CTRL_ARRIVE_CM * 0.5, &arr);
            break; }
        case PH_ALIGN: {
            double e = wrap(p->approach_heading - psi); m = pivot(e, align_tol()); d.target = p->strike_pos;
            if (fabs(dist(self, p->strike_pos)) > 12.0) { b->phase = PH_TRANSIT; b->wp_i = p->nwp - 1; b->phase_t = now; break; }
            if (fabs(e) <= align_tol()) b->align_ok++; else b->align_ok = 0;
            if (b->align_ok >= 4 || (now - b->phase_t > 3.0 && fabs(e) < 0.3)) { b->phase = PH_STRIKE; b->phase_t = now; b->strike_ball0 = ball; b->contact = 0; b->gear = p->reverse ? -1 : 1; }
            else if (now - b->phase_t > 5.0) { b->have_plan = 0; }
            break; }
        case PH_STRIKE: {
            if (p->kind == PLAN_WALL_TRAP) {
                Vec2 n = {-p->push_dir.x, -p->push_dir.y};
                double dw = n.y > 0.5 ? self.y - f.min.y : (n.y < -0.5 ? f.max.y - self.y : (n.x > 0 ? self.x - (f.min.x + f.depth) : (f.max.x - f.depth) - self.x));
                if (b->trap_stage == 0) {
                    if (b->trap_prog_t < b->phase_t) { b->trap_prog_t = now; b->trap_prog_d = dw; }
                    if (dw < b->trap_prog_d - WALL_TRAP_STALL_CM) { b->trap_prog_d = dw; b->trap_prog_t = now; }
                    if (now - b->trap_prog_t > WALL_TRAP_NOPROG_S) {
                        b->trap_stage = 1; b->trap_t = now; b->trap_turn_t = now; b->trap_last_psi = psi;
                        b->trap_target = trap_heading(&f, w, self, psi, ball, p->push_dir, &b->trap_sign, &b->trap_mid, &b->trap_flick);
                    } else {
                        Vec2 u = p->push_dir; double t = (self.x - ball.x) * u.x + (self.y - ball.y) * u.y; Vec2 la = {ball.x + u.x * (t + 30.0), ball.y + u.y * (t + 30.0)};
                        int g = 1; m = steer_to_point(self, psi, la, &g, 1, WALL_TRAP_V_CMPS, 1.0, &arr); d.target = la;
                        if (now - b->phase_t > CTRL_STRIKE_TIMEOUT_S) { b->phase = PH_FOLLOW; b->phase_t = now; m = (Motion){0, 0}; }
                        break;
                    }
                }
                if (b->trap_flick) { Vec2 G = field_goal_mouth_centre(&f, 0); b->trap_target = atan2(G.y - self.y, G.x - self.x) + b->trap_flick * M_PI / 4; }
                if (fabs(wrap(psi - b->trap_last_psi)) > WALL_TRAP_MOVED_RAD) { b->trap_last_psi = psi; b->trap_turn_t = now; }
                int aimed = wrap(b->trap_target - psi) * b->trap_sign <= WALL_TRAP_AIM_TOL_RAD;
                if (aimed || now - b->trap_turn_t > WALL_TRAP_JAM_S || now - b->trap_t > WALL_TRAP_PIVOT_MAX_S) {
                    m = (Motion){0, 0};
                    if (aimed && !b->trap_flick && b->trap_mid && cos(psi) * (field_inner_x(&f, 0) - self.x) > 0) {
                        p->kind = PLAN_WALL_PUSH; p->push_dir = (Vec2){cos(psi), sin(psi)}; p->approach_heading = psi; p->unstick = 0; p->line_off = (Vec2){0, 0}; p->carry_dir = (Vec2){0, 0};
                        b->phase_t = now; b->strike_ball0 = ball; b->contact = 1; b->contact_t = now; b->gear = 1;
                    } else { b->phase = PH_FOLLOW; b->phase_t = now; }
                    break;
                }
                m = (Motion){-WALL_TRAP_W_RADPS * 0.5 * BOT_TRACK_CM, b->trap_sign * WALL_TRAP_W_RADPS}; d.target = (Vec2){self.x + cos(b->trap_target) * 20.0, self.y + sin(b->trap_target) * 20.0};
                break;
            }
            Vec2 u = p->push_dir; Vec2 bc = {ball.x + p->line_off.x, ball.y + p->line_off.y}; double t = (self.x - bc.x) * u.x + (self.y - bc.y) * u.y;   // line_off: the unstick scoop runs beside the ball, not through it
            Vec2 proj = {bc.x + u.x * t, bc.y + u.y * t}; Vec2 la = {proj.x + u.x * 20.0, proj.y + u.y * 20.0};
            int g = p->reverse ? -1 : 1;
            if (p->unstick && b->contact && (p->carry_dir.x != 0 || p->carry_dir.y != 0)) la = (Vec2){self.x + p->carry_dir.x * 30.0, self.y + p->carry_dir.y * 30.0};   // ball is on the comb: curve away from the wall carrying it
            int swing_strike = swing_enabled() && (p->kind == PLAN_DIRECT || p->kind == PLAN_BANK) && !p->reverse && !p->unstick;
            double sbias = swing_strike ? swing_bias_deg(b) * M_PI / 180.0 : 0.0;   // adaptive (see swing_adapt_update); may be 0 or negative
            if (swing_strike && sbias != 0.0) { double ca = cos(sbias), sa = sin(sbias); Vec2 ub = {u.x * ca - u.y * sa, u.x * sa + u.y * ca}; la = (Vec2){proj.x + ub.x * 20.0, proj.y + ub.y * 20.0}; }   // aim the heading at (shot direction + bias): that is where the swinger's ball really goes along the shot line
            m = steer_to_point(self, psi, la, &g, g, p->unstick ? p->v_strike : (swing_strike ? env_d("ROBO_SWING_V", SWING_APPROACH_V) : CTRL_V_STRIKE), 1.0, &arr); d.target = la;
            if (swing_strike && b->swing_stage == 0 && (w->ball.valid || b->mem.state == BALL_VISIBLE)) {   // swinger shot: the ball is TOUCHING the comb (it has been pushed along) and we point along the shot: kick while still creeping forward
                double fb = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi), lb = -(ball.x - self.x) * sin(psi) + (ball.y - self.y) * cos(psi);
                if (fb <= env_d("ROBO_SWING_TRIG_F", SWING_TRIGGER_F_CM) && fb >= SWING_TRIGGER_MIN_F_CM && fabs(lb) <= SWING_LAT_CM && fabs(wrap(p->approach_heading + sbias - psi)) <= env_d("ROBO_SWING_HEAD", SWING_HEAD_RAD)) {
                    if (getenv("SWING_DBG")) fprintf(stderr, "SWINGFIRE t=%.3f f=%.1f l=%.1f head_err=%.1f v=%.1f kind=%d aim=(%.0f,%.0f) ball=(%.1f,%.1f) self=(%.1f,%.1f)\n", now, fb, lb, wrap(p->approach_heading - psi) * 57.3, b->last_motion.v, p->kind, p->aim_point.x, p->aim_point.y, ball.x, ball.y, self.x, self.y);
                    swing_fire(b, now, p->kind == PLAN_BANK); if (p->kind == PLAN_DIRECT) { b->kk_on = 1; b->kk_t = now; b->kk_aim = p->aim_point; b->kk_he = wrap(p->approach_heading - psi); b->kk_have0 = 0; b->kk_pv = 0; } b->swing_carry_until = now + env_d("ROBO_SWING_CARRY_S", SWING_CARRY_S); }   // do NOT stop: keep creeping so the ball rides on the comb through the kick latency
            }
            if (swing_strike && b->swing_carry_until > 0 && now >= b->swing_carry_until) { b->swing_carry_until = 0; b->phase = PH_FOLLOW; b->phase_t = now; m = (Motion){0, 0}; break; }
            if (!b->contact && w->ball.valid && dist(w->ball.pos, b->strike_ball0) > 6.0) { b->contact = 1; b->contact_t = now; }
            if (w->opp.valid && dist(self, w->opp.pos) < OPP_RADIUS_CM + BOT_RADIUS_CM - 3.0) { b->phase = PH_FOLLOW; b->phase_t = now; m = (Motion){0, 0}; break; }   // do not ram the opponent
            {   // Carry-through: after contact keep driving along the push line (the ball rides on the comb at OUR speed) and brake only when the ball has detached, the goal line is near, or time is up.
                // A free strike left the ball at ~33 cm/s and it stopped 18 cm short in the real log; carrying lets the ball leave at full strike speed right at the goal.
                static int carry_on = -1; if (carry_on < 0) { const char *e = getenv("ROBO_CARRY"); carry_on = e ? (e[0] != '0') : CTRL_CARRY; }
                int carry = carry_on && p->kind == PLAN_DIRECT && !p->reverse;
                int release = 0;
                if (b->contact) {
                    if (p->unstick && (p->carry_dir.x != 0 || p->carry_dir.y != 0)) release = field_wall_dist(&f, ball) > UNSTICK_CARRY_CLEAR_CM || now - b->contact_t > UNSTICK_CARRY_MAX_S || (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi) > 28.0;   // carry the ball off the wall, then let it go
                    else if (!carry) release = now - b->contact_t > (p->unstick ? 0.05 : CTRL_FOLLOW_S);   // unstick: let go at once so the ball bounces off the wall instead of being pressed into it
                    else { double ahead = (ball.x - self.x) * u.x + (ball.y - self.y) * u.y, dgoal = fabs(self.x - field_inner_x(&f, 0));
                           release = ahead > CTRL_CARRY_DETACH_CM || dgoal < CTRL_CARRY_STOP_CM || now - b->contact_t > CTRL_CARRY_MAX_S; }
                }
                if (release || now - b->phase_t > CTRL_STRIKE_TIMEOUT_S + (carry ? CTRL_CARRY_MAX_S : 0.0)) { b->phase = PH_FOLLOW; b->phase_t = now; }
            }
            break; 
        }
        case PH_FOLLOW:
            m = (Motion){0, 0};
            if (now - b->phase_t > 0.25) b->have_plan = 0;   // replan from scratch
            break;
        }
    } else if (role == ROLE_ATTACK || role == ROLE_CONTEST || role == ROLE_CLEAR) {
        // wanted to attack but NO feasible plan (e.g. ball pinned in a corner or beside the opponent): never sit idle. Cycle GOTO (open side of the ball) -> PUSH
        // (nudge it) -> BACK (retreat), then replan; after 3 failed cycles hold the block line for a moment so the situation can change.
        d.fallback = 1;
        int arr; int g = b->gear; Vec2 cen = {0.5 * (f.min.x + f.max.x), f.mid_y};
        Vec2 dir = {cen.x - ball.x, cen.y - ball.y}; double L = hypot(dir.x, dir.y); if (L < 1e-6) { dir = (Vec2){1, 0}; L = 1; }
        Vec2 pre = {ball.x + dir.x / L * 28.0, ball.y + dir.y / L * 28.0};
        pre.x = clampd2(pre.x, f.min.x + f.depth + 14, f.max.x - f.depth - 14); pre.y = clampd2(pre.y, f.min.y + 14, f.max.y - 14);
        int opp_at_ball = w->opp.valid && dist(w->opp.pos, ball) < OPP_RADIUS_CM + BOT_RADIUS_CM + 4.0;   // its body is on the ball
        if (opp_at_ball && now > b->fb_force_until) {                     // patience: hold off for 3 s, then try anyway for 8 s
            if (b->fb_hold_t0 == 0) b->fb_hold_t0 = now;
            if (now - b->fb_hold_t0 > 3.0) { b->fb_force_until = now + 8.0; b->fb_hold_t0 = 0; }
        }
        if (!opp_at_ball) b->fb_hold_t0 = 0;
        if (now <= b->fb_force_until) opp_at_ball = 0;
        if (b->fb_tries >= 3 || opp_at_ball) {   // pause at the block line (also whenever the opponent is at the ball: do not ram it), then start over
            m = go_around(b, &f, w, self, psi, block_t, ball, 1, 4.0, &arr, &d.target);
            if (arr) m = pivot(wrap(atan2(ball.y - self.y, ball.x - self.x) - psi), 0.25);
            if (now - b->fb_t > 2.5) { b->fb_tries = 0; b->fb_phase = 0; b->fb_t = now; }
        } else if (b->fb_phase == 0) {          // GOTO the open side, around the opponent and the ball
            PlanCircle oc[2]; int no = 0;
            oc[no++] = (PlanCircle){ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
            if (w->opp.valid) oc[no++] = (PlanCircle){w->opp.pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
            Vec2 wp[PLAN_MAX_WP]; double plen; int nw = plan_path(&f, self, pre, oc, no, 12.0, wp, PLAN_MAX_WP, &plen);
            Vec2 tgt = nw > 0 ? wp[0] : pre; int last = (nw <= 1);
            m = steer_to_point(self, psi, tgt, &g, 0, CTRL_V_TRANSIT, last ? 7.0 : 3.0, &arr); b->gear = g; d.target = tgt;
            if ((arr && last) || now - b->fb_t > 6.0 || nw == 0) { b->fb_phase = 1; b->fb_t = now; }
        } else if (b->fb_phase == 1) {          // PUSH toward the ball
            int gg = 1; m = steer_to_point(self, psi, ball, &gg, 1, 22.0, 9.0, &arr); d.target = ball;
            if (arr || now - b->fb_t > 1.6) { b->fb_phase = 2; b->fb_t = now; }
        } else {                                // BACK off
            m = (Motion){-25.0, 0}; if (now - b->fb_t > 0.8) { b->fb_phase = 0; b->fb_t = now; b->fb_tries++; b->have_plan = 0; }
        }
    } else if (role == ROLE_BLOCK) {
        // defend: hold the ball-goal line in front of the protrusion and face the ball
        int arr; m = go_around(b, &f, w, self, psi, block_t, ball, 1, 4.0, &arr, &d.target);
        if (arr) m = pivot(wrap(atan2(ball.y - self.y, ball.x - self.x) - psi), 0.25);
    } else {   // ROLE_SEARCH
        int arr;
        if (b->mem.state == BALL_UNDER_US) { m = (b->mem.age < 1.0) ? (Motion){-20.0, 0} : pivot(0.8, 0.0); d.target = self; }
        else { Vec2 t = b->mem.est; m = go_around(b, &f, w, self, psi, t, t, 0, 15.0, &arr, &d.target);
               if (arr) { Vec2 c = {0.5 * (f.min.x + f.max.x), f.mid_y}; m = go_around(b, &f, w, self, psi, c, c, 0, 20.0, &arr, &d.target); } }
    }

    }  // !handled

    // ---- ball-clear filter (see ball_clear) ----
    { static int bc = -1; if (bc < 0) { const char *e = getenv("ROBO_BALLCLEAR"); bc = !(e && e[0] == '0'); }
      int pushing = (b->phase == PH_STRIKE) || (d.fallback && b->fb_phase == 1);
      if (bc && !pushing && !d.recovering && (fabs(m.v) > 1.0 || fabs(m.w) > 0.05) && (w->ball.valid || b->mem.state == BALL_VISIBLE || (confident && b->mem.age < 2.0)) && dist(self, ball) < 60.0) { Motion m0 = m;
        if (now < b->bc_off_until) { /* watchdog released: let the brain's own motion through */ }
        else {
          m = ball_clear(self, psi, ball, w->ball.valid ? w->ball.vel : (Vec2){0, 0}, m);
          int changed = (m.v != m0.v || m.w != m0.w);
          if (!changed || b->bc_t0 <= 0 || dist(self, b->bc_ref) > 4.0) { b->bc_t0 = changed ? now : 0; b->bc_ref = self; }
          else if (now - b->bc_t0 > 1.2) { b->bc_off_until = now + 0.8; b->bc_t0 = 0; m = m0; }   // overridden for >1.2 s without the robot moving: the safeguard itself is the obstacle
        } if (getenv("BALLCLEAR_DBG") && (m.v != m0.v || m.w != m0.w)) fprintf(stderr, "ballclear: phase %d role %d d_ball %.1f cmd (%.1f,%.2f) -> (%.1f,%.2f) ball v %.0f\n", b->phase, d.role, dist(self, ball), m0.v, m0.w, m.v, m.w, w->ball.valid ? hypot(w->ball.vel.x, w->ball.vel.y) : 0.0); } }
    // ---- body-overlap reflex: if we are touching the opponent's body, back away from it (never sustain a head-to-side shove) ----
    if (w->opp.valid && !d.recovering && !(b->have_plan && b->plan.kind == PLAN_WALL_TRAP && b->phase == PH_STRIKE)) {
        double dd = dist(self, w->opp.pos);
        if (dd < OPP_RADIUS_CM + BOT_RADIUS_CM - 4.0) {
            double ahead = (w->opp.pos.x - self.x) * w->self.heading.x + (w->opp.pos.y - self.y) * w->self.heading.y;
            m = (Motion){ahead > 0 ? -22.0 : 22.0, 0}; d.fallback = d.fallback; b->last_override_t = now;
        }
    }
    // ---- safety filter: never drive toward a place the robot may not be (walls, protrusions) ----
    { Vec2 ahead = {self.x + w->self.heading.x * m.v * 0.35, self.y + w->self.heading.y * m.v * 0.35};
      double wa = field_wall_dist(&f, ahead), ws = field_wall_dist(&f, self);
      double lim = (b->phase == PH_STRIKE || b->phase == PH_ALIGN) ? PLAN_STRIKE_WALL_MARGIN_CM : 12.0;
      // a move that only grazes the wall (backing away from a ball along the wall: the 0.35 s look-ahead point ends <1.5 cm closer) is not an approach: the old strict test froze the robot 25 s in the lab (log 20261205_190606)
      if (fabs(m.v) > 1.0 && wa < ws - (ws > lim - 4.0 ? 1.5 : 0.0) && !(b->have_plan && b->plan.kind == PLAN_WALL_TRAP && b->phase == PH_STRIKE && b->trap_stage == 0)) {
          // moving closer to a wall: cap the speed by the room left (stopping needs ~0.3 s of travel) but never freeze while there is room: the robot may creep at >= 12 cm/s until its axle is
          // within `lim` of the wall. (The old rule zeroed the speed whenever the 0.35 s look-ahead point entered the band, which froze the robot 16 cm from a ball resting near the goal line.)
          double vcap = (ws - lim) / 0.30; if (vcap < 12.0) vcap = 12.0;
          if (fabs(m.v) > vcap) m.v = m.v > 0 ? vcap : -vcap;
          if (ws <= lim + 0.5) m.v = 0;
      }      // moving closer to a wall/protrusion inside the keep-out band: stop (pivoting and backing off stay allowed)
    }
    // clean = nothing is pushing on us: not recovering, not in contact/strike, no opponent within 45 cm, away from walls
    b->last_motion = m;
    mpc_observe(&b->mpc, now, m, self_meas, psi_meas);
    out->v = m.v / b->kv; out->w = m.w / b->kw;     // divide by the achieved/sent ratios: compensates a wrong calibration constant
    // the regression must use what was actually SENT (scaled), otherwise the correction feeds back into its own measurement (converges to sqrt of the true ratio)
    { int clean = !d.recovering && now - b->last_override_t > 1.5 && b->phase != PH_STRIKE && b->phase != PH_FOLLOW && !(w->opp.valid && dist(self, w->opp.pos) < 45.0) && field_wall_dist(&f, self) > 20.0;
      adapt_step(b, now, clean, self, psi, *out); }
    d.phase = b->phase; if (dbg) *dbg = d;
}
