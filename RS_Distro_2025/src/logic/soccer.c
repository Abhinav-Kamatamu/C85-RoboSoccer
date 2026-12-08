#include "soccer.h"
#include "tpath.h"
#include "config.h"
#include "settings.h"
#include "plantmap.h"
#include "vec2.h"
#include "steer.h"
#include "defence.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

static double env_double(const char *name, double dflt);
static double throttle_env(const char *name, double dflt);
static double align_tol(void);

static double wrap(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

static double dist(Vec2 a, Vec2 b) { return hypot(a.x - b.x, a.y - b.y); }
static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

void brain_init(Brain *b) {
    memset(b, 0, sizeof *b);
    role_init(&b->role);
    ballmem_init(&b->ball_mem);
    defence_init(&b->defence);
    blitz_init(&b->blitz);
    guard_init(&b->guard);
    b->gear = 1;
    b->opp_speed = PLAN_OPP_SPEED_CMPS;
    b->opp_vmax = OPP_SPEED_INIT_CMPS;
    b->last_self_t = -1;
    b->v_gain = 1.0;
    b->w_gain = 1.0;
    // Online gain adaptation is OFF by default since 2026-12-04: the measured plant is good to ~15 %
    // and on the real robot the adaptation ran to its floor (ROBO_ADAPT=1 enables)
    b->adapt_on = 0;
}

// ============================================================================
// Basic controllers
// ============================================================================

// Turn to heading error `err` (rad, + = heading angle must increase): bang-bang-ish P with a minimum
// rate; zero inside the tolerance.
Motion pivot(double err, double tol) {
    Motion m = {0, 0};
    if (fabs(err) <= tol) return m;
    double w = CTRL_K_HEAD * err;
    double rate = clamp(fabs(w), CTRL_W_FLOOR, CTRL_W_MAX);
    m.w = err > 0 ? rate : -rate;
    return m;
}

// Drive toward a point. gear: +1 forward, -1 reverse (the rear leads). With lock_gear = 0 the gear is
// chosen by heading error (with hysteresis; *gear_state keeps it), otherwise it is forced to lock_gear.
Motion steer_to_point(Vec2 pos, double psi, Vec2 target, int *gear_state, int lock_gear, double v_max,
                      double stop_r, int *arrived) {
    Motion m = {0, 0};
    double d = dist(pos, target);
    if (arrived) *arrived = d < stop_r;
    if (d < stop_r) return m;

    double bearing = atan2(target.y - pos.y, target.x - pos.x);
    double err_fwd = wrap(bearing - psi), err_rev = wrap(bearing + M_PI - psi);
    if (lock_gear) *gear_state = lock_gear;
    else if (*gear_state >= 0 && fabs(err_rev) < fabs(err_fwd) - 0.35) *gear_state = -1;
    else if (*gear_state < 0 && fabs(err_fwd) < fabs(err_rev) - 0.35) *gear_state = 1;

    double err = *gear_state > 0 ? err_fwd : err_rev;
    if (fabs(err) > CTRL_PIVOT_ERR_RAD) return pivot(err, align_tol());

    double slow = clamp(d / 25.0, 0.35, 1.0);   // ease off near the target
    double c = cos(err);
    c = c < 0 ? 0 : c;
    m.v = *gear_state * v_max * slow * c * c;
    m.w = clamp(CTRL_K_HEAD * err, -CTRL_W_MAX, CTRL_W_MAX);
    if (fabs(m.v) < 1.0 && fabs(err) <= align_tol()) m.w = 0;
    return m;
}

// Drive to `target` around the opponent (and optionally the ball) via the visibility-graph path;
// straight line if no path exists. *dbg_target receives the point actually steered at.
static Motion go_around(Brain *b, const Field *f, const World *w, Vec2 self, double psi, Vec2 target, Vec2 ball,
                        int avoid_ball, double stop_r, int *arrived, Vec2 *dbg_target) {
    PlanCircle obstacles[2];
    int n_obstacles = 0;
    if (avoid_ball) obstacles[n_obstacles++] = (PlanCircle){ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (w->opp.valid) obstacles[n_obstacles++] = (PlanCircle){w->opp.pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};

    Vec2 wp[PLAN_MAX_WP];
    double path_len;
    int n_wp = plan_path(f, self, target, obstacles, n_obstacles, 12.0, wp, PLAN_MAX_WP, &path_len);
    Vec2 next = n_wp > 0 ? wp[0] : target;
    int is_last = (n_wp <= 1);
    if (dbg_target) *dbg_target = next;

    int reached = 0;
    int gear = b->gear;
    Motion m = steer_to_point(self, psi, next, &gear, 0, env_double("ROBO_VTRANSIT", CTRL_V_TRANSIT), is_last ? stop_r : 3.0, &reached);
    b->gear = gear;
    if (arrived) *arrived = reached && is_last;
    return m;
}

// ============================================================================
// Online gain adaptation
// ============================================================================
// Achieved speed / turn rate (central differences over the last 5 frames) are regressed on the
// lag-filtered physical command (first-order lag, ADAPT_TAU_S, which also stands in for the transport
// delay), through the origin, with exponential forgetting and a prior at k = 1. Only clean frames
// count: nothing pushing on us, the command is big enough to measure, and (for speed) not mid-pivot /
// (for turn rate) not driving fast. v_gain, w_gain then scale every command (divide), clamped.

#define ADAPT_TAU_S 0.4
#define ADAPT_FORGET_S 8.0
// Tightened 2026-12-04 (was 0.4..2.5): a reflex/phantom drove the gain to the 0.4 floor in a real run
// and every command became 2.5x; the measured plant (plantmap.h) is good to ~15 %
#define K_MIN 0.6
#define K_MAX 1.7

static void adapt_step(Brain *b, double now, int clean, Vec2 pos, double psi, Motion cmd) {
    if (!b->adapt_on) return;

    // History of (t, pos, unwrapped psi) for central differences
    if (b->hist_count > 0 && now - b->hist_last_t > 0.25) b->hist_count = 0;   // gap (self lost): restart
    double dt_frame = b->hist_count > 0 ? now - b->hist_last_t : 0.0;
    b->hist_last_t = now;
    double psi_unwrapped = psi;
    if (b->hist_count > 0) {
        double prev = b->hist_psi[b->hist_count - 1 < 4 ? b->hist_count - 1 : 4];
        psi_unwrapped = prev + wrap(psi - prev);
    }
    if (b->hist_count < 5) {
        b->hist_t[b->hist_count] = now;
        b->hist_pos[b->hist_count] = pos;
        b->hist_psi[b->hist_count] = psi_unwrapped;
        b->hist_count++;
    } else {
        for (int i = 0; i < 4; i++) {
            b->hist_t[i] = b->hist_t[i + 1];
            b->hist_pos[i] = b->hist_pos[i + 1];
            b->hist_psi[i] = b->hist_psi[i + 1];
        }
        b->hist_t[4] = now;
        b->hist_pos[4] = pos;
        b->hist_psi[4] = psi_unwrapped;
    }

    // Lag-filtered command
    double lag_gain = dt_frame > 0 ? 1.0 - exp(-dt_frame / ADAPT_TAU_S) : 1.0;
    b->v_cmd_filt += lag_gain * (cmd.v - b->v_cmd_filt);
    b->w_cmd_filt += lag_gain * (cmd.w - b->w_cmd_filt);
    if (b->hist_count < 5 || !clean) return;

    double span = b->hist_t[4] - b->hist_t[0];
    if (span < 0.08 || span > 0.25) return;
    double v_actual = ((b->hist_pos[4].x - b->hist_pos[0].x) * cos(psi) + (b->hist_pos[4].y - b->hist_pos[0].y) * sin(psi)) / span;
    double w_actual = (b->hist_psi[4] - b->hist_psi[0]) / span;

    // Exponential forgetting, then accumulate the regression sums
    double forget = exp(-dt_frame / ADAPT_FORGET_S);
    b->sum_vv *= forget;
    b->sum_va *= forget;
    b->sum_ww *= forget;
    b->sum_wa *= forget;
    if (fabs(b->v_cmd_filt) > 8.0 && fabs(b->w_cmd_filt) < 0.6) {
        b->sum_vv += b->v_cmd_filt * b->v_cmd_filt;
        b->sum_va += b->v_cmd_filt * v_actual;
    }
    if (fabs(b->w_cmd_filt) > 0.5 && fabs(b->v_cmd_filt) < 6.0) {
        b->sum_ww += b->w_cmd_filt * b->w_cmd_filt;
        b->sum_wa += b->w_cmd_filt * w_actual;
    }
    const double PRIOR_V = 3000.0, PRIOR_W = 12.0;   // prior weight ~ a few seconds of data at nominal commands
    b->v_gain = clamp((PRIOR_V + b->sum_va) / (PRIOR_V + b->sum_vv), K_MIN, K_MAX);
    b->w_gain = clamp((PRIOR_W + b->sum_wa) / (PRIOR_W + b->sum_ww), K_MIN, K_MAX);
}

// Distance from point c to segment a-b
static double point_seg_dist(Vec2 a, Vec2 b, Vec2 c) {
    Vec2 ab = {b.x - a.x, b.y - a.y};
    double len_sq = ab.x * ab.x + ab.y * ab.y;
    double t = len_sq > 1e-9 ? ((c.x - a.x) * ab.x + (c.y - a.y) * ab.y) / len_sq : 0;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    return hypot(c.x - (a.x + t * ab.x), c.y - (a.y + t * ab.y));
}

// Numeric env override (used for field-test tuning, e.g. ROBO_VCURVE = approach speed on the curve
// (cm/s), ROBO_CURVE_K = Hermite tangent length multiplier). Non-positive / missing -> dflt.
static double throttle_env(const char *name, double dflt) {
    const char *env = getenv(name);
    return env ? atof(env) : dflt;   // unlike env_double, 0 is a meaningful value here
}

static double env_double(const char *name, double dflt) {
    const char *env = getenv(name);
    return (env && atof(env) > 0) ? atof(env) : dflt;
}

static int swing_enabled(void);

// How close (rad) the heading must be before a pivot is "done". env ROBO_ALIGN_TOL overrides.
static double align_tol(void) {
    static double tol = -1;
    if (tol < 0) tol = env_double("ROBO_ALIGN_TOL", swing_enabled() ? SWING_ALIGN_TOL_RAD : CTRL_ALIGN_TOL_RAD);
    return tol;
}

// ============================================================================
// Swinger shot
// ============================================================================

static int swing_enabled(void) {
    static int enabled = -1;
    if (enabled < 0) {
        const char *env = getenv("ROBO_SWING");
        enabled = env ? (env[0] != '0') : CTRL_SWING;
    }
    return enabled;
}

// Start a new stage of the swing sequence; modes.c sends `power` to the swinger motor.
static void swing_set(Brain *b, int stage, int power, double now) {
    b->swing_stage = stage;
    b->swing_out = power;
    b->swing_new = 1;
    b->swing_t = now;
}

// Runs every frame, also when the robot is lost: the kick -> stop -> return sequence must always finish.
static void swing_update(Brain *b, double now) {
    if (!swing_enabled()) return;
    // First frame: drive the arm home (against its stop) so the first kick starts from home
    // env ROBO_SWING_HOME=<seconds after the first frame> delays the homing (default 0 = first frame); a NEGATIVE value skips it. Lab diagnostic (2026-12-06): with the swinger on, the robot sits almost
    // still for the first ~1.5 s although the brain commands ~42 cm/s (real logs 17:20-22:35); without the swinger it is at 32 cm/s within 0.5-1 s. This switch tests whether the homing command is the cause.
    static int homed = 0; static double t_first = -1;
    if (!homed) {
        const char *hm = getenv("ROBO_SWING_HOME"); double delay = hm ? atof(hm) : 0.0;
        if (t_first < 0) t_first = now;
        if (delay < 0) homed = 1;
        else if (now - t_first >= delay) {
            homed = 1;
            swing_set(b, 3, 25, now);
            return;
        }
    }
    if (b->swing_stage == 1 && now - b->swing_t >= env_double("ROBO_SWING_KICK_S", SWING_KICK_S)) swing_set(b, 2, 0, now);   // kick over: stop
    else if (b->swing_stage == 2 && now - b->swing_t >= 0.05) swing_set(b, 3, 25, now);                                     // pause over: return
    else if (b->swing_stage == 3 && now - b->swing_t >= SWING_RETURN_S) swing_set(b, 0, 0, now);                            // home: idle
}

// ---- where will the kicked ball go? ----
// The ball leaves ~0.23 s AFTER the fire command, and it goes where the robot points THEN. Fit on 71 real kicks (logs 2026-12-05 20:35-22:37): ball direction = (straight-line fit of the RAW vision heading over
// the last HIT_FIT_S, evaluated now) + HIT_LEAD_S * (commanded turn rate) + HIT_OFFSET_DEG. It predicts the heading at the hit to 2.1 deg RMS; the delay-predicted psi used for driving managed 5.8 deg with a
// -4.4 deg offset (that was the whole "swinger aim bias"). env ROBO_HIT_EST=0 = old behaviour (psi + swing bias), ROBO_HIT_LEAD, ROBO_HIT_OFFSET_DEG.
static int hit_est_on(void) {
    static int on = -1;
    if (on < 0) {
        const char *env = getenv("ROBO_HIT_EST");
        on = env ? (env[0] != '0') : CTRL_HIT_EST;
    }
    return on;
}
static double hit_offset_deg(Brain *b) {
    if (!b->hit_off_init) {
        const char *env = getenv("ROBO_HIT_OFFSET_DEG");
        b->hit_off_deg = env ? atof(env) : HIT_OFFSET_DEG;
        b->hit_off_init = 1;
    }
    return b->hit_off_deg;
}
// predicted direction (rad) the ball would leave in if the kick were commanded now; returns 0 until there is enough heading history
static int hit_direction(Brain *b, double now, double *out) {
    double ref = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, newest = -1e18;
    int n = 0;
    for (int i = 0; i < HIT_HIST; i++) if (b->vh_t[i] > newest) { newest = b->vh_t[i]; ref = b->vh_psi[i]; }
    for (int i = 0; i < HIT_HIST; i++) {
        double x = b->vh_t[i] - now;
        if (b->vh_t[i] <= 0 || x < -HIT_FIT_S || x > 0.001) continue;
        double y = wrap(b->vh_psi[i] - ref);
        sx += x; sy += y; sxx += x * x; sxy += x * y; n++;
    }
    if (n < 4) return 0;
    double den = n * sxx - sx * sx, slope = den > 1e-9 ? (n * sxy - sx * sy) / den : 0.0, at_now = ref + (sy - slope * sx) / n;
    double w_sum = 0; int wn = 0;
    for (int i = 0; i < HIT_HIST; i++) if (b->cw_t[i] > 0 && now - b->cw_t[i] <= 0.25) { w_sum += b->cw_w[i]; wn++; }
    static double lead = -1;
    if (lead < 0) { const char *env = getenv("ROBO_HIT_LEAD"); lead = env ? atof(env) : HIT_LEAD_S; }
    *out = wrap(at_now + lead * (wn ? w_sum / wn : 0.0) + hit_offset_deg(b) * M_PI / 180.0);
    return 1;
}

// ---- adaptive swinger aim bias ----
// After every direct kick compare the direction the ball LEFT in with the aim and correct the bias estimate.
// Lab fit (20 kicks, log 20261205_203541): ball direction error = a + B*heading_error with B = -1.39
// (funnel amplification) and a = -6.4 deg; the bias that cancels it is a/B. Per kick:
//   a_k = error - B*heading_error_at_fire, bias_k = a_k/B, bias += mu*(bias_k - bias) (clamped).
// The heading offset moves between sessions (-1..-2.7 deg in the logs), so a fixed constant drifts.

static double swing_bias_deg(Brain *b) {
    if (!b->swing_bias_init) {
        const char *env = getenv("ROBO_SWING_BIAS_DEG");
        b->swing_bias = env ? atof(env) : SWING_AIM_BIAS_DEG;
        b->swing_bias_init = 1;
    }
    return b->swing_bias;
}

static void swing_adapt_update(Brain *b, const World *w, double now) {
    if (!b->kick_tracking) return;
    if (now - b->kick_t > 2.0) {
        b->kick_tracking = 0;
        return;
    }
    if (!w->ball.valid) return;
    Vec2 ball = w->ball.pos;

    if (!b->kick_have_launch) {
        // Wait for the ball to start moving at a kick-like speed: that is the launch point
        if (b->kick_have_prev && now - b->kick_prev_t > 0 && now - b->kick_prev_t < 0.1) {
            double speed = dist(ball, b->kick_prev_pos) / (now - b->kick_prev_t);
            if (speed > 45 && speed < 170) {
                b->kick_launch_pos = b->kick_prev_pos;
                b->kick_launch_t = b->kick_prev_t;
                b->kick_have_launch = 1;
            }
        }
        b->kick_prev_pos = ball;
        b->kick_prev_t = now;
        b->kick_have_prev = 1;
    } else if (now - b->kick_launch_t >= 0.3) {
        double ball_dir = atan2(ball.y - b->kick_launch_pos.y, ball.x - b->kick_launch_pos.x);
        double aim_dir = atan2(b->kick_aim.y - b->kick_launch_pos.y, b->kick_aim.x - b->kick_launch_pos.x);
        double err_deg = wrap(ball_dir - aim_dir) * 57.29578, head_err_deg = b->kick_head_err * 57.29578;

        if (hit_est_on()) {
            double residual = wrap(ball_dir - b->kick_pred_dir) * 57.29578;
            if (fabs(err_deg) < 25.0 && fabs(residual) < 15.0 && dist(ball, b->kick_launch_pos) > 12.0) {
                double old_off = hit_offset_deg(b);
                if (!getenv("ROBO_SWING_ADAPT") || atof(getenv("ROBO_SWING_ADAPT")) != 0) {
                    b->hit_off_deg = old_off + 0.10 * residual;
                    if (b->hit_off_deg < -8.0) b->hit_off_deg = -8.0;
                    if (b->hit_off_deg > 3.0) b->hit_off_deg = 3.0;
                }
                fprintf(stderr, "[hit-offset] kick error %+.1f deg (prediction off by %+.1f) -> offset %.2f -> %.2f deg\n", err_deg, residual, old_off, b->hit_off_deg);
            }
            b->kick_tracking = 0;
            return;
        }
        // Only a clean launch counts (deflections / pushes are ignored)
        if (fabs(err_deg) < 25.0 && fabs(head_err_deg) < 12.0 && dist(ball, b->kick_launch_pos) > 12.0) {
            const double B = -1.39;
            double offset_k = err_deg - B * head_err_deg, bias_k = offset_k / B;
            if (bias_k < -3.0) bias_k = -3.0;
            if (bias_k > 9.0) bias_k = 9.0;

            double old_bias = swing_bias_deg(b);
            static double mu = -1;
            if (mu < 0) {
                const char *env = getenv("ROBO_SWING_ADAPT_MU");
                mu = env ? atof(env) : 0.10;
            }
            // env ROBO_SWING_ADAPT=0 measures but does not adapt
            if (!getenv("ROBO_SWING_ADAPT") || atof(getenv("ROBO_SWING_ADAPT")) != 0) b->swing_bias = old_bias + mu * (bias_k - old_bias);
            fprintf(stderr, "[swing-bias] kick error %+.1f deg at heading error %+.1f deg -> bias %.2f -> %.2f deg\n",
                    err_deg, head_err_deg, old_bias, b->swing_bias);
        }
        b->kick_tracking = 0;
    }
}

static void swing_fire(Brain *b, double now, int bank) {
    swing_set(b, 1, -(int)env_double(bank ? "ROBO_SWING_BANK_POWER" : "ROBO_SWING_POWER", bank ? SWING_BANK_POWER : SWING_POWER), now);
}

// ============================================================================
// Planning: adopt a new plan and build the smooth approach path
// ============================================================================

static int curve_enabled(void) {
    static int enabled = -1;
    if (enabled < 0) {
        const char *env = getenv("ROBO_CURVE");
        enabled = env ? (env[0] != '0') : CTRL_CURVE;
    }
    return enabled;
}

static int trap_curve_enabled(void) {
    static int enabled = -1;
    if (enabled < 0) {
        const char *env = getenv("ROBO_TRAP_CURVE");
        enabled = env ? (env[0] != '0') : WALL_TRAP_CURVE;
    }
    return enabled;
}

static void new_plan(Brain *b, const PlanIn *pin, Plan np, int ok, double now) {
    // Log each new bank shot once (for setting up the loose wall in the lab)
    static Vec2 last_bank = {-1e9, -1e9};
    if (ok && np.kind == PLAN_BANK
        && (fabs(np.bounce_point.x - last_bank.x) > 3.0 || fabs(np.bounce_point.y - last_bank.y) > 3.0)) {
        last_bank = np.bounce_point;
        fprintf(stderr, "[bank] ball=(%.0f,%.0f): hits the wall at x=%.0f, wall surface y=%.1f (centre a 40 cm wall there), then aims at the mouth at y=%.0f\n",
                pin->ball_pos.x, pin->ball_pos.y, np.bounce_point.x,
                np.bounce_point.y + (np.bounce_point.y < pin->f.mid_y ? -BALL_RADIUS_CM : BALL_RADIUS_CM), np.aim_point.y);
    }
    int old_phase = b->phase, had_plan = b->have_plan;
    double old_age = now - b->plan_t;
    (void)old_phase;
    (void)had_plan;
    (void)old_age;

    // CONTINUE instead of restart (env ROBO_SOFTPLAN=1): when the new plan is basically the SAME shot, update the target but keep the phase, the driving direction and the progress. Without this every
    // re-plan (about every half second near a moving ball or on the timer) threw the robot back to the start of the routine.
    static int soft_on = -1;
    if (soft_on < 0) {
        const char *env = getenv("ROBO_SOFTPLAN");
        soft_on = env ? (env[0] != '0') : CTRL_SOFTPLAN;
    }
    int soft = soft_on && had_plan && ok && np.kind == b->plan.kind && np.reverse == b->plan.reverse && np.unstick == b->plan.unstick && np.kind != PLAN_WALL_TRAP
            && fabs(wrap(atan2(np.push_dir.y, np.push_dir.x) - atan2(b->plan.push_dir.y, b->plan.push_dir.x))) < SOFTPLAN_ANGLE_RAD
            && dist(np.strike_pos, b->plan.strike_pos) < SOFTPLAN_DIST_CM;
    int kept_phase = b->phase, kept_gear = b->gear, kept_wp = b->wp_index, kept_align = b->align_ok, kept_contact = b->in_contact;
    double kept_phase_t = b->phase_t;

    b->plan_category = 0;
    b->plan_opp = pin->opp_pos;
    b->plan_opp_valid = pin->opp_valid;
    b->have_plan = ok;
    b->plan = np;
    b->plan_ball = pin->ball_pos;
    b->plan_cost = np.cost;
    b->plan_t = now;
    b->wp_index = 0;
    b->gear = 1;
    b->phase = PHASE_TRANSIT;
    b->phase_t = now;
    b->align_ok = 0;
    b->in_contact = 0;
    b->trap_stage = 0;
    b->trap_fix = 0;
    if (dist(pin->ball_pos, b->trap_try_ball) > WALL_TRAP_RETRY_RESET_CM) {
        b->trap_tries = 0;
        b->trap_try_ball = pin->ball_pos;
    }
    if (soft) {
        b->phase = kept_phase;
        b->phase_t = kept_phase_t;
        b->gear = kept_gear;
        b->wp_index = kept_wp < np.nwp ? kept_wp : (np.nwp > 0 ? np.nwp - 1 : 0);
        b->align_ok = kept_align;
        b->in_contact = kept_contact;
    }

    // Smooth approach path: self -> planned waypoints -> GATE (a point on the shot line CURVE_GATE_CM
    // behind the strike pose) -> strike pose. Following it with a leading carrot rounds the corners and
    // arrives on the shot line already moving and aligned, instead of stopping at the pose and pivoting.
    b->n_path = 0;
    b->path_seg = 0;
    b->curve_ok = 0;
    b->orbit_sign = 0;
    b->reverse_in = 0;
    b->reverse_in_from = 0;

    // The curve helps in an open field but costs goals next to a defender (sim, static defender: 288 ->
    // 246 of 600): with the opponent within ROBO_CURVE_OPP_CM of the ball use the plain waypoint driver
    int curve_opp_ok = !pin->opp_valid
        || hypot(pin->opp_pos.x - pin->ball_pos.x, pin->opp_pos.y - pin->ball_pos.y) > env_double("ROBO_CURVE_OPP_CM", CTRL_CURVE_OPP_CM);
    int trap_curve = np.kind == PLAN_WALL_TRAP && trap_curve_enabled();
    if (ok && !np.reverse && np.nwp >= 1 && ((np.kind == PLAN_DIRECT && curve_enabled() && curve_opp_ok) || trap_curve)) {
        b->path[b->n_path++] = pin->self_pos;
        for (int i = 0; i < np.nwp - 1; i++) b->path[b->n_path++] = np.wp[i];
        Vec2 strike = np.wp[np.nwp - 1], u = trap_curve ? (Vec2){cos(np.approach_heading), sin(np.approach_heading)} : np.push_dir;

        // MERGE LEGS: the visibility path usually ends with a short hop (a waypoint beside the ball, then the
        // strike pose 5-15 cm further): too short to curve, so the long approach was never smoothed and the
        // robot arrived sideways (sim, corner start + ball in the centre: 'leg too short' with 70-98 deg
        // turns). If the last leg is too short or turns too sharply, drop trailing waypoints and start the
        // curve at an earlier path point instead (the clearance check on the curve samples keeps it off the
        // ball, the walls and the opponent). env ROBO_CURVE_MERGE=0 = last leg only.
        int curve_start = b->n_path - 1;
        {
            static int merge = -1;
            if (merge < 0) {
                const char *env = getenv("ROBO_CURVE_MERGE");
                merge = env ? (env[0] != '0') : 1;
            }
            double min_leg = env_double("ROBO_CURVE_MINLEG", 15.0), max_turn = env_double("ROBO_CURVE_MAXTURN", CTRL_CURVE_MAX_TURN_RAD);
            if (merge) {
                for (int j = b->n_path - 1; j >= 0; j--) {
                    Vec2 pj = b->path[j];
                    double leg = hypot(strike.x - pj.x, strike.y - pj.y);
                    if (leg < 1e-6) continue;
                    double turn_j = acos(clamp(((strike.x - pj.x) * u.x + (strike.y - pj.y) * u.y) / leg, -1.0, 1.0));
                    // The leg must be long enough to TURN turn_j rad at a radius the robot can drive at curve speed
                    if (leg > fmax(min_leg, env_double("ROBO_CURVE_R", CTRL_CURVE_R_CM) * turn_j) && turn_j < max_turn) {
                        curve_start = j;
                        break;
                    }
                }
            }
        }
        Vec2 prev = b->path[curve_start];

        // (Tried 2026-12-05: ending short-leg curves closer to the ball - ROBO_CURVE_ADVANCE - made things
        // much worse: the robot arrives inside the ball's keep-out zone, goals 463 -> 286-419 of 500; removed)
        //
        // Last segment as a cubic Hermite curve prev -> strike ending TANGENT to the shot direction u: the
        // robot arrives on the shot line already pointing along it (no stop-and-pivot), from whichever side
        // the path came.
        double leg_len = hypot(strike.x - prev.x, strike.y - prev.y);
        Vec2 leg_dir = {leg_len > 1e-9 ? (strike.x - prev.x) / leg_len : 1.0, leg_len > 1e-9 ? (strike.y - prev.y) / leg_len : 0.0};

        // START tangent = the robot's own heading (when it points roughly at the strike pose): the curve then
        // begins where the robot IS pointing, so driving it is one continuous motion with no turn-first phase.
        Vec2 start_tangent = leg_dir;
        {
            static int heading_tangent = -1;
            if (heading_tangent < 0) {
                const char *env = getenv("ROBO_CURVE_HEADTAN");
                heading_tangent = env ? (env[0] != '0') : 1;
            }
            double heading_len = hypot(pin->self_heading.x, pin->self_heading.y);
            if (curve_start < b->n_path - 1 && curve_start > 0) {
                // Merged: leave along the original leg
                Vec2 next = {b->path[curve_start + 1].x - prev.x, b->path[curve_start + 1].y - prev.y};
                double next_len = hypot(next.x, next.y);
                if (next_len > 1e-6) start_tangent = (Vec2){next.x / next_len, next.y / next_len};
            }
            if (heading_tangent && curve_start == 0 && heading_len > 0.5) {
                Vec2 heading = {pin->self_heading.x / heading_len, pin->self_heading.y / heading_len};
                if (heading.x * leg_dir.x + heading.y * leg_dir.y > cos(env_double("ROBO_CURVE_HEADMAX", 1.75))) start_tangent = heading;
            }
        }

        double turn = acos(clamp(leg_dir.x * u.x + leg_dir.y * u.y, -1.0, 1.0));
        if (leg_len > env_double("ROBO_CURVE_MINLEG", 15.0) && turn < env_double("ROBO_CURVE_MAXTURN", CTRL_CURVE_MAX_TURN_RAD)) {
            Vec2 samples[CTRL_CURVE_SAMPLES];
            int samples_ok = 1;
            double ball_clear_r = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0, opp_clear_r = OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0;
            // Tangent length, capped: a long leg + a big turn made a loop 100+ cm past the strike pose (off the board)
            double k = env_double("ROBO_CURVE_K", CTRL_CURVE_TANGENT_K);
            double tangent_len = fmin(k * leg_len, env_double("ROBO_CURVE_TMAX", CTRL_CURVE_TMAX_CM));
            for (int q = 1; q <= CTRL_CURVE_SAMPLES; q++) {
                // Cubic Hermite basis
                double t = (double)q / CTRL_CURVE_SAMPLES, t2 = t * t, t3 = t2 * t;
                double h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
                Vec2 P = {h00 * prev.x + h10 * tangent_len * start_tangent.x + h01 * strike.x + h11 * tangent_len * u.x,
                          h00 * prev.y + h10 * tangent_len * start_tangent.y + h01 * strike.y + h11 * tangent_len * u.y};
                if (hypot(P.x - pin->ball_pos.x, P.y - pin->ball_pos.y) < ball_clear_r || !field_robot_ok(&pin->f, P, 9.0)
                    || (pin->opp_valid && hypot(P.x - pin->opp_pos.x, P.y - pin->opp_pos.y) < opp_clear_r)) {
                    samples_ok = 0;
                    break;
                }
                samples[q - 1] = P;
            }
            if (samples_ok) {
                b->n_path = curve_start + 1;
                for (int q = 0; q < CTRL_CURVE_SAMPLES - 1; q++) b->path[b->n_path++] = samples[q];
            }
            b->plan_category = samples_ok ? 1 : 4;
            if (getenv("CURVE_DEBUG"))
                fprintf(stderr, "curve plan: L=%.0f turn=%.0f deg -> %s\n", leg_len, turn * 57.3, samples_ok ? "HERMITE" : "samples blocked (ball/wall/opp clearance)");
        } else {
            b->plan_category = leg_len <= env_double("ROBO_CURVE_MINLEG", 15.0) ? 2 : 3;

            // REVERSE-IN: the last leg runs almost AGAINST the shot direction (the robot is on the goal side of
            // the ball and goes round it to the strike pose): a forward curve would be a U-turn. Back into the
            // strike pose instead: the robot keeps FACING the shot direction the whole way (it drives along -u),
            // so it arrives aligned with nothing left to turn. Hermite whose end tangent is -u.
            static int reverse_in_on = -1;
            if (reverse_in_on < 0) {
                const char *env = getenv("ROBO_REVIN");
                reverse_in_on = env ? (env[0] != '0') : 1;
            }
            if (reverse_in_on && !trap_curve && leg_len > env_double("ROBO_CURVE_MINLEG", 15.0) && (M_PI - turn) < env_double("ROBO_REVIN_MAX", 1.2)) {
                Vec2 samples[CTRL_CURVE_SAMPLES];
                int samples_ok = 1;
                double ball_clear_r = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0, opp_clear_r = OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0;
                double k = env_double("ROBO_CURVE_K", CTRL_CURVE_TANGENT_K);
                Vec2 rev_start_tangent = leg_dir, end_tangent = {-u.x, -u.y};
                double heading_len = hypot(pin->self_heading.x, pin->self_heading.y);
                if (b->n_path == 1 && heading_len > 0.5) {
                    // The robot's rear points along its start
                    Vec2 rear = {-pin->self_heading.x / heading_len, -pin->self_heading.y / heading_len};
                    if (rear.x * leg_dir.x + rear.y * leg_dir.y > cos(1.75)) rev_start_tangent = rear;
                }
                for (int q = 1; q <= CTRL_CURVE_SAMPLES && samples_ok; q++) {
                    double t = (double)q / CTRL_CURVE_SAMPLES, t2 = t * t, t3 = t2 * t;
                    double h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
                    Vec2 P = {h00 * prev.x + h10 * k * leg_len * rev_start_tangent.x + h01 * strike.x + h11 * k * leg_len * end_tangent.x,
                              h00 * prev.y + h10 * k * leg_len * rev_start_tangent.y + h01 * strike.y + h11 * k * leg_len * end_tangent.y};
                    if (hypot(P.x - pin->ball_pos.x, P.y - pin->ball_pos.y) < ball_clear_r || !field_robot_ok(&pin->f, P, 9.0)
                        || (pin->opp_valid && hypot(P.x - pin->opp_pos.x, P.y - pin->opp_pos.y) < opp_clear_r))
                        samples_ok = 0;
                    else
                        samples[q - 1] = P;
                }
                if (samples_ok) {
                    b->reverse_in_from = b->n_path - 1;
                    for (int q = 0; q < CTRL_CURVE_SAMPLES - 1; q++) b->path[b->n_path++] = samples[q];
                    b->reverse_in = 1;
                    b->plan_category = 5;
                }
                if (getenv("CURVE_DEBUG"))
                    fprintf(stderr, "curve plan: L=%.0f turn=%.0f deg -> %s\n", leg_len, turn * 57.3, samples_ok ? "REVERSE-IN" : "reverse-in blocked");
            } else if (getenv("CURVE_DEBUG")) {
                fprintf(stderr, "curve plan: L=%.0f turn=%.0f deg -> straight (%s)\n", leg_len, turn * 57.3,
                        leg_len <= env_double("ROBO_CURVE_MINLEG", 15.0) ? "leg too short" : "turn too big");
            }
        }

        b->path[b->n_path++] = strike;
        b->curve_ok = 1;
        b->path_ext = 0;
        {
            // Virtual extension of the path beyond the strike pose along the shot line: with the carrot ahead
            // on it, the robot keeps converging ONTO the line and arrives pointing along it
            double ext = env_double("ROBO_CURVE_EXT", CTRL_CURVE_EXT_CM);
            if (ext > 0 && !b->reverse_in && b->n_path < PLAN_MAX_WP + 12) {
                b->path[b->n_path++] = (Vec2){strike.x + u.x * ext, strike.y + u.y * ext};
                b->path_ext = ext;
            }
        }
    }
}

// ============================================================================
// Path / field followers
// ============================================================================

// Carrot point on the polyline: project pos onto the current segment (advancing segments), then walk
// `look_ahead` cm further along the path. *remaining = path length left from the projection to the end.
static Vec2 path_carrot(Brain *b, Vec2 pos, double look_ahead, double *remaining) {
    int n = b->n_path;
    for (;;) {
        Vec2 a = b->path[b->path_seg], c = b->path[b->path_seg + 1];
        Vec2 ac = {c.x - a.x, c.y - a.y};
        double len_sq = ac.x * ac.x + ac.y * ac.y;
        double t = len_sq > 1e-9 ? ((pos.x - a.x) * ac.x + (pos.y - a.y) * ac.y) / len_sq : 1.0;
        if (t >= 1.0 && b->path_seg < n - 2) {
            b->path_seg++;
            continue;
        }
        if (t < 0) t = 0;
        if (t > 1) t = 1;

        Vec2 proj = {a.x + t * ac.x, a.y + t * ac.y};
        double rem = hypot(c.x - proj.x, c.y - proj.y);
        for (int k = b->path_seg + 1; k < n - 1; k++) rem += hypot(b->path[k + 1].x - b->path[k].x, b->path[k + 1].y - b->path[k].y);
        if (remaining) *remaining = rem;

        double left = look_ahead;
        Vec2 cur = proj;
        for (int k = b->path_seg + 1; k < n; k++) {
            double seg_len = hypot(b->path[k].x - cur.x, b->path[k].y - cur.y);
            if (seg_len >= left && seg_len > 1e-9) {
                return (Vec2){cur.x + (b->path[k].x - cur.x) * left / seg_len, cur.y + (b->path[k].y - cur.y) * left / seg_len};
            }
            left -= seg_len;
            cur = b->path[k];
        }
        return b->path[n - 1];
    }
}

// ---- vector field (univector-style) approach to the ball ----
// Desired heading at every position, in the frame of the ball and the shot direction u:
//   * BEHIND sector (the robot is within ~50 deg of the point directly behind the ball, on the correct
//     side): follow the shot line - head for a point a look-ahead further along the line, so the robot
//     merges onto it smoothly (Stanley / pure-pursuit behaviour) and arrives pointing along u.
//   * elsewhere (beside or in front of the ball): ORBIT the ball at radius R_orb in the direction that
//     reaches "behind" the shortest way (latched, so it never flip-flops), with a radial term that holds
//     the radius. No stopping, no pivot-in-place: the robot keeps translating while it turns.
//   * far from the ball with a clear straight line to the standoff pose: head straight for it.
// Returns the desired heading; *done = 1 once the robot is on the shot line, aligned and at/inside the
// standoff distance (the strike can start without stopping).

// Does the orbit arc (from angle a0, `sweep` rad in direction `sign`) stay inside the robot-playable box?
static int orbit_feasible(const Field *f, Vec2 ball, double a0, int sign, double sweep, double radius) {
    for (double q = 0; q <= sweep + 1e-9; q += 0.2) {
        double a = a0 + sign * q;
        Vec2 P = {ball.x + radius * cos(a), ball.y + radius * sin(a)};
        if (!field_robot_ok(f, P, 11.0)) return 0;
    }
    return 1;
}

static double field_heading(Brain *b, const Field *f, Vec2 pos, double psi, Vec2 ball, Vec2 u,
                            int *done, int *orbiting, int *infeasible) {
    Vec2 r = {pos.x - ball.x, pos.y - ball.y};
    double rho = hypot(r.x, r.y), alpha = atan2(r.y, r.x), shot_angle = atan2(u.y, u.x);
    double behind_angle = wrap(shot_angle + M_PI);
    double to_behind = wrap(behind_angle - alpha);   // angle still to go round the ball to reach "behind"
    // Along-line (negative = behind) and signed lateral offset
    double along = r.x * u.x + r.y * u.y, lateral = r.x * (-u.y) + r.y * u.x;
    double orbit_r = CTRL_FIELD_ORBIT_CM, standoff = PLAN_STANDOFF_CM;
    *done = 0;
    *orbiting = 0;
    *infeasible = 0;

    if (b->orbit_sign == 0) {
        // Choose the orbit direction: the shorter way round if its arc fits inside the board, else the
        // other way, else give up (the caller uses the planned path)
        double sweep_pos = to_behind >= 0 ? to_behind : to_behind + 2 * M_PI, sweep_neg = 2 * M_PI - sweep_pos;
        int preferred = sweep_pos <= sweep_neg ? 1 : -1;
        double sweep_pref = preferred == 1 ? sweep_pos : sweep_neg, sweep_other = preferred == 1 ? sweep_neg : sweep_pos;
        if (orbit_feasible(f, ball, alpha, preferred, sweep_pref, orbit_r)) b->orbit_sign = preferred;
        else if (orbit_feasible(f, ball, alpha, -preferred, sweep_other, orbit_r)) b->orbit_sign = -preferred;
        else {
            b->orbit_sign = preferred;
            *infeasible = 1;
        }
    }

    // The shot line corridor: behind the ball (along < -12) and within the sector
    if (fabs(to_behind) < CTRL_FIELD_SECTOR_RAD && along < -12.0) {
        double look_ahead = clamp(0.5 * fabs(lateral) + 16.0, 16.0, 34.0);
        double aim_along = along + look_ahead;
        if (aim_along > -8.0) aim_along = -8.0;   // never aim past the ball
        Vec2 aim = {ball.x + u.x * aim_along, ball.y + u.y * aim_along};
        double heading = atan2(aim.y - pos.y, aim.x - pos.x);
        if (fabs(lateral) < CTRL_FIELD_LAT_CM && fabs(wrap(shot_angle - psi)) < CTRL_FIELD_ALIGN_RAD && rho <= standoff + 14.0) *done = 1;
        b->orbit_sign = to_behind >= 0 ? 1 : -1;   // re-latch inside the sector
        return heading;
    }

    // Far away and the straight line to the standoff pose clears the ball: go straight there
    Vec2 standoff_pose = {ball.x - u.x * standoff, ball.y - u.y * standoff};
    double ball_clear_r = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0;
    if (rho > CTRL_FIELD_FAR_CM && point_seg_dist(pos, standoff_pose, ball) > ball_clear_r)
        return atan2(standoff_pose.y - pos.y, standoff_pose.x - pos.x);

    // Orbit
    {
        double sweep_pos = to_behind >= 0 ? to_behind : to_behind + 2 * M_PI, sweep_neg = 2 * M_PI - sweep_pos;
        if (!orbit_feasible(f, ball, alpha, b->orbit_sign, b->orbit_sign == 1 ? sweep_pos : sweep_neg, orbit_r)) {
            *infeasible = 1;
        }
    }
    *orbiting = 1;
    double radial_correction = clamp(1.4 * (orbit_r - rho) / orbit_r, -1.0, 1.0) * (M_PI / 3.0);
    return alpha + b->orbit_sign * (M_PI / 2.0 - radial_correction);
}

// Like steer_to_point but for a moving carrot: no slow-down by distance, a bigger turn-in-place
// threshold (arcs are efficient: yaw per power is 1.5x higher while driving).
static Motion steer_curve(Vec2 pos, double psi, Vec2 carrot, double v_max, double pivot_rad) {
    Motion m = {0, 0};
    double bearing = atan2(carrot.y - pos.y, carrot.x - pos.x), err = wrap(bearing - psi);
    if (fabs(err) > pivot_rad) {
        // A big heading error used to mean a full stop and a spin in place (the 0.2-0.9 s stops seen in the
        // lab). Keep rolling instead: turn at the maximum rate while creeping forward, so the robot swings
        // round on a tight arc and never fully stops. Only for errors up to ROBO_CURVE_ARC_MAX (the carrot
        // is then roughly ahead); beyond that the carrot is behind us and a pivot is still the right move.
        static double arc_v = -1;
        if (arc_v < 0) {
            const char *env = getenv("ROBO_CURVE_ARC_V");
            arc_v = env ? atof(env) : CTRL_CURVE_ARC_V;
        }
        if (arc_v > 0 && fabs(err) < env_double("ROBO_CURVE_ARC_MAX", CTRL_CURVE_ARC_MAX_RAD)) {
            m.v = arc_v;
            m.w = err > 0 ? CTRL_W_MAX : -CTRL_W_MAX;
            return m;
        }
        return pivot(err, align_tol());
    }
    double c = cos(err);
    c = c < 0 ? 0 : c;
    m.v = v_max * c * c;
    if (m.v < 12.0) m.v = 12.0;   // never crawl while arcing (the minimum drive power would stall at lower values anyway)
    m.w = clamp(CTRL_K_HEAD * err, -CTRL_W_MAX, CTRL_W_MAX);
    return m;
}

// Heading-tracking path follower (Stanley-style). Pure pursuit steers at a point ahead on the path, so
// it cuts the inside of every curve and arrives pointing wherever the last chord points (lab / sim: the
// curve was driven but the robot arrived ~90 deg off the shot line and had to stop and pivot). This one
// steers the HEADING to the path tangent at the nearest path point, adds a cross-track term that pulls
// the robot back onto the path, and feeds forward the path curvature (otherwise a first-order heading
// loop lags a turning path by ~1 rad). The extension beyond the strike pose runs along the shot line, so
// the end heading is the shot direction. env ROBO_FOLLOW=0 = old pure pursuit; ROBO_FOLLOW_K = cross-track gain.
static Motion steer_stanley(Brain *b, Vec2 pos, double psi, double v_max) {
    int n = b->n_path, seg = b->path_seg;
    if (seg > n - 2) seg = n - 2;
    if (seg < 0) seg = 0;

    Vec2 a = b->path[seg], c = b->path[seg + 1];
    double seg_len = hypot(c.x - a.x, c.y - a.y);
    if (seg_len < 1e-6) seg_len = 1e-6;
    double seg_angle = atan2(c.y - a.y, c.x - a.x);
    double t = ((pos.x - a.x) * (c.x - a.x) + (pos.y - a.y) * (c.y - a.y)) / (seg_len * seg_len);
    t = t < 0 ? 0 : (t > 1 ? 1 : t);

    // Path tangent at the projection (blended toward the next segment) and the path curvature
    double tangent = seg_angle, curvature = 0.0;
    if (seg + 2 < n) {
        Vec2 d = b->path[seg + 2];
        double next_len = hypot(d.x - c.x, d.y - c.y);
        if (next_len > 1e-6) {
            double next_angle = atan2(d.y - c.y, d.x - c.x), turn = wrap(next_angle - seg_angle);
            tangent = seg_angle + t * turn;
            curvature = turn / (0.5 * (seg_len + next_len));
        }
    }

    Vec2 proj = {a.x + t * (c.x - a.x), a.y + t * (c.y - a.y)};
    // Offset of the robot along (path direction + 90 deg)
    double cross_track = -(pos.x - proj.x) * sin(seg_angle) + (pos.y - proj.y) * cos(seg_angle);
    static double k_cross = -1;
    if (k_cross < 0) k_cross = env_double("ROBO_FOLLOW_K", 5.0);
    double v_ref = fmax(12.0, v_max);
    double desired = tangent - atan(k_cross * cross_track / (0.5 * v_ref + 8.0));
    double err = wrap(desired - psi);

    Motion m = {0, 0};
    double cos_err = cos(err);
    cos_err = cos_err < 0 ? 0 : cos_err;
    double v = v_max * cos_err * cos_err;
    if (fabs(curvature) > 1e-4) {
        // A tight curve needs a lower speed so that the turn rate can follow
        double v_limit = 0.8 * CTRL_W_MAX / fabs(curvature);
        if (v > v_limit) v = v_limit;
    }
    if (v < 12.0) v = 12.0;
    m.v = v;
    m.w = clamp(CTRL_K_HEAD * err + v * curvature, -CTRL_W_MAX, CTRL_W_MAX);
    return m;
}

// Same as steer_curve but driving BACKWARD toward the carrot (the robot's rear leads; its heading is the
// carrot direction + pi): used on a reverse-in leg.
static Motion steer_curve_rev(Vec2 pos, double psi, Vec2 carrot, double v_max, double pivot_rad) {
    Motion m = {0, 0};
    double bearing = atan2(carrot.y - pos.y, carrot.x - pos.x), err = wrap(bearing + M_PI - psi);
    if (fabs(err) > pivot_rad) {
        static double arc_v = -1;
        if (arc_v < 0) {
            const char *env = getenv("ROBO_CURVE_ARC_V");
            arc_v = env ? atof(env) : CTRL_CURVE_ARC_V;
        }
        if (arc_v > 0 && fabs(err) < env_double("ROBO_CURVE_ARC_MAX", CTRL_CURVE_ARC_MAX_RAD)) {
            m.v = -arc_v;
            m.w = err > 0 ? CTRL_W_MAX : -CTRL_W_MAX;
            return m;
        }
        return pivot(err, align_tol());
    }
    double c = cos(err);
    c = c < 0 ? 0 : c;
    m.v = -v_max * c * c;
    if (m.v > -12.0) m.v = -12.0;
    m.w = clamp(CTRL_K_HEAD * err, -CTRL_W_MAX, CTRL_W_MAX);
    return m;
}

// The curve follower is forward-only: with the carrot BEHIND the robot it could only spin, drive, spin
// again (lab 2026-12-05: reversing fell from ~20% to 7% of the attack time once ROBO_CURVE was on).
// Same gear rule as the waypoint driver (steer_to_point): back up toward a carrot that is clearly behind
// (rear error smaller than the front error by 0.35 rad), drive forward otherwise.
// env ROBO_CURVE_REVERSE=0 = forward only.
static Motion steer_curve_gear(Brain *b, Vec2 pos, double psi, Vec2 carrot, double v_max, double pivot_rad) {
    if (b->reverse_in && b->path_seg >= b->reverse_in_from) {
        // On a planned reverse-in leg
        b->gear = -1;
        return steer_curve_rev(pos, psi, carrot, 0.85 * v_max, pivot_rad);
    }

    static int reverse_ok = -1;
    if (reverse_ok < 0) {
        const char *env = getenv("ROBO_CURVE_REVERSE");
        reverse_ok = env ? (env[0] != '0') : 1;
    }
    double bearing = atan2(carrot.y - pos.y, carrot.x - pos.x);
    double err_fwd = wrap(bearing - psi), err_rev = wrap(bearing + M_PI - psi);
    if (!reverse_ok || b->plan.kind == PLAN_WALL_TRAP) b->gear = 1;
    else if (b->gear >= 0 && fabs(err_rev) < fabs(err_fwd) - 0.35) b->gear = -1;
    else if (b->gear < 0 && fabs(err_fwd) < fabs(err_rev) - 0.35) b->gear = 1;

    if (b->gear < 0) {
        int gear = -1, reached;
        Motion m = steer_to_point(pos, psi, carrot, &gear, -1, v_max, 0.0, &reached);
        return m;
    }
    {
        // Heading tracking only for the final stretch: cutting corners earlier is faster
        static int follow = -1;
        if (follow < 0) {
            const char *env = getenv("ROBO_FOLLOW");
            follow = env ? (env[0] != '0') : CTRL_FOLLOW;
        }
        if (follow && b->curve_ok && b->n_path >= 2 && fabs(err_fwd) < pivot_rad
            && b->path_rem < env_double("ROBO_FOLLOW_DIST", CTRL_FOLLOW_DIST_CM))
            return steer_stanley(b, pos, psi, v_max);
    }
    return steer_curve(pos, psi, carrot, v_max, pivot_rad);
}

// ============================================================================
// Ball-clear filter: a motion that is NOT meant to touch the ball must not sweep the robot's body into it
// ============================================================================
// Body footprint (robot frame, x forward from the axle): the hull of the arm tips (13.5, +-10.8) and the
// rear (-15.5, +-10.8). Over the next 0.5 s the commanded motion is rolled out (first-order lag) and the
// ball is rolled with its measured velocity and the rolling deceleration; if the body would get closer
// to the ball than ball-radius + a margin than it is NOW, the offending part of the command is removed
// (rotation first, then translation). Not applied in the strike phase or while the fallback is
// deliberately pushing. Only motions that bring the body closer are touched, so a robot beside the ball
// can always move away from it. env ROBO_BALLCLEAR=0 switches it off.

// Distance from (fwd, left) in the robot frame to the robot's footprint: the body behind the comb face,
// plus the two funnel beams (comb corners (7.4, +-2.85) out to the arm tips (13.5, +-10.8)).
// The footprint used to be a solid rectangle out to fwd = 13.5, so a ball sitting in the funnel pocket
// was INSIDE it (distance 0): nothing could bring the body closer, every motion passed the check, and a
// full-rate pivot swept the beam into the ball (real log 20261205_165738, t=31.5: ball 11 cm ahead,
// hidden by the funnel, pushed 20 cm along the wall).
static double footprint_dist(double fwd, double left) {
    double comb_front = BOT_COMB_FRONT_CM;
    double dx = fwd < -15.5 ? -15.5 - fwd : (fwd > comb_front ? fwd - comb_front : 0.0);
    double dy = fabs(left) > 10.8 ? fabs(left) - 10.8 : 0.0;
    double d = hypot(dx, dy);
    for (int side = -1; side <= 1; side += 2) {
        double beam_dist = point_seg_dist((Vec2){comb_front, side * 2.85}, (Vec2){13.5, side * 10.8}, (Vec2){fwd, left});
        if (beam_dist < d) d = beam_dist;
    }
    return d;
}

static double body_ball_dist(Vec2 p, double heading, Vec2 ball) {
    double dx = ball.x - p.x, dy = ball.y - p.y;
    return footprint_dist(dx * cos(heading) + dy * sin(heading), -dx * sin(heading) + dy * cos(heading));
}

static Motion ball_clear(Vec2 self, double psi, Vec2 ball, Vec2 ball_vel, Motion m) {
    double ball_speed = hypot(ball_vel.x, ball_vel.y);
    double dist_now = body_ball_dist(self, psi, ball), limit = BALL_RADIUS_CM + 0.5;
    Motion tests[3] = {m, {m.v, 0.0}, {0.0, m.w}};   // as commanded, without rotation, without translation

    for (int k = 0; k < 3; k++) {
        if (k > 0 && ((k == 1 && fabs(m.w) < 1e-6) || (k == 2 && fabs(m.v) < 1e-6))) continue;
        // "Do nothing" is not an answer: it would freeze the robot beside the ball; back away instead
        if (k > 0 && fabs(tests[k].v) < 1.0 && fabs(tests[k].w) < 0.05) continue;

        double x = self.x, y = self.y, heading = psi, worst = 1e9;
        for (int i = 1; i <= 10; i++) {
            double t = 0.05 * i, lag = 1.0 - exp(-0.05 / 0.12);
            double v = tests[k].v * (1.0 - exp(-t / 0.12)), w = tests[k].w * (1.0 - exp(-t / 0.12));
            (void)lag;
            heading += w * 0.05;
            x += v * cos(heading) * 0.05;
            y += v * sin(heading) * 0.05;

            double ball_t = fmin(t, ball_speed / ROLL_C0_CMPS2);
            double ball_travel_t = ball_speed > 1e-6 ? (ball_t - 0.5 * ROLL_C0_CMPS2 * ball_t * ball_t / ball_speed) : 0.0;
            Vec2 ball_pos = {ball.x + ball_vel.x * ball_travel_t, ball.y + ball_vel.y * ball_travel_t};
            double d = body_ball_dist((Vec2){x, y}, heading, ball_pos);
            if (d < worst) worst = d;
        }
        // This version stays clear of the ball (or does not bring the body closer than it already is)
        if (worst >= limit || worst >= dist_now - 0.3) return tests[k];
    }

    // Nothing stays clear: back away from the ball first (reverse if it is ahead, forward if it is
    // behind); the wanted motion becomes possible a moment later
    {
        double ball_ahead = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi);
        return (Motion){ball_ahead >= 0 ? -25.0 : 25.0, 0.0};
    }
}

// ============================================================================
// Box geometry for the wall trap (robot / opponent footprints as rotated rectangles)
// ============================================================================

// Corners of a rectangle centred on c with heading `heading`, extending `fwd` ahead, `back` behind and
// `half_width` to each side.
static void box_corners(Vec2 c, double heading, double fwd, double back, double half_width, Vec2 *corners) {
    double cs = cos(heading), sn = sin(heading);
    double local[4][2] = {{fwd, half_width}, {fwd, -half_width}, {-back, -half_width}, {-back, half_width}};
    for (int i = 0; i < 4; i++) {
        corners[i] = (Vec2){c.x + local[i][0] * cs - local[i][1] * sn, c.y + local[i][0] * sn + local[i][1] * cs};
    }
}

// Is p inside the convex quadrilateral q? (all edge cross products have the same sign)
static int in_box(const Vec2 *q, Vec2 p) {
    int pos = 0, neg = 0;
    for (int i = 0; i < 4; i++) {
        Vec2 a = q[i], c = q[(i + 1) % 4];
        double cross = (c.x - a.x) * (p.y - a.y) - (c.y - a.y) * (p.x - a.x);
        if (cross > 0) pos = 1;
        else if (cross < 0) neg = 1;
    }
    return !(pos && neg);
}

// Do segments p-q and r-s properly cross?
static int seg_cross(Vec2 p, Vec2 q, Vec2 r, Vec2 s) {
    double d1 = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x), d2 = (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x);
    double d3 = (s.x - r.x) * (p.y - r.y) - (s.y - r.y) * (p.x - r.x), d4 = (s.x - r.x) * (q.y - r.y) - (s.y - r.y) * (q.x - r.x);
    return d1 * d2 < 0 && d3 * d4 < 0;
}

// Gap between two boxes (0 if they overlap)
static double box_gap(const Vec2 *a, const Vec2 *b) {
    double gap = 1e9;
    for (int i = 0; i < 4; i++) {
        if (in_box(b, a[i]) || in_box(a, b[i])) return 0.0;
        for (int j = 0; j < 4; j++) {
            if (seg_cross(a[i], a[(i + 1) % 4], b[j], b[(j + 1) % 4])) return 0.0;
            gap = fmin(gap, fmin(point_seg_dist(b[j], b[(j + 1) % 4], a[i]), point_seg_dist(a[j], a[(j + 1) % 4], b[i])));
        }
    }
    return gap;
}

static void body_box(Vec2 p, double heading, Vec2 *corners) {
    box_corners(p, heading, BOT_FRONT_TIP_CM, BOT_REAR_CM, 0.5 * BOT_FULL_WIDTH_CM, corners);
}

// Pose after pivoting by `angle` around one WHEEL (side s = +1 / -1), the wall-trap turning move.
static void pivot_pose(Vec2 p, double heading, double s, double angle, Vec2 *pos_out, double *heading_out) {
    Vec2 centre = {p.x + sin(heading) * s * 0.5 * BOT_TRACK_CM, p.y - cos(heading) * s * 0.5 * BOT_TRACK_CM};
    double a = s * angle, rx = p.x - centre.x, ry = p.y - centre.y;
    *pos_out = (Vec2){centre.x + rx * cos(a) - ry * sin(a), centre.y + rx * sin(a) + ry * cos(a)};
    *heading_out = heading + a;
}

// Ball sitting in our funnel
static int ball_with_us(const BallMem *mem, const World *w, Vec2 self, double psi) {
    if (!w->ball.valid) return mem->state == BALL_UNDER_US;
    double dx = w->ball.pos.x - self.x, dy = w->ball.pos.y - self.y;
    double fwd = dx * cos(psi) + dy * sin(psi), lat = fabs(-dx * sin(psi) + dy * cos(psi));
    double back = BOT_COMB_FRONT_CM, tip = BOT_FRONT_TIP_CM + BALL_RADIUS_CM;
    if (fwd < back || fwd > tip) return 0;
    return lat <= 2.85 + (0.5 * BOT_FULL_WIDTH_CM - 2.85) * (fwd - back) / (tip - back);
}

static int ball_near_funnel(Vec2 ball, Vec2 self, double psi, double fwd_extra, double lat_extra) {
    double dx = ball.x - self.x, dy = ball.y - self.y;
    double fwd = dx * cos(psi) + dy * sin(psi), lat = fabs(-dx * sin(psi) + dy * cos(psi));
    return fwd >= BOT_COMB_FRONT_CM - 2.0 && fwd <= BOT_FRONT_TIP_CM + BALL_RADIUS_CM + fwd_extra && lat <= 0.5 * BOT_FULL_WIDTH_CM + lat_extra;
}

static int ball_carry_ok(Brain *b, const World *w, Vec2 self, double psi, double now) {
    if (w->ball.valid) {
        if (!ball_near_funnel(w->ball.pos, self, psi, WALL_TRAP_CARRY_FWD_CM, WALL_TRAP_CARRY_LAT_CM)) return 0;
        b->trap_near_t = now;
        return 1;
    }
    return now - b->trap_near_t < WALL_TRAP_CARRY_GRACE_S;
}

static int ball_carry_lost(Brain *b, const World *w, Vec2 self, double psi, double now) {
    if (w->ball.valid && ball_near_funnel(w->ball.pos, self, psi, WALL_TRAP_CARRY_AWAY_CM, WALL_TRAP_CARRY_AWAY_CM)) b->trap_away_t = now;
    return now - b->trap_away_t > (w->ball.valid ? WALL_TRAP_CARRY_LOST_S : WALL_TRAP_CARRY_BLIND_S);
}

static Vec2 trap_goal_point(const Field *f) { return (Vec2){f->own_at_low_x ? f->max.x : f->min.x, f->mid_y}; }

static Vec2 trap_aim_point(const Field *f) {
    return (Vec2){f->own_at_low_x ? f->max.x + WALL_TRAP_CARRY_AIM_CM : f->min.x - WALL_TRAP_CARRY_AIM_CM, f->mid_y};
}

static double trap_leash(const Plan *plan, Vec2 ball) { return fmax(WALL_TRAP_LEASH_CM, dist(plan->strike_pos, ball) + 15.0); }

static int trap_along_wall(const Plan *plan) { return plan->trap_kind == TRAP_SCOOP || plan->trap_kind == TRAP_CORNER; }

static int trap_commit_ok(const Plan *plan, Vec2 self, double psi, Vec2 ball) {
    if (fabs(wrap(plan->approach_heading - psi)) > WALL_TRAP_COMMIT_RAD) return 0;
    if (trap_along_wall(plan)) return 1;
    Vec2 u = plan->push_dir, p = {ball.x + plan->line_off.x, ball.y + plan->line_off.y};
    return fabs((self.x - p.x) * u.y - (self.y - p.y) * u.x) < WALL_TRAP_COMMIT_LAT_CM;
}

static void trap_start_strike(Brain *b, double now, Vec2 ball) {
    b->phase = PHASE_STRIKE;
    b->phase_t = now;
    b->strike_ball_start = ball;
    b->in_contact = 0;
    b->gear = 1;
    b->trap_stage = 0;
    b->trap_fix = 0;
}

static void trap_start_fix(Brain *b, double now, Vec2 self, double psi, int back) {
    b->phase = PHASE_ALIGN;
    b->phase_t = now;
    b->trap_fix = back;
    b->trap_fix_t = now;
    b->trap_fix_prog_t = now;
    b->trap_fix_psi = psi;
    b->trap_fix_pos = self;
    b->trap_fix_sign = 0;
    if (back) b->trap_tries++;
}

static void trap_start_carry(Brain *b, const Field *f, double now, Vec2 self) {
    b->trap_stage = 2;
    b->trap_t = now;
    b->trap_progress_t = now;
    b->trap_progress_dist = dist(self, trap_goal_point(f));
    b->trap_away_t = now;
}

static Motion trap_fix_step(Brain *b, const Field *f, const World *w, Vec2 self, double psi, Vec2 ball, double now) {
    Plan *plan = &b->plan;
    int max_tries = plan->trap_kind == TRAP_CORNER ? WALL_TRAP_CORNER_TRIES : WALL_TRAP_TRIES;
    double err = wrap(plan->approach_heading - psi);
    if (b->trap_fix_t < b->phase_t) trap_start_fix(b, now, self, psi, 0);
    if (b->trap_fix == 0 && trap_commit_ok(plan, self, psi, ball)) {
        trap_start_strike(b, now, ball);
        return (Motion){WALL_TRAP_ARC_V_CMPS, 0};
    }
    if (b->trap_tries > max_tries) {
        b->phase = PHASE_STRIKE;
        b->phase_t = now;
        b->trap_stage = 3;
        b->trap_t = now;
        return (Motion){0, 0};
    }
    if (dist(self, ball) > trap_leash(plan, ball) && b->trap_fix == 0) {
        b->have_plan = 0;
        return (Motion){0, 0};
    }
    if (b->trap_fix_sign == 0) {
        int s = err >= 0 ? 1 : -1;
        if (w->opp.valid && dist(w->opp.pos, ball) < WALL_TRAP_SHIELD_CM) {
            double v = b->trap_fix ? -WALL_TRAP_BACK_V_CMPS : WALL_TRAP_ARC_V_CMPS, gap[2];
            for (int k = 0; k < 2; k++) {
                double th = psi + (k ? -1.0 : 1.0) * CTRL_W_MAX * 0.2;
                gap[k] = point_seg_dist(ball, w->opp.pos, (Vec2){self.x + v * 0.4 * cos(th), self.y + v * 0.4 * sin(th)});
            }
            if (fabs(gap[0] - gap[1]) > 3.0) s = gap[0] < gap[1] ? 1 : -1;
        }
        b->trap_fix_sign = s;
    }
    if (b->trap_fix == 0) {
        if (fabs(wrap(psi - b->trap_fix_psi)) > 2.0 * WALL_TRAP_MOVED_RAD) {
            b->trap_fix_psi = psi;
            b->trap_fix_prog_t = now;
        }
        if (now - b->trap_fix_prog_t > WALL_TRAP_FIX_STALL_S) {
            trap_start_fix(b, now, self, psi, 1);
            return (Motion){0, 0};
        }
        Vec2 nose = {self.x + cos(psi) * BOT_FRONT_TIP_CM, self.y + sin(psi) * BOT_FRONT_TIP_CM};
        double v = dist(self, ball) > BALL_RADIUS_CM + BOT_FRONT_TIP_CM + 4.0 && field_wall_dist(f, nose) > 3.0 ? WALL_TRAP_ARC_V_CMPS : 0.0;
        return (Motion){v, b->trap_fix_sign * CTRL_W_MAX};
    }
    Vec2 rear = {self.x - cos(psi) * BOT_REAR_CM, self.y - sin(psi) * BOT_REAR_CM};
    int opp_behind = w->opp.valid && dist(w->opp.pos, self) < OPP_RADIUS_CM + BOT_RADIUS_CM + 8.0
                  && (w->opp.pos.x - self.x) * cos(psi) + (w->opp.pos.y - self.y) * sin(psi) < 0;
    if (dist(self, b->trap_fix_pos) >= WALL_TRAP_BACK_MAX_CM || now - b->trap_fix_t > WALL_TRAP_BACK_MAX_S || opp_behind
        || field_wall_dist(f, rear) < 3.0 || dist(self, ball) > trap_leash(plan, ball)) {
        b->trap_fix = 0;
        b->trap_fix_t = now;
        b->trap_fix_prog_t = now;
        b->trap_fix_psi = psi;
        b->trap_fix_pos = self;
        return (Motion){0, 0};
    }
    return (Motion){-WALL_TRAP_BACK_V_CMPS, b->trap_fix_sign * 0.6 * CTRL_W_MAX};
}

// Angle (0..2pi) still to turn from psi to target when turning in direction s
static double turn_left(double target, double psi, double s) {
    double r = fmod(s * (target - psi), 2.0 * M_PI);
    return r < 0 ? r + 2.0 * M_PI : r;
}

// Heading the wall trap should pivot to (and the direction *sign to turn), with the ball pinned against
// the wall in the funnel. *mid: the ball is in the middle part of a long wall; *flick: the target is a
// 45 deg "flick" toward their goal (+1 / -1) rather than a heading along the wall (0).
static double trap_heading(const Field *f, const World *w, Vec2 self, double psi, Vec2 ball, Vec2 u, int corner, int nudge,
                           double *sign, int *mid, int *flick) {
    if (nudge) {
        // Nudge into their goal
        Vec2 goal = field_goal_mouth_centre(f, 0);
        double inner = ball.y >= f->mid_y ? -M_PI / 2 : M_PI / 2, s = wrap(inner - psi) >= 0 ? 1.0 : -1.0;
        *mid = 0;
        *flick = (int)s;
        *sign = s;
        return atan2(goal.y - self.y, goal.x - self.x) + s * M_PI / 4;
    }
    if (corner) {
        double side = fabs(u.x) > 0.5 ? (ball.y >= f->mid_y ? M_PI / 2 : -M_PI / 2) : (ball.x >= 0.5 * (f->min.x + f->max.x) ? 0.0 : M_PI);
        *mid = 0;
        *flick = 0;
        *sign = wrap(side - psi) >= 0 ? 1.0 : -1.0;
        return side;
    }
    if (fabs(u.x) > 0.5) {
        // Ball on an end wall: flick toward their goal if that is within half a turn, else turn out along the wall
        Vec2 goal = field_goal_mouth_centre(f, 0);
        double out = ball.y >= f->mid_y ? M_PI / 2 : -M_PI / 2, s = wrap(out - psi) >= 0 ? 1.0 : -1.0;
        double goal_angle = atan2(goal.y - self.y, goal.x - self.x);
        double flick_a = goal_angle + M_PI / 4, flick_b = goal_angle - M_PI / 4;
        double turn_a = turn_left(flick_a, psi, s), turn_b = turn_left(flick_b, psi, s);
        *mid = 0;
        *sign = s;
        if (fmin(turn_a, turn_b) <= M_PI) {
            *flick = turn_a <= turn_b ? 1 : -1;
            return turn_a <= turn_b ? flick_a : flick_b;
        }
        *flick = 0;
        return out;
    }

    // Ball on a side wall
    double x0 = f->min.x + f->depth, x1 = f->max.x - f->depth, along = (ball.x - x0) / (x1 - x0);
    double along_wall[2];   // the two headings along the wall (0 or pi), one per turn direction
    for (int k = 0; k < 2; k++) along_wall[k] = cos(psi + (k ? -1.0 : 1.0) * M_PI / 2) >= 0 ? 0.0 : M_PI;
    *mid = along >= WALL_TRAP_END_FRAC && along <= 1.0 - WALL_TRAP_END_FRAC;
    double wanted_x = *mid ? field_inner_x(f, 0) - self.x : (along < 0.5 ? -1.0 : 1.0);

    Vec2 opp_box[4], body[4];
    double gap_now = 1e9;
    if (w->opp.valid) {
        box_corners(w->opp.pos, atan2(w->opp.heading.y, w->opp.heading.x), 0.5 * OPP_L_CM, 0.5 * OPP_L_CM, 0.5 * OPP_W_CM, opp_box);
        body_box(self, psi, body);
        gap_now = box_gap(body, opp_box);
    }

    {
        // Prefer a flick toward their goal if the pivot keeps clear of the walls and the opponent
        Vec2 goal = field_goal_mouth_centre(f, 0);
        double goal_angle = atan2(goal.y - self.y, goal.x - self.x), flick_a = goal_angle + M_PI / 4, flick_b = goal_angle - M_PI / 4;
        double flick_target = cos(flick_a) * u.x + sin(flick_a) * u.y >= cos(flick_b) * u.x + sin(flick_b) * u.y ? flick_a : flick_b;
        double flick_sign = wrap(flick_target - psi) >= 0 ? 1.0 : -1.0, turn = turn_left(flick_target, psi, flick_sign);
        double wall_start = 1e9, wall_min = 1e9, opp_gap = 1e9;
        for (int i = 0; i <= 9; i++) {
            Vec2 pp;
            double th;
            pivot_pose(self, psi, flick_sign, turn * i / 9.0, &pp, &th);
            body_box(pp, th, body);
            for (int c = 0; c < 4; c++) {
                double wall_dist = field_wall_dist(f, body[c]);
                if (i == 0) wall_start = fmin(wall_start, wall_dist);
                else wall_min = fmin(wall_min, wall_dist);
            }
            if (i > 0 && w->opp.valid) opp_gap = fmin(opp_gap, box_gap(body, opp_box));
        }
        if (wall_min >= fmin(wall_start, WALL_TRAP_WALL_CLEAR_CM) - 1.0
            && (gap_now >= WALL_TRAP_OPP_GAP_CM || opp_gap >= fmin(gap_now, WALL_TRAP_OPP_CLEAR_CM) - 0.5)) {
            *flick = flick_target == flick_a ? 1 : -1;
            *sign = flick_sign;
            return flick_target;
        }
    }
    *flick = 0;

    if (*mid && w->opp.valid) {
        if (gap_now < WALL_TRAP_OPP_GAP_CM) {
            // Opponent close: pick the turn direction whose sweep stays clearest of it
            double gap[2] = {1e9, 1e9}, gap_end[2] = {0, 0};
            int ok[2];
            for (int k = 0; k < 2; k++) {
                double s = k ? -1.0 : 1.0, turn = turn_left(along_wall[k], psi, s);
                for (int i = 1; i <= 9; i++) {
                    Vec2 pp;
                    double th;
                    pivot_pose(self, psi, s, turn * i / 9.0, &pp, &th);
                    body_box(pp, th, body);
                    gap_end[k] = box_gap(body, opp_box);
                    gap[k] = fmin(gap[k], gap_end[k]);
                }
                ok[k] = gap[k] >= fmin(gap_now, WALL_TRAP_OPP_CLEAR_CM) - 0.5;
            }
            if (ok[0] != ok[1] || !ok[0]) {
                int k = ok[0] != ok[1] ? (ok[0] ? 0 : 1)
                                       : (fabs(gap[0] - gap[1]) > 0.5 ? (gap[0] > gap[1] ? 0 : 1) : (gap_end[0] >= gap_end[1] ? 0 : 1));
                *sign = k ? -1.0 : 1.0;
                return along_wall[k];
            }
        }
    }

    // Default: turn to the along-wall heading that points the way we want the ball to go
    int k = cos(along_wall[0]) * wanted_x >= cos(along_wall[1]) * wanted_x ? 0 : 1;
    *sign = k ? -1.0 : 1.0;
    return along_wall[k];
}

// One non-finite number from vision (a bad homography division, a corrupt blob) must cost one frame,
// not poison the filters / ball memory for the rest of the match.
static int vec_is_finite(Vec2 v) { return isfinite(v.x) && isfinite(v.y); }

static void sanitize_agent(Agent *a, int robot) {
    if (!vec_is_finite(a->vel)) a->vel = (Vec2){0, 0};
    if (a->valid && (!vec_is_finite(a->pos) || (robot && (!vec_is_finite(a->heading) || (a->heading.x == 0 && a->heading.y == 0))))) {
        a->valid = 0;
        a->lost_frames = a->lost_frames > 0 ? a->lost_frames : 1;
    }
}

// ============================================================================
// The brain: one frame
// ============================================================================

void brain_step(Brain *b, const World *w_in, Motion *out, BrainDbg *dbg) {
    Motion motion = {0, 0};
    int tpath_driving = 0;   // the time-optimal planner is steering: it keeps its own distance from the ball
    BrainDbg info;
    memset(&info, 0, sizeof info);
    info.trap_kind = -1;

    World w_clean = *w_in;
    const World *w = &w_clean;
    // Only OUR heading is used (the opponent heading may legitimately be (0,0)).
    // NB keep comments on their OWN line here: a trailing comment once swallowed the ball call below.
    sanitize_agent(&w_clean.self, 1);
    sanitize_agent(&w_clean.opp, 0);
    sanitize_agent(&w_clean.ball, 0);
    if (!isfinite(w_clean.now)) {
        w_clean.now = b->have_plan ? b->plan_t : 0.0;
    }
    double now = w->now;
    if (b->last_step_t <= 0 || now - b->last_step_t > 1.0 || now < b->last_step_t) {   // first frame, or play resumed after a pause / reset
        b->kick_arm_t = now > 0 ? now : 1e-9;
        b->charge_t0 = 0;
        b->recover_until = 0;
        b->stall_t0 = 0;
    }
    b->last_step_t = now;
    swing_update(b, now);
    swing_adapt_update(b, w, now);
    Field f = field_from_world(w);

    // ---- self lost: hold the last command briefly, then stop (cannot steer without a pose) ----
    if (w->self.valid) b->last_self_t = now;
    if (!w->self.valid) {
        double lost_for = b->last_self_t >= 0 ? now - b->last_self_t : 0.0;
        int trap_hold = b->have_plan && b->plan.kind == PLAN_WALL_TRAP && lost_for < WALL_TRAP_SELF_LOST_HOLD_S;
        if (b->last_self_t >= 0 && lost_for < 0.3 && !(trap_hold && b->phase == PHASE_ALIGN && b->trap_fix == 1)) {
            motion = b->last_motion;
        } else if (trap_hold) {
            motion = (Motion){0, 0};
        } else if (b->have_last_pose && lost_for < 3.0 && field_wall_dist(&f, b->last_pos) < 25.0) {
            // Lost near the board edge (real log: the jersey half off the rectified image at the boundary
            // = invisible for up to 20 s, and the brain just stood still). Blind recovery: creep toward
            // the board centre (forward or reverse, whichever the last known heading says is inward).
            // SHORT: two 0.6 s pulses (~20 cm), then wait. It ran for 8 s (~85 cm): with someone merely standing in front of the camera the robot backed right off the board (lab 2026-12-07 21:57).
            double cycle = fmod(lost_for - 0.3, 1.5);
            if (cycle < 0.6) {
                double toward_centre = cos(b->last_psi) * (0.5 * (f.min.x + f.max.x) - b->last_pos.x)
                                     + sin(b->last_psi) * (f.mid_y - b->last_pos.y);
                motion.v = toward_centre >= 0 ? 18.0 : -18.0;
            }
            info.recovering = 1;
            info.recover_kind = 3;
        }
        *out = motion;
        if (dbg) *dbg = info;
        return;
    }

    // ---- pose correction ----
    // Measured (config.h): the tracked blob sits BLOB_BEHIND_AXLE_CM behind the axle (the pivot, and the
    // point the planner reasons about) and its axis is HEADING_BIAS_RAD off the drive direction.
    // env ROBO_NOPOSECORR=1 disables (A/B on the robot).
    double psi = atan2(w->self.heading.y, w->self.heading.x);
    if (vec2_len(w->self.heading) < 1e-6) psi = 0;
    if (vec2_len(w->self.heading) >= 1e-6) {
        b->vh_i = (b->vh_i + 1) % HIT_HIST;
        b->vh_t[b->vh_i] = now;
        b->vh_psi[b->vh_i] = psi;
    }
    static int pose_correction = -1;
    if (pose_correction < 0) {
        const char *env = getenv("ROBO_NOPOSECORR");
        pose_correction = !(env && env[0] == '1');
    }
    if (pose_correction) psi += HEADING_BIAS_RAD;
    // HEADING KALMAN FILTER: predict with the turn we commanded one delay ago, correct with the camera. On past logs: 1.16 deg RMS against 1.82 for the raw camera heading, and 4.6 against 7.6 deg when
    // looking 0.2 s ahead (a filter on the camera alone cannot see a turn that has been commanded but not yet happened). env ROBO_KF=0 switches it off.
    {
        static int kf_on = -1;
        if (kf_on < 0) {
            const char *env = getenv("ROBO_KF");
            kf_on = env ? (env[0] != '0') : CTRL_KF;
        }
        if (kf_on && vec2_len(w->self.heading) >= 1e-6) {
            double dt = now - b->kf_t, w_cmd = 0;
            if (b->kf_t <= 0 || dt <= 0 || dt > 0.2) {
                b->kf_psi = psi;
                b->kf_p = 0.01;
            } else {
                double best = -1e18, want = now - PLAN_CMD_DELAY_S;   // newest command already acting on the wheels
                for (int i = 0; i < HIT_HIST; i++)
                    if (b->cw_t[i] > 0 && b->cw_t[i] <= want && b->cw_t[i] > best) {
                        best = b->cw_t[i];
                        w_cmd = b->cw_w[i];
                    }
                double pred = b->kf_psi + w_cmd * dt;
                double q = env_double("ROBO_KF_Q", KF_Q_BASE) * dt, qw = env_double("ROBO_KF_QT", KF_Q_TURN) * fabs(w_cmd) * dt;
                double p = b->kf_p + q * q + qw * qw;
                double innov = wrap(psi - pred), gain = p / (p + KF_R_RAD * KF_R_RAD);
                if (fabs(innov) > 0.5) {   // far off: the camera or the model jumped, trust the camera
                    gain = 1.0;
                    p = 0.01;
                }
                b->kf_psi = wrap(pred + gain * innov);
                b->kf_p = (1.0 - gain) * p;
            }
            b->kf_t = now;
            psi = b->kf_psi;
        }
    }
    Vec2 self = w->self.pos;
    if (pose_correction) {
        self.x += BLOB_BEHIND_AXLE_CM * cos(psi);
        self.y += BLOB_BEHIND_AXLE_CM * sin(psi);
    }
    b->last_pos = self;
    b->last_psi = psi;
    b->have_last_pose = 1;

    // What vision says; the delay model (mpc_observe) must see this, not the predicted pose
    Vec2 self_meas = self;
    double psi_meas = psi;
    {
        // Steer from the pose the robot will have when this frame's command takes effect
        static int predict = -1;
        if (predict < 0) {
            const char *env = getenv("ROBO_PREDICT");
            predict = env ? (env[0] != '0') : CTRL_PREDICT;
        }
        if (predict) {
            Vec2 pred_pos;
            double pred_psi, pred_w;
            mpc_predict_pose(&b->mpc, now, self, psi, &pred_pos, &pred_psi, &pred_w);
            self = pred_pos;
            static double coast = -1;
            if (coast < 0) {
                const char *env = getenv("ROBO_COAST_S");
                coast = env ? atof(env) : CTRL_PRED_COAST_S;
            }
            // Heading used for control = where the robot would stop turning if we commanded "stop" now
            psi = pred_psi + pred_w * coast;
        }
    }
    World w_pred = *w;
    w_pred.self.pos = self;
    w_pred.self.heading = (Vec2){cos(psi), sin(psi)};

    // ---- alpha-beta velocity of the ball and the opponent ----
    // (Vision velocity = 1-frame difference: noisy, see abfilter.h); positions stay as measured
    {
        static int ab_on = -1;
        if (ab_on < 0) {
            const char *env = getenv("ROBO_ABFILTER");
            ab_on = env ? (env[0] != '0') : CTRL_ABFILTER;
        }
        if (ab_on) {
            Vec2 filtered_pos;
            Vec2 ball_vel = ab_update(&b->ab_ball, now, w->ball.valid, w->ball.pos, &filtered_pos);
            if (w->ball.valid) w_pred.ball.vel = ball_vel;
            Vec2 opp_vel = ab_update(&b->ab_opp, now, w->opp.valid, w->opp.pos, &filtered_pos);
            if (w->opp.valid) w_pred.opp.vel = opp_vel;
        }
    }
    w = &w_pred;

    // ---- opponent memory: bridge short dropouts with the last sighting (extrapolated, capped) so a replan never forgets it is there ----
    World w_mem = *w;
    if (w->opp.valid) {
        b->opp_last = w->opp.pos;
        b->opp_last_vel = w->opp.vel;
        b->opp_last_t = now;
        b->opp_seen = 1;
    } else if (b->opp_seen && now - b->opp_last_t < 1.0) {
        double age = now - b->opp_last_t, speed = hypot(b->opp_last_vel.x, b->opp_last_vel.y);
        double extrapolate_t = speed > 1e-6 ? fmin(age, 0.5) : 0.0;
        w_mem.opp.valid = 1;
        w_mem.opp.pos = (Vec2){b->opp_last.x + b->opp_last_vel.x * extrapolate_t, b->opp_last.y + b->opp_last_vel.y * extrapolate_t};
        w_mem.opp.vel = b->opp_last_vel;
    }
    w = &w_mem;

    // ---- opponent speed estimate ----
    // How fast has it actually been moving? (median of 3 speeds, each over >= 0.4 s of position change,
    // with a slowly decaying maximum). A parked defender is then no longer assumed to reach the ball at
    // 40 cm/s, so we attack instead of holding the block line; a chaser keeps the high estimate and keeps
    // us careful.
    {
        static int opp_adapt = -1;
        if (opp_adapt < 0) {
            const char *env = getenv("ROBO_OPP_ADAPT");
            opp_adapt = env ? (env[0] != '0') : CTRL_OPP_ADAPT;
        }
        if (opp_adapt && !b->opp_speed_fixed) {
            double dt_est = b->opp_est_t > 0 ? now - b->opp_est_t : 0.0;
            b->opp_est_t = now;
            if (dt_est > 0 && dt_est < 1.0) b->opp_vmax *= exp(-dt_est / OPP_SPEED_DECAY_S);
            if (w->opp.valid) {
                if (b->opp_sample_t <= 0 || now - b->opp_sample_t > 2.0) {
                    b->opp_sample_t = now;
                    b->opp_sample_pos = w->opp.pos;
                    b->opp_n_samples = 0;
                } else if (now - b->opp_sample_t >= 0.4) {
                    double sample = dist(w->opp.pos, b->opp_sample_pos) / (now - b->opp_sample_t);
                    if (sample > 120.0) sample = 120.0;
                    b->opp_sample_t = now;
                    b->opp_sample_pos = w->opp.pos;
                    if (b->opp_n_samples < 3) {
                        b->opp_speed_samples[b->opp_n_samples++] = sample;
                    } else {
                        b->opp_speed_samples[0] = b->opp_speed_samples[1];
                        b->opp_speed_samples[1] = b->opp_speed_samples[2];
                        b->opp_speed_samples[2] = sample;
                    }
                    if (b->opp_n_samples == 3) {
                        double s0 = b->opp_speed_samples[0], s1 = b->opp_speed_samples[1], s2 = b->opp_speed_samples[2];
                        double median = fmax(fmin(s0, s1), fmin(fmax(s0, s1), s2));
                        if (median > b->opp_vmax) b->opp_vmax = median;
                    }
                }
            }
            b->opp_speed = clamp(b->opp_vmax, env_double("ROBO_OPP_MIN", OPP_SPEED_MIN_CMPS), OPP_SPEED_MAX_CMPS);
        }
    }

    // ---- lost-ball memory -> ball estimate ----
    ballmem_update(&b->ball_mem, &f, now, w->ball.valid, w->ball.pos, w->ball.vel, self, w->self.heading, w->opp.valid, w->opp.pos);
    Vec2 ball = b->ball_mem.est;
    int confident = (b->ball_mem.state == BALL_VISIBLE) || b->ball_mem.sigma < 25.0;
    info.ball_state = b->ball_mem.state;

    int handled = 0;

    // ---- pushed outside the allowed area (e.g. rammed into a protrusion): leave promptly, nothing else matters ----
    if (!field_robot_ok(&f, self, 6.0)) {
        Vec2 target = {clamp(self.x, f.min.x + f.depth + 16, f.max.x - f.depth - 16), clamp(self.y, f.min.y + 16, f.max.y - 16)};
        int arrived;
        int gear = b->gear;
        motion = steer_to_point(self, psi, target, &gear, 0, 25.0, 3.0, &arrived);
        b->gear = gear;
        info.recovering = 1;
        info.recover_kind = 1;
        b->last_override_t = now;
        info.target = target;
        handled = 1;
    }

    // ---- stall recovery (commanded to move, did not): back off briefly ----
    // NOT against the opponent: pushing head to head looks like a stall, and backing off gave them the ball (log 20261207_221922: we reversed 36 % of the time spent in clashes)
    if (settings()->clash && w->opp.valid && dist(self, w->opp.pos) < OPP_CONTACT_CM) {
        b->recover_until = 0;
        b->stall_t0 = 0;
    }
    if (!handled && now < b->recover_until) {
        // direction fixed at detection time: taken from the last command, it flipped sign every frame (the "back-off" never backed off)
        motion = (Motion){b->recover_v, 0};
        info.recovering = 1;
        info.recover_kind = 2;
        b->last_override_t = now;
        handled = 1;
    }

    if (!handled) {
        // stuck = told to drive for most of the window, yet neither moved NOR turned
        b->stall_frames++;
        if (fabs(b->last_motion.v) > 10.0) b->stall_driving++;
        if (b->stall_t0 == 0 || now - b->stall_t0 > 1.5) {
            // TODO: remove this when we have a smarter stall handler
            if (b->stall_t0 > 0 && fabs(b->last_motion.v) > 10.0 && dist(self, b->stall_ref) < 2.0
                && fabs(wrap(psi - b->stall_heading)) < 0.25 && b->stall_driving * 10 >= b->stall_frames * 7
                && !(b->have_plan && b->plan.kind == PLAN_WALL_TRAP && b->phase != PHASE_TRANSIT)) {
                b->recover_until = now + 0.7;
                b->recover_v = b->last_motion.v >= 0 ? -25.0 : 25.0;
                b->have_plan = 0;
            }
            b->stall_t0 = now;
            b->stall_ref = self;
            b->stall_heading = psi;
            b->stall_frames = b->stall_driving = 0;
        }

        // ---- plan (with hysteresis; frozen near the ball) ----
        PlanIn plan_in = plan_defaults(w);
        plan_in.ball_pos = ball;
        plan_in.opp_speed = b->opp_speed;
        Plan candidate;
        int plan_found = plan_shot(&plan_in, &candidate);
        double ball_dist = dist(self, ball);
        int final_phase = (b->phase == PHASE_ALIGN || b->phase == PHASE_STRIKE || b->phase == PHASE_FOLLOW);
        int ball_moved = b->have_plan && dist(ball, b->plan_ball) > (final_phase ? 6.0 : 8.0);
        // The ball moving is the strike working: do not replan mid-carry (the strike phase releases by itself)
        if (b->phase == PHASE_STRIKE && b->have_plan) ball_moved = 0;
        {
            // MPC mode: stand still for the FOLLOW time after a strike (do not push the ball on with the new approach)
            static int mpc_follow = -1;
            if (mpc_follow < 0) {
                const char *env = getenv("ROBO_MPC");
                mpc_follow = env ? (env[0] != '0') : CTRL_MPC;
            }
            if (mpc_follow && b->phase == PHASE_FOLLOW && b->have_plan && now - b->phase_t < 0.25) ball_moved = 0;
        }
        int timer_replan = !final_phase && now - b->plan_t > 1.5 && plan_found;
        if (timer_replan && b->have_plan && !ball_moved) {
            // The 1.5 s refresh rebuilt the approach path from wherever the robot happened to be (and, near
            // the strike pose, from a leg too short to curve): keep the plan while the new one is the same shot.
            // Default OFF: sim shows it slows the non-curve baseline (9.0 -> 9.6 s) and is noisy against the defender
            static int stable = -1;
            if (stable < 0) {
                const char *env = getenv("ROBO_PLAN_STABLE");
                stable = env ? (env[0] != '0') : 0;
            }
            double angle_change = fabs(wrap(atan2(candidate.push_dir.y, candidate.push_dir.x) - atan2(b->plan.push_dir.y, b->plan.push_dir.x)));
            int opp_same = (!plan_in.opp_valid && !b->plan_opp_valid)
                        || (plan_in.opp_valid && b->plan_opp_valid && dist(plan_in.opp_pos, b->plan_opp) < 20.0);
            if (stable && candidate.kind == b->plan.kind && dist(candidate.strike_pos, b->plan.strike_pos) < 6.0 && angle_change < 0.10 && opp_same) {
                b->plan_t = now;
                timer_replan = 0;
            }
        }
        if (!b->have_plan || ball_moved
            || (!final_phase && plan_found && candidate.cost < 0.8 * b->plan_cost && candidate.kind != b->plan.kind)
            || timer_replan) {
            if (!(final_phase && b->have_plan && !ball_moved)) new_plan(b, &plan_in, candidate, plan_found, now);
        }
        (void)ball_dist;

        // ---- role ----
        RoleIn role_in;
        memset(&role_in, 0, sizeof role_in);
        role_in.f = f;
        role_in.now = now;
        role_in.ball_valid = w->ball.valid;
        role_in.ball_confident = confident;
        role_in.ball = ball;
        role_in.self = self;
        role_in.opp_valid = w->opp.valid;
        role_in.opp = w->opp.pos;
        role_in.t_us = b->have_plan ? b->plan.t_us : 99.0;
        role_in.opp_speed = b->opp_speed;
        Vec2 block_target;
        Role role = role_step(&b->role, &role_in, &block_target);
        info.role = role;
        info.zone = b->role.zone;
        info.phase = b->phase;
        info.plan_kind = b->have_plan ? b->plan.kind : PLAN_NONE;

        // ---- defence FSM (defence.c): when it is active it owns the motion this frame ----
        static int defence_on = -1;
        if (defence_on < 0) {
            const char *env = getenv("ROBO_DEFENCE");
            defence_on = env ? (env[0] != '0') : DEF_ENABLE;
        }
        int defence_owns = 0;
        if (defence_on) {
            // The ball estimate (ballmem) stands in for the ball position; the velocity is the filtered one
            World defence_world = *w;
            defence_world.ball.pos = ball;
            defence_world.ball.valid = w->ball.valid;
            defence_owns = defence_step(&b->defence, &defence_world, &f, b->opp_speed, &motion, &info.target);
        }
        if (defence_owns && !b->defence_was_active) {
            // Taking over from the attack logic: forget the plan so it restarts cleanly afterwards
            b->have_plan = 0;
            b->phase = PHASE_TRANSIT;
            b->fallback_phase = 0;
        }
        b->defence_was_active = defence_owns;
        info.defence = b->defence.state;
        info.ball_est = ball;
        info.ball_vel_filt = w->ball.vel;
        info.opp_vel_filt = w->opp.vel;
        info.self_pred = self;
        info.psi_pred = psi;
        info.own_at_low_x = f.own_at_low_x;
        info.opp_speed = b->opp_speed;
        info.defence_steer = b->defence.steer_point;
        info.defence_pushing = b->defence.pushing;

        // BLITZ (env ROBO_BLITZ=1; 2 = also instead of the BLOCK role): one continuous full-speed controller for any ball it can get behind. Walls and unseen balls stay with the routines below.
        static int blitz_mode = -1;
        if (blitz_mode < 0) {
            const char *env = getenv("ROBO_BLITZ");
            blitz_mode = env ? atoi(env) : CTRL_BLITZ;
        }
        // GUARD (env ROBO_GUARD=1): the new defence (guard.c). It decides by who reaches the ball first; use it with ROBO_DEFENCE=0.
        static int guard_on = -1;
        if (guard_on < 0) {
            const char *env = getenv("ROBO_GUARD");
            guard_on = env ? (env[0] != '0') : CTRL_GUARD;
        }
        int guard_owns = 0;
        if (guard_on && !defence_owns) {
            GuardIn gin = {f, now, self, psi, b->last_motion.v, w->ball.valid || confident, ball, w->ball.vel, w->opp.valid, w->opp.pos, w->opp.vel, w->opp.heading};
            gin.opp_speed = b->opp_speed_fixed ? b->opp_speed : fmax(b->opp_vmax, 1.0);
            Motion gm;
            if (guard_step(&b->guard, &gin, &gm, &info.target)) {
                motion = gm;
                guard_owns = 1;
                b->have_plan = 0;
                b->phase = PHASE_TRANSIT;
                b->fallback_phase = 0;
            }
        }
        b->guard_active = guard_owns;
        // ONE decider: with the new defence on and not asking to defend, the old planner's BLOCK role must not park us (it did, for balls near walls: it waited at a blocking spot while guard.c said attack)
        if (guard_on && !guard_owns && !defence_owns && role == ROLE_BLOCK && settings()->one_defender) {
            role = ROLE_CONTEST;
            info.role = role;
        }
        int blitz_owns = 0;
        if (blitz_mode > 0 && !defence_owns && !guard_owns && confident && (role == ROLE_ATTACK || role == ROLE_CONTEST || role == ROLE_CLEAR || (blitz_mode > 1 && role == ROLE_BLOCK))
            && blitz_can_take(&f, ball, b->blitz_active) && !(b->have_plan && b->plan.kind == PLAN_WALL_TRAP && b->phase == PHASE_STRIKE)) {
            BlitzIn bin = {f, now, self, psi, b->last_motion.v, w->ball.valid, ball, w->ball.vel, w->opp.valid, w->opp.pos, w->opp.vel, swing_enabled()};
            bin.opp_still_s = guard_on ? b->guard.opp_still_s : 0.0;
            bin.seen_ok = w->ball.valid;
            bin.self_seen = self_meas;
            bin.psi_seen = psi_meas;
            if (!b->blitz_active) {
                b->blitz.mode = 0;
                b->blitz.stall_t0 = 0;
                b->blitz.mode_t = now;
            }
            motion = blitz_control(&b->blitz, &bin);
            if (b->blitz.kick) {
                b->blitz.kick = 0;
                if (b->swing_stage == 0) swing_fire(b, now, 0);
            }
            blitz_owns = 1;
            b->have_plan = 0;
            b->phase = PHASE_TRANSIT;
            b->fallback_phase = 0;
            info.target = ball;
        }
        b->blitz_active = blitz_owns;

        if (defence_owns || blitz_owns || guard_owns) {
            // motion already set
        } else if ((role == ROLE_ATTACK || role == ROLE_CONTEST || role == ROLE_CLEAR
             || (b->plan.kind == PLAN_WALL_TRAP && (b->phase == PHASE_ALIGN || (b->phase == PHASE_STRIKE && b->trap_stage >= 1) || dist(self, ball) < trap_leash(&b->plan, ball))))
            && b->have_plan && b->plan.kind != PLAN_NONE) {
            Plan *plan = &b->plan;
            int arrived;
            switch (b->phase) {

            // ======== TRANSIT: get to the strike pose ========
            case PHASE_TRANSIT: {
                info.approach = 4;   // overwritten below when TIME_PATH / MPC / field / curve takes the frame
                if (plan->kind == PLAN_WALL_TRAP && w->ball.valid
                    && ball_near_funnel(w->ball.pos, self_meas, psi_meas, WALL_TRAP_CARRY_START_CM, WALL_TRAP_CARRY_START_CM)) {
                    trap_start_strike(b, now, ball);
                    b->trap_near_t = now;
                    if (plan->trap_nudge || trap_along_wall(plan)) trap_start_carry(b, &f, now, self);
                    motion = (Motion){0, 0};
                    break;
                }
                {
                    // TIME-OPTIMAL APPROACH, NO PIVOTS (tpath.c): plan arcs from the current pose to the "ready to shoot" pose and hand straight over to STRIKE there. env ROBO_TPATH=1.
                    static int tpath_on = -1;
                    if (tpath_on < 0) {
                        const char *env = getenv("ROBO_TPATH");
                        tpath_on = env ? (env[0] != '0') : CTRL_TPATH;
                    }
                    if (tpath_on && (plan->kind == PLAN_DIRECT || plan->kind == PLAN_BANK) && !plan->reverse && !plan->unstick) {
                        Vec2 u = plan->push_dir;
                        double gate_cm = env_double("ROBO_TPATH_GATE", TPATH_GATE_CM), gate_lat = env_double("ROBO_TPATH_LAT", TPATH_ENTRY_LAT_CM);
                        double entry_head = env_double("ROBO_TPATH_HEAD", TPATH_ENTRY_HEAD_RAD);   // how far off the shot line the robot may point when STRIKE takes over
                        // The run-up must FIT: with the ball near our end a long gate put the ready pose inside the wall, the planner found no route and the old stop-and-pivot driver took over (log 20261206_200344, kicks 3 and 8)
                        while (gate_cm > TPATH_GATE_MIN_CM && !field_robot_ok(&f, (Vec2){ball.x - u.x * gate_cm, ball.y - u.y * gate_cm}, TPATH_WALL_CM + 1.0)) gate_cm -= 2.0;
                        Vec2 ready = {ball.x - u.x * gate_cm, ball.y - u.y * gate_cm};
                        double ready_psi = atan2(u.y, u.x), head_off = fabs(wrap(ready_psi - psi));
                        double along = (self.x - ball.x) * u.x + (self.y - ball.y) * u.y, lat = fabs(-(self.x - ball.x) * u.y + (self.y - ball.y) * u.x);
                        // ready: at the pose, or already inside the corridor between it and the ball
                        if ((dist(self, ready) < TPATH_GOAL_CM + 1.0 && lat < gate_lat && head_off < fmin(TPATH_GOAL_RAD + 0.05, entry_head))
                            || (along < -9.0 && along > -gate_cm - 6.0 && lat < gate_lat && head_off < entry_head)) {
                            b->phase = PHASE_STRIKE;
                            b->phase_t = now;
                            b->strike_ball_start = ball;
                            b->in_contact = 0;
                            b->gear = 1;
                            b->tp_handover = now;
                            b->tp_handover_off = head_off;
                            motion = (Motion){TPATH_V_SLOW, clamp(2.2 * wrap(ready_psi - psi), -2.0, 2.0)};
                            break;
                        }
                        // commit to forward/reverse for TPATH_GEAR_HOLD_S: replanning from scratch every frame otherwise flips the gear each frame and the robot stands still (seen 35 s in the sim)
                        int hold = (b->tp_gear && now - b->tp_gear_t < TPATH_GEAR_HOLD_S) ? b->tp_gear : 0;
                        static int straight_arcs = -1;
                        if (straight_arcs < 0) {
                            const char *env = getenv("ROBO_TPATH_STRAIGHT");
                            straight_arcs = env ? atoi(env) : TPATH_STRAIGHT_ARCS;
                        }
                        // the path must END inside what the hand-over accepts, or the robot would hover at a pose the check rejects
                        TpathIn tp_in = {f, ball, u, w->opp.valid, w->opp.pos, straight_arcs, fmin(TPATH_GOAL_RAD, 0.8 * entry_head), hold};
                        TpathOut tp_out;
                        int tp_ok = tpath_plan(&tp_in, self, psi, ready, ready_psi, b->last_motion, &tp_out);
                        b->tp_calls++;
                        b->tp_found += tp_ok;
                        if (tp_ok) {
                            motion = tp_out.first;
                            int gear_now = motion.v > 0 ? 1 : -1;
                            if (gear_now != b->tp_gear || now - b->tp_gear_t > 2.0) {
                                b->tp_gear = gear_now;
                                b->tp_gear_t = now;
                            }
                            tpath_driving = 1;
                            info.approach = 5;
                            info.target = tp_out.n > 3 ? tp_out.pts[3] : ready;
                            if (getenv("TPATH_DEBUG")) fprintf(stderr, "tpath: eta %.2f s, %d nodes, cmd v=%.0f w=%.1f\n", tp_out.time_s, tp_out.expanded, motion.v, motion.w);
                            break;
                        }
                        // no pivot-free route (e.g. ball against a wall): fall through to the old approach
                    }
                }
                {
                    // Receding-horizon approach (mpc.c): one continuous behaviour from "anywhere" to "on the
                    // shot line, aligned, moving" - no waypoint stop, no pivot state
                    static int mpc_on = -1;
                    if (mpc_on < 0) {
                        const char *env = getenv("ROBO_MPC");
                        mpc_on = env ? (env[0] != '0') : CTRL_MPC;
                    }
                    if (mpc_on && !plan->reverse) {
                        MpcIn mpc_in;
                        memset(&mpc_in, 0, sizeof mpc_in);
                        mpc_in.f = f;
                        mpc_in.self = self;
                        mpc_in.psi = psi;
                        mpc_in.ball = ball;
                        mpc_in.push_dir = plan->push_dir;
                        mpc_in.strike_pos = plan->strike_pos;
                        mpc_in.ball_vel = w->ball.vel;
                        mpc_in.opp_valid = w->opp.valid;
                        mpc_in.opp_pos = w->opp.pos;
                        mpc_in.opp_vel = w->opp.vel;
                        MpcOut mpc_out;
                        Motion mpc_motion = mpc_step(&b->mpc, &mpc_in, now, &mpc_out);
                        if (mpc_out.ok) {
                            info.target = mpc_out.guide;
                            info.approach = 1;
                            motion = mpc_motion;
                            if (mpc_out.ready) {
                                b->phase = PHASE_STRIKE;
                                b->phase_t = now;
                                b->strike_ball_start = ball;
                                b->in_contact = 0;
                                b->gear = 1;
                            }
                            break;
                        }
                    }
                }

                // Vector-field approach
                int field_used = 0;
                {
                    static int field_on = -1;
                    if (field_on < 0) {
                        const char *env = getenv("ROBO_FIELD");
                        field_on = env ? (env[0] != '0') : CTRL_FIELD;
                    }
                    int opp_near = w->opp.valid && dist(w->opp.pos, ball) < CTRL_FIELD_OPP_CLEAR_CM;
                    if (field_on && !plan->reverse && plan->kind == PLAN_DIRECT && !opp_near) {
                        int done = 0, orbiting = 0, infeasible = 0;
                        double heading = field_heading(b, &f, self, psi, ball, plan->push_dir, &done, &orbiting, &infeasible);
                        if (!infeasible) {
                            field_used = 1;
                            Vec2 carrot = {self.x + cos(heading) * 25.0, self.y + sin(heading) * 25.0};
                            info.target = carrot;
                            if (done) {
                                b->phase = PHASE_STRIKE;
                                b->phase_t = now;
                                b->strike_ball_start = ball;
                                b->in_contact = 0;
                                b->gear = 1;
                                motion = steer_curve(self, psi, carrot, CTRL_V_STRIKE, CTRL_CURVE_PIVOT_RAD);
                            } else if (!orbiting && dist(self, ball) < PLAN_STANDOFF_CM - 6.0) {
                                // Too close to the ball and not lined up: hand over to the waypoint driver (it can reverse to restore the standoff)
                                field_used = 0;
                            } else {
                                motion = steer_curve(self, psi, carrot, orbiting ? CTRL_FIELD_ORBIT_V : env_double("ROBO_VCURVE", CTRL_V_CURVE), CTRL_CURVE_PIVOT_RAD);
                            }
                        }
                    }
                }
                if (field_used) { info.approach = 2; break; }

                // Curved approach path
                if (b->curve_ok && b->n_path >= 2) {
                    double rem = 0;
                    double look_ahead = clamp(CTRL_CURVE_LOOK_MIN_CM + 0.4 * fabs(b->last_motion.v), CTRL_CURVE_LOOK_MIN_CM, CTRL_CURVE_LOOK_MAX_CM);
                    Vec2 carrot = path_carrot(b, self, look_ahead, &rem);
                    info.target = carrot;
                    b->path_rem = rem;
                    info.approach = 3;
                    if (rem - b->path_ext < env_double("ROBO_CURVE_ARRIVE", CTRL_CURVE_ARRIVE_CM) && plan->kind == PLAN_WALL_TRAP) {
                        if (trap_commit_ok(plan, self, psi, ball)) {
                            trap_start_strike(b, now, ball);
                            motion = steer_curve(self, psi, carrot, WALL_TRAP_SCOOP_V_CMPS, CTRL_CURVE_PIVOT_RAD);
                        } else {
                            trap_start_fix(b, now, self, psi, 0);
                            motion = (Motion){0, 0};
                        }
                        break;
                    }
                    if (rem - b->path_ext < env_double("ROBO_CURVE_ARRIVE", CTRL_CURVE_ARRIVE_CM)) {
                        // At the strike pose: strike straight away if already aligned and on the shot line, else the old stop-and-pivot
                        Vec2 shot_dir = plan->push_dir;
                        double lateral = fabs((self.x - ball.x) * shot_dir.y - (self.y - ball.y) * shot_dir.x);
                        double heading_err = fabs(wrap(plan->approach_heading - psi));
                        if (getenv("CURVE_DEBUG")) {
                            fprintf(stderr, "curve arrive[cat=%d]: eh=%.0f deg lat=%.1f cm v=%.1f npath=%d -> %s\n",
                                    b->plan_category, heading_err * 57.3, lateral, b->last_motion.v, b->n_path,
                                    (heading_err < env_double("ROBO_CURVE_ALIGN", CTRL_CURVE_ALIGN_RAD) && lateral < env_double("ROBO_CURVE_LAT", CTRL_CURVE_LAT_CM)) ? "STRIKE" : "ALIGN");
                        }
                        if (heading_err < (b->reverse_in ? env_double("ROBO_REVIN_ALIGN", 0.5) : env_double("ROBO_CURVE_ALIGN", CTRL_CURVE_ALIGN_RAD))
                            && lateral < (b->reverse_in ? env_double("ROBO_REVIN_LAT", 6.0) : env_double("ROBO_CURVE_LAT", CTRL_CURVE_LAT_CM))) {
                            b->phase = PHASE_STRIKE;
                            b->phase_t = now;
                            b->strike_ball_start = ball;
                            b->in_contact = 0;
                            b->gear = 1;
                        } else {
                            b->phase = PHASE_ALIGN;
                            b->phase_t = now;
                            b->align_ok = 0;
                        }
                        motion = (Motion){0, 0};
                        if (b->phase == PHASE_STRIKE) motion = steer_curve(self, psi, carrot, CTRL_V_STRIKE, CTRL_CURVE_PIVOT_RAD);
                        break;
                    }
                    motion = steer_curve_gear(b, self, psi, carrot, env_double("ROBO_VCURVE", CTRL_V_CURVE), CTRL_CURVE_PIVOT_RAD);
                    break;
                }

                // Plain waypoint driver
                Vec2 target = plan->wp[b->wp_index];
                info.target = target;
                if (dist(self, target) < CTRL_ARRIVE_CM + (b->wp_index + 1 < plan->nwp ? 4.0 : 0.0)) {
                    if (b->wp_index + 1 < plan->nwp) {
                        b->wp_index++;
                    } else {
                        // Fluid approach (experiment): if we arrive roughly facing the strike direction, go
                        // straight into the strike WITHOUT stopping to pivot (the strike's pure pursuit merges
                        // onto the push line while moving)
                        static double skip_align = -1;
                        if (skip_align < 0) {
                            const char *env = getenv("ROBO_ALIGN_SKIP");
                            skip_align = env ? atof(env) : CTRL_ALIGN_SKIP_RAD;
                        }
                        double heading_err = fabs(wrap(plan->approach_heading - psi));
                        if (plan->kind == PLAN_WALL_TRAP) {
                            if (trap_commit_ok(plan, self, psi, ball)) trap_start_strike(b, now, ball);
                            else trap_start_fix(b, now, self, psi, 0);
                        } else if (heading_err < skip_align) {
                            b->phase = PHASE_STRIKE;
                            b->phase_t = now;
                            b->strike_ball_start = ball;
                            b->in_contact = 0;
                            b->gear = plan->reverse ? -1 : 1;
                        } else {
                            b->phase = PHASE_ALIGN;
                            b->phase_t = now;
                            b->align_ok = 0;
                        }
                    }
                    target = plan->wp[b->wp_index];
                }
                motion = steer_to_point(self, psi, target, &b->gear, 0, env_double("ROBO_VTRANSIT", CTRL_V_TRANSIT), CTRL_ARRIVE_CM * 0.5, &arrived);
                break;
            }

            // ======== ALIGN: pivot to the approach heading at the strike pose ========
            case PHASE_ALIGN: {
                if (plan->kind == PLAN_WALL_TRAP) {
                    motion = trap_fix_step(b, &f, w, self, psi, ball, now);
                    info.target = ball;
                    break;
                }
                double err = wrap(plan->approach_heading - psi);
                motion = pivot(err, align_tol());
                info.target = plan->strike_pos;
                if (fabs(dist(self, plan->strike_pos)) > 12.0) {
                    // Drifted off the strike pose: drive back to it
                    b->phase = PHASE_TRANSIT;
                    b->wp_index = plan->nwp - 1;
                    b->phase_t = now;
                    break;
                }
                if (fabs(err) <= align_tol()) b->align_ok++;
                else b->align_ok = 0;
                // A line-up may never take more than ALIGN_MAX_S (user rule): then go, and let the strike steer while moving. env ROBO_ALIGN_MAX
                if (b->align_ok >= 4 || (now - b->phase_t > 3.0 && fabs(err) < 0.3) || now - b->phase_t > env_double("ROBO_ALIGN_MAX", ALIGN_MAX_S)) {
                    b->phase = PHASE_STRIKE;
                    b->phase_t = now;
                    b->strike_ball_start = ball;
                    b->in_contact = 0;
                    b->gear = plan->reverse ? -1 : 1;
                } else if (now - b->phase_t > 5.0) {
                    b->have_plan = 0;
                }
                break;
            }

            // ======== STRIKE ========
            case PHASE_STRIKE: {
                if (plan->kind == PLAN_WALL_TRAP) {
                    if (b->trap_stage == 3) {
                        Vec2 to_ball = {ball.x - self.x, ball.y - self.y}, centre = {0.5 * (f.min.x + f.max.x), f.mid_y};
                        double len = fmax(hypot(to_ball.x, to_ball.y), 1e-6);
                        Vec2 d = {to_ball.x / len, to_ball.y / len}, c = {centre.x - ball.x, centre.y - ball.y};
                        double along_c = c.x * d.x + c.y * d.y;
                        Vec2 side = {c.x - along_c * d.x, c.y - along_c * d.y};
                        double side_len = fmax(hypot(side.x, side.y), 1e-6);
                        Vec2 aim = {ball.x + side.x / side_len * 6.0 + d.x * 20.0, ball.y + side.y / side_len * 6.0 + d.y * 20.0};
                        motion = steer_curve(self, psi, aim, UNSTICK_V_CMPS, CTRL_CURVE_PIVOT_RAD);
                        info.target = aim;
                        if (now - b->trap_t > WALL_TRAP_POKE_S) {
                            b->trap_tries = 0;
                            b->phase = PHASE_FOLLOW;
                            b->phase_t = now;
                            motion = (Motion){0, 0};
                        }
                        break;
                    }
                    if (trap_along_wall(plan) && b->trap_stage == 0) {
                        Vec2 u = plan->push_dir, line_point = {b->plan_ball.x + plan->line_off.x, b->plan_ball.y + plan->line_off.y};
                        double along = (self.x - line_point.x) * u.x + (self.y - line_point.y) * u.y;
                        if (b->trap_progress_t < b->phase_t) {
                            b->trap_progress_t = now;
                            b->trap_progress_dist = along;
                        }
                        if (along > b->trap_progress_dist + WALL_TRAP_STALL_CM) {
                            b->trap_progress_dist = along;
                            b->trap_progress_t = now;
                        }
                        double left = plan->trap_kind == TRAP_CORNER ? fabs(ball.x - field_inner_x(&f, 0)) : fabs(ball.y - f.mid_y);
                        double turn_at = plan->trap_kind == TRAP_CORNER ? WALL_TRAP_CORNER_TURN_CM : f.goal_half_width;
                        int stalled = now - b->trap_progress_t > WALL_TRAP_NOPROG_S;
                        int at_funnel = w->ball.valid && ball_near_funnel(w->ball.pos, self_meas, psi_meas, WALL_TRAP_CARRY_START_CM, WALL_TRAP_CARRY_START_CM);
                        if (at_funnel) b->trap_near_t = now;
                        if (at_funnel && (left < turn_at || stalled)) {
                            trap_start_carry(b, &f, now, self);
                        } else if (stalled || now - b->phase_t > CTRL_STRIKE_TIMEOUT_S) {
                            trap_start_fix(b, now, self, psi, 1);
                            motion = (Motion){0, 0};
                            break;
                        } else {
                            Vec2 look_ahead = {line_point.x + u.x * (along + 25.0), line_point.y + u.y * (along + 25.0)};
                            motion = steer_curve(self, psi, look_ahead, WALL_TRAP_SCOOP_V_CMPS, CTRL_CURVE_PIVOT_RAD);
                            info.target = look_ahead;
                            break;
                        }
                    }
                    // ---- wall trap: press the ball into the wall until it stops moving, then pivot it out ----
                    Vec2 n = {-plan->push_dir.x, -plan->push_dir.y};
                    double wall_dist = n.y > 0.5 ? self.y - f.min.y
                                     : (n.y < -0.5 ? f.max.y - self.y
                                     : (n.x > 0 ? self.x - (f.min.x + f.depth) : (f.max.x - f.depth) - self.x));
                    if (b->trap_stage == 0) {
                        if (b->trap_progress_t < b->phase_t) {
                            b->trap_progress_t = now;
                            b->trap_progress_dist = wall_dist;
                        }
                        if (wall_dist < b->trap_progress_dist - WALL_TRAP_STALL_CM) {
                            b->trap_progress_dist = wall_dist;
                            b->trap_progress_t = now;
                        }
                        if (now - b->trap_progress_t > WALL_TRAP_NOPROG_S) {
                            // No more progress toward the wall: the ball is trapped, start the pivot
                            b->trap_stage = 1;
                            b->trap_t = now;
                            b->trap_turn_t = now;
                            b->trap_last_psi = psi;
                            b->trap_target = trap_heading(&f, w, self, psi, ball, plan->push_dir, plan->trap_corner, plan->trap_nudge, &b->trap_sign, &b->trap_mid, &b->trap_flick);
                        } else {
                            Vec2 u = plan->push_dir;
                            Vec2 line_point = {ball.x + plan->line_off.x, ball.y + plan->line_off.y};
                            double along = (self.x - line_point.x) * u.x + (self.y - line_point.y) * u.y;
                            Vec2 look_ahead = {line_point.x + u.x * (along + 30.0), line_point.y + u.y * (along + 30.0)};
                            motion = steer_curve(self, psi, look_ahead, WALL_TRAP_V_CMPS, CTRL_CURVE_PIVOT_RAD);
                            info.target = look_ahead;
                            if (now - b->phase_t > CTRL_STRIKE_TIMEOUT_S) {
                                b->phase = PHASE_FOLLOW;
                                b->phase_t = now;
                                motion = (Motion){0, 0};
                            }
                            break;
                        }
                    }
                    if (b->trap_stage == 2) {
                        // Full power into their goal
                        Vec2 goal = trap_goal_point(&f), target = trap_aim_point(&f);
                        double goal_dist = dist(self, goal);
                        if (goal_dist < b->trap_progress_dist - WALL_TRAP_STALL_CM) {
                            b->trap_progress_dist = goal_dist;
                            b->trap_progress_t = now;
                        }
                        int carry_lost = ball_carry_lost(b, w, self_meas, psi_meas, now);
                        if (!carry_lost && now - b->trap_progress_t > WALL_TRAP_CARRY_NOPROG_S && fabs(self.x - field_inner_x(&f, 0)) >= WALL_TRAP_CARRY_DONE_CM) {
                            trap_start_fix(b, now, self, psi, 1);
                            motion = (Motion){0, 0};
                            break;
                        }
                        if (carry_lost || now - b->trap_t > WALL_TRAP_DRIVE_MAX_S || fabs(self.x - field_inner_x(&f, 0)) < WALL_TRAP_CARRY_DONE_CM) {
                            b->phase = PHASE_FOLLOW;
                            b->phase_t = now;
                            motion = (Motion){0, 0};
                            break;
                        }
                        if (swing_enabled() && b->swing_stage == 0 && w->ball.valid) {
                            double ball_fwd = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi);
                            double ball_lat = -(ball.x - self.x) * sin(psi) + (ball.y - self.y) * cos(psi);
                            double to_wall = field_inner_x(&f, 0) - ball.x, y_hit = ball.y + to_wall * tan(psi);
                            if (cos(psi) * to_wall > 0 && fabs(cos(psi)) > WALL_TRAP_KICK_MIN_COS && fabs(y_hit - f.mid_y) < f.goal_half_width - BALL_RADIUS_CM
                                && ball_fwd <= SWING_TRIGGER_F_CM + WALL_TRAP_CARRY_START_CM && ball_fwd >= SWING_TRIGGER_MIN_F_CM
                                && fabs(ball_lat) <= SWING_LAT_CM + WALL_TRAP_CARRY_START_CM) {
                                swing_fire(b, now, 0);
                            }
                        }
                        double carry_v = env_double("ROBO_TRAP_CARRY_V", WALL_TRAP_SCOOP_V_CMPS), carry_r = env_double("ROBO_TRAP_CARRY_R", WALL_TRAP_CARRY_R_CM);
                        motion = steer_curve(self, psi, target, carry_v, CTRL_CURVE_PIVOT_RAD);
                        Vec2 nose = {self.x + cos(psi) * BOT_FRONT_TIP_CM, self.y + sin(psi) * BOT_FRONT_TIP_CM};
                        double turn_err = wrap(atan2(target.y - self.y, target.x - self.x) - psi);
                        if (field_wall_dist(&f, nose) < 4.0 && fabs(turn_err) > 0.3) {
                            motion = (Motion){0, turn_err > 0 ? WALL_TRAP_W_RADPS : -WALL_TRAP_W_RADPS};
                        } else {
                            if (motion.v < fmin(carry_v, WALL_TRAP_ARC_V_CMPS)) motion.v = fmin(carry_v, WALL_TRAP_ARC_V_CMPS);
                            motion.w = clamp(motion.w, -motion.v / carry_r, motion.v / carry_r);
                        }
                        info.target = target;
                        break;
                    }
                    if (b->trap_flick) {
                        Vec2 goal = field_goal_mouth_centre(&f, 0);
                        b->trap_target = atan2(goal.y - self.y, goal.x - self.x) + b->trap_flick * M_PI / 4;
                    }
                    if (fabs(wrap(psi - b->trap_last_psi)) > WALL_TRAP_MOVED_RAD) {
                        b->trap_last_psi = psi;
                        b->trap_turn_t = now;
                    }
                    int aimed = wrap(b->trap_target - psi) * b->trap_sign <= WALL_TRAP_AIM_TOL_RAD;
                    if (aimed || now - b->trap_turn_t > WALL_TRAP_JAM_S || now - b->trap_t > WALL_TRAP_PIVOT_MAX_S) {
                        motion = (Motion){0, 0};
                        if (aimed && plan->trap_nudge && ball_carry_ok(b, w, self_meas, psi_meas, now)) {
                            trap_start_carry(b, &f, now, self);
                        } else if (aimed && !b->trap_flick && b->trap_mid && cos(psi) * (field_inner_x(&f, 0) - self.x) > 0) {
                            // Pointing along the wall toward their goal: carry on as a wall push with the ball on the comb
                            plan->kind = PLAN_WALL_PUSH;
                            plan->push_dir = (Vec2){cos(psi), sin(psi)};
                            plan->approach_heading = psi;
                            plan->unstick = 0;
                            plan->line_off = (Vec2){0, 0};
                            plan->carry_dir = (Vec2){0, 0};
                            b->phase_t = now;
                            b->strike_ball_start = ball;
                            b->in_contact = 1;
                            b->contact_t = now;
                            b->gear = 1;
                        } else {
                            b->phase = PHASE_FOLLOW;
                            b->phase_t = now;
                        }
                        break;
                    }
                    // Pivot around the wall-side wheel
                    motion = (Motion){-WALL_TRAP_W_RADPS * 0.5 * BOT_TRACK_CM, b->trap_sign * WALL_TRAP_W_RADPS};
                    info.target = (Vec2){self.x + cos(b->trap_target) * 20.0, self.y + sin(b->trap_target) * 20.0};
                    break;
                }

                // ---- normal strike: pure pursuit along the shot line ----
                Vec2 u = plan->push_dir;
                // RE-AIM from where the ball is NOW: push_dir was fixed when the plan was made, but the ball is pushed along during the strike, so by kick time the line to the aim point has changed.
                // env ROBO_REAIM=0 = old behaviour.
                static int reaim = -1;
                if (reaim < 0) {
                    const char *env = getenv("ROBO_REAIM");
                    reaim = env ? (env[0] != '0') : 1;
                }
                if (reaim && swing_enabled() && plan->kind == PLAN_DIRECT && !plan->reverse && !plan->unstick) {
                    Vec2 to_aim = {plan->aim_point.x - ball.x, plan->aim_point.y - ball.y};
                    double len = hypot(to_aim.x, to_aim.y);
                    if (len > 15.0) u = (Vec2){to_aim.x / len, to_aim.y / len};
                }
                double aim_psi = (plan->reverse || plan->unstick) ? plan->approach_heading : atan2(u.y, u.x);
                // line_off: the unstick scoop runs beside the ball, not through it
                Vec2 line_point = {ball.x + plan->line_off.x, ball.y + plan->line_off.y};
                double along = (self.x - line_point.x) * u.x + (self.y - line_point.y) * u.y;
                Vec2 proj = {line_point.x + u.x * along, line_point.y + u.y * along};
                Vec2 look_ahead = {proj.x + u.x * 20.0, proj.y + u.y * 20.0};
                int gear = plan->reverse ? -1 : 1;
                if (plan->unstick && b->in_contact && (plan->carry_dir.x != 0 || plan->carry_dir.y != 0)) {
                    // Ball is on the comb: curve away from the wall carrying it
                    look_ahead = (Vec2){self.x + plan->carry_dir.x * 30.0, self.y + plan->carry_dir.y * 30.0};
                }
                int swing_strike = swing_enabled() && (plan->kind == PLAN_DIRECT || plan->kind == PLAN_BANK) && !plan->reverse && !plan->unstick;
                // Preferred: steer and gate on where the ball would actually go (hit_direction). Otherwise the older constant bias on the driving psi.
                double hit_dir = 0;
                int use_hit = swing_strike && hit_est_on() && hit_direction(b, now, &hit_dir);
                // Adaptive (see swing_adapt_update); may be 0 or negative
                double swing_bias = (swing_strike && !use_hit) ? swing_bias_deg(b) * M_PI / 180.0 : 0.0;
                if (swing_strike && swing_bias != 0.0) {
                    // Aim the heading at (shot direction + bias): that is where the swinger's ball really goes along the shot line
                    double cb = cos(swing_bias), sb = sin(swing_bias);
                    Vec2 biased = {u.x * cb - u.y * sb, u.x * sb + u.y * cb};
                    look_ahead = (Vec2){proj.x + biased.x * 20.0, proj.y + biased.y * 20.0};
                }
                motion = steer_to_point(self, use_hit ? hit_dir : psi, look_ahead, &gear, gear,
                                        plan->unstick ? plan->v_strike : (swing_strike ? env_double("ROBO_SWING_V", SWING_APPROACH_V) : CTRL_V_STRIKE),
                                        1.0, &arrived);
                info.target = look_ahead;
                // With the ball just ahead, steer the HEADING onto the shot instead of the robot onto the line (the ball leaves along the heading, so a line-following correction is itself aim error)
                {
                    double hold_f = env_double("ROBO_STRIKE_HOLD", STRIKE_HOLD_F_CM);
                    double bf = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi), bl = -(ball.x - self.x) * sin(psi) + (ball.y - self.y) * cos(psi);
                    if (swing_strike && hold_f > 0.5 && bf > 5.0 && bf < hold_f && fabs(bl) < env_double("ROBO_STRIKE_HOLD_LAT", STRIKE_HOLD_LAT_CM)) {
                        double he = wrap(aim_psi + swing_bias - (use_hit ? hit_dir : psi));
                        double wmax = env_double("ROBO_STRIKE_HOLD_W", STRIKE_HOLD_WMAX);
                        motion.v = env_double("ROBO_SWING_V", SWING_APPROACH_V);
                        motion.w = clamp(env_double("ROBO_STRIKE_HOLD_K", STRIKE_HOLD_K) * he, -wmax, wmax);
                    }
                }

                // CAPTURE: get the ball through the funnel tips first (centre on the BALL, not on the shot line), aim afterwards.
                {
                    static int cap_on = -1;
                    if (cap_on < 0) {
                        const char *env = getenv("ROBO_CAPTURE");
                        cap_on = env ? (env[0] != '0') : CTRL_CAPTURE;
                    }
                    if (cap_on && swing_strike) {
                        if (b->cap_phase_t != b->phase_t) {
                            b->cap_phase_t = b->phase_t;
                            b->cap_state = 0;
                        }
                        double bf = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi), bl = -(ball.x - self.x) * sin(psi) + (ball.y - self.y) * cos(psi);
                        double tip_f = env_double("ROBO_CAPTURE_TIP", CAPTURE_TIP_F_CM), lat_max = env_double("ROBO_CAPTURE_LAT", CAPTURE_LAT_CM);
                        if (b->cap_state != 1 && bf > 4.0 && bf < tip_f - 1.0 && fabs(bl) < 5.0) b->cap_state = 1;
                        if (b->cap_state == 1 && (bf > tip_f + 3.0 || fabs(bl) > 8.0)) b->cap_state = 0;   // it got away
                        // Reverse ONLY when the ball is already level with a tip and off to the side. While it is still clear of the tips, turning toward it is enough (a turn moves the ball sideways in our frame by
                        // distance x angle), so curve in, slowing to a turn on the spot if the offset is large and the ball close. (The first version backed off 8 cm before the tips: real log 2026-12-06 19:48, six
                        // back-offs in 12 s.) env ROBO_CAPTURE_CLEAR = how far beyond the tips counts as "clear".
                        double clear_f = tip_f + env_double("ROBO_CAPTURE_CLEAR", CAPTURE_CLEAR_CM);
                        if (b->cap_state == 0 && bf > 0 && bf < clear_f && fabs(bl) > lat_max + 0.7) b->cap_state = 2;
                        if (b->cap_state == 2 && (bf > clear_f + 2.5 || fabs(bl) < 0.6 * lat_max)) b->cap_state = 0;
                        if (b->cap_state == 2) {
                            motion = (Motion){-28.0, 0.0};
                        } else if (b->cap_state == 0 && bf > 0 && bf < CAPTURE_ZONE_F_CM) {
                            double bearing = atan2(bl, bf);
                            double v_cap = env_double("ROBO_CAPTURE_V", CAPTURE_V_CMPS);
                            double off = fmax(0.0, fabs(bl) - lat_max);                  // cm too far off to drive in now
                            double near = clamp((clear_f + 10.0 - bf) / 10.0, 0.0, 1.0);   // 0 far out ... 1 at the tips
                            motion.v = v_cap * clamp(1.0 - near * off / env_double("ROBO_CAPTURE_SLOW", CAPTURE_SLOW_CM), env_double("ROBO_CAPTURE_VMIN", CAPTURE_VFLOOR), 1.0);
                            motion.w = clamp(env_double("ROBO_CAPTURE_K", CAPTURE_K) * bearing, -3.0, 3.0);
                        }
                    }
                }

                if (swing_strike && b->swing_stage == 0 && (w->ball.valid || b->ball_mem.state == BALL_VISIBLE || b->ball_mem.age < 0.3)) {
                    // Swinger shot: the ball is TOUCHING the comb (it has been pushed along) and we point along
                    // the shot: kick while still creeping forward
                    // distance ahead from what the camera saw (robot and ball from the same frame): predicting only the robot made a carried ball look ~5 cm nearer than it was
                    double ball_fwd = w->ball.valid ? (w->ball.pos.x - self_meas.x) * cos(psi_meas) + (w->ball.pos.y - self_meas.y) * sin(psi_meas)
                                                    : (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi);
                    double ball_lat = -(ball.x - self.x) * sin(psi) + (ball.y - self.y) * cos(psi);
                    // Heading gate scaled by the shot distance: the angle that still fits the scoring slot is larger up close. env ROBO_SWING_HEAD fixes the strict value.
                    double shot_len = fmax(dist(ball, plan->aim_point), 10.0);
                    double head_gate = clamp(env_double("ROBO_SWING_HEAD_K", SWING_HEAD_K) * atan2(0.5 * GOAL_SCORE_WIDTH_CM - BALL_RADIUS_CM, shot_len), SWING_HEAD_MIN_RAD, SWING_HEAD_MAX_RAD);
                    if (getenv("ROBO_SWING_HEAD")) head_gate = env_double("ROBO_SWING_HEAD", SWING_HEAD_MIN_RAD);
                    // Start strict, relax a little after some pushing, and only as a LAST RESORT open wide: a close, slightly worse kick beats pushing on and giving up. The ball often settles ~3 cm off-centre against a funnel beam.
                    double age = b->in_contact ? now - b->contact_t : 0.0;
                    double lat_gate = env_double("ROBO_SWING_LAT", SWING_LAT_CM), relax = b->in_contact ? clamp((age - 0.5) / 0.8, 0.0, 1.0) : 0.0;
                    int near_goal = b->in_contact && fabs(self.x - field_inner_x(&f, 0)) < CTRL_CARRY_STOP_CM + 14.0;   // last chance before the goal-line brake
                    if (near_goal) relax = 1.0;
                    double last = near_goal ? 1.0 : (b->in_contact ? clamp((age - env_double("ROBO_SWING_LAST_S", SWING_LAST_S)) / 0.4, 0.0, 1.0) : 0.0);
                    lat_gate += relax * (env_double("ROBO_SWING_LAT_MAX", SWING_LAT_RELAXED_CM) - lat_gate);
                    head_gate += relax * (env_double("ROBO_SWING_HEAD_RELAX", SWING_HEAD_RELAX) - 1.0) * head_gate;
                    head_gate += last * fmax(0.0, env_double("ROBO_SWING_HEAD_LAST", SWING_HEAD_LAST_RAD) - head_gate);
                    double kick_err = fabs(wrap(aim_psi + swing_bias - (use_hit ? hit_dir : psi)));
                    if (ball_fwd <= env_double("ROBO_SWING_TRIG_F", SWING_TRIGGER_F_CM) && ball_fwd >= SWING_TRIGGER_MIN_F_CM
                        && fabs(ball_lat) <= lat_gate
                        && kick_err <= head_gate
                        // Carry a long direct shot closer first: the swinger scatters ~5 deg, so every extra cm of distance widens the miss. Not applied as a last resort.
                        && (plan->kind != PLAN_DIRECT || shot_len <= env_double("ROBO_SWING_DIST", SWING_MAX_DIST_CM) || last >= 0.99)) {
                        if (getenv("SWING_DBG")) {
                            fprintf(stderr, "SWINGFIRE t=%.3f f=%.1f l=%.1f head_err=%.1f v=%.1f kind=%d aim=(%.0f,%.0f) ball=(%.1f,%.1f) self=(%.1f,%.1f)\n",
                                    now, ball_fwd, ball_lat, wrap(aim_psi - psi) * 57.3, b->last_motion.v, plan->kind,
                                    plan->aim_point.x, plan->aim_point.y, ball.x, ball.y, self.x, self.y);
                        }
                        b->fire_relax = relax;
                        swing_fire(b, now, plan->kind == PLAN_BANK);
                        if (plan->kind == PLAN_DIRECT) {
                            // Track where this kick goes, to adapt the aim bias
                            b->kick_tracking = 1;
                            b->kick_t = now;
                            b->kick_aim = plan->aim_point;
                            b->kick_head_err = wrap(aim_psi - psi);
                            b->kick_pred_dir = use_hit ? hit_dir : psi;
                            b->kick_have_launch = 0;
                            b->kick_have_prev = 0;
                        }
                        // Do NOT stop: keep creeping so the ball rides on the comb through the kick latency
                        b->swing_carry_until = now + env_double("ROBO_SWING_CARRY_S", SWING_CARRY_S);
                    }
                }
                if (swing_strike && b->swing_carry_until > 0 && now >= b->swing_carry_until) {
                    b->swing_carry_until = 0;
                    b->phase = PHASE_FOLLOW;
                    b->phase_t = now;
                    motion = (Motion){0, 0};
                    break;
                }
                if (!b->in_contact && w->ball.valid && dist(w->ball.pos, b->strike_ball_start) > 6.0) {
                    b->in_contact = 1;
                    b->contact_t = now;
                }
                // Only one that is IN FRONT can be rammed: with them merely beside us this aborted every strike and the robot stood still (lab 2026-12-07 20:51, parked 29 cm to the side)
                if (w->opp.valid && dist(self, w->opp.pos) < OPP_RADIUS_CM + BOT_RADIUS_CM - 3.0
                    && (w->opp.pos.x - self.x) * cos(psi) + (w->opp.pos.y - self.y) * sin(psi) > 6.0
                    && fabs(-(w->opp.pos.x - self.x) * sin(psi) + (w->opp.pos.y - self.y) * cos(psi)) < 20.0) {
                    // Do not ram the opponent
                    b->phase = PHASE_FOLLOW;
                    b->phase_t = now;
                    motion = (Motion){0, 0};
                    break;
                }
                {
                    // Carry-through: after contact keep driving along the push line (the ball rides on the comb
                    // at OUR speed) and brake only when the ball has detached, the goal line is near, or time
                    // is up. A free strike left the ball at ~33 cm/s and it stopped 18 cm short in the real
                    // log; carrying lets the ball leave at full strike speed right at the goal.
                    static int carry_on = -1;
                    if (carry_on < 0) {
                        const char *env = getenv("ROBO_CARRY");
                        carry_on = env ? (env[0] != '0') : CTRL_CARRY;
                    }
                    int carry = carry_on && plan->kind == PLAN_DIRECT && !plan->reverse;
                    int release = 0;
                    // SWINGER: pushing the ball along IS part of the shot. The old rule released 0.35 s after the first contact whether or not the swinger had fired, then stopped, re-planned with the ball at its
                    // nose and BACKED AWAY to try again (yesterday's runs: 95 of 168 approaches ended with no kick, 93 of them then reversed). Keep going until the kick; give up only if the ball leaves the
                    // funnel, their goal is close, or time is up. env ROBO_SWING_CARRYON=0 = old rule.
                    static int carry_swing = -1;
                    if (carry_swing < 0) {
                        const char *env = getenv("ROBO_SWING_CARRYON");
                        carry_swing = env ? (env[0] != '0') : 1;
                    }
                    int swing_carry = carry_swing && swing_strike;
                    if (swing_carry && b->in_contact) {
                        double bf = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi), bl = -(ball.x - self.x) * sin(psi) + (ball.y - self.y) * cos(psi);
                        release = (w->ball.valid && (bf > 24.0 || bf < 3.0 || fabs(bl) > 9.0))
                               || fabs(self.x - field_inner_x(&f, 0)) < CTRL_CARRY_STOP_CM || now - b->contact_t > env_double("ROBO_SWING_CARRY_MAX", SWING_CARRY_MAX_S);
                    } else if (b->in_contact) {
                        if (plan->unstick && (plan->carry_dir.x != 0 || plan->carry_dir.y != 0)) {
                            // Carry the ball off the wall, then let it go
                            release = field_wall_dist(&f, ball) > UNSTICK_CARRY_CLEAR_CM || now - b->contact_t > UNSTICK_CARRY_MAX_S
                                   || (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi) > 28.0;
                        } else if (!carry) {
                            // Unstick: let go at once so the ball bounces off the wall instead of being pressed into it
                            release = now - b->contact_t > (plan->unstick ? 0.05 : CTRL_FOLLOW_S);
                        } else {
                            double ball_ahead = (ball.x - self.x) * u.x + (ball.y - self.y) * u.y;
                            double dist_to_goal = fabs(self.x - field_inner_x(&f, 0));
                            release = ball_ahead > CTRL_CARRY_DETACH_CM || dist_to_goal < CTRL_CARRY_STOP_CM || now - b->contact_t > CTRL_CARRY_MAX_S;
                        }
                    }
                    if (release || now - b->phase_t > CTRL_STRIKE_TIMEOUT_S + (carry ? CTRL_CARRY_MAX_S : 0.0) + (swing_carry ? SWING_CARRY_MAX_S : 0.0)) {
                        b->phase = PHASE_FOLLOW;
                        b->phase_t = now;
                    }
                }
                break;
            }

            // ======== FOLLOW: brief stop, then replan ========
            case PHASE_FOLLOW:
                motion = (Motion){0, 0};
                if (now - b->phase_t > 0.25) b->have_plan = 0;   // replan from scratch
                break;
            }

        } else if (role == ROLE_ATTACK || role == ROLE_CONTEST || role == ROLE_CLEAR) {
            // ---- no feasible plan ----
            // Wanted to attack but NO feasible plan (e.g. ball pinned in a corner or beside the opponent):
            // never sit idle. Cycle GOTO (open side of the ball) -> PUSH (nudge it) -> BACK (retreat), then
            // replan; after 3 failed cycles hold the block line for a moment so the situation can change.
            info.fallback = 1;
            int arrived;
            int gear = b->gear;
            Vec2 centre = {0.5 * (f.min.x + f.max.x), f.mid_y};
            Vec2 dir = {centre.x - ball.x, centre.y - ball.y};
            double len = hypot(dir.x, dir.y);
            if (len < 1e-6) {
                dir = (Vec2){1, 0};
                len = 1;
            }
            // The open side of the ball (toward the board centre), kept inside the robot box
            Vec2 pre = {ball.x + dir.x / len * 28.0, ball.y + dir.y / len * 28.0};
            pre.x = clamp(pre.x, f.min.x + f.depth + 14, f.max.x - f.depth - 14);
            pre.y = clamp(pre.y, f.min.y + 14, f.max.y - 14);

            // Its body is on the ball
            int opp_at_ball = w->opp.valid && dist(w->opp.pos, ball) < OPP_RADIUS_CM + BOT_RADIUS_CM + 4.0;
            if (opp_at_ball && now > b->fallback_force_until) {
                // Patience: hold off for 3 s, then try anyway for 8 s
                if (b->fallback_hold_t0 == 0) b->fallback_hold_t0 = now;
                if (now - b->fallback_hold_t0 > 3.0) {
                    b->fallback_force_until = now + 8.0;
                    b->fallback_hold_t0 = 0;
                }
            }
            if (!opp_at_ball) b->fallback_hold_t0 = 0;
            if (now <= b->fallback_force_until) opp_at_ball = 0;

            if (b->fallback_tries >= 3 || opp_at_ball) {
                // Pause at the block line (also whenever the opponent is at the ball: do not ram it), then start over
                motion = go_around(b, &f, w, self, psi, block_target, ball, 1, 4.0, &arrived, &info.target);
                if (arrived) motion = pivot(wrap(atan2(ball.y - self.y, ball.x - self.x) - psi), 0.25);
                if (now - b->fallback_t > 2.5) {
                    b->fallback_tries = 0;
                    b->fallback_phase = 0;
                    b->fallback_t = now;
                }
            } else if (b->fallback_phase == 0) {
                // GOTO the open side, around the opponent and the ball
                PlanCircle obstacles[2];
                int n_obstacles = 0;
                obstacles[n_obstacles++] = (PlanCircle){ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
                if (w->opp.valid) obstacles[n_obstacles++] = (PlanCircle){w->opp.pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
                Vec2 wp[PLAN_MAX_WP];
                double path_len;
                int n_wp = plan_path(&f, self, pre, obstacles, n_obstacles, 12.0, wp, PLAN_MAX_WP, &path_len);
                Vec2 target = n_wp > 0 ? wp[0] : pre;
                int is_last = (n_wp <= 1);
                motion = steer_to_point(self, psi, target, &gear, 0, env_double("ROBO_VTRANSIT", CTRL_V_TRANSIT), is_last ? 7.0 : 3.0, &arrived);
                b->gear = gear;
                info.target = target;
                if ((arrived && is_last) || now - b->fallback_t > 6.0 || n_wp == 0) {
                    b->fallback_phase = 1;
                    b->fallback_t = now;
                }
            } else if (b->fallback_phase == 1) {
                // PUSH toward the ball
                int push_gear = 1;
                motion = steer_to_point(self, psi, ball, &push_gear, 1, 22.0, 9.0, &arrived);
                info.target = ball;
                if (arrived || now - b->fallback_t > 1.6) {
                    b->fallback_phase = 2;
                    b->fallback_t = now;
                }
            } else {
                // BACK off
                motion = (Motion){-25.0, 0};
                if (now - b->fallback_t > 0.8) {
                    b->fallback_phase = 0;
                    b->fallback_t = now;
                    b->fallback_tries++;
                    b->have_plan = 0;
                }
            }

        } else if (role == ROLE_BLOCK) {
            // ---- defend: hold the ball-goal line in front of the protrusion and face the ball ----
            int arrived;
            motion = go_around(b, &f, w, self, psi, block_target, ball, 1, 4.0, &arrived, &info.target);
            if (arrived) motion = pivot(wrap(atan2(ball.y - self.y, ball.x - self.x) - psi), 0.25);

        } else {
            // ---- ROLE_SEARCH ----
            int arrived;
            if (b->ball_mem.state == BALL_UNDER_US) {
                // We are probably sitting on it: back off, then turn to look
                motion = (b->ball_mem.age < 1.0) ? (Motion){-20.0, 0} : pivot(0.8, 0.0);
                info.target = self;
            } else {
                // Go to where the ball probably is; if it is not there, go to the centre
                Vec2 target = b->ball_mem.est;
                motion = go_around(b, &f, w, self, psi, target, target, 0, 15.0, &arrived, &info.target);
                if (arrived) {
                    Vec2 centre = {0.5 * (f.min.x + f.max.x), f.mid_y};
                    motion = go_around(b, &f, w, self, psi, centre, centre, 0, 20.0, &arrived, &info.target);
                }
            }
        }
    }   // !handled

    // NO SPINNING (env ROBO_NOSPIN=<cm/s>): turn every on-the-spot rotation into a tight curve, forward or backward, whichever leaves more room to the walls without driving into the ball. Off by default.
    {
        double v_arc = env_double("ROBO_NOSPIN", 0.0);
        if (v_arc > 0 && fabs(motion.v) < 2.0 && fabs(motion.w) > 0.5 && !info.recovering) {
            double best = -1e9, best_v = 0;
            for (int dir = 1; dir >= -1; dir -= 2) {
                double th = psi, px = self.x, py = self.y, room = 1e9;
                for (int k = 0; k < 8; k++) {   // 0.4 s along the arc
                    th += motion.w * 0.05;
                    px += dir * v_arc * cos(th) * 0.05;
                    py += dir * v_arc * sin(th) * 0.05;
                    room = fmin(room, field_wall_dist(&f, (Vec2){px, py}) - 12.0);
                    double bf = (ball.x - px) * cos(th) + (ball.y - py) * sin(th), bl = -(ball.x - px) * sin(th) + (ball.y - py) * cos(th);
                    if (bf > -20.0 && bf < 18.0 && fabs(bl) < 14.0 && !(dir > 0 && fabs(bl) < 2.0)) room = fmin(room, -5.0);   // would bump the ball
                }
                if (room > best) {
                    best = room;
                    best_v = dir * v_arc;
                }
            }
            if (best > 0) motion.v = best_v;   // otherwise keep spinning: there is no room for a curve
        }
    }

    // THROTTLE (env ROBO_FULL=1): while driving, the faster wheel runs at m x full power, m chosen by the stage of the play. v and w are scaled together, so the curve being driven keeps its shape.
    // Turning on the spot and stops are untouched, and the safety filters below still apply. A multiplier of 0 leaves that stage at the speed the code chose.
    {
        static int full_on = -1;
        if (full_on < 0) {
            const char *env = getenv("ROBO_FULL");
            full_on = env ? (env[0] != '0') : CTRL_FULL;
        }
        if (full_on && fabs(motion.v) > 2.0 && !info.recovering && !b->defence_was_active && !b->blitz_active && !b->guard_active) {
            double m;
            if (motion.v < 0) m = throttle_env("ROBO_M_REV", THROTTLE_REV);
            else if (b->phase == PHASE_STRIKE) {
                double ball_fwd = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi);
                m = ball_fwd < CAPTURE_TIP_F_CM ? throttle_env("ROBO_M_AIM", THROTTLE_AIM) : throttle_env("ROBO_M_CAPTURE", THROTTLE_CAPTURE);
            } else m = dist(self, ball) > THROTTLE_NEAR_CM ? throttle_env("ROBO_M_FAR", THROTTLE_FAR) : throttle_env("ROBO_M_NEAR", THROTTLE_NEAR);
            if (m > 0) {
                double target = fmin(m, 1.0) * MAX_POWER, lo = 0.0, hi = 5.0;
                for (int i = 0; i < 24; i++) {   // peak wheel power grows with the scale: bisect for the scale that hits the target
                    double k = 0.5 * (lo + hi), t = plantmap_v_to_power(k * motion.v / b->v_gain / drive_gear()), r = plantmap_w_to_power(k * motion.w / b->w_gain / drive_gear(), t);
                    if (fabs(t) + fabs(r) > target) hi = k;
                    else lo = k;
                }
                double k = fmin(lo, THROTTLE_W_MAX / fmax(fabs(motion.w), 1e-9));
                motion.v *= k;
                motion.w *= k;
            }
        }
    }

    // ---- ball-clear filter (see ball_clear) ----
    {
        static int ball_clear_on = -1;
        if (ball_clear_on < 0) {
            const char *env = getenv("ROBO_BALLCLEAR");
            ball_clear_on = !(env && env[0] == '0');
        }
        int pushing = (b->phase == PHASE_STRIKE) || (info.fallback && b->fallback_phase == 1) || b->defence.pushing;
        if (ball_clear_on && !pushing && !tpath_driving && !b->blitz_active && !b->guard_active && !info.recovering
            && (fabs(motion.v) > 1.0 || fabs(motion.w) > 0.05)                                                   // moving
            && (w->ball.valid || b->ball_mem.state == BALL_VISIBLE || (confident && b->ball_mem.age < 2.0))   // ball position known
            && dist(self, ball) < 60.0) {
            Motion wanted = motion;
            if (now < b->clear_off_until) {
                // Watchdog released: let the brain's own motion through
            } else {
                motion = ball_clear(self, psi, ball, w->ball.valid ? w->ball.vel : (Vec2){0, 0}, motion);
                int changed = (motion.v != wanted.v || motion.w != wanted.w);
                info.ball_clear_active = changed;
                if (!changed || b->clear_t0 <= 0 || dist(self, b->clear_ref) > 4.0) {
                    b->clear_t0 = changed ? now : 0;
                    b->clear_ref = self;
                } else if (now - b->clear_t0 > 1.2) {
                    // Overridden for >1.2 s without the robot moving: the safeguard itself is the obstacle
                    b->clear_off_until = now + 0.8;
                    b->clear_t0 = 0;
                    motion = wanted;
                    changed = 0;
                }
            }
            if (getenv("BALLCLEAR_DBG") && (motion.v != wanted.v || motion.w != wanted.w)) {
                fprintf(stderr, "ballclear: phase %d role %d d_ball %.1f cmd (%.1f,%.2f) -> (%.1f,%.2f) ball v %.0f\n",
                        b->phase, info.role, dist(self, ball), wanted.v, wanted.w, motion.v, motion.w,
                        w->ball.valid ? hypot(w->ball.vel.x, w->ball.vel.y) : 0.0);
            }
        }
    }

    // ---- body-overlap reflex: never sustain a head-to-side shove. Steps in only for a command that takes us CLOSER to the opponent, and slides round them; backs straight off only when really on top of
    // them. (The old rule drove straight forwards / back for any command inside the radius: with them beside us the robot bounced on the edge for 16 s at a time, lab 2026-12-07 20:50.) ----
    if (w->opp.valid && !info.recovering && !b->defence.pushing
        && !(b->have_plan && b->plan.kind == PLAN_WALL_TRAP && b->phase == PHASE_STRIKE)) {
        double opp_dist = dist(self, w->opp.pos);
        double reach = OPP_RADIUS_CM + BOT_RADIUS_CM - 4.0;
        double turned = psi + motion.w * 0.3;
        Vec2 next = {self.x + cos(turned) * motion.v * 0.3, self.y + sin(turned) * motion.v * 0.3};
        // Only hitting their SIDE is penalised. So (ROBO_CLASH>0) act only when we are DRIVING INTO their side: their axis across our path, the ball not between us. Head-on, standing still, or backing: leave it alone.
        int side_hit_risk = 1;
        if (settings()->clash) {
            double rbf = (ball.x - self.x) * cos(psi) + (ball.y - self.y) * sin(psi), rbl = -(ball.x - self.x) * sin(psi) + (ball.y - self.y) * cos(psi);
            double hl = vec2_len(w->opp.heading);
            int across = hl > 0.5 && fabs((w->opp.heading.x * cos(psi) + w->opp.heading.y * sin(psi)) / hl) < 0.5;
            int ball_between = w->ball.valid && rbf > 2.0 && fabs(rbl) < 14.0 && dist(self, ball) < opp_dist - 4.0;
            side_hit_risk = across && !ball_between && motion.v > 3.0 && dist(next, w->opp.pos) < opp_dist - 0.5;
        }
        if (side_hit_risk && opp_dist < reach && (dist(next, w->opp.pos) < opp_dist - 0.5 || opp_dist < reach - 6.0)) {
            double opp_ahead = (w->opp.pos.x - self.x) * w->self.heading.x + (w->opp.pos.y - self.y) * w->self.heading.y;
            if (!settings()->clash && (opp_dist < reach - 6.0 || motion.v == 0)) {   // (the old straight back-off gave them the ball)
                motion = (Motion){opp_ahead > 0 ? -22.0 : 22.0, 0};
            } else {   // slide round them instead of bouncing straight off
                double radial = atan2(self.y - w->opp.pos.y, self.x - w->opp.pos.x), travel = psi + (motion.v < 0 ? M_PI : 0.0);
                double side = wrap(travel - radial) >= 0 ? 1.0 : -1.0;
                motion = (Motion){(motion.v < 0 ? -1.0 : 1.0) * fmin(fabs(motion.v), 28.0), 2.5 * wrap(radial + side * 1.75 - travel)};
            }
            info.overlap_active = 1;
            b->last_override_t = now;
        }
    }

    // NEVER BACK INTO THE BALL (all routines and reflexes; planned reverse strikes excepted): drive forward instead, turning the tail away from it
    if (w->ball.valid && motion.v < -3.0 && !(b->have_plan && b->plan.reverse)) {
        double rf = (w->ball.pos.x - self.x) * cos(psi) + (w->ball.pos.y - self.y) * sin(psi);
        double rl = -(w->ball.pos.x - self.x) * sin(psi) + (w->ball.pos.y - self.y) * cos(psi);
        if (rf < -3.0 && rf > -(BOT_REAR_CM + BALL_RADIUS_CM + 2.0 + 0.3 * fabs(motion.v)) && fabs(rl) < 13.0)
            motion = blitz_goal_guard(&f, self, psi, 0.0, (Motion){18.0, rl > 0 ? 1.2 : -1.2});
    }

    // the defence gets the same never-inside-a-goal rule as blitz (the older attack routines keep their own handling: in the sim this filter cost them 2-4 s per goal). env ROBO_GOALGUARD=0
    {
        static int gg = -1;
        if (gg < 0) {
            const char *env = getenv("ROBO_GOALGUARD");
            gg = env ? (env[0] != '0') : CTRL_GOALGUARD;
        }
        if (gg && b->guard_active && !info.recovering) motion = blitz_goal_guard(&f, self, psi, b->last_motion.v, motion);
    }

    // ---- safety filter: never drive toward a place the robot may not be (walls, protrusions) ----
    {
        Vec2 ahead = {self.x + w->self.heading.x * motion.v * 0.35, self.y + w->self.heading.y * motion.v * 0.35};
        double wall_ahead = field_wall_dist(&f, ahead), wall_now = field_wall_dist(&f, self);
        double limit = (b->phase == PHASE_STRIKE || b->phase == PHASE_ALIGN) ? PLAN_STRIKE_WALL_MARGIN_CM : 12.0;
        // A move that only grazes the wall (backing away from a ball along the wall: the 0.35 s look-ahead
        // point ends <1.5 cm closer) is not an approach: the old strict test froze the robot 25 s in the lab
        // (log 20261205_190606)
        // blitz does its own wall handling (this filter's creep speeds would undo it); the leave-the-protrusion recovery above still applies
        if (!b->blitz_active && fabs(motion.v) > 1.0 && wall_ahead < wall_now - (wall_now > limit - 4.0 ? 1.5 : 0.0)
            && !(b->have_plan && b->plan.kind == PLAN_WALL_TRAP && b->phase == PHASE_STRIKE && b->trap_stage != 1)) {
            // Moving closer to a wall: cap the speed by the room left (stopping needs ~0.3 s of travel) but
            // never freeze while there is room: the robot may creep at >= 12 cm/s until its axle is within
            // `limit` of the wall. (The old rule zeroed the speed whenever the 0.35 s look-ahead point entered
            // the band, which froze the robot 16 cm from a ball resting near the goal line.)
            double v_cap = (wall_now - limit) / 0.30;
            if (v_cap < 12.0) v_cap = 12.0;
            if (fabs(motion.v) > v_cap) { motion.v = motion.v > 0 ? v_cap : -v_cap; info.wall_limited = 1; }
            // Inside the keep-out band: stop (pivoting and backing off stay allowed)
            if (wall_now <= limit + 0.5) { motion.v = 0; info.wall_limited = 2; }
        }
    }

    // ======== KICKOFF CHARGE: replaces whatever was decided above (only the never-inside-a-goal rule still applies) ========
    {
        const double mid_x = 0.5 * (f.min.x + f.max.x);
        double their_x = f.own_at_low_x ? f.max.x : f.min.x, toward = their_x > mid_x ? 1.0 : -1.0;
        // KICKOFF: play just started with the ball on the centre spot and us away from it: drive straight at it at full power until contact
        if (settings()->kickoff && b->kick_arm_t > 0) {
            if (now - b->kick_arm_t > 0.6) b->kick_arm_t = 0;
            else if (w->ball.valid && dist(ball, (Vec2){mid_x, f.mid_y}) < 25.0 && dist(self, ball) > 40.0) {
                b->charge_t0 = now;
                b->charge_ball = ball;
                b->kick_arm_t = 0;
            }
        }
        if (b->charge_t0 > 0 && (now - b->charge_t0 > 2.5 || dist(ball, b->charge_ball) > 6.0 || dist(self, ball) < 24.0
                                 || (w->opp.valid && dist(self, w->opp.pos) < OPP_CONTACT_CM)))
            b->charge_t0 = 0;

        if (b->charge_t0 > 0) {
            Vec2 target = {ball.x - toward * 4.0, ball.y};
            double e = wrap(atan2(target.y - self.y, target.x - self.x) - psi);
            if (fabs(e) > 1.4) motion = blitz_motion_from(0.35, e > 0 ? 0.65 : -0.65);
            else motion = blitz_motion_from(1.0, clamp(settings()->kick_gain * e, -0.4, 0.4));   // point at it and go: faster wheel at full
            motion = blitz_goal_guard(&f, self, psi, b->last_motion.v, motion);
            info.recover_kind = 4;
            info.target = target;
        }
    }

    b->last_motion = motion;
    b->cw_i = (b->cw_i + 1) % HIT_HIST;
    b->cw_t[b->cw_i] = now;
    b->cw_w[b->cw_i] = motion.w;
    mpc_observe(&b->mpc, now, motion, self_meas, psi_meas);

    // Divide by the achieved/sent ratios: compensates a wrong calibration constant
    out->v = motion.v / b->v_gain;
    out->w = motion.w / b->w_gain;

    // The regression must use what was actually SENT (scaled), otherwise the correction feeds back into its
    // own measurement (converges to sqrt of the true ratio).
    // clean = nothing is pushing on us: not recovering, not in contact/strike, no opponent within 45 cm, away from walls
    {
        int clean = !info.recovering && now - b->last_override_t > 1.5 && b->phase != PHASE_STRIKE && b->phase != PHASE_FOLLOW
                 && !(w->opp.valid && dist(self, w->opp.pos) < 45.0) && field_wall_dist(&f, self) > 20.0;
        adapt_step(b, now, clean, self, psi, *out);
    }

    info.phase = b->phase;
    info.swing_stage = b->swing_stage;
    info.trap_stage = b->trap_stage;
    info.trap_kind = b->have_plan && b->plan.kind == PLAN_WALL_TRAP ? (int)b->plan.trap_kind : -1;
    info.trap_tries = b->trap_tries;
    info.trap_fix = b->phase == PHASE_ALIGN && info.trap_kind >= 0 ? b->trap_fix + 1 : 0;
    info.fallback_phase = b->fallback_phase;
    info.fallback_tries = b->fallback_tries;
    info.plan_t_us = b->have_plan ? b->plan.t_us : -1.0;
    info.ball_sigma = b->ball_mem.sigma;
    info.ball_age = b->ball_mem.age;
    info.v_gain = b->v_gain;
    info.w_gain = b->w_gain;
    if (dbg) *dbg = info;
}


// ============================================================================
// Diagnostics
// ============================================================================

void brain_describe(const BrainDbg *d, char *buf, int n) {
    static const char *role_names[] = {"SEARCH", "ATTACK", "CONTEST", "BLOCK", "CLEAR"};
    static const char *phase_names[] = {"TRANSIT", "ALIGN", "STRIKE", "FOLLOW"};
    static const char *plan_names[] = {"NONE", "DIRECT", "BANK", "REVERSE_DIRECT", "WALL_PUSH", "WALL_TRAP"};
    static const char *ball_names[] = {"VISIBLE", "FREE(lost)", "UNDER_US", "OPP_HAS"};
    static const char *approach_names[] = {"-", "MPC", "VECTOR_FIELD", "CURVE", "WAYPOINTS", "TIME_PATH"};
    static const char *fallback_names[] = {"GOTO", "PUSH", "BACK"};
    static const char *recover_names[] = {"-", "OUT_OF_AREA", "STALL_BACKOFF", "SELF_LOST", "KICKOFF_CHARGE"};
    static const char *swing_names[] = {"-", "KICK", "PAUSE", "RETURN"};

    const char *role = (int)d->role >= 0 && (int)d->role < 5 ? role_names[(int)d->role] : "?";
    const char *phase = (int)d->phase >= 0 && (int)d->phase < 4 ? phase_names[(int)d->phase] : "?";
    const char *plan = (int)d->plan_kind >= 0 && (int)d->plan_kind < 6 ? plan_names[(int)d->plan_kind] : "?";
    const char *ball = (int)d->ball_state >= 0 && (int)d->ball_state < 4 ? ball_names[(int)d->ball_state] : "?";
    const char *recover = d->recover_kind >= 0 && d->recover_kind < 5 ? recover_names[d->recover_kind] : "?";
    const char *swing = d->swing_stage >= 0 && d->swing_stage < 4 ? swing_names[d->swing_stage] : "?";

    char role_detail[96];
    if (d->fallback) {
        const char *fb = d->fallback_phase >= 0 && d->fallback_phase < 3 ? fallback_names[d->fallback_phase] : "?";
        snprintf(role_detail, sizeof role_detail, "NO_PLAN_FALLBACK[%s,tries=%d]", fb, d->fallback_tries);
    } else if (d->plan_kind != PLAN_NONE && (d->role == ROLE_ATTACK || d->role == ROLE_CONTEST || d->role == ROLE_CLEAR)) {
        snprintf(role_detail, sizeof role_detail, "%s/%s", phase, d->phase == PHASE_TRANSIT ? approach_names[d->approach] : "-");
    } else {
        snprintf(role_detail, sizeof role_detail, "-");
    }

    static const char *trap_names[] = {"NS_TRAP", "EW_TRAP", "EW_SCOOP", "CORNER"};
    static const char *fix_names[] = {"-", "ARC", "BACK"};
    char trap_detail[48];
    if (d->trap_kind >= 0 && d->trap_kind < 4)
        snprintf(trap_detail, sizeof trap_detail, "%s/try%d/%s", trap_names[d->trap_kind], d->trap_tries, d->trap_fix >= 0 && d->trap_fix < 3 ? fix_names[d->trap_fix] : "?");
    else
        snprintf(trap_detail, sizeof trap_detail, "-");

    snprintf(buf, n,
             "defence=%s role=%s zone=%d ball=%s plan=%s attack=%s trap_stage=%d trap=%s recover=%s swing=%s filters[ballclear=%d overlap=%d wall=%d]",
             defence_state_name(d->defence), role, d->zone, ball, plan, role_detail, d->trap_stage, trap_detail, recover, swing,
             d->ball_clear_active, d->overlap_active, d->wall_limited);
}
