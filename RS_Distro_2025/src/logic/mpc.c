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

static double wrap(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

static double mp_clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static double hyp(double x, double y) { return sqrt(x * x + y * y); }

// ============================================================================
// Dubins paths (forward only)
// ============================================================================

static double mod2pi(double a) {
    a = fmod(a, 2 * M_PI);
    if (a < 0) a += 2 * M_PI;
    return a;
}

// Shortest Dubins path between two poses with turning radius r.
// Returns its length and, optionally, the best word in *word
// (0 LSL, 1 RSR, 2 LSR, 3 RSL, 4 RLR, 5 LRL) and its normalised segment
// lengths in seg[3]; the length is (seg[0] + seg[1] + seg[2]) * r.
// Notation follows the usual Dubins derivation: alpha / beta are the start /
// end headings relative to the line joining the poses, d the normalised distance.
static double dubins_word(double x0, double y0, double th0, double x1, double y1, double th1, double r,
                          int *word, double *seg) {
    double dx = x1 - x0, dy = y1 - y0;
    double dist = hyp(dx, dy);
    double d = dist / r;
    double theta = dist > 1e-9 ? atan2(dy, dx) : 0.0;
    double alpha = mod2pi(th0 - theta), beta = mod2pi(th1 - theta);
    double sa = sin(alpha), ca = cos(alpha), sb = sin(beta), cb = cos(beta), cab = cos(alpha - beta);
    double best = INF_;
    int best_word = -1;
    double best_seg[3] = {0, 0, 0};

    for (int w = 0; w < 6; w++) {
        double p_sq, tmp, t, p, q;
        switch (w) {
        case 0:   // LSL
            p_sq = 2 + d * d - 2 * cab + 2 * d * (sa - sb);
            if (p_sq < -1e-9) continue;
            p = sqrt(fmax(p_sq, 0.0));
            if (p < 1e-6) {
                t = 0;
                q = mod2pi(beta - alpha);
                break;
            }
            tmp = atan2(cb - ca, d + sa - sb);
            t = mod2pi(-alpha + tmp);
            q = mod2pi(beta - tmp);
            break;
        case 1:   // RSR
            p_sq = 2 + d * d - 2 * cab + 2 * d * (sb - sa);
            if (p_sq < -1e-9) continue;
            p = sqrt(fmax(p_sq, 0.0));
            if (p < 1e-6) {
                t = 0;
                q = mod2pi(alpha - beta);
                break;
            }
            tmp = atan2(ca - cb, d - sa + sb);
            t = mod2pi(alpha - tmp);
            q = mod2pi(-beta + tmp);
            break;
        case 2:   // LSR
            p_sq = -2 + d * d + 2 * cab + 2 * d * (sa + sb);
            if (p_sq < 0) continue;
            p = sqrt(p_sq);
            tmp = atan2(-ca - cb, d + sa + sb) - atan2(-2.0, p);
            t = mod2pi(-alpha + tmp);
            q = mod2pi(-beta + tmp);
            break;
        case 4: {   // RLR
            double t0 = (6.0 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8.0;
            if (fabs(t0) > 1) continue;
            double phi = atan2(ca - cb, d - sa + sb);
            p = mod2pi(2 * M_PI - acos(t0));
            t = mod2pi(alpha - phi + mod2pi(p / 2));
            q = mod2pi(alpha - beta - t + mod2pi(p));
            break;
        }
        case 5: {   // LRL
            double t0 = (6.0 - d * d + 2 * cab + 2 * d * (-sa + sb)) / 8.0;
            if (fabs(t0) > 1) continue;
            double phi = atan2(ca - cb, d + sa - sb);
            p = mod2pi(2 * M_PI - acos(t0));
            t = mod2pi(-alpha - phi + p / 2);
            q = mod2pi(mod2pi(beta) - alpha - t + mod2pi(p));
            break;
        }
        default:  // case 3: RSL
            p_sq = -2 + d * d + 2 * cab - 2 * d * (sa + sb);
            if (p_sq < 0) continue;
            p = sqrt(p_sq);
            tmp = atan2(ca + cb, d - sa - sb) - atan2(2.0, p);
            t = mod2pi(alpha - tmp);
            q = mod2pi(beta - tmp);
            break;
        }
        double length = t + p + q;
        if (length < best) {
            best = length;
            best_word = w;
            best_seg[0] = t;
            best_seg[1] = p;
            best_seg[2] = q;
        }
    }

    if (word) *word = best_word;
    if (seg) {
        seg[0] = best_seg[0];
        seg[1] = best_seg[1];
        seg[2] = best_seg[2];
    }
    return best >= INF_ ? INF_ : best * r;
}

double mpc_dubins_len(double x0, double y0, double th0, double x1, double y1, double th1, double r) {
    return dubins_word(x0, y0, th0, x1, y1, th1, r, NULL, NULL);
}

// Point at path-distance `ahead` along the shortest Dubins path (clamped to the end).
// With `ahead` >= the path length it returns the end pose reached by full integration (unit test).
int mpc_dubins_point(double x0, double y0, double th0, double x1, double y1, double th1, double r, double ahead,
                     double *px, double *py, double *pth, double *total) {
    int word;
    double seg[3];
    double length = dubins_word(x0, y0, th0, x1, y1, th1, r, &word, seg);
    if (word < 0 || length >= INF_) return 0;

    // Turn direction of each segment: +1 left turn, -1 right turn, 0 straight
    static const int seg_turn[6][3] = {{1, 0, 1}, {-1, 0, -1}, {1, 0, -1}, {-1, 0, 1}, {-1, 1, -1}, {1, -1, 1}};
    double x = x0, y = y0, th = th0;
    double remaining = ahead < 0 ? 0 : ahead;
    for (int k = 0; k < 3; k++) {
        double seg_len = seg[k] * r;
        int turn = seg_turn[word][k];
        if (word < 4 && k == 1) turn = 0;   // the middle segment of the CSC words is straight
        double used = fmin(seg_len, remaining);
        remaining -= used;
        if (turn == 0) {
            x += used * cos(th);
            y += used * sin(th);
        } else {
            double phi = used / r;
            x += turn * r * (sin(th + turn * phi) - sin(th));
            y -= turn * r * (cos(th + turn * phi) - cos(th));
            th += turn * phi;
        }
        if (remaining <= 1e-12 && used < seg_len) break;
        if (remaining <= 1e-12) {
            // Consumed exactly: later segments contribute nothing
            remaining = 0;
        }
    }
    if (px) *px = x;
    if (py) *py = y;
    if (pth) *pth = th;
    if (total) *total = length;
    return 1;
}

// ============================================================================
// Plant model
// ============================================================================

#define MODEL_H (1.0 / 60.0)   // model integration step (s)

// The command that is taking effect at time tau (sent at tau - delay); zero before anything was sent.
// Returns the time that command was sent.
static double cmd_at(const MpcState *s, double tau, Motion *m) {
    double sent_by = tau - PLAN_CMD_DELAY_S;
    int best = -1;
    double best_t = -1e18;
    for (int i = 0; i < s->cmd_count; i++) {
        if (s->cmd_t[i] <= sent_by + 1e-9 && s->cmd_t[i] > best_t) {
            best_t = s->cmd_t[i];
            best = i;
        }
    }
    if (best < 0) {
        m->v = 0;
        m->w = 0;
        return 0;
    }
    *m = s->cmd[best];
    return best_t;
}

// Integrate the modelled speed / turn rate (first-order lag) up to time `to`.
static void model_advance(MpcState *s, double to) {
    if (!s->inited) return;
    double lag_gain = 1.0 - exp(-MODEL_H / MPC_TAU_S);
    for (double t = s->t_prev; t < to - 1e-9; t += MODEL_H) {
        Motion m;
        cmd_at(s, t + 0.5 * MODEL_H, &m);
        s->v += (m.v - s->v) * lag_gain;
        s->w += (m.w - s->w) * lag_gain;
    }
    if (to > s->t_prev) s->t_prev = to;
}

void mpc_reset(MpcState *s) { memset(s, 0, sizeof *s); }

void mpc_observe(MpcState *s, double now, Motion executed, Vec2 pos, double psi) {
    // NOTE: single-robot pose history for the measured-speed correction
    static Vec2 prev_pos;
    static double prev_t = -1;

    if (!s->inited || now - s->t_prev > 0.5) {
        mpc_reset(s);
        s->inited = 1;
        s->t_prev = now;
        prev_t = -1;
    }
    model_advance(s, now);

    // Pull the modelled speed / turn rate toward what vision measured
    if (prev_t > 0 && now - prev_t > 0.02 && now - prev_t < 0.2) {
        double dt = now - prev_t;
        double v_meas = ((pos.x - prev_pos.x) * cos(psi) + (pos.y - prev_pos.y) * sin(psi)) / dt;
        double w_meas = s->have_psi ? wrap(psi - s->psi_prev) / dt : s->w;
        s->v += MPC_MEAS_GAIN * (v_meas - s->v);
        s->w += MPC_MEAS_GAIN * (mp_clamp(w_meas, -6, 6) - s->w);
    }
    prev_pos = pos;
    prev_t = now;
    s->psi_prev = psi;
    s->have_psi = 1;

    // Record the command in the ring
    int i = s->cmd_next;
    s->cmd_t[i] = now;
    s->cmd[i] = executed;
    s->cmd_next = (i + 1) % MPC_RING;
    if (s->cmd_count < MPC_RING) s->cmd_count++;
}

// ============================================================================
// Scoring
// ============================================================================
//
// POLICY ROLLOUT: every candidate first command is held for MPC_SEG1_STEPS,
// then a BASE POLICY (waypoint pursuit + merge onto the shot line, no stopping)
// drives the rest of the simulated approach until the strike-ready state is
// reached (or the horizon ends). The cost of a candidate is the simulated time
// to ready plus penalties; the candidate "follow the base policy" gets a small
// bonus, so the controller behaves like the base policy except where a
// deviation is clearly better (clearance, speed, a moving opponent).

typedef struct {
    const Field *f;
    Vec2 ball, ball_v;
    Vec2 shot_dir;          // unit push direction
    double shot_angle;      // angle of shot_dir
    Vec2 strike_pos;
    double strike_dist;     // distance from the strike pose to the ball

    int opp;
    Vec2 opp_p, opp_v;
    double ball_tmax;       // time until the ball stops rolling (0 = treat the ball as still)

    // Route waypoints (last = strike pose) and the polyline length from each waypoint to the end
    int n_route;
    Vec2 route[PLAN_MAX_WP + 1];
    double rest[PLAN_MAX_WP + 1];
} Ctx;

typedef struct { double v, w; } Cmd;

// Highest forward speed that still leaves room for turn rate w (wheel-power budget: translate + |differential| <= 100)
static double vmax_for_w(double w) {
    double diff = 5.4 + fabs(w) / 0.08;
    double v = 0.628 * (100.0 - diff - 10.5);
    return fmin(v, CTRL_V_STRIKE);
}

// Strike-ready: on the shot line, aligned with it, behind the ball at the right distance, and moving.
// Optionally reports the lateral offset, heading error and along-line position.
static int is_ready(const Ctx *c, Vec2 p, double psi, double v, double *lat, double *head_err, double *along) {
    double rx = p.x - c->ball.x, ry = p.y - c->ball.y;
    double along_line = rx * c->shot_dir.x + ry * c->shot_dir.y;
    double lateral = -rx * c->shot_dir.y + ry * c->shot_dir.x;
    double heading_err = wrap(psi - c->shot_angle);
    if (lat) *lat = lateral;
    if (head_err) *head_err = heading_err;
    if (along) *along = along_line;
    return fabs(lateral) <= MPC_READY_LAT_CM
        && fabs(heading_err) <= MPC_READY_HEAD_RAD
        && along_line <= -fmax(c->strike_dist - MPC_READY_NEAR_CM, 24.0)
        && along_line >= -(c->strike_dist + MPC_READY_FAR_EXTRA_CM)
        && v >= MPC_READY_V_CMPS;
}

// The base policy: where to aim and how to steer (no phases: speed falls with the heading error,
// a big error turns on the spot only as a last resort). *k is the current route waypoint index.
static Cmd base_policy(const Ctx *c, Vec2 p, double psi, int *k) {
    while (*k < c->n_route - 1 && hyp(c->route[*k].x - p.x, c->route[*k].y - p.y) < MPC_SWITCH_CM) (*k)++;

    Vec2 aim;
    double path_len = 0;
    if (*k < c->n_route - 1) {
        aim = c->route[*k];
    } else {
        // Last leg: follow the shortest curvature-bounded (Dubins) path to the strike pose, ending on
        // the shot line pointing along it, with a carrot a little way ahead
        double px, py, pth;
        if (hyp(c->strike_pos.x - p.x, c->strike_pos.y - p.y) > 4.0
            && mpc_dubins_point(p.x, p.y, psi, c->strike_pos.x, c->strike_pos.y, c->shot_angle,
                                MPC_DUBINS_R_CM, MPC_CARROT_CM, &px, &py, &pth, &path_len))
            aim = (Vec2){px, py};
        else
            aim = (Vec2){c->strike_pos.x + c->shot_dir.x * 20.0, c->strike_pos.y + c->shot_dir.y * 20.0};
        if (path_len < MPC_CARROT_CM) {
            // Path nearly over: carry on along the shot line
            aim = (Vec2){c->strike_pos.x + c->shot_dir.x * (MPC_CARROT_CM - path_len),
                         c->strike_pos.y + c->shot_dir.y * (MPC_CARROT_CM - path_len)};
        }
    }

    double err = wrap(atan2(aim.y - p.y, aim.x - p.x) - psi);
    Cmd m;
    if (fabs(err) > MPC_PIVOT_RAD) {
        m.v = 0;
        m.w = err > 0 ? 2.2 : -2.2;
        return m;
    }
    double cos_err = cos(err);
    m.v = fmin(CTRL_V_TRANSIT * cos_err * cos_err, vmax_for_w(2.2 * err));
    if (m.v < 14.0) m.v = 14.0;
    m.w = fmax(-2.2, fmin(2.2, CTRL_K_HEAD * err));
    return m;
}

static int g_trace = 0;   // debug: print the rollout of the base-policy candidate

// Simulate one candidate: `first_cmd` for `first_steps` steps, then the base policy.
// Returns the cost; *got_ready / *t_ready_out say whether and when the strike-ready state was reached.
static double rollout(const Ctx *c, double x, double y, double psi, double v, double w, Cmd first_cmd, int first_steps,
                      double *t_ready_out, int *got_ready) {
    const double dt = MPC_DT, lag_gain = 1.0 - exp(-dt / MPC_TAU_S);
    double cost = 0, t = 0;
    int k = 0;
    *got_ready = 0;
    const double ball_clearance = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0;
    const double opp_clearance = OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0;

    for (int n = 0; n < MPC_STEPS; n++) {
        Cmd cmd = n < first_steps ? first_cmd : base_policy(c, (Vec2){x, y}, psi, &k);
        v += (cmd.v - v) * lag_gain;
        w += (cmd.w - w) * lag_gain;
        double psi_mid = psi + 0.5 * w * dt;
        psi += w * dt;
        x += v * cos(psi_mid) * dt;
        y += v * sin(psi_mid) * dt;
        t += dt;
        Vec2 p = {x, y};
        if (g_trace && n % 4 == 0) {
            fprintf(stderr, "       n=%2d k=%d pos=(%.0f,%.0f) psi=%.0f v=%.0f cmd(%.0f,%.1f) J=%.2f dBall=%.0f\n",
                    n, k, x, y, psi * 57.3, v, cmd.v, cmd.w, cost, hyp(x - c->ball.x, y - c->ball.y));
        }

        // Ball body (rolling ball decelerates at ROLL_C0_CMPS2)
        double ball_t = fmin(t, c->ball_tmax);
        double ball_travel_t = c->ball_tmax > 0
            ? ball_t - 0.5 * ROLL_C0_CMPS2 * ball_t * ball_t / fmax(hyp(c->ball_v.x, c->ball_v.y), 1e-9)
            : 0.0;
        double bx = c->ball.x + c->ball_v.x * ball_travel_t, by = c->ball.y + c->ball_v.y * ball_travel_t;
        double ball_dist = hyp(x - bx, y - by);
        if (ball_dist < ball_clearance)
            cost += MPC_PEN_BALL * (ball_clearance - ball_dist) / 10.0 + (ball_dist < MPC_BALL_HARD_CM ? MPC_PEN_BALL_HARD : 0.0);

        // Opponent (extrapolated at most 0.8 s)
        if (c->opp) {
            double opp_t = fmin(t + PLAN_CMD_DELAY_S, 0.8);
            double ox = c->opp_p.x + c->opp_v.x * opp_t, oy = c->opp_p.y + c->opp_v.y * opp_t;
            double opp_dist = hyp(x - ox, y - oy);
            if (opp_dist < opp_clearance)
                cost += MPC_PEN_OPP * (opp_clearance - opp_dist) / 10.0 + (opp_dist < OPP_RADIUS_CM + 15.0 ? MPC_PEN_BALL_HARD : 0.0);
        }

        // Walls and the playable box
        {
            double wall_dist = field_wall_dist(c->f, p);
            if (wall_dist < MPC_WALL_MARGIN_CM) cost += MPC_PEN_WALL * (MPC_WALL_MARGIN_CM - wall_dist) / 6.0;
            if (!field_robot_ok(c->f, p, 5.0)) cost += MPC_PEN_BALL_HARD;
        }

        if (is_ready(c, p, psi, v, NULL, NULL, NULL)) {
            *got_ready = 1;
            *t_ready_out = t;
            return cost + t;
        }
    }

    // Not ready within the horizon: time so far + the route still to go at nominal speed + a penalty for not being there
    double dist_to_wp = hyp(c->route[k].x - x, c->route[k].y - y);
    return cost + t + (dist_to_wp + c->rest[k]) / PLAN_V_NOM_CMPS + 1.0;
}

// Safety filter: near a wall, reject a forward command whose short look-ahead point is closer to the wall than we are now.
static int filter_blocks(const MpcIn *in, double wall_dist_now, double v) {
    if (v <= 1.0 || wall_dist_now > MPC_FILTER_BAND_CM + 0.5) return 0;
    Vec2 ahead = {in->self.x + cos(in->psi) * v * 0.35, in->self.y + sin(in->psi) * v * 0.35};
    return field_wall_dist(&in->f, ahead) < wall_dist_now;
}

Motion mpc_step(MpcState *s, const MpcIn *in, double now, MpcOut *out) {
    Motion zero = {0, 0};
    MpcOut o;
    memset(&o, 0, sizeof o);
    if (out) *out = o;

    Ctx c;
    memset(&c, 0, sizeof c);
    c.f = &in->f;
    c.ball = in->ball;
    c.shot_dir = in->push_dir;
    c.shot_angle = atan2(c.shot_dir.y, c.shot_dir.x);
    c.strike_pos = in->strike_pos;
    c.strike_dist = hyp(c.strike_pos.x - c.ball.x, c.strike_pos.y - c.ball.y);
    {
        // Only a clearly rolling ball is extrapolated
        double ball_speed = hyp(in->ball_vel.x, in->ball_vel.y);
        if (ball_speed > 12.0) {
            c.ball_v = in->ball_vel;
            c.ball_tmax = ball_speed / ROLL_C0_CMPS2;
        }
    }
    c.opp = in->opp_valid;
    c.opp_p = in->opp_pos;
    c.opp_v = in->opp_vel;
    {
        // Cap the opponent's velocity at 60 cm/s
        double opp_speed = hyp(c.opp_v.x, c.opp_v.y);
        if (opp_speed > 60.0) {
            c.opp_v.x *= 60.0 / opp_speed;
            c.opp_v.y *= 60.0 / opp_speed;
        }
    }

    // Route: the visibility-graph path to the strike pose round the ball and the opponent
    // (recomputed every frame, so a moving opponent re-routes it)
    {
        PlanCircle obstacles[2];
        int n_obstacles = 0;
        obstacles[n_obstacles++] = (PlanCircle){in->ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
        if (in->opp_valid) obstacles[n_obstacles++] = (PlanCircle){in->opp_pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
        Vec2 waypoints[PLAN_MAX_WP];
        double path_len;
        int n_wp = plan_path(&in->f, in->self, in->strike_pos, obstacles, n_obstacles, 12.0, waypoints, PLAN_MAX_WP, &path_len);
        if (n_wp <= 0) return zero;   // the strike pose is not routable (box / obstacle): the caller uses the legacy controller

        c.n_route = n_wp;
        for (int i = 0; i < n_wp; i++) c.route[i] = waypoints[i];
        c.rest[n_wp - 1] = 0;
        for (int i = n_wp - 2; i >= 0; i--)
            c.rest[i] = c.rest[i + 1] + hyp(c.route[i + 1].x - c.route[i].x, c.route[i + 1].y - c.route[i].y);
        o.n_guide = n_wp;
        o.guide = c.route[0];
    }
    o.ok = 1;

    // Current modelled speed, then predict the pose one command-delay ahead (the commands already sent are still in flight)
    MpcState model = *s;
    model_advance(&model, now);
    o.ready = is_ready(&c, in->self, in->psi, model.v > 0 ? model.v : 0.0, &o.lat_cm, &o.head_rad, &o.along_cm);
    double x = in->self.x, y = in->self.y, psi = in->psi, v = model.v, w = model.w;
    {
        double lag_gain = 1.0 - exp(-MODEL_H / MPC_TAU_S);
        for (double t = now; t < now + PLAN_CMD_DELAY_S - 1e-9; t += MODEL_H) {
            Motion cmd;
            cmd_at(&model, t + 0.5 * MODEL_H, &cmd);
            v += (cmd.v - v) * lag_gain;
            w += (cmd.w - w) * lag_gain;
            psi += w * MODEL_H;
            x += v * cos(psi) * MODEL_H;
            y += v * sin(psi) * MODEL_H;
        }
    }

    // Candidates: the base policy's own action, and a grid of arcs / spins / reverse
    static const double CAND_V[] = {14.0, 24.0, 34.0, 44.0, 50.0};
    static const double CAND_W[] = {-2.2, -1.2, -0.5, 0.0, 0.5, 1.2, 2.2};
    Cmd cand[64];
    int n_cand = 0, k0 = 0;
    cand[n_cand++] = base_policy(&c, (Vec2){x, y}, psi, &k0);   // index 0 = follow the base policy
    // Spins on the spot
    cand[n_cand++] = (Cmd){0.0, -2.2};
    cand[n_cand++] = (Cmd){0.0, -1.5};
    cand[n_cand++] = (Cmd){0.0, 1.5};
    cand[n_cand++] = (Cmd){0.0, 2.2};
    // Forward arcs
    for (unsigned i = 0; i < sizeof CAND_V / sizeof *CAND_V; i++) {
        for (unsigned j = 0; j < sizeof CAND_W / sizeof *CAND_W; j++) {
            double v_max = vmax_for_w(CAND_W[j]);
            cand[n_cand++] = (Cmd){fmin(CAND_V[i], v_max), CAND_W[j]};
        }
    }
    // Reverse
    cand[n_cand++] = (Cmd){-28.0, -1.2};
    cand[n_cand++] = (Cmd){-28.0, 0.0};
    cand[n_cand++] = (Cmd){-28.0, 1.2};

    double best_cost = INF_;
    Cmd best_cmd = cand[0];
    double t_ready;
    double wall_dist_now = field_wall_dist(&in->f, in->self);

    // Debugging: MPC_DBG_T=<t> dumps the candidates at that time; MPC_BASEONLY scores only the base policy
    const char *dbg_t = getenv("MPC_DBG_T");
    int dbg = dbg_t && fabs(now - atof(dbg_t)) < 0.02;
    if (dbg) {
        fprintf(stderr, "MPC t=%.2f self=(%.1f,%.1f) psi=%.0f model v=%.1f w=%.2f pred=(%.1f,%.1f,%.0f) ball=(%.1f,%.1f) S=(%.1f,%.1f) ng=%d g0=(%.1f,%.1f) ready=%d lat=%.1f head=%.2f along=%.1f\n",
                now, in->self.x, in->self.y, in->psi * 57.3, v, w, x, y, psi * 57.3, in->ball.x, in->ball.y,
                in->strike_pos.x, in->strike_pos.y, c.n_route, c.route[0].x, c.route[0].y, o.ready, o.lat_cm, o.head_rad, o.along_cm);
    }
    int base_only = getenv("MPC_BASEONLY") != NULL;

    for (int i = 0; i < n_cand; i++) {
        if (base_only && i > 0) break;
        if (filter_blocks(in, wall_dist_now, cand[i].v)) continue;

        int got_ready;
        double cost = rollout(&c, x, y, psi, v, w, cand[i], MPC_SEG1_STEPS, &t_ready, &got_ready);
        // Anti-chatter: changing the command costs a little; flipping the turn direction costs more
        cost += MPC_CHATTER_S * (fabs(cand[i].v - s->last.v) / 40.0 + fabs(cand[i].w - s->last.w) / 2.0);
        if (cand[i].w * s->last.w < 0 && fabs(cand[i].w) > 0.4 && fabs(s->last.w) > 0.4) cost += MPC_FLIP_S;
        if (cand[i].v < 0) cost += MPC_REV_S;
        if (i == 0) cost -= MPC_POLICY_BONUS_S;

        if (dbg && i == 0) {
            g_trace = 1;
            double t2;
            int got2;
            rollout(&c, x, y, psi, v, w, cand[i], MPC_SEG1_STEPS, &t2, &got2);
            g_trace = 0;
        }
        if (dbg) fprintf(stderr, "   cand %2d (v=%5.1f w=%5.2f) J=%.2f%s\n", i, cand[i].v, cand[i].w, cost, got_ready ? " ready" : "");

        if (cost < best_cost) {
            best_cost = cost;
            best_cmd = cand[i];
        }
    }

    if (best_cost >= INF_) {
        if (out) out->ok = 0;
        return zero;
    }
    s->last = (Motion){best_cmd.v, best_cmd.w};
    o.cost = best_cost;
    o.v_cmd = best_cmd.v;
    if (out) *out = o;
    return (Motion){best_cmd.v, best_cmd.w};
}

// Pose the robot will have when a command sent NOW starts to act (now + command delay): the measured
// pose advanced through the commands already in flight, with the modelled speed / turn-rate lag.
// Steering from this pose instead of the measured one is what makes a P(D) law behave through the
// delay (the turn-rate term it contains is the derivative action).
void mpc_predict_pose(const MpcState *s, double now, Vec2 pos, double psi, Vec2 *pos_out, double *psi_out, double *w_out) {
    if (w_out) *w_out = 0;
    if (!s->inited) {
        *pos_out = pos;
        *psi_out = psi;
        return;
    }
    MpcState model = *s;
    model_advance(&model, now);
    double x = pos.x, y = pos.y, v = model.v, w = model.w;
    double lag_gain = 1.0 - exp(-MODEL_H / MPC_TAU_S);
    for (double t = now; t < now + PLAN_CMD_DELAY_S - 1e-9; t += MODEL_H) {
        Motion cmd;
        cmd_at(&model, t + 0.5 * MODEL_H, &cmd);
        v += (cmd.v - v) * lag_gain;
        w += (cmd.w - w) * lag_gain;
        psi += w * MODEL_H;
        x += v * cos(psi) * MODEL_H;
        y += v * sin(psi) * MODEL_H;
    }
    pos_out->x = x;
    pos_out->y = y;
    *psi_out = psi;
    if (w_out) *w_out = w;
}
