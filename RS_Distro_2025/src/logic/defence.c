#include "defence.h"
#include "config.h"
#include "steer.h"
#include "plan.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// ============================================================================
// Per-frame context
// ============================================================================
// The StateDef callbacks only receive (World *), so everything else they need (the field, the pose, the
// derived quantities) is computed once per frame into this file-local struct. The brain is single threaded.

typedef struct {
    DefenceFsm *d;
    Field f;
    double now;
    double opp_speed;

    Vec2 self, ball, ball_vel, opp, goal;   // goal = centre of OUR goal mouth
    double psi;                             // our heading
    int ball_valid, opp_valid;

    int zone_self, zone_ball, zone_opp;     // 1 (theirs) .. 3 (ours)
    double ratio;                           // ball_to_opp / ball_to_us
    int gate_start, gate_keep;              // master gate without / with hysteresis
    int aimed, aimed_keep;                  // opponent heading points at our goal (start / keep thresholds)
    int we_nearer_goal;                     // we are closer to our goal than the opponent
    double ball_gap;                        // ball surface to opponent surface (cm)
    int shot;                               // confirmed shot toward our goal
    double shot_ball_speed;
} Ctx;

static Ctx C;
static const char *g_reason = "";

static double dist2(Vec2 a, Vec2 b) { return hypot(a.x - b.x, a.y - b.y); }
static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

static double wrap_angle(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

// ============================================================================
// Zones, gates and triggers
// ============================================================================

// 1 = their third, 2 = middle, 3 = our third
static int zone_of(const Field *f, Vec2 p) {
    double x_own = field_inner_x(f, 1), x_their = field_inner_x(f, 0);
    double fraction = clampd((p.x - x_own) / (x_their - x_own), 0.0, 1.0);
    return fraction < DEF_ZONE_Z3_MAX ? 3 : (fraction < DEF_ZONE_Z2_MAX ? 2 : 1);
}

static double pick_by_zone(int zone, double z1, double z2, double z3) {
    return zone == 3 ? z3 : (zone == 2 ? z2 : z1);
}

// Is the filtered ball velocity a shot at our goal mouth? (single frame; debounced in defence_step)
static int ball_is_shot(const Ctx *c, double *eta, double *y_cross) {
    if (!c->ball_valid) return 0;
    double speed = hypot(c->ball_vel.x, c->ball_vel.y);
    if (speed < DEF_SHOT_MIN_SPEED_CMPS) return 0;

    double x_mouth = field_inner_x(&c->f, 1);
    double toward = c->f.own_at_low_x ? -c->ball_vel.x : c->ball_vel.x;   // > 0: moving toward our end wall
    double dx = x_mouth - c->ball.x;
    if (toward <= 1e-6 || dx * (c->f.own_at_low_x ? -1.0 : 1.0) < 0) return 0;

    double t_goal = dx / c->ball_vel.x;
    if (t_goal <= 0 || t_goal > DEF_SHOT_MAX_ETA_S) return 0;
    double y = c->ball.y + c->ball_vel.y * t_goal;
    if (fabs(y - c->f.mid_y) > c->f.goal_half_width + DEF_SHOT_MOUTH_MARGIN_CM) return 0;

    if (eta) *eta = t_goal;
    if (y_cross) *y_cross = y;
    return 1;
}

static void build_context(DefenceFsm *d, const World *w, const Field *f, double opp_speed) {
    memset(&C, 0, sizeof C);
    C.d = d;
    C.f = *f;
    C.now = w->now;
    C.opp_speed = opp_speed > 1.0 ? opp_speed : 1.0;

    C.self = w->self.pos;
    C.psi = atan2(w->self.heading.y, w->self.heading.x);
    C.ball = w->ball.pos;
    C.ball_vel = w->ball.vel;
    C.ball_valid = w->ball.valid;
    C.opp = w->opp.pos;
    C.opp_valid = w->opp.valid;
    C.goal = field_goal_mouth_centre(f, 1);

    C.zone_self = zone_of(f, C.self);
    C.zone_ball = zone_of(f, C.ball);
    C.zone_opp = C.opp_valid ? zone_of(f, C.opp) : 0;

    if (C.opp_valid) {
        double ball_to_opp = dist2(C.ball, C.opp);
        double ball_to_us = fmax(dist2(C.ball, C.self), 1.0);
        C.ratio = ball_to_opp / ball_to_us;
        double threshold = pick_by_zone(C.zone_ball, DEF_RATIO_Z1, DEF_RATIO_Z2, DEF_RATIO_Z3);
        C.gate_start = C.ratio < threshold;
        C.gate_keep = C.ratio < threshold * DEF_RATIO_HYST;
        C.ball_gap = ball_to_opp - OPP_RADIUS_CM - BALL_RADIUS_CM;
        C.we_nearer_goal = dist2(C.self, C.goal) < dist2(C.opp, C.goal);

        // Is the opponent facing our goal? (angle between its heading and the opponent->goal direction)
        Vec2 h = w->opp.heading;
        Vec2 to_goal = {C.goal.x - C.opp.x, C.goal.y - C.opp.y};
        double hl = hypot(h.x, h.y), gl = hypot(to_goal.x, to_goal.y);
        if (hl > 1e-6 && gl > 1e-6) {
            double c = (h.x * to_goal.x + h.y * to_goal.y) / (hl * gl);
            double angle_deg = acos(clampd(c, -1.0, 1.0)) * 180.0 / M_PI;
            double limit = pick_by_zone(C.zone_opp, DEF_AIM_DEG_Z1, DEF_AIM_DEG_Z2, DEF_AIM_DEG_Z3);
            C.aimed = angle_deg < limit;
            C.aimed_keep = angle_deg < limit * DEF_AIM_HYST;
        }
    }

    // Shot detection with a confirm counter (the velocity is already alpha-beta filtered, this just rejects 1-frame blips)
    if (ball_is_shot(&C, NULL, NULL)) {
        d->shot_frames++;
        if (d->shot_frames >= DEF_SHOT_CONFIRM_FRAMES) d->shot_last_t = C.now;
    } else {
        d->shot_frames = 0;
    }
    C.shot = d->shot_frames >= DEF_SHOT_CONFIRM_FRAMES;
}

// The state the notes ask for when we are not (or no longer) in a defensive state; `keep` uses the exit hysteresis
static int choose_entry(int keep) {
    if (C.shot) {
        g_reason = "shot incoming";
        return DEF_SHOT_GUARD;
    }
    if (!C.opp_valid) {
        g_reason = "opponent not visible";
        return DEF_IDLE;
    }
    int gate = keep ? C.gate_keep : C.gate_start;
    if (!gate) {
        g_reason = "opponent not closer to ball";
        return DEF_IDLE;
    }
    if (C.zone_opp == 3) {
        if (C.zone_self == 3) {
            // Both in our third: defend in between whatever way the opponent faces, if we are nearer the goal
            if (C.we_nearer_goal) {
                if (C.now < C.d->block_cooldown_until) {
                    g_reason = "block cooldown";
                    return DEF_IDLE;
                }
                g_reason = "both in Z3, we are nearer the goal";
                return DEF_INTERCEPT;
            }
            g_reason = "both in Z3, opponent nearer the goal";
            return DEF_IDLE;
        }
        // Ramming is OFF by default: it charges without checking which way they face, and hitting their side is penalised (env ROBO_DEF_RAM=1 enables it). Without it, get back between them and our goal.
        if (!(getenv("ROBO_DEF_RAM") && getenv("ROBO_DEF_RAM")[0] != '0') && !DEF_RAM_ENABLE) {
            if (C.now < C.d->block_cooldown_until) {
                g_reason = "block cooldown";
                return DEF_IDLE;
            }
            g_reason = "opponent in our third: get goal-side";
            return DEF_INTERCEPT;
        }
        if (C.now < C.d->ram_cooldown_until) {
            g_reason = "ram cooldown";
            return DEF_IDLE;
        }
        g_reason = "opponent in Z3, we are in Z1/Z2";
        return DEF_RAM;
    }
    if (keep ? C.aimed_keep : C.aimed) {
        if (C.now < C.d->block_cooldown_until) {
            g_reason = "block cooldown";
            return DEF_IDLE;
        }
        g_reason = "opponent aimed at our goal";
        return DEF_INTERCEPT;
    }
    g_reason = "opponent not aimed at our goal";
    return DEF_IDLE;
}

// ============================================================================
// Targets
// ============================================================================

// Time for us to drive straight to p at full speed (a pivot first if it is not ahead or behind us)
static double our_time_to(Vec2 p) {
    double bearing = atan2(p.y - C.self.y, p.x - C.self.x);
    double err_fwd = fabs(wrap_angle(bearing - C.psi));
    double err = fmin(err_fwd, M_PI - err_fwd);   // reverse is allowed
    return dist2(C.self, p) / DEF_V_MAX_CMPS + err / CTRL_W_MAX;
}

// Point on the opponent->goal line, inside Z3, as far out as we can still beat the opponent to it
// (speed-ratio rule). Falls back to the best-slack point, then to a spot just in front of the mouth.
static Vec2 block_line_point(void) {
    Vec2 to_opp = {C.opp.x - C.goal.x, C.opp.y - C.goal.y};
    double L = hypot(to_opp.x, to_opp.y);
    Vec2 u = L > 1e-6 ? (Vec2){to_opp.x / L, to_opp.y / L}
                      : (Vec2){C.f.own_at_low_x ? 1.0 : -1.0, 0.0};

    double s_max = L - (OPP_RADIUS_CM + BOT_RADIUS_CM + DEF_OPP_CLEAR_CM);
    double s_lo = fmin(DEF_MIN_GOAL_STANDOFF_CM, fmax(s_max, 0.0));
    double best_s = -1, best_slack_s = -1, best_slack = -1e9;
    for (double s = s_lo; s <= s_max; s += DEF_BLOCK_SCAN_STEP_CM) {
        Vec2 p = {C.goal.x + u.x * s, C.goal.y + u.y * s};
        if (!field_robot_ok(&C.f, p, DEF_BLOCK_WALL_MARGIN_CM) || zone_of(&C.f, p) != 3) continue;
        double opp_time = fmax(0.0, dist2(C.opp, p) - OPP_RADIUS_CM) / C.opp_speed;
        double slack = opp_time - our_time_to(p);
        if (slack >= DEF_BLOCK_SLACK_S) best_s = s;     // keeps the largest feasible s
        if (slack > best_slack) { best_slack = slack; best_slack_s = s; }
    }
    double s = best_s >= 0 ? best_s : best_slack_s;
    if (s < 0) {
        // Nothing valid. When the opponent is already near our mouth there is no room to stand clear of it:
        // take the point just touching clearance in front of it (never inside its body, which the
        // body-overlap reflex would fight), otherwise stay near the mouth.
        double touching = L - (OPP_RADIUS_CM + BOT_RADIUS_CM + 2.0);
        s = touching < DEF_MIN_GOAL_STANDOFF_CM ? fmax(touching, 0.0) : fmin(s_max, DEF_BLOCK_FALLBACK_CM);
    }

    Vec2 p = {C.goal.x + u.x * s, C.goal.y + u.y * s};
    // Keep it in the robot-playable box
    p.x = clampd(p.x, C.f.min.x + C.f.depth + DEF_BLOCK_BOX_MARGIN_CM, C.f.max.x - C.f.depth - DEF_BLOCK_BOX_MARGIN_CM);
    p.y = clampd(p.y, C.f.min.y + DEF_BLOCK_BOX_MARGIN_CM, C.f.max.y - DEF_BLOCK_BOX_MARGIN_CM);

    // Light smoothing so the target does not jitter with the opponent's velocity noise
    DefenceFsm *d = C.d;
    if (d->have_target) {
        p.x = DEF_TARGET_SMOOTH * p.x + (1.0 - DEF_TARGET_SMOOTH) * d->target.x;
        p.y = DEF_TARGET_SMOOTH * p.y + (1.0 - DEF_TARGET_SMOOTH) * d->target.y;
    }
    d->target = p;
    d->have_target = 1;
    return p;
}

// Where to stand against a shot: on the ball's path, on a defence line a fixed distance in front of the mouth
// (or where we already are if we are between that line and the ball), so the point only slides sideways with the
// path instead of jumping around as the ball approaches.
static Vec2 shot_guard_point(void) {
    double eta = 0, y_cross = C.f.mid_y;
    double inward = C.f.own_at_low_x ? 1.0 : -1.0;
    double x_line = field_inner_x(&C.f, 1) + inward * DEF_SHOT_LINE_CM;

    Vec2 p;
    if (ball_is_shot(&C, &eta, &y_cross) && fabs(C.ball_vel.x) > 1e-6) {
        // Stay where we are along x if that is already in front of the line and not past the ball
        double x = x_line;
        double ahead_of_line = (C.self.x - x_line) * inward;
        double behind_ball = (C.ball.x - C.self.x) * inward;
        if (ahead_of_line > 0 && behind_ball > DEF_SHOT_MIN_STANDOFF_CM) x = C.self.x;
        double t = (x - C.ball.x) / C.ball_vel.x;
        p = (Vec2){x, C.ball.y + C.ball_vel.y * t};
    } else {
        p = (Vec2){x_line, clampd(C.ball.y, C.f.mid_y - C.f.goal_half_width, C.f.mid_y + C.f.goal_half_width)};
    }
    p.x = clampd(p.x, C.f.min.x + C.f.depth + DEF_BLOCK_BOX_MARGIN_CM, C.f.max.x - C.f.depth - DEF_BLOCK_BOX_MARGIN_CM);
    p.y = clampd(p.y, C.f.min.y + DEF_BLOCK_BOX_MARGIN_CM, C.f.max.y - DEF_BLOCK_BOX_MARGIN_CM);

    // Smooth so a noisy velocity does not make the target twitch
    DefenceFsm *d = C.d;
    if (d->have_target) {
        p.x = DEF_TARGET_SMOOTH * p.x + (1.0 - DEF_TARGET_SMOOTH) * d->target.x;
        p.y = DEF_TARGET_SMOOTH * p.y + (1.0 - DEF_TARGET_SMOOTH) * d->target.y;
    }
    d->target = p;
    d->have_target = 1;
    return p;
}

// Drive to a point WITHOUT ever stopping to turn: curve, and reverse when the target is behind (user rule: no turning on the spot)
static Motion flow_to(Vec2 target, int lock_gear, double v_max, double stop_r, int *arrived) {
    double d = dist2(C.self, target);
    if (arrived) *arrived = d < stop_r;
    if (d < stop_r) return (Motion){0, 0};
    double bearing = atan2(target.y - C.self.y, target.x - C.self.x), err_fwd = wrap_angle(bearing - C.psi), err_rev = wrap_angle(bearing + M_PI - C.psi);
    if (lock_gear) C.d->gear = lock_gear;
    else if (fabs(err_rev) < fabs(err_fwd) - 0.35) C.d->gear = -1;
    else if (fabs(err_fwd) < fabs(err_rev) - 0.35) C.d->gear = 1;
    double err = C.d->gear > 0 ? err_fwd : err_rev, slow = clampd(d / 20.0, 0.4, 1.0);
    return (Motion){C.d->gear * v_max * slow * clampd(cos(err), 0.35, 1.0), clampd(4.0 * err, -3.5, 3.5)};
}

// Drive toward `target` around the opponent (and the ball) via the visibility-graph path, so the full-speed run
// never sweeps through the opponent's body (which the body-overlap reflex then fights).
static Motion steer_around(Vec2 target, int avoid_ball, int lock_gear, double v_max, double stop_r, int *arrived) {
    PlanCircle obstacles[2];
    int n_obstacles = 0;
    if (avoid_ball) obstacles[n_obstacles++] = (PlanCircle){C.ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (C.opp_valid) obstacles[n_obstacles++] = (PlanCircle){C.opp, OPP_RADIUS_CM + BOT_RADIUS_CM + DEF_AVOID_PAD_CM};

    Vec2 wp[PLAN_MAX_WP];
    double path_len;
    int n_wp = plan_path(&C.f, C.self, target, obstacles, n_obstacles, 12.0, wp, PLAN_MAX_WP, &path_len);
    Vec2 next = n_wp > 0 ? wp[0] : target;
    int is_last = (n_wp <= 1);
    int reached = 0;
    Motion m = flow_to(next, lock_gear, v_max, is_last ? stop_r : 3.0, &reached);
    if (arrived) *arrived = reached && is_last;
    C.d->steer_point = next;
    return m;
}

// On the spot we stay still: no turning in place to face the ball (it made no difference in the sim)
static Motion face_ball(void) {
    return (Motion){0, 0};
}

// ============================================================================
// States
// ============================================================================

// ---- IDLE ----
static SkillStatus run_idle(World *w, Motion *out) {
    (void)w;
    *out = (Motion){0, 0};
    return SKILL_RUNNING;
}
static int next_idle(World *w, SkillStatus s, double t) {
    (void)w; (void)s; (void)t;
    DefenceFsm *d = C.d;
    int candidate = choose_entry(0);
    if (candidate == DEF_IDLE || candidate == DEF_SHOT_GUARD) {          // shots are never delayed
        d->entry_cand = 0;
        return candidate;
    }
    // The same candidate must persist briefly (opponent visibility / heading flicker causes one-frame blips)
    if (d->entry_cand != candidate) {
        d->entry_cand = candidate;
        d->entry_since = C.now;
    }
    if (C.now - d->entry_since < DEF_ENTRY_CONFIRM_S) return DEF_IDLE;
    return candidate;
}

// Common exit logic for the states that hold the line: returns a new state id or -1 to stay
static int leave_to(double t_in_state, int target_state) {
    if (target_state == DEF_SHOT_GUARD) return DEF_SHOT_GUARD;          // never delayed
    if (t_in_state < DEF_MIN_DWELL_S) return -1;                          // anti-flicker
    if (target_state == DEF_IDLE) {
        // The reason to defend must be gone for a short while before we really stop (noisy heading / ratio)
        C.d->lost_touched = 1;
        if (C.d->lost_since <= 0) C.d->lost_since = C.now;
        if (C.now - C.d->lost_since < DEF_EXIT_DEBOUNCE_S) return -1;
    }
    return target_state;
}

// ---- INTERCEPT: full-speed run to the block point ----
static SkillStatus run_intercept(World *w, Motion *out) {
    (void)w;
    Vec2 target = block_line_point();
    int arrived = 0;
    *out = steer_around(target, 1, 0, DEF_V_MAX_CMPS, DEF_ARRIVE_CM, &arrived);
    return arrived ? SKILL_DONE : SKILL_RUNNING;
}
static int next_intercept(World *w, SkillStatus s, double t) {
    (void)w;
    int entry = choose_entry(1);
    if (entry != DEF_INTERCEPT) {
        int go = leave_to(t, entry);
        if (go >= 0) return go;
    }
    if (s == SKILL_DONE) { g_reason = "on the line"; return DEF_HOLD; }
    if (t > DEF_INTERCEPT_MAX_S) {
        C.d->block_cooldown_until = C.now + DEF_BLOCK_COOLDOWN_S;
        g_reason = "intercept timeout";
        return DEF_IDLE;
    }
    return DEF_INTERCEPT;
}

// ---- HOLD: stay on the opponent->goal line facing the ball ----
static SkillStatus run_hold(World *w, Motion *out) {
    (void)w;
    Vec2 target = block_line_point();
    if (dist2(C.self, target) <= DEF_HOLD_ARRIVE_FACTOR * DEF_ARRIVE_CM) {
        *out = face_ball();
        return SKILL_DONE;                                // blocking the line of sight
    }
    int arrived = 0;
    *out = steer_around(target, 1, 0, DEF_V_MAX_CMPS, DEF_ARRIVE_CM, &arrived);
    return SKILL_RUNNING;
}
static int next_hold(World *w, SkillStatus s, double t) {
    (void)w;
    int entry = choose_entry(1);
    if (entry != DEF_INTERCEPT && entry != DEF_HOLD) {
        int go = leave_to(t, entry);
        if (go >= 0) return go;
    }
    // Holding for too long (e.g. the opponent just sits on the ball): give the normal attack logic a turn
    if (t > DEF_HOLD_MAX_S) {
        C.d->block_cooldown_until = C.now + DEF_BLOCK_COOLDOWN_S;
        g_reason = "hold timeout";
        return DEF_IDLE;
    }
    // Line blocked and the ball is loose enough to take
    if (s == SKILL_DONE && t > DEF_HOLD_TAKE_DELAY_S && C.ball_valid && C.ball_gap >= DEF_GRAB_GAP_CM) {
        g_reason = "line blocked, ball grabbable";
        return DEF_TAKE_BALL;
    }
    return DEF_HOLD;
}

// ---- TAKE_BALL: along the line of sight to the ball ----
static SkillStatus run_take_ball(World *w, Motion *out) {
    (void)w;
    C.d->pushing = 1;
    int arrived = 0;
    // Around the opponent, straight at the ball (it is the target, so it is not an obstacle)
    *out = steer_around(C.ball, 0, 1, DEF_V_TAKE_CMPS, DEF_TAKE_ARRIVE_CM, &arrived);
    if (dist2(C.self, C.ball) < DEF_TAKE_DONE_CM) return SKILL_DONE;                  // we have it
    if (C.ball_gap < DEF_TAKE_LOST_FRAC * DEF_GRAB_GAP_CM) return SKILL_FAILED;                      // the opponent got to it first
    return SKILL_RUNNING;
}
static int next_take_ball(World *w, SkillStatus s, double t) {
    (void)w;
    int entry = choose_entry(1);
    if (entry == DEF_SHOT_GUARD) return DEF_SHOT_GUARD;
    if (s == SKILL_DONE) { g_reason = "ball taken"; return DEF_IDLE; }
    if (s == SKILL_FAILED) { g_reason = "opponent reached the ball"; return DEF_HOLD; }
    if (entry == DEF_IDLE) {
        int go = leave_to(t, entry);
        if (go >= 0) return go;
    }
    if (t > DEF_TAKE_MAX_S) { g_reason = "take-ball timeout"; return DEF_HOLD; }
    return DEF_TAKE_BALL;
}

// ---- RAM: charge the opponent sitting in our third ----
static SkillStatus run_ram(World *w, Motion *out) {
    C.d->pushing = 1;
    Vec2 lead = {C.opp.x + w->opp.vel.x * DEF_RAM_LEAD_S, C.opp.y + w->opp.vel.y * DEF_RAM_LEAD_S};
    int arrived = 0;
    *out = steer_to_point(C.self, C.psi, lead, &C.d->gear, 1, DEF_V_RAM_CMPS, 0.0, &arrived);
    if (dist2(C.self, C.opp) < OPP_RADIUS_CM + BOT_RADIUS_CM + DEF_RAM_CONTACT_PAD_CM) {
        if (C.d->contact_since <= 0) C.d->contact_since = C.now;
        if (C.now - C.d->contact_since > DEF_RAM_CONTACT_S) return SKILL_DONE;
    } else {
        C.d->contact_since = 0;
    }
    return SKILL_RUNNING;
}
static int next_ram(World *w, SkillStatus s, double t) {
    (void)w;
    int entry = choose_entry(1);
    if (entry == DEF_SHOT_GUARD) return DEF_SHOT_GUARD;
    if (entry == DEF_INTERCEPT) return DEF_INTERCEPT;                                 // we got back into Z3 ahead of it
    if (s == SKILL_DONE || t > DEF_RAM_MAX_S) {
        C.d->ram_cooldown_until = C.now + DEF_RAM_COOLDOWN_S;
        g_reason = s == SKILL_DONE ? "rammed" : "ram timeout";
        return DEF_IDLE;
    }
    if (entry == DEF_IDLE) {
        int go = leave_to(t, entry);
        if (go >= 0) return go;
    }
    return DEF_RAM;
}

// ---- SHOT_GUARD: get onto the ball's path in front of the mouth ----
static SkillStatus run_shot_guard(World *w, Motion *out) {
    (void)w;
    Vec2 target = shot_guard_point();
    int arrived = 0;
    *out = flow_to(target, 0, DEF_V_MAX_CMPS, DEF_SHOT_ARRIVE_CM, &arrived);
    if (arrived) *out = face_ball();
    return (C.now - C.d->shot_last_t > DEF_SHOT_HOLD_S) ? SKILL_DONE : SKILL_RUNNING;
}
static int next_shot_guard(World *w, SkillStatus s, double t) {
    (void)w;
    if (s == SKILL_DONE || t > DEF_SHOT_GUARD_MAX_S) {
        // The shot is over: whatever the notes want now (never SHOT_GUARD again, C.shot is false by then)
        int entry = choose_entry(0);
        if (g_reason[0] == 0) g_reason = "shot over";
        return entry;
    }
    return DEF_SHOT_GUARD;
}

// ============================================================================
// Table
// ============================================================================
// timeout_s is 0 for every state: timeouts are handled inside each `next` (see fsm.h).
static const StateDef DEFENCE_TABLE[] = {
    {DEF_IDLE,       "IDLE",       run_idle,       next_idle,       0.0},
    {DEF_INTERCEPT,  "INTERCEPT",  run_intercept,  next_intercept,  0.0},
    {DEF_HOLD,       "HOLD",       run_hold,       next_hold,       0.0},
    {DEF_TAKE_BALL,  "TAKE_BALL",  run_take_ball,  next_take_ball,  0.0},
    {DEF_RAM,        "RAM",        run_ram,        next_ram,        0.0},
    {DEF_SHOT_GUARD, "SHOT_GUARD", run_shot_guard, next_shot_guard, 0.0},
};
static const int DEFENCE_COUNT = sizeof DEFENCE_TABLE / sizeof DEFENCE_TABLE[0];

const char *defence_state_name(int id) {
    const StateDef *s = fsm_find(DEFENCE_TABLE, DEFENCE_COUNT, id);
    return s ? s->name : "?";
}

void defence_init(DefenceFsm *d) {
    memset(d, 0, sizeof *d);
    d->state = DEF_IDLE;
    d->gear = 1;
}

int defence_step(DefenceFsm *d, const World *w, const Field *f, double opp_speed, Motion *out, Vec2 *target) {
    build_context(d, w, f, opp_speed);
    if (!d->inited) {
        d->inited = 1;
        d->since = C.now;
    }

    World wc = *w;
    Motion motion = {0, 0};
    SkillStatus status = SKILL_RUNNING;
    d->pushing = 0;

    const StateDef *state = fsm_find(DEFENCE_TABLE, DEFENCE_COUNT, d->state);
    if (!state) return 0;
    g_reason = "";
    if (state->run) status = state->run(&wc, &motion);
    d->lost_touched = 0;
    int next_id = state->next(&wc, status, C.now - d->since);
    if (!d->lost_touched) d->lost_since = 0;

    if (next_id != d->state) {
        fsm_log_transition(DEFENCE_TABLE, DEFENCE_COUNT, d->state, next_id, C.now, g_reason);
        d->state = next_id;
        d->since = C.now;
        d->contact_since = 0;
        d->lost_since = 0;
        d->entry_cand = 0;
        if (next_id != DEF_INTERCEPT && next_id != DEF_HOLD) d->have_target = 0;

        // Run the new state this frame so the motion matches the state we report
        d->pushing = 0;
        motion = (Motion){0, 0};
        state = fsm_find(DEFENCE_TABLE, DEFENCE_COUNT, d->state);
        if (state && state->run) state->run(&wc, &motion);
    }

    if (getenv("DEFENCE_DBG2")) fprintf(stderr, "DD2 t=%.2f st=%s ballv(%.0f,%.0f) valid=%d shot=%d frames=%d ratio=%.2f aimed=%d zs=%d zb=%d zo=%d\n", C.now, defence_state_name(d->state), C.ball_vel.x, C.ball_vel.y, C.ball_valid, C.shot, d->shot_frames, C.ratio, C.aimed, C.zone_self, C.zone_ball, C.zone_opp);
    if (getenv("DEFENCE_DBG") && d->state != DEF_IDLE)
        fprintf(stderr, "DDBG t=%.2f %s self(%.0f,%.0f) psi=%.2f tgt(%.0f,%.0f) opp(%.0f,%.0f) v=%.1f w=%.2f gear=%d\n", C.now, defence_state_name(d->state), C.self.x, C.self.y, C.psi, d->target.x, d->target.y, C.opp.x, C.opp.y, motion.v, motion.w, d->gear);
    if (d->state == DEF_IDLE) return 0;
    *out = motion;
    if (target) *target = d->have_target ? d->target : C.self;
    return 1;
}
