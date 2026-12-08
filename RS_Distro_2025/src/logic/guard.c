#include "guard.h"
#include "blitz.h"
#include "config.h"
#include "settings.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

static double wrap(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}
static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static double dist(Vec2 a, Vec2 b) { return hypot(a.x - b.x, a.y - b.y); }

void guard_init(Guard *g) {
    memset(g, 0, sizeof *g);
    g->gear = 1;
    // opponent configuration (notes: set by hand before a match): ROBO_OPP_SPEED = their top speed in cm/s; otherwise learnt during play
    const char *e = getenv("ROBO_OPP_SPEED");
    g->opp_speed_seen = e && atof(e) > 10.0 ? atof(e) : 40.0;
}

const char *guard_state_name(int s) {
    static const char *n[] = {"OFF", "BLOCK", "KEEPER", "INTERCEPT", "CHALLENGE"};
    return s >= 0 && s <= 4 ? n[s] : "?";
}

// time for a differential robot at `pos` facing `psi` to reach `p`: turn (roughly, it turns while it drives) + distance; reverse allowed
static double reach_time(Vec2 pos, double psi, int psi_ok, Vec2 p, double speed, int may_reverse) {
    double d = dist(pos, p);
    double turn = 0.5;
    if (psi_ok && d > 3.0) {
        double e = fabs(wrap(atan2(p.y - pos.y, p.x - pos.x) - psi));
        if (may_reverse && e > M_PI / 2) e = M_PI - e;
        turn = e / 5.0;
    }
    return 0.12 + turn + d / fmax(speed, 15.0);
}

// drive to `target` without stopping to turn; `hold_cm`: considered there. Reverses when the target is behind.
static Motion go_to(Guard *g, const GuardIn *in, Vec2 target, double peak, double hold_cm, double face_psi, int lock_forward) {
    double dx = target.x - in->self.x, dy = target.y - in->self.y, r = hypot(dx, dy), los = atan2(dy, dx);
    if (r < hold_cm) {
        // there: line the nose up with the ball by a short creep along an arc (forward then back, never a standing spin that loses the spot)
        double e = wrap(face_psi - in->psi);
        if (fabs(e) < 0.3) return (Motion){0, 0};
        return blitz_motion_from(0.0, clamp(0.8 * e, -settings()->align_turn, settings()->align_turn));
    }
    double ef = wrap(los - in->psi), er = wrap(los + M_PI - in->psi);
    double bx = (in->ball.x - in->self.x) * cos(in->psi) + (in->ball.y - in->self.y) * sin(in->psi);
    double by = -(in->ball.x - in->self.x) * sin(in->psi) + (in->ball.y - in->self.y) * cos(in->psi);
    if (settings()->clash && dist(in->self, in->opp) < OPP_CONTACT_CM && bx > 2.0 && bx < 28.0 && fabs(by) < 14.0) lock_forward = 1;   // do not back away from a contested ball
    // forward / reverse: with the spot near 90 degrees and noisy it flipped many times a second, cancelling out, so a change must stand for 0.4 s
    int gear = g->gear;
    if (lock_forward) gear = 1;
    else if (fabs(er) < fabs(ef) - 0.4) gear = -1;
    else if (fabs(ef) < fabs(er) - 0.4) gear = 1;
    if (gear != g->gear && (lock_forward || !settings()->challenge || in->now - g->gear_t > 0.4)) {
        g->gear = gear;
        g->gear_t = in->now;
    }
    double e = g->gear > 0 ? ef : er;
    double k = 2.2 * sin(clamp(e, -1.57, 1.57)) / fmax(r, 14.0);
    // defence is not a precision move: stay fast, ease off only in the last few cm
    double p = peak * clamp((r - hold_cm * 0.5) / (settings()->challenge ? 14.0 : 28.0), settings()->challenge || g->care ? 0.6 : 0.3, 1.0);
    if (fabs(e) > 1.2) return settings()->challenge ? blitz_motion_from(g->gear * 0.30, e > 0 ? 0.65 : -0.65) : blitz_motion_from(g->gear * 0.15, e > 0 ? 0.45 : -0.45);
    Motion m = blitz_motion_curve(g->gear * k, p, settings()->challenge ? 0.75 : 0.5, g->gear > 0);
    if (g->gear < 0) m.w = -m.w;   // curve helper mirrors speed only: keep the turn sense toward the target
    return m;
}

int guard_step(Guard *g, const GuardIn *in, Motion *out, Vec2 *target) {
    const Field *f = &in->f;
    double now = in->now;
    Vec2 goal = {f->own_at_low_x ? f->min.x + f->depth : f->max.x - f->depth, f->mid_y};   // centre of OUR mouth line
    double inward = f->own_at_low_x ? 1.0 : -1.0;
    double length = (f->max.x - f->depth) - (f->min.x + f->depth);
    Vec2 ball = in->ball, bv = in->ball_vel;

    // ---- bookkeeping ----
    int in_ours = in->ball_valid && (ball.x - goal.x) * inward < 0.5 && fabs(ball.y - f->mid_y) < f->goal_half_width;
    if (in_ours && !g->ball_in_ours) g->conceded++;
    g->ball_in_ours = in_ours;
    double opp_v = hypot(in->opp_vel.x, in->opp_vel.y);
    // PARKED OPPONENT: how long since they moved more than 5 cm (a new sighting after 1 s unseen starts over)
    if (in->opp_valid) {
        if (g->opp_ref_t <= 0 || now - g->opp_seen_t > 1.0 || dist(in->opp, g->opp_ref) > 5.0) {
            g->opp_ref = in->opp;
            g->opp_ref_t = now;
        }
        g->opp_seen_t = now;
        g->opp_still_s = now - g->opp_ref_t;
    } else if (now - g->opp_seen_t > 1.0)
        g->opp_still_s = 0;
    if (in->opp_valid) {
        // their top speed: the brain's estimate (median of 0.4 s samples, decaying). The old one here only ever rose, on single noisy frames, and sat at 100 cm/s for a whole match (log 20261207_221922)
        if (in->opp_speed > 0) g->opp_speed_seen = clamp(in->opp_speed, settings()->guard_opp_min, settings()->guard_opp_max);
        double hl = hypot(in->opp_heading.x, in->opp_heading.y);
        if (hl > 0.5) {
            double h = atan2(in->opp_heading.y, in->opp_heading.x);
            if (opp_v > 18.0) {   // the jersey axis can be read 180 degrees out: motion settles it
                if (cos(h - atan2(in->opp_vel.y, in->opp_vel.x)) < 0) h = wrap(h + M_PI);
                g->opp_psi_ok = 1;
            } else if (g->opp_psi_ok && cos(h - g->opp_psi) < 0)
                h = wrap(h + M_PI);
            g->opp_psi = h;
        }
    }
    if (!in->opp_valid || !in->ball_valid) {
        g->state = GUARD_OFF;
        return 0;
    }
    // PATIENCE: a ball that has not moved for a while is a stand-off, not an attack. Watching it forever scores nothing (and a team that never attacks may get no penalty shot).
    if (g->still_since <= 0 || dist(ball, g->still_ref) > 6.0) {
        g->still_since = now;
        g->still_ref = ball;
    } else if (g->state != GUARD_OFF && now - g->still_since > settings()->guard_patience   /* off: in the sim it cost more goals than it won */) {
        g->release_until = now + 3.0;
        g->still_since = now;
    }
    if (now < g->release_until && hypot(bv.x, bv.y) < 25.0) {
        g->state = GUARD_OFF;
        return 0;
    }

    // ---- the race for the ball ----
    double ball_goal = dist(ball, goal);
    double zone_x = clamp(ball_goal / length, 0.0, 1.0);   // 0 at our mouth, 1 at theirs
    // adaptive: every goal conceded pushes the zones outward; a lead makes us more careful
    double widen = 0.05 * fmin(g->conceded, 2) + 0.02 * clamp(settings()->score_diff, -3.0, 3.0);
    int zone = zone_x > 0.75 - widen ? 0 : zone_x > 0.55 - widen ? 1 : zone_x > 0.40 - widen ? 2 : zone_x > 0.22 - widen ? 3 : 4;

    Vec2 lead = {ball.x + bv.x * 0.3, ball.y + bv.y * 0.3};
    double self_bf = (ball.x - in->self.x) * cos(in->psi) + (ball.y - in->self.y) * sin(in->psi);
    double self_bl = -(ball.x - in->self.x) * sin(in->psi) + (ball.y - in->self.y) * cos(in->psi);
    int we_hold = self_bf > 4.0 && self_bf < 19.0 && fabs(self_bl) < 7.0;
    // our time: to the ball, plus the cost of getting round if we are not behind it (relative to attacking their goal)
    Vec2 their = {f->own_at_low_x ? f->max.x : f->min.x, f->mid_y};
    double att = atan2(their.y - lead.y, their.x - lead.x), from = atan2(lead.y - in->self.y, lead.x - in->self.x);
    double t_us = reach_time(in->self, in->psi, 1, lead, 60.0, 0) + 0.45 * fabs(wrap(from - att)) / M_PI * 2.0;
    double d_opp_ball = dist(in->opp, lead);
    double t_them = reach_time(in->opp, g->opp_psi, g->opp_psi_ok, lead, settings()->guard_opp_frac * g->opp_speed_seen, 1) - 14.0 / fmax(g->opp_speed_seen, 20.0);
    int they_hold = d_opp_ball < 24.0 && (!g->opp_psi_ok || cos(g->opp_psi - atan2(ball.y - in->opp.y, ball.x - in->opp.x)) > 0.5);
    g->t_us = t_us;
    g->t_them = t_them;

    // ---- a shot / ball running at our goal ----
    double toward = -bv.x * inward;   // > 0: moving to our end
    int running = 0;
    if (toward > settings()->guard_shot_v) {
        double tx = (goal.x - ball.x) / bv.x;
        double y_at = ball.y + bv.y * tx;
        running = tx > 0 && tx < 2.5 && fabs(y_at - f->mid_y) < f->goal_half_width + 10.0;
    }

    // ---- defend or not ----
    static const double margin_by_zone[5] = {-9.0, -0.5, -0.25, 0.0, 0.35};   // defend if t_them < t_us + margin
    double margin = margin_by_zone[zone] + settings()->guard_margin + 0.1 * clamp(settings()->score_diff, -2.0, 2.0);   // leading: defend more readily; behind: less
    int was = g->state != GUARD_OFF;
    int defend = (!we_hold && t_them < t_us + margin + (was ? 0.25 : 0.0)) || (they_hold && zone >= 1 && !we_hold);
    if (running && !we_hold && t_us > 0.3) defend = 1;
    // never keep defending a loose ball we can clearly get
    if (!they_hold && !running && t_us < t_them - 0.25) defend = 0;
    // a parked robot is not attacking: stop waiting for it. Longer near our goal, where they may only be lining up a shot. The own-goal care rule below still applies.
    if (!running && g->opp_still_s > (zone >= 3 ? settings()->guard_stall_near_s : settings()->guard_stall_s)) defend = 0;
    // OWN-GOAL CARE: ball near our goal and we are not goal-side of it. With a parked opponent, HYSTERESIS: takes over below 6 cm goal-side, lets go only at 9. With one threshold the robot sat right on it and defence (reversing)
    // and attack (driving on) swapped every few frames, cancelling out, for 40 s (lab 2026-12-07 21:38). With a PARKED opponent, if it has not moved the ball or let go for 5 s, the attack gets 3 s.
    {
        double care = settings()->guard_care_cm;
        double gx = goal.x - ball.x, gy = goal.y - ball.y, gl = fmax(hypot(gx, gy), 1.0);
        double along = ((in->self.x - ball.x) * gx + (in->self.y - ball.y) * gy) / gl;
        int parked = g->opp_still_s > 2.0;   // both safeguards only in a stand-off: against a live opponent they conceded more (sim)
        int held = g->care && parked;
        int want = care > 0 && !we_hold && ball_goal < care + (held ? 5.0 : 0.0) && along < (held ? 9.0 : 6.0) && !(parked && now < g->care_off_until);
        if (want && (!g->care || dist(ball, g->care_ball) > 6.0)) {
            g->care_since = now;
            g->care_ball = ball;
        } else if (want && parked && now - g->care_since > 5.0) {
            g->care_off_until = now + 3.0;
            want = 0;
        }
        g->care = want;
        if (g->care) defend = 1;
    }
    if (defend != g->engaged) {
        if (g->flip_t <= 0) g->flip_t = now;
        if (now - g->flip_t < 0.3 && g->engaged && !running && !g->care && settings()->challenge) defend = 1;   // start defending at once, stop only after 0.3 s
        else {
            g->engaged = defend;
            g->flip_t = 0;
        }
    } else
        g->flip_t = 0;
    if (!defend) {
        if (g->state != GUARD_OFF) g->since = now;
        g->state = GUARD_OFF;
        return 0;
    }

    // NEAR OUR OWN GOAL and we are on the wrong side of the ball: touching it from here sends it in. Get to the goal side first (round it, clear of it); only then play it.
    {
        double care = settings()->guard_care_cm;
        double gx = goal.x - ball.x, gy = goal.y - ball.y, gl = fmax(hypot(gx, gy), 1.0);
        double along = ((in->self.x - ball.x) * gx + (in->self.y - ball.y) * gy) / gl;   // > 0: we are between ball and our goal
        (void)care;
        if (g->care && !running) {
            double nx = -gy / gl, ny = gx / gl;
            double side = (in->self.x - ball.x) * nx + (in->self.y - ball.y) * ny >= 0 ? 1.0 : -1.0;
            Vec2 via = {ball.x + gx / gl * 14.0 + side * nx * 27.0, ball.y + gy / gl * 14.0 + side * ny * 27.0};
            if (via.y < f->min.y + 12.0 || via.y > f->max.y - 12.0) via = (Vec2){ball.x + gx / gl * 14.0 - side * nx * 27.0, ball.y + gy / gl * 14.0 - side * ny * 27.0};
            via.x = clamp(via.x, f->min.x + f->depth + 13.0, f->max.x - f->depth - 13.0);
            via.y = clamp(via.y, f->min.y + 12.0, f->max.y - 12.0);
            if (g->state != GUARD_KEEPER) {
                g->state = GUARD_KEEPER;
                g->since = now;
            }
            if (target) *target = via;
            *out = go_to(g, in, via, 1.0, 3.0, atan2(ball.y - in->self.y, ball.x - in->self.x), 0);
            return 1;
        }
    }

    // cover where the ball is GOING: lead it by its own motion, and by theirs while they have it
    Vec2 aim_ball = ball;
    if (settings()->challenge) {
        Vec2 lv = bv;
        if (they_hold) lv = in->opp_vel;
        aim_ball.x = clamp(ball.x + clamp(lv.x, -60.0, 60.0) * 0.3, f->min.x + f->depth, f->max.x - f->depth);
        aim_ball.y = clamp(ball.y + clamp(lv.y, -60.0, 60.0) * 0.3, f->min.y, f->max.y);
    }
    double aim_goal = dist(aim_ball, goal);
    int state = GUARD_BLOCK;
    Vec2 spot;
    double face = atan2(ball.y - in->self.y, ball.x - in->self.x);
    double peak = 1.0, hold = 6.0;
    int lock_forward = 0;

    if (running) {
        // the point of the ball's path where we have the most time to spare
        state = GUARD_INTERCEPT;
        double best = -1e9, sp = hypot(bv.x, bv.y);
        Vec2 p = ball;
        spot = (Vec2){goal.x + inward * 18.0, clamp(ball.y, f->mid_y - 14.0, f->mid_y + 14.0)};
        for (double t = 0.05; t < 2.5; t += 0.05) {
            double s = fmax(0.0, sp - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * sp) * t);
            double travelled = 0.5 * (sp + s) * t;
            p = (Vec2){ball.x + bv.x / fmax(sp, 1.0) * travelled, ball.y + bv.y / fmax(sp, 1.0) * travelled};
            if ((p.x - goal.x) * inward < 12.0 || p.y < 12.0 || p.y > f->max.y - 12.0) break;
            double slack = t - reach_time(in->self, in->psi, 1, p, 60.0, 1);
            if (slack > best) {
                best = slack;
                spot = p;
            }
            if (s <= 0) break;
        }
        hold = 3.0;
    } else if (zone >= 4 || ball_goal < 38.0) {
        // all or nothing: slide on a line just in front of the mouth, on the ball -> goal line
        state = GUARD_KEEPER;
        double line_x = goal.x + inward * settings()->guard_keeper_cm;
        double dx = aim_ball.x - goal.x;
        double y = fabs(dx) > 1.0 ? goal.y + (aim_ball.y - goal.y) * (line_x - goal.x) / dx : aim_ball.y;
        spot = (Vec2){line_x, clamp(y, f->mid_y - 15.0, f->mid_y + 15.0)};
        hold = 4.0;
    } else {
        double d = clamp(aim_goal * 0.42, 26.0, 62.0);
        d = fmin(d, fmax(aim_goal - 22.0, 18.0));
        if (settings()->challenge) {
            // GET ONTO THE SHOT LINE BY THE SHORTEST WAY: the point of the ball -> goal line nearest to us, goal side of the ball
            double ux = (aim_ball.x - goal.x) / fmax(aim_goal, 1.0), uy = (aim_ball.y - goal.y) / fmax(aim_goal, 1.0);
            double far = fmax(aim_goal - 20.0, 16.0);
            d = clamp((in->self.x - goal.x) * ux + (in->self.y - goal.y) * uy, fmin(16.0, far), far);
        }
        spot = (Vec2){goal.x + (aim_ball.x - goal.x) / fmax(aim_goal, 1.0) * d, goal.y + (aim_ball.y - goal.y) / fmax(aim_goal, 1.0) * d};
    }

    // CHALLENGE: they have it, we are on the line and goal side, they face us: meet them head-on and take it
    double self_goal = dist(in->self, goal), opp_goal = dist(in->opp, goal);
    int facing_us = g->opp_psi_ok && cos(g->opp_psi - atan2(in->self.y - in->opp.y, in->self.x - in->opp.x)) > 0.45;
    double off_line = fabs((in->self.x - goal.x) * (ball.y - goal.y) - (in->self.y - goal.y) * (ball.x - goal.x)) / fmax(ball_goal, 1.0);
    int goal_side = self_goal < opp_goal - 4.0 && self_goal < ball_goal + 4.0;
    int nose_on_ball = self_bf > 0 && fabs(atan2(self_bl, self_bf)) < 0.5;
    // ON THE LINE: now go and take it. (The old rule also needed the ball within 48 cm, but the blocking spot was usually farther than that, so it parked and watched.)
    // Rules: head-on contact is fine, hitting their side is not, so go only if the ball is between us or they face along our approach.
    int ball_between = dist(in->self, ball) < dist(in->self, in->opp) - 4.0;
    int head_on = fabs(cos(g->opp_psi - atan2(ball.y - in->self.y, ball.x - in->self.x))) > 0.5;
    int go;
    if (settings()->challenge) {
        int on_line = goal_side && off_line < (g->state == GUARD_CHALLENGE ? 20.0 : 14.0);
        go = on_line && (ball_between || head_on || !they_hold);   // no stopping to aim: the drive law curves onto the ball on the way
    } else
        go = goal_side && off_line < 14.0 && dist(in->self, ball) < 48.0 && nose_on_ball && (facing_us || !they_hold);
    // already touching them with the ball on our nose and our goal behind us: push, never back away to a tidier spot
    if (settings()->challenge && goal_side && dist(in->self, in->opp) < OPP_CONTACT_CM && nose_on_ball && self_bf < 28.0) go = 1;
    // a ball so near our own mouth that driving at it would put our nose past the goal line: hold the keeper line instead
    if (settings()->challenge && go && fabs(ball.y - f->mid_y) < f->goal_half_width + 8.0 && fabs(ball.x - goal.x) < 17.0) go = 0;
    if (!running && go) {
        state = GUARD_CHALLENGE;
        spot = ball;
        peak = settings()->challenge ? 1.0 : they_hold ? 0.75 : 0.9;
        hold = 0.0;
        lock_forward = 1;
    }

    // never aim inside the goal or into a wall
    spot.x = clamp(spot.x, f->min.x + f->depth + 12.0, f->max.x - f->depth - 12.0);
    spot.y = clamp(spot.y, f->min.y + 12.0, f->max.y - 12.0);
    // in front of a mouth the whole body must stay out (nose 15 cm ahead of the axle): a nearer spot is refused by the never-inside-a-goal rule, and we just sat there
    if (settings()->challenge && state != GUARD_CHALLENGE && fabs(spot.y - f->mid_y) < f->goal_half_width + 11.0)
        spot.x = clamp(spot.x, f->min.x + f->depth + 19.0, f->max.x - f->depth - 19.0);

    // do not drive through their body to get there: pass beside them
    if (state != GUARD_CHALLENGE) {
        double sx = spot.x - in->self.x, sy = spot.y - in->self.y, L2 = sx * sx + sy * sy;
        double t = L2 > 1.0 ? clamp(((in->opp.x - in->self.x) * sx + (in->opp.y - in->self.y) * sy) / L2, 0.0, 1.0) : 0.0;
        Vec2 near = {in->self.x + t * sx, in->self.y + t * sy};
        if (t > 0.05 && t < 0.95 && dist(near, in->opp) < 27.0) {
            double nx = -sy / sqrt(L2), ny = sx / sqrt(L2);
            double side = ((near.x - in->opp.x) * nx + (near.y - in->opp.y) * ny) >= 0 ? 1.0 : -1.0;
            spot = (Vec2){clamp(in->opp.x + side * nx * 31.0, f->min.x + f->depth + 12.0, f->max.x - f->depth - 12.0), clamp(in->opp.y + side * ny * 31.0, f->min.y + 12.0, f->max.y - 12.0)};
            hold = 0.0;
        }
    }

    if (g->state != state) {
        g->state = state;
        g->since = now;
        if (getenv("GUARD_DBG")) fprintf(stderr, "guard t=%.2f -> %s zone=S%d t_us=%.2f t_them=%.2f hold=%d\n", now, guard_state_name(state), zone, t_us, t_them, they_hold);
    }
    if (target) *target = spot;
    *out = go_to(g, in, spot, peak, hold, face, lock_forward);
    return 1;
}
