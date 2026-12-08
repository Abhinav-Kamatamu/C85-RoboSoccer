#include "blitz.h"
#include "config.h"
#include "plantmap.h"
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

#define AXLE_TO_BALL_AT_COMB 9.5    // comb face 6.0 + ball radius
#define TIP_F 14.5                  // the funnel teeth, ahead of the axle
static double env_wall_line(void) {   // distance of our centre line from the wall in a wall run (half width 10.8: the front corner reaches the ball)
    static double v = -1;
    if (v < 0) v = getenv("ROBO_WALL_LINE") ? atof(getenv("ROBO_WALL_LINE")) : 11.5;
    return v;
}

void blitz_params_default(BlitzParams *p) {
    // cross-entropy search in .local/new/sim3 (motor model fitted on game driving); 2026-12-08: all the speed limits raised to full (v_max, v_near, v_carry 1.0, v_floor .85) - faster to the ball in the sim and no worse at scoring
    *p = (BlitzParams){.k_theta = 0.224, .k_head = 4.764, .curve_slow = 2.867, .v_max = 1.0, .v_floor = 0.85, .v_near = 1.0, .near_cm = 45.090, .lat_slow = 5.498, .side_cm = 113.859, .back_cm = 22.955, .hold_k = 1.220, .hold_turn = 0.260, .v_carry = 1.0, .stop_margin = -3.537, .kick_range = 38.364, .tol_scale = 0.466, .lead_s = 0.650, .turn_max = 0.775, .clear_cm = 27.753, .rev_deg = 163.000, .rev_run = 26.864};
}

void blitz_init(Blitz *z) {
    memset(z, 0, sizeof *z);
    blitz_params_default(&z->p);
    z->gear = 1;
    z->aim_y = 57.5;
    z->last_kick_t = -10;
    // env ROBO_BLITZ_P="a,b,c,..." overrides the parameters in struct order (used by the optimiser and for lab tuning)
    const char *env = getenv("ROBO_BLITZ_P");
    if (env) {
        double *q = (double *)&z->p;
        for (int i = 0; i < BLITZ_NPARAM && *env; i++) {
            char *end;
            double v = strtod(env, &end);
            if (end == env) break;
            q[i] = v;
            env = *end == ',' ? end + 1 : end;
        }
    }
}

// (speed fraction, turn fraction) in [-1,1] -> wheel powers -> the Motion that drive.c will turn back into exactly those powers
static double g_bat_scale = 1.0;
void blitz_set_plant_scale(double s) {
    if (s > 0.5 && s < 2.0) g_bat_scale = s;
}

Motion blitz_motion_from(double v_frac, double turn) {
    double t = MAX_POWER * v_frac, d = MAX_POWER * turn;
    if (fabs(t) + fabs(d) > MAX_POWER) t = (t > 0 ? 1.0 : -1.0) * fmax(0.0, MAX_POWER - fabs(d));
    double g = drive_gear() * g_bat_scale;   // drive.c divides by the same two factors, so the powers come out exactly as asked
    Motion m = {g * plantmap_v_ss(t), g * plantmap_w_ss(t, d)};
    return m;
}

// Drive curvature k (1/cm, sign = turn sense) with the FASTER wheel at `peak` (fraction of full power): the inner wheel slows only as much as the curve needs. turn_max caps the differential.
Motion blitz_motion_curve(double k, double peak, double turn_max, int forward) {
    double g = drive_gear(), lo = 0.0, hi = fmin(turn_max, peak);
    for (int i = 0; i < 18; i++) {
        double d = 0.5 * (lo + hi), t = MAX_POWER * (peak - d);
        double v = g * plantmap_v_ss(t), w = fabs(g * plantmap_w_ss(t, MAX_POWER * d));
        if (w > fabs(k) * fmax(v, 6.0)) hi = d;
        else lo = d;
    }
    double d = lo, t = peak - d;
    return blitz_motion_from(forward ? t : -t, k >= 0 ? d : -d);
}

// is the robot allowed to be here? (inside the walls, never in a goal protrusion)
static int inside(const Field *f, Vec2 p, double margin) {
    return p.x > f->min.x + f->depth + margin && p.x < f->max.x - f->depth - margin && p.y > f->min.y + margin && p.y < f->max.y - margin;
}

// how far the opponent's body is from the ball's way to `to` (negative = in the way). The opponent keeps moving a little before it can react.
static double lane_gap(const BlitzIn *in, Vec2 ball, Vec2 to) {
    if (!in->opp_valid) return 100.0;
    Vec2 o = {in->opp.x + in->opp_vel.x * 0.25, in->opp.y + in->opp_vel.y * 0.25};
    double dx = to.x - ball.x, dy = to.y - ball.y, L2 = dx * dx + dy * dy;
    double t = L2 > 1e-9 ? clamp(((o.x - ball.x) * dx + (o.y - ball.y) * dy) / L2, 0.0, 1.0) : 0.0;
    return hypot(o.x - ball.x - t * dx, o.y - ball.y - t * dy) - (12.5 + BALL_RADIUS_CM);
}

// Which point of the scoring slot is most open (with a preference for the middle and for keeping the last choice)
static double open_aim(Blitz *z, const BlitzIn *in, Vec2 ball, Vec2 aim, double *gap_out) {
    static const double offs[5] = {0.0, 5.0, -5.0, 7.5, -7.5};
    double best = -1e9, best_y = aim.y, best_gap = 0;
    for (int i = 0; i < 5; i++) {
        double y = aim.y + offs[i], gap = lane_gap(in, ball, (Vec2){aim.x, y});
        double score = fmin(gap, 8.0) - 0.12 * fabs(offs[i]) - 0.05 * fabs(y - z->aim_y);
        if (score > best) {
            best = score;
            best_y = y;
            best_gap = gap;
        }
    }
    *gap_out = best_gap;
    z->aim_y = best_y;
    return best_y;
}

double blitz_clear_heading(const BlitzIn *in, Vec2 ball, double toward) {
    double fwd = toward > 0 ? 0.0 : M_PI, best = -1e9, best_a = fwd;
    const double offs[2] = {settings()->clear_angle, -settings()->clear_angle};   // forward and across: off a side wall and on into their half
    for (int i = 0; i < 2; i++) {
        double a = fwd + offs[i];
        Vec2 to = {ball.x + cos(a) * 45.0, ball.y + sin(a) * 45.0};
        double score = fmin(lane_gap(in, ball, to), 20.0) - 5.0 * fabs(wrap(a - in->psi));
        if (score > best) {
            best = score;
            best_a = a;
        }
    }
    return wrap(best_a);
}

int blitz_must_clear(const Field *f, const BlitzIn *in, Vec2 ball) {
    double their_x = f->own_at_low_x ? f->max.x : f->min.x, mid = 0.5 * (f->min.x + f->max.x);
    double toward = their_x > mid ? 1.0 : -1.0;
    return settings()->clear && in->opp_valid && (ball.x - mid) * toward < -settings()->clear_depth && dist(in->opp, ball) < settings()->clear_opp_cm;
}

// Shot direction for the ball: at the goal, but turned so that the place we must come from is inside the field
static double shot_direction(const Field *f, Vec2 ball, Vec2 aim) {
    double want = atan2(aim.y - ball.y, aim.x - ball.x);
    for (int i = 0; i < 18; i++) {
        double off = (i + 1) / 2 * 0.17 * ((i & 1) ? 1.0 : -1.0);
        double a = want + (i ? off : 0.0);
        Vec2 behind = {ball.x - cos(a) * (AXLE_TO_BALL_AT_COMB + 6.0), ball.y - sin(a) * (AXLE_TO_BALL_AT_COMB + 6.0)};
        if (inside(f, behind, 9.0)) return a;
    }
    return want;
}

static Motion wall_play(Blitz *z, const BlitzIn *in, Vec2 ball, double toward);

static Motion blitz_decide(Blitz *z, const BlitzIn *in) {
    const BlitzParams *p = &z->p;
    const Field *f = &in->f;
    double now = in->now, psi = in->psi;
    Vec2 self = in->self;
    double c = cos(psi), s = sin(psi);

    double their_x = f->own_at_low_x ? f->max.x : f->min.x;
    double toward = their_x > 0.5 * (f->min.x + f->max.x) ? 1.0 : -1.0;
    double mouth_x = their_x - toward * f->depth;   // the line the robot must never cross inside the mouth
    Vec2 aim = {their_x, f->mid_y};
    double gap = 100.0;
    if (in->opp_valid) aim.y = open_aim(z, in, in->ball, aim, &gap);   // aim at the open part of the slot
    else z->aim_y = f->mid_y;

    // stall: told to drive but not moving -> back out briefly
    if (z->mode == 5) {
        if (now - z->mode_t < 0.35) return blitz_motion_from(-0.6 * z->gear, 0.15);
        z->mode = 0;
        z->mode_t = now;
        z->stall_t0 = now;
        z->stall_ref = self;
    }
    int against_them = settings()->clash && in->opp_valid && dist(self, in->opp) < OPP_CONTACT_CM;
    if (z->mode == 5 && against_them) z->mode = 0;
    if (z->stall_t0 == 0 || dist(self, z->stall_ref) > 4.0 || fabs(wrap(psi - z->stall_psi)) > 0.3 || z->mode == 3 || against_them || (settings()->clash && fabs(in->v) < 8.0)) {
        z->stall_t0 = now;
        z->stall_ref = self;
        z->stall_psi = psi;
    } else if (now - z->stall_t0 > 0.8) {
        z->mode = 5;
        z->mode_t = now;
        return blitz_motion_from(-0.6 * z->gear, 0.15);
    }

    Vec2 ball = in->ball;
    {
        double side = fmin(ball.y - f->min.y, f->max.y - ball.y);
        double end = fmin(ball.x - (f->min.x + f->depth), (f->max.x - f->depth) - ball.x);
        int on_wall = side < 9.0 || (end < 7.5 && fabs(ball.y - f->mid_y) > 9.0);   // 7.5, not 13: a ball a little off the end wall is not a wall ball (the wall move never reached it)
        // watchdog: a wall move that has not moved the ball for 2.5 s is not going to (e.g. its start point is beyond the side wall): use the normal approach for 3 s
        if (!on_wall || (z->mode != 6 && z->mode != 7)) z->wall_busy = 0;
        else if (!z->wall_busy || dist(ball, z->wall_ref) > 4.0) { z->wall_busy = 1; z->wall_t0 = now; z->wall_ref = ball; }
        else if (now - z->wall_t0 > 2.5) { z->wall_off_until = now + 3.0; z->wall_busy = 0; z->mode = 0; }
        if (now < z->wall_off_until) on_wall = 0;
        if (on_wall && blitz_wall_enabled() && z->mode != 3) {
            double rf = (ball.x - self.x) * c + (ball.y - self.y) * s;
            int carrying = z->mode == 2 && rf > 4.0 && rf < TIP_F + 5.0;
            if (!carrying) return wall_play(z, in, ball, toward);
        }
        if (z->mode == 6 || z->mode == 7) z->mode = 0;
    }
    double rx = ball.x - self.x, ry = ball.y - self.y;
    double bf = rx * c + ry * s, bl = -rx * s + ry * c;   // ball ahead / to the side of the axle
    // the swinger is decided on the measured pose: `self` is predicted ahead by the command delay but the ball is not, so a carried ball looked ~5 cm nearer than it was and the arm swung at air
    // how far ahead of the axle (as SEEN) the ball may be for a swing. 11.1 never fired (lab 21:37: the aimed, centred ball is seen at 12.5 cm or more). env ROBO_SWING_REACH to adjust
    static double reach = 0;
    if (reach <= 0) reach = getenv("ROBO_SWING_REACH") ? atof(getenv("ROBO_SWING_REACH")) : 13.5;
    double kick_f = in->seen_ok ? (in->ball.x - in->self_seen.x) * cos(in->psi_seen) + (in->ball.y - in->self_seen.y) * sin(in->psi_seen) : bf;
    int holding = bf > 5.0 && bf < TIP_F + 1.0 && fabs(bl) < 5.5;
    if (z->mode == 2 && bf > 4.0 && bf < TIP_F + 5.0 && fabs(bl) < 7.5) holding = 1;   // hysteresis: it bounces in the funnel

    // ---- after a release: stand clear for a moment so the ball can run ----
    if (z->mode == 3) {
        if (now - z->release_t < 0.45) return (Motion){0, 0};
        z->mode = 0;
        z->mode_t = now;
    }

    if (holding) {
        if (z->mode != 2) {
            z->mode = 2;
            z->mode_t = now;
        }
        z->gear = 1;
        double aim_psi = atan2(aim.y - ball.y, aim.x - ball.x);
        // BLOCKED: they are on the way. Take the ball round them (the side with more room), keeping the goal side in mind; shoot as soon as a lane opens.
        int blocked = gap < 0.5;
        if (blocked) {
            double to_opp = atan2(in->opp.y - ball.y, in->opp.x - ball.x), d_opp = fmax(dist(in->opp, ball), 20.0);
            double spread = asin(clamp(24.0 / d_opp, 0.0, 1.0));
            double side_a = to_opp + spread, side_b = to_opp - spread;
            Vec2 pa = {self.x + cos(side_a) * 40.0, self.y + sin(side_a) * 40.0}, pb = {self.x + cos(side_b) * 40.0, self.y + sin(side_b) * 40.0};
            double ra = fmin(pa.y - f->min.y, f->max.y - pa.y) - 6.0 * fabs(wrap(side_a - aim_psi)) - 4.0 * fabs(wrap(side_a - psi));
            double rb = fmin(pb.y - f->min.y, f->max.y - pb.y) - 6.0 * fabs(wrap(side_b - aim_psi)) - 4.0 * fabs(wrap(side_b - psi));
            if (z->round_side) { ra += z->round_side > 0 ? 18.0 : 0.0; rb += z->round_side < 0 ? 18.0 : 0.0; }
            z->round_side = ra >= rb ? 1 : -1;
            aim_psi = ra >= rb ? side_a : side_b;
        } else
            z->round_side = 0;
        // BLOCKED IN OUR OWN HALF with them close: do not try to dribble round - kick it forward off a side wall
        int clearing = blocked && blitz_must_clear(f, in, ball);
        if (clearing) aim_psi = blitz_clear_heading(in, ball, toward);
        double err = wrap(aim_psi - psi);
        if (clearing && in->swinger && fabs(err) < 0.40 && kick_f < reach + 1.0 && fabs(bl) < 4.5 && now - z->last_kick_t > 1.0) {
            z->kick = 1;
            z->last_kick_t = now;
        }
        double ball_to_goal = hypot(aim.x - ball.x, aim.y - ball.y);
        double tol = clamp(p->tol_scale * atan2(0.5 * GOAL_SCORE_WIDTH_CM - BALL_RADIUS_CM, fmax(ball_to_goal, 10.0)), 0.035, 0.35);
        double nose_gap = (mouth_x - (self.x + TIP_F * c)) * toward;   // free distance from the teeth to the mouth line
        double vnow = fmax(in->v, 0.0);
        double stop_dist = vnow * PLAN_CMD_DELAY_S + vnow * vnow / (2.0 * BRAKE_DECEL_CMPS2) + p->stop_margin;
        // 1) lined up and about to run out of room: brake and let the ball roll on in
        if (!blocked && fabs(err) < 1.4 * tol && nose_gap < stop_dist && nose_gap > -2.0) {
            z->mode = 3;
            z->release_t = now;
            if (in->swinger && now - z->last_kick_t > 1.0 && ball_to_goal > 25.0) {
                z->kick = 1;
                z->last_kick_t = now;
            }
            return (Motion){0, 0};
        }
        // 2) lined up within range: swing
        // against an opponent a lane may be gone in a moment: shoot from farther when it is open
        double range = in->opp_valid ? fmax(p->kick_range, 95.0) : p->kick_range;
        if (!blocked && in->swinger && p->kick_range > 0 && fabs(err) < tol && ball_to_goal < range && kick_f < reach && fabs(bl) < 3.0 && now - z->last_kick_t > 1.0) {
            z->kick = 1;
            z->last_kick_t = now;
        }
        // 3) carry: turn the ball's line into the goal, faster when already pointing right
        double turn = clamp(p->hold_k * err, -p->hold_turn, p->hold_turn);
        double v = p->v_carry * clamp(cos(err * 1.3), 0.3, 1.0);
        if (nose_gap < stop_dist + 25.0) v *= clamp(nose_gap / (stop_dist + 25.0), 0.25, 1.0);
        // do not carry it into a wall: if the nose would leave the field, turn harder and slow down
        Vec2 ahead = {self.x + c * (TIP_F + 12.0), self.y + s * (TIP_F + 12.0)};
        if (!inside(f, ahead, -3.0) && fabs(ahead.y - f->mid_y) > 0.5 * 2 * f->goal_half_width * 0.5) {
            v *= 0.45;
            turn = clamp(1.4 * turn + (turn >= 0 ? 0.08 : -0.08), -0.5, 0.5);
        }
        if (nose_gap < 1.0 && fabs(ball.y - f->mid_y) < f->goal_half_width) v = 0;   // never enter the protrusion
        // right at their goal: kick if roughly pointing in, otherwise turn on the spot with the ball (legal) - do not back off and leave it
        if (nose_gap < 5.0 && fabs(ball.y - f->mid_y) < f->goal_half_width && ball_to_goal < 30.0) {
            if (fabs(err) < fmax(tol, 0.30) && kick_f < reach + 0.5 && in->swinger && now - z->last_kick_t > 1.0) {
                z->kick = 1;
                z->last_kick_t = now;
                return (Motion){0, 0};
            }
            if (nose_gap < 2.0 && fabs(err) >= 0.12) return blitz_motion_from(0.0, err > 0 ? settings()->align_turn : -settings()->align_turn);
        }
        if (v <= 0) return blitz_motion_from(-0.35, turn);   // nose at the line and not lined up: ease back while turning
        return blitz_motion_from(v, turn);
    }

    // ---- approach ----
    Vec2 lead = ball;
    double d_ball = dist(self, ball);
    double t_est = clamp(d_ball / 55.0, 0.0, p->lead_s);
    lead.x += in->ball_vel.x * t_est;
    lead.y += in->ball_vel.y * t_est;
    lead.x = clamp(lead.x, f->min.x + f->depth + BALL_RADIUS_CM, f->max.x - f->depth - BALL_RADIUS_CM);
    lead.y = clamp(lead.y, f->min.y + BALL_RADIUS_CM, f->max.y - BALL_RADIUS_CM);

    double a = shot_direction(f, lead, aim);
    Vec2 u = {cos(a), sin(a)}, n = {-sin(a), cos(a)};
    double along = (self.x - lead.x) * u.x + (self.y - lead.y) * u.y;   // < 0: we are behind the ball (the right side)
    double lat = (self.x - lead.x) * n.x + (self.y - lead.y) * n.y;

    // Opponent right at the ball: do not take a long way round, get to the ball and secure it
    // A PARKED opponent is an obstacle, not a rival: if the spot behind the ball is free of them, make the normal approach and drive round them
    int parked = in->opp_valid && in->opp_still_s > 2.0;
    int contested = in->opp_valid && dist(in->opp, lead) < 34.0 && dist(self, lead) < dist(in->opp, lead) + 40.0
                    && !(parked && dist(in->opp, (Vec2){lead.x - u.x * 28.0, lead.y - u.y * 28.0}) > 24.0);

    double away = (in->ball_vel.x - in->v * c) * c + (in->ball_vel.y - in->v * s) * s;   // ball running ahead of us (cm/s)
    // the teeth only admit a ball within ~2 cm of centre: if one is about to be hit by a tooth, back off briefly and come again
    if (z->mode == 4) {
        if (bf > TIP_F + 9.0 || fabs(bl) < 1.2 || fabs(bl) > 10.0 || away > 15.0 || now - z->mode_t > 0.4) {
            z->mode = 0;
            z->mode_t = now;
        } else
            return blitz_motion_from(-0.55, 0.0);
    }
    if (!(settings()->clash && contested) && bf > 8.0 && bf < TIP_F + 2.0 && fabs(bl) > p->lat_slow && fabs(bl) < 8.5 && away < 8.0 && in->v > 5.0) {
        z->mode = 4;
        z->mode_t = now;
        return blitz_motion_from(-0.55, 0.0);
    }

    // BALL CLOSE IN FRONT OF THEIR GOAL: only a SQUARE approach can reach it without a corner crossing the mouth line (diagonal tries looped for 25 s in the lab)
    {
        double gap_m = (mouth_x - ball.x) * toward, off_y = fabs(ball.y - f->mid_y);
        if (gap_m < 18.0 && gap_m > -3.0 && off_y < 9.0 && !contested) {
            double goal_dir = toward > 0 ? 0.0 : M_PI, herr = wrap(goal_dir - psi);
            double ahead_x = (ball.x - self.x) * toward, side_y = ball.y - self.y;
            int square = fabs(herr) < (z->mouth_go ? 0.40 : 0.22) && fabs(side_y) < (z->mouth_go || ahead_x > 24.0 ? 6.0 : 3.5) && ahead_x > 7.0;   // from far back 6 cm can still be steered out (it must match the "there" test below, else it turns on the spot for ever)
            z->mouth_go = square;
            if (square) {   // straight in, gently; kick as soon as the ball is in the pocket
                if (kick_f < reach + 0.5 && fabs(bl) < 4.0 && in->swinger && now - z->last_kick_t > 1.0) { z->kick = 1; z->last_kick_t = now; }
                double st = clamp(0.8 * herr + 0.02 * side_y * toward, -0.12, 0.12);
                z->mode = 0;
                return blitz_motion_from(0.45, st);
            }
            // go (back) to the spot square behind it
            Vec2 stage = {ball.x - toward * 36.0, clamp(ball.y, f->min.y + 14.0, f->max.y - 14.0)};
            double sx = stage.x - self.x, sy = stage.y - self.y, r = hypot(sx, sy);
            if (r < 6.0 || (ahead_x > 24.0 && fabs(side_y) < 6.0)) return blitz_motion_from(0.0, clamp(1.2 * herr, -settings()->align_turn, settings()->align_turn));   // there: turn square
            double los = atan2(sy, sx), fwd = wrap(los - psi);
            z->mode = 8;
            if (fabs(fwd) > M_PI / 2) return blitz_motion_curve(2.0 * sin(wrap(los - psi - M_PI)) / fmax(r, 14.0), 0.55, p->turn_max, 0);
            return blitz_motion_curve(2.0 * sin(fwd) / fmax(r, 14.0), 0.55, p->turn_max, 1);
        }
        z->mouth_go = 0;
    }

    // is the ball where our back end would sweep? then no reversing
    int tail_hit = bf < -2.0 && bf > -(BOT_REAR_CM + 12.0) && fabs(bl) < 15.0;

    // REVERSE ROUND: the spot behind the ball is behind US and we already face roughly the shot way. Backing there is far quicker than turning round twice.
    {
        double back = AXLE_TO_BALL_AT_COMB + p->rev_run;
        Vec2 stage = {clamp(lead.x - u.x * back, f->min.x + f->depth + 18.0, f->max.x - f->depth - 18.0), clamp(lead.y - u.y * back, f->min.y + 17.0, f->max.y - 17.0)};
        double off = fabs(wrap(atan2(stage.y - self.y, stage.x - self.x) - psi));
        int not_behind_yet = along > -back + 8.0 && dist(self, stage) > 14.0;
        int enter = !contested && !tail_hit && not_behind_yet && off > p->rev_deg * M_PI / 180.0 && cos(wrap(psi - a)) > 0.0 && dist(self, stage) > 25.0;
        int stay = !contested && !tail_hit && z->mode == 8 && not_behind_yet && off > 1.5 && now - z->mode_t < 4.0;
        if (enter || stay) {
            Vec2 to = stage;
            double dx = stage.x - self.x, dy = stage.y - self.y, L2 = dx * dx + dy * dy;
            double q = L2 > 1e-9 ? clamp(((lead.x - self.x) * dx + (lead.y - self.y) * dy) / L2, 0.0, 1.0) : 0.0;
            if (along > -6.0 && hypot(lead.x - self.x - q * dx, lead.y - self.y - q * dy) < 18.0) {   // the ball is in the way: pass beside it
                double side = lat >= 0 ? 1.0 : -1.0;
                Vec2 via = {lead.x - u.x * 4.0 + n.x * side * p->clear_cm, lead.y - u.y * 4.0 + n.y * side * p->clear_cm};
                if (!inside(f, via, 14.0)) via = (Vec2){lead.x - u.x * 4.0 - n.x * side * p->clear_cm, lead.y - u.y * 4.0 - n.y * side * p->clear_cm};
                to = (Vec2){clamp(via.x, f->min.x + f->depth + 14.0, f->max.x - f->depth - 14.0), clamp(via.y, f->min.y + 13.0, f->max.y - 13.0)};
            }
            Vec2 tail = {self.x - c * 20.0, self.y - s * 20.0};
            if (inside(f, tail, -2.0)) {
                if (z->mode != 8) { z->mode = 8; z->mode_t = now; }
                double err = wrap(atan2(to.y - self.y, to.x - self.x) - (psi + M_PI));
                double k = 2.4 * sin(clamp(err, -1.57, 1.57)) / fmax(dist(self, to), 14.0);
                return blitz_motion_curve(k, p->v_max, p->turn_max, 0);
            }
        }
        if (z->mode == 8) z->mode = 0;
    }

    // angle of our position off "directly behind the ball": 0 = perfectly behind, 180 = in front
    double off_angle = fabs(atan2(lat, -along));
    double round_limit = p->side_cm * M_PI / 180.0 + (z->mode == 1 ? -0.25 : 0.0);
    int round_mode = !contested && off_angle > round_limit && d_ball < 60.0;

    Vec2 target = {lead.x - u.x * AXLE_TO_BALL_AT_COMB * 0.5, lead.y - u.y * AXLE_TO_BALL_AT_COMB * 0.5};
    double target_psi = a;
    if (round_mode) {
        // Swing round on the side we are already on (or the one with room). While we are still level with / ahead of the ball, first go WIDE beside it: a straight line to the point behind it
        // clips the ball with our flank and knocks it toward our own goal.
        double side = lat >= 0 ? 1.0 : -1.0;
        int wide = along > -6.0;
        double off_n = wide ? p->clear_cm : p->back_cm, off_u = wide ? 4.0 : p->back_cm;
        Vec2 via = {lead.x - u.x * off_u + n.x * side * off_n, lead.y - u.y * off_u + n.y * side * off_n};
        if (!inside(f, via, 8.0)) {
            side = -side;
            via = (Vec2){lead.x - u.x * off_u + n.x * side * off_n, lead.y - u.y * off_u + n.y * side * off_n};
        }
        via.x = clamp(via.x, f->min.x + f->depth + 13.0, f->max.x - f->depth - 13.0);
        via.y = clamp(via.y, f->min.y + 12.0, f->max.y - 12.0);
        target = via;
        target_psi = atan2(via.y - self.y, via.x - self.x);
    }
    if (contested) {   // straight at it, only slightly shaped toward the goal
        target = (Vec2){lead.x - u.x * 3.0, lead.y - u.y * 3.0};
        double los_b = atan2(lead.y - self.y, lead.x - self.x);
        target_psi = los_b + 0.35 * wrap(a - los_b);
    }
    if (parked && !contested) {   // their body is on our way to the target: pass beside it
        double sx = target.x - self.x, sy = target.y - self.y, L2 = sx * sx + sy * sy;
        double t = L2 > 1.0 ? clamp(((in->opp.x - self.x) * sx + (in->opp.y - self.y) * sy) / L2, 0.0, 1.0) : 0.0;
        Vec2 close = {self.x + t * sx, self.y + t * sy};
        if (t > 0.05 && t < 0.95 && dist(close, in->opp) < 25.0) {
            double nx = -sy / sqrt(L2), ny = sx / sqrt(L2);
            double side = (close.x - in->opp.x) * nx + (close.y - in->opp.y) * ny >= 0 ? 1.0 : -1.0;
            Vec2 beside = {in->opp.x + side * nx * 30.0, in->opp.y + side * ny * 30.0};
            if (!inside(f, beside, 12.0)) beside = (Vec2){in->opp.x - side * nx * 30.0, in->opp.y - side * ny * 30.0};
            target = (Vec2){clamp(beside.x, f->min.x + f->depth + 13.0, f->max.x - f->depth - 13.0), clamp(beside.y, f->min.y + 12.0, f->max.y - 12.0)};
            target_psi = atan2(target.y - self.y, target.x - self.x);
        }
    }
    if (z->mode != round_mode) {
        z->mode = round_mode;
        z->mode_t = now;
    }

    // smooth pose law toward (target, target_psi) -> curvature
    double dx = target.x - self.x, dy = target.y - self.y, r = hypot(dx, dy), los = atan2(dy, dx);
    double th = wrap(target_psi - los), de = wrap(psi - los);
    double k = -(1.0 / fmax(r, 10.0)) * (p->k_head * (de - atan(-p->k_theta * th)) + (1.0 + p->k_theta / (1.0 + p->k_theta * p->k_theta * th * th)) * sin(de));
    double peak = p->v_max;
    if (!round_mode && bf > 0 && d_ball < p->near_cm) {
        // close in: steer so the ball goes to the middle of the funnel
        double near = clamp((p->near_cm - bf) / fmax(p->near_cm - TIP_F, 1.0), 0.0, 1.0);
        double bearing = atan2(bl, fmax(bf, 6.0));
        k = (1.0 - near) * k + near * (2.0 * sin(bearing) / fmax(d_ball, 12.0)) * p->curve_slow;
        peak = fmin(peak, p->v_near + fmax(0.0, p->v_max - p->v_near) * (1.0 - near));
        if (fabs(bl) > 2.0 && bf < TIP_F + 12.0) peak = fmin(peak, fmax(p->v_floor, p->v_near * (1.0 - 0.08 * (fabs(bl) - 2.0))));
    }
    // walls: if where we are about to be is not allowed, turn toward the middle, tighter and a bit slower
    double look = clamp(fabs(in->v) * 0.35 + 13.0, 13.0, 45.0);
    Vec2 soon = {self.x + c * look, self.y + s * look};
    if (!inside(f, soon, -1.0) && !(dist(soon, lead) < 16.0) && !(d_ball < 22.0)) {
        double to_mid = wrap(atan2(f->mid_y - self.y, 0.5 * (f->min.x + f->max.x) - self.x) - psi);
        k = (to_mid >= 0 ? 1.0 : -1.0) * 0.12;
        peak = fmin(peak, 0.55);
        if (!inside(f, (Vec2){self.x + c * 14.0, self.y + s * 14.0}, -2.0) && fabs(to_mid) > 1.2) return blitz_motion_from(-0.55, to_mid >= 0 ? -0.25 : 0.25);
    }
    if (getenv("BLITZ_DBG")) fprintf(stderr, "B t=%.2f mode=%d bf=%.0f bl=%.0f along=%.0f lat=%.0f tgt=(%.0f,%.0f) k=%.3f peak=%.2f\n", now, z->mode, bf, bl, along, lat, target.x, target.y, k, peak);
    // target behind us and close: turn as hard as allowed
    if (cos(de) < -0.3 && r < 45.0) k = (wrap(los - psi) >= 0 ? 1.0 : -1.0) * 0.5;
    return blitz_motion_curve(k, peak, p->turn_max, 1);
}

// NEVER BE INSIDE A GOAL (rule): where will our corners be if we keep this command until we could stop? If any of them crosses a mouth line, brake; if one is already at the line, back out.
static int corner_in_goal(const Field *f, Vec2 p, double psi, double margin) {
    static const double fs[4] = {15.0, 15.0, -16.0, -16.0}, ls[4] = {10.8, -10.8, 10.8, -10.8};
    for (int i = 0; i < 4; i++) {
        double x = p.x + fs[i] * cos(psi) - ls[i] * sin(psi), y = p.y + fs[i] * sin(psi) + ls[i] * cos(psi);
        if (fabs(y - f->mid_y) < f->goal_half_width + 1.0 && (x < f->min.x + f->depth + margin || x > f->max.x - f->depth - margin)) return i < 2 ? 1 : -1;
    }
    return 0;
}

// would this command, held until we could stop, put a corner past a mouth line? returns the step (1..6) at which it would, 0 if never
static int goal_roll(const Field *f, Vec2 p, double a, double v_now, Motion m, double margin) {
    // momentum counts only when it goes the same way as the command. Taking the faster of the two regardless made the filter alternate every frame (refuse forward, back off, accept forward again ...) and the robot froze
    double v = v_now * m.v > 0 && fabs(v_now) > fabs(m.v) ? v_now : m.v;
    double horizon = PLAN_CMD_DELAY_S + fabs(v) / 250.0 + 0.05;
    for (int i = 1; i <= 6; i++) {
        double h = horizon / 6.0;
        a += m.w * h;
        p.x += v * cos(a) * h;
        p.y += v * sin(a) * h;
        if (corner_in_goal(f, p, a, margin)) return i;
    }
    return 0;
}

Motion blitz_goal_guard(const Field *f, Vec2 self, double psi, double v_now, Motion m) {
    int now_in = corner_in_goal(f, self, psi, 0.5);
    if (now_in) return blitz_motion_from(now_in > 0 ? -0.45 : 0.45, 0.0);
    int hit = goal_roll(f, self, psi, v_now, m, fmax(0.0, 0.15 * (fabs(v_now) - 15.0)));   // fast: stop short of the line, the delay and coasting carried the nose 5-10 cm in
    if (!hit) return m;
    // CREEP before braking: the same curve more slowly may well be legal, kept 2 cm short of the line. Braking outright meant a ball just in front of the mouth, beside the slot, was never reached
    // (lab 2026-12-07: the robot looped on one for 2 minutes)
    for (double sc = 0.5; sc > 0.15; sc *= 0.7) {
        Motion slow = {m.v * sc, m.w * sc};
        if (!goal_roll(f, self, psi, fmin(fabs(v_now), fabs(slow.v) + 6.0) * (v_now < 0 ? -1 : 1), slow, 2.0)) return slow;
    }
    Motion turn_only = {0, m.w};   // turning where we are is often legal and gets us facing the right way
    if (fabs(m.w) > 0.3 && !goal_roll(f, self, psi, 0.0, turn_only, 0.5)) return turn_only;
    // back off away from what we ASKED for; judging by the momentum flipped the answer every frame
    if (hit <= 2) return blitz_motion_from((fabs(m.v) > 0.5 ? m.v : v_now) > 0 ? -0.35 : 0.35, 0.0);
    if (fabs(v_now) > 8.0) return (Motion){0, 0};   // brake first
    // Standing and the wanted command is not allowed: do NOT just stand (it was refused again every frame: lab 2026-12-07 21:22, 24 s). Drive straight, whichever way leads off the nearer goal line.
    double away = self.x < 0.5 * (f->min.x + f->max.x) ? 1.0 : -1.0;
    Motion off = blitz_motion_from(cos(psi) * away >= 0 ? 0.4 : -0.4, 0.0);
    if (!goal_roll(f, self, psi, 0.0, off, 0.0)) return off;
    return (Motion){0, 0};
}

Motion blitz_control(Blitz *z, const BlitzIn *in) {
    return blitz_goal_guard(&in->f, in->self, in->psi, in->v, blitz_decide(z, in));
}

// ---- stand-alone wrapper ----
// WALL BALL: the funnel cannot get behind a ball on a wall, but the front corner can. Drive ALONG the wall, a little further out than half our width, and clip the ball: it runs on along the wall
// at our speed. Side walls: toward their end. Their end wall: toward the mouth. Our end wall: away from the mouth. No stopping.
static Motion wall_play(Blitz *z, const BlitzIn *in, Vec2 ball, double toward) {
    const Field *f = &in->f;
    const BlitzParams *p = &z->p;
    double lo_x = f->min.x + f->depth, hi_x = f->max.x - f->depth;
    double d_side = fmin(ball.y - f->min.y, f->max.y - ball.y), d_end = fmin(ball.x - lo_x, hi_x - ball.x);
    double their_end_x = toward > 0 ? hi_x : lo_x;
    Vec2 u, inward;
    if (d_side <= d_end || d_side < 7.0) {
        u = (Vec2){toward, 0.0};
        inward = (Vec2){0.0, ball.y < f->mid_y ? 1.0 : -1.0};
    } else {
        int theirs = fabs(ball.x - their_end_x) < 0.5 * (hi_x - lo_x);
        double to_mid = ball.y < f->mid_y ? 1.0 : -1.0;
        u = (Vec2){0.0, theirs ? to_mid : -to_mid};
        inward = (Vec2){ball.x < 0.5 * (lo_x + hi_x) ? 1.0 : -1.0, 0.0};
        if (!theirs && fabs(ball.y - f->mid_y) < f->goal_half_width * 0.5) u = (Vec2){0.0, ball.y < f->mid_y ? -1.0 : 1.0};
    }
    double wall_gap = (d_side <= d_end || d_side < 7.0) ? d_side : d_end;
    double line = env_wall_line() - wall_gap;   // how far from the ball, away from the wall, our centre line runs
    double c = cos(in->psi), s = sin(in->psi);
    double along = (in->self.x - ball.x) * u.x + (in->self.y - ball.y) * u.y;
    double out = (in->self.x - ball.x) * inward.x + (in->self.y - ball.y) * inward.y;
    Vec2 target;
    double target_psi = atan2(u.y, u.x);
    if (along < -14.0 && fabs(out - line) < 0.55 * -along) {
        // lined up behind: drive through it
        target = (Vec2){ball.x + inward.x * line + u.x * 8.0, ball.y + inward.y * line + u.y * 8.0};
        z->mode = 6;
    } else if (along < 4.0 && fabs(out - line) < 6.0 && z->mode == 6) {
        target = (Vec2){ball.x + inward.x * line + u.x * 25.0, ball.y + inward.y * line + u.y * 25.0};
    } else {
        // get to the start of the run: behind the ball and out from the wall
        double clear = along > -10.0 ? 16.0 : 4.0;
        target = (Vec2){ball.x - u.x * 24.0 + inward.x * (line + clear), ball.y - u.y * 24.0 + inward.y * (line + clear)};
        target.x = clamp(target.x, lo_x + 13.0, hi_x - 13.0);
        target.y = clamp(target.y, f->min.y + 12.0, f->max.y - 12.0);
        z->mode = 7;
        if (dist(in->self, target) > 12.0) target_psi = atan2(target.y - in->self.y, target.x - in->self.x);
    }
    double dx = target.x - in->self.x, dy = target.y - in->self.y, r = hypot(dx, dy), los = atan2(dy, dx);
    double th = wrap(target_psi - los), de = wrap(in->psi - los);
    double k = -(1.0 / fmax(r, 10.0)) * (p->k_head * (de - atan(-1.2 * th)) + (1.0 + 1.2 / (1.0 + 1.44 * th * th)) * sin(de));
    if (z->mode == 6) k = 2.4 * sin(wrap(los - in->psi)) / fmax(r, 16.0);
    double peak = p->v_max;
    // a nose about to hit a wall head-on: back away while turning
    Vec2 nose = {in->self.x + c * 17.0, in->self.y + s * 17.0};
    if ((nose.y < f->min.y - 1.0 || nose.y > f->max.y + 1.0 || nose.x < lo_x - 1.0 || nose.x > hi_x + 1.0) && fabs(in->v) < 15.0)
        return blitz_motion_from(-0.6, wrap(los - in->psi) > 0 ? -0.2 : 0.2);
    if (cos(de) < -0.3 && r < 45.0) k = (wrap(los - in->psi) >= 0 ? 1.0 : -1.0) * 0.5;
    return blitz_motion_curve(k, peak, p->turn_max, 1);
}

int blitz_wall_enabled(void) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("ROBO_BLITZ_WALL");
        on = e ? (e[0] != '0') : 1;
    }
    return on;
}

// Without blitz's own wall move, balls against a wall go to the older routines (the teammates' wall trap). `holding` = blitz has the ball now: 2 cm of hysteresis so a ball on the boundary does
// not make the two swap many times a second (lab 2026-12-07 20:51: they did, for 16 s, on a ball in front of their goal).
int blitz_can_take(const Field *f, Vec2 ball, int holding) {
    if (blitz_wall_enabled()) return 1;
    double side = fmin(ball.y - f->min.y, f->max.y - ball.y);
    double end = fmin(ball.x - (f->min.x + f->depth), (f->max.x - f->depth) - ball.x);
    double give = holding ? 2.0 : 0.0;
    if (side < 10.0 - give) return 0;
    if (end < 13.0 - give && fabs(ball.y - f->mid_y) > 10.0 + give) return 0;   // (+ give: with "-" the two swapped every frame for a ball 8-10 cm off the mouth centre)
    return 1;
}

void blitz_step(Blitz *z, const World *w, Motion *out) {
    Field f = field_from_world(w);
    double now = w->now;
    double psi = atan2(w->self.heading.y, w->self.heading.x) + HEADING_BIAS_RAD;
    Vec2 self = {w->self.pos.x + BLOB_BEHIND_AXLE_CM * cos(psi), w->self.pos.y + BLOB_BEHIND_AXLE_CM * sin(psi)};
    if (!z->init) {
        z->init = 1;
        z->ball_prev = w->ball.pos;
        z->ball_prev_t = now;
    }
    // ball velocity: alpha-beta on positions
    if (w->ball.valid) {
        double dt = now - z->ball_prev_t;
        if (dt > 1e-3 && dt < 0.5) {
            Vec2 pred = {z->ball_prev.x + z->ball_vel.x * dt, z->ball_prev.y + z->ball_vel.y * dt};
            double ex = w->ball.pos.x - pred.x, ey = w->ball.pos.y - pred.y;
            double big = hypot(ex, ey) > 3.0;
            double al = big ? 1.0 : 0.6, be = big ? 0.7 : 0.2;
            z->ball_prev = (Vec2){pred.x + al * ex, pred.y + al * ey};
            z->ball_vel.x += be * ex / dt;
            z->ball_vel.y += be * ey / dt;
            if (hypot(z->ball_vel.x, z->ball_vel.y) > 200) z->ball_vel = (Vec2){0, 0};
        } else {
            z->ball_prev = w->ball.pos;
            z->ball_vel = (Vec2){0, 0};
        }
        z->ball_prev_t = now;
    }
    // where will we be when this frame's command takes effect? replay the commands still in the pipe
    double v_now = 0;
    for (int k = 31; k >= 0; k--) {
        int i = (z->cmd_i - k + 64) % 32;
        double t0 = z->cmd_t[i] + PLAN_CMD_DELAY_S, t1 = (k > 0 ? z->cmd_t[(i + 1) % 32] : now) + PLAN_CMD_DELAY_S;
        if (z->cmd_t[i] <= 0) continue;
        double a = fmax(t0, now), b = fmin(t1, now + PLAN_CMD_DELAY_S);
        if (b <= a) {
            if (t0 <= now && t1 > now) v_now = z->cmd[i].v;
            continue;
        }
        double h = b - a;
        psi += z->cmd[i].w * h * 0.5;
        self.x += z->cmd[i].v * cos(psi) * h;
        self.y += z->cmd[i].v * sin(psi) * h;
        psi += z->cmd[i].w * h * 0.5;
        v_now = z->cmd[i].v;
    }
    BlitzIn in = {f, now, self, psi, v_now, w->ball.valid, z->ball_prev, z->ball_vel, w->opp.valid, w->opp.pos, w->opp.vel, 1};
    if (!w->self.valid) {
        *out = (Motion){0, 0};
    } else {
        *out = blitz_control(z, &in);
    }
    z->cmd_i = (z->cmd_i + 1) % 32;
    z->cmd_t[z->cmd_i] = now;
    z->cmd[z->cmd_i] = *out;
}
