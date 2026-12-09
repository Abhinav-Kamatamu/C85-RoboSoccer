// attack, one smooth motion that arrives already pointing at the goal

#include "geometry.h"
#include "skill_attack.h"
#include "ai_config.h"
#include "plantmap.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define AXLE_TO_BALL_AT_COMB 9.5
#define TIP_F 14.5
// numbers found by searching in our simulator
void attack_params_default(AttackParams *p) {
    *p = (AttackParams){.k_theta = 0.224,
                        .k_head = 4.764,
                        .curve_slow = 2.867,
                        .v_max = 1.0,
                        .v_floor = 0.85,
                        .v_near = 1.0,
                        .near_cm = 45.090,
                        .lat_slow = 5.498,
                        .side_cm = 113.859,
                        .back_cm = 22.955,
                        .hold_k = 1.220,
                        .hold_turn = 0.260,
                        .v_carry = 1.0,
                        .stop_margin = -3.537,
                        .kick_range = 38.364,
                        .tol_scale = 0.466,
                        .lead_s = 0.650,
                        .turn_max = 0.775,
                        .clear_cm = 27.753,
                        .rev_deg = 163.000,
                        .rev_run = 26.864};
}

// clean start for the smooth attack
void attack_init(Attack *attack) {
    memset(attack, 0, sizeof *attack);
    attack_params_default(&attack->params);
    attack->gear = 1;
    attack->aim_y = 57.5;
    attack->last_kick_t = -10;
}

static double g_bat_scale = 1.0;
// battery correction for its speed estimates
void attack_set_plant_scale(double s) {
    if (s > 0.5 && s < 2.0)
        g_bat_scale = s;
}

// wheel power fractions to a motion
Motion attack_motion_from(double v_frac, double turn) {
    double t = MAX_POWER * v_frac, d = MAX_POWER * turn;
    if (fabs(t) + fabs(d) > MAX_POWER)
        t = (t > 0 ? 1.0 : -1.0) * fmax(0.0, MAX_POWER - fabs(d));
    double g = drive_gear() * g_bat_scale;
    Motion motion = {g * plantmap_v_ss(t), g * plantmap_w_ss(t, d)};
    return motion;
}

// drive a curve with the faster wheel at a given power
Motion attack_motion_curve(double k, double peak, double turn_max, int forward) {
    double g = drive_gear(), lo = 0.0, hi = fmin(turn_max, peak);
    for (int i = 0; i < 18; i++) {
        double d = 0.5 * (lo + hi), t = MAX_POWER * (peak - d);
        double v = g * plantmap_v_ss(t), w = fabs(g * plantmap_w_ss(t, MAX_POWER * d));
        if (w > fabs(k) * fmax(v, 6.0))
            hi = d;
        else
            lo = d;
    }
    double d = lo, t = peak - d;
    return attack_motion_from(forward ? t : -t, k >= 0 ? d : -d);
}

// is a point on the field with this margin
static int inside(const Field *field, Vec2 p, double margin) {
    return p.x > field->min.x + field->depth + margin && p.x < field->max.x - field->depth - margin &&
           p.y > field->min.y + margin && p.y < field->max.y - margin;
}

// how clear the ball path is of the opponent
static double lane_gap(const AttackIn *in, Vec2 ball, Vec2 to) {
    if (!in->opp_valid)
        return 100.0;
    Vec2 o = {in->opp.x + in->opp_vel.x * 0.25, in->opp.y + in->opp_vel.y * 0.25};
    double dx = to.x - ball.x, dy = to.y - ball.y, span_sq = dx * dx + dy * dy;
    double t = span_sq > 1e-9 ? clamp(((o.x - ball.x) * dx + (o.y - ball.y) * dy) / span_sq, 0.0, 1.0) : 0.0;
    return hypot(o.x - ball.x - t * dx, o.y - ball.y - t * dy) - (12.5 + BALL_RADIUS_CM);
}

// aim at the most open part of the goal
static double open_aim(Attack *attack, const AttackIn *in, Vec2 ball, Vec2 aim, double *gap_out) {
    static const double offs[5] = {0.0, 5.0, -5.0, 7.5, -7.5};
    double best = -1e9, best_y = aim.y, best_gap = 0;
    for (int i = 0; i < 5; i++) {
        double y = aim.y + offs[i], gap = lane_gap(in, ball, (Vec2){aim.x, y});
        double score = fmin(gap, 8.0) - 0.12 * fabs(offs[i]) - 0.05 * fabs(y - attack->aim_y);
        if (score > best) {
            best = score;
            best_y = y;
            best_gap = gap;
        }
    }
    *gap_out = best_gap;
    attack->aim_y = best_y;
    return best_y;
}

// which way to bounce the ball off a side wall
double attack_clear_heading(const AttackIn *in, Vec2 ball, double toward) {
    double fwd = toward > 0 ? 0.0 : M_PI, best = -1e9, best_a = fwd;
    const double offs[2] = {CLEAR_ANGLE_RAD, -CLEAR_ANGLE_RAD};
    for (int i = 0; i < 2; i++) {
        double a = fwd + offs[i];
        Vec2 to = {ball.x + cos(a) * 45.0, ball.y + sin(a) * 45.0};
        double score = fmin(lane_gap(in, ball, to), 20.0) - 5.0 * fabs(wrap(a - in->heading));
        if (score > best) {
            best = score;
            best_a = a;
        }
    }
    return wrap(best_a);
}

// deep in our half with them close
int attack_must_clear(const Field *field, const AttackIn *in, Vec2 ball) {
    double their_x = field->own_at_low_x ? field->max.x : field->min.x,
           mid = 0.5 * (field->min.x + field->max.x);
    double toward = their_x > mid ? 1.0 : -1.0;
    return settings()->clear && in->opp_valid && (ball.x - mid) * toward < -CLEAR_DEPTH_CM &&
           dist(in->opp, ball) < CLEAR_OPP_CM;
}

// aim so that the spot behind the ball is still on the field
static double shot_direction(const Field *field, Vec2 ball, Vec2 aim) {
    double want = atan2(aim.y - ball.y, aim.x - ball.x);
    for (int i = 0; i < 18; i++) {
        double off = (i + 1) / 2 * 0.17 * ((i & 1) ? 1.0 : -1.0);
        double a = want + (i ? off : 0.0);
        Vec2 behind = {ball.x - cos(a) * (AXLE_TO_BALL_AT_COMB + 6.0),
                       ball.y - sin(a) * (AXLE_TO_BALL_AT_COMB + 6.0)};
        if (inside(field, behind, 9.0))
            return a;
    }
    return want;
}

// what the attack knows about this frame
typedef struct {
    const AttackIn *in;
    const AttackParams *params;
    const Field *field;
    double now, heading, cos_h, sin_h;
    Vec2 self, ball, aim;
    double lane_clear;            // room between the opponent and our shot
    double toward;                // 1 if their goal is at the high x end
    double mouth_x;               // the goal line we must not cross
    double ball_ahead, ball_side; // ball relative to our nose
    double kick_ahead;            // same, from the pose as seen, used for the swinger
    // only filled in while approaching
    Vec2 lead, shot_dir, shot_left; // where the ball will be and the line we want to hit it on
    double shot_angle, ball_dist;
    double along, lateral; // our position along and beside that line
    int parked, contested;
    double ball_running; // how fast the ball is getting away from us
} AttackView;

// ask for a kick and note when
static void fire_swinger(Attack *attack, double now) {
    attack->kick = 1;
    attack->last_kick_t = now;
}

// long enough since the last kick
static int swinger_ready(const Attack *attack, double now) { return now - attack->last_kick_t > 1.0; }

// work out where the ball and goal are relative to us
static AttackView look_around(Attack *attack, const AttackIn *in) {
    AttackView view;
    memset(&view, 0, sizeof view);
    view.in = in;
    view.params = &attack->params;
    view.field = &in->field;
    view.now = in->now;
    view.heading = in->heading;
    view.self = in->self;
    view.ball = in->ball;
    view.cos_h = cos(in->heading);
    view.sin_h = sin(in->heading);

    double their_x = view.field->own_at_low_x ? view.field->max.x : view.field->min.x;
    view.toward = their_x > 0.5 * (view.field->min.x + view.field->max.x) ? 1.0 : -1.0;
    view.mouth_x = their_x - view.toward * view.field->depth;

    // aim at the open part of their goal
    view.aim = (Vec2){their_x, view.field->mid_y};
    view.lane_clear = 100.0;
    if (in->opp_valid)
        view.aim.y = open_aim(attack, in, in->ball, view.aim, &view.lane_clear);
    else
        attack->aim_y = view.field->mid_y;

    double rel_x = view.ball.x - view.self.x, rel_y = view.ball.y - view.self.y;
    view.ball_ahead = rel_x * view.cos_h + rel_y * view.sin_h;
    view.ball_side = -rel_x * view.sin_h + rel_y * view.cos_h;
    // the prediction moves us but not the ball, so judge the kick on what the camera saw
    view.kick_ahead = in->seen_ok ? (in->ball.x - in->self_seen.x) * cos(in->heading_seen) +
                                        (in->ball.y - in->self_seen.y) * sin(in->heading_seen)
                                  : view.ball_ahead;
    return view;
}

// told to drive but not moving, so back out for a moment, but never while pushing against them
static int back_out_of_stall(Attack *attack, const AttackView *view, Motion *out) {
    const AttackIn *in = view->in;
    if (attack->mode == 5) {
        if (view->now - attack->mode_t < 0.35) {
            *out = attack_motion_from(-0.6 * attack->gear, 0.15);
            return 1;
        }
        attack->mode = 0;
        attack->mode_t = view->now;
        attack->stall_t0 = view->now;
        attack->stall_ref = view->self;
    }
    int against_them = settings()->clash && in->opp_valid && dist(view->self, in->opp) < OPP_CONTACT_CM;
    if (attack->mode == 5 && against_them)
        attack->mode = 0;
    // moving, turning or standing on purpose all reset the timer
    if (attack->stall_t0 == 0 || dist(view->self, attack->stall_ref) > 4.0 ||
        fabs(wrap(view->heading - attack->stall_heading)) > 0.3 || attack->mode == 3 || against_them ||
        (settings()->clash && fabs(in->v) < 8.0)) {
        attack->stall_t0 = view->now;
        attack->stall_ref = view->self;
        attack->stall_heading = view->heading;
    } else if (view->now - attack->stall_t0 > 0.8) {
        attack->mode = 5;
        attack->mode_t = view->now;
        *out = attack_motion_from(-0.6 * attack->gear, 0.15);
        return 1;
    }
    return 0;
}

// they are in the lane, so take the ball round the side with more room
static double heading_round_them(Attack *attack, const AttackView *view, double aim_heading) {
    const AttackIn *in = view->in;
    const Field *field = view->field;
    Vec2 self = view->self, ball = view->ball;
    double to_opp = atan2(in->opp.y - ball.y, in->opp.x - ball.x), opp_dist = fmax(dist(in->opp, ball), 20.0);
    double spread = asin(clamp(24.0 / opp_dist, 0.0, 1.0));
    double side_a = to_opp + spread, side_b = to_opp - spread;
    Vec2 point_a = {self.x + cos(side_a) * 40.0, self.y + sin(side_a) * 40.0},
         point_b = {self.x + cos(side_b) * 40.0, self.y + sin(side_b) * 40.0};
    double room_a = fmin(point_a.y - field->min.y, field->max.y - point_a.y) -
                    6.0 * fabs(wrap(side_a - aim_heading)) - 4.0 * fabs(wrap(side_a - view->heading));
    double room_b = fmin(point_b.y - field->min.y, field->max.y - point_b.y) -
                    6.0 * fabs(wrap(side_b - aim_heading)) - 4.0 * fabs(wrap(side_b - view->heading));
    // stick with the side we already picked unless the other is clearly better
    if (attack->round_side) {
        room_a += attack->round_side > 0 ? 18.0 : 0.0;
        room_b += attack->round_side < 0 ? 18.0 : 0.0;
    }
    attack->round_side = room_a >= room_b ? 1 : -1;
    return room_a >= room_b ? side_a : side_b;
}

// the ball is in the funnel, line it up with the goal, drive and shoot
static Motion carry_ball(Attack *attack, const AttackView *view) {
    const AttackIn *in = view->in;
    const AttackParams *params = view->params;
    const Field *field = view->field;
    Vec2 self = view->self, ball = view->ball, aim = view->aim;
    double now = view->now, heading = view->heading;
    if (attack->mode != 2) {
        attack->mode = 2;
        attack->mode_t = now;
    }
    attack->gear = 1;

    double aim_heading = atan2(aim.y - ball.y, aim.x - ball.x);
    int blocked = view->lane_clear < 0.5;
    if (blocked)
        aim_heading = heading_round_them(attack, view, aim_heading);
    else
        attack->round_side = 0;

    // pressed deep in our half, bounce it away off a side wall instead
    int clearing = blocked && attack_must_clear(field, in, ball);
    if (clearing)
        aim_heading = attack_clear_heading(in, ball, view->toward);
    double err = wrap(aim_heading - heading);
    if (clearing && in->swinger && fabs(err) < 0.40 && view->kick_ahead < SWING_REACH_CM + 1.0 &&
        fabs(view->ball_side) < 4.5 && swinger_ready(attack, now))
        fire_swinger(attack, now);

    double ball_to_goal = hypot(aim.x - ball.x, aim.y - ball.y);
    double tol =
        clamp(params->tol_scale * atan2(0.5 * GOAL_SCORE_WIDTH_CM - BALL_RADIUS_CM, fmax(ball_to_goal, 10.0)),
              0.035, 0.35);
    double nose_gap = (view->mouth_x - (self.x + TIP_F * view->cos_h)) * view->toward;
    double speed_now = fmax(in->v, 0.0);
    double stop_dist = speed_now * PLAN_CMD_DELAY_S + speed_now * speed_now / (2.0 * BRAKE_DECEL_CMPS2) +
                       params->stop_margin;

    // lined up and nearly at the goal line, brake and let the ball roll in
    if (!blocked && fabs(err) < 1.4 * tol && nose_gap < stop_dist && nose_gap > -2.0) {
        attack->mode = 3;
        attack->release_t = now;
        if (in->swinger && swinger_ready(attack, now) && ball_to_goal > 25.0)
            fire_swinger(attack, now);
        return (Motion){0, 0};
    }

    // lined up within range, swing, from farther away when they could close the lane
    double range = in->opp_valid ? fmax(params->kick_range, 95.0) : params->kick_range;
    if (!blocked && in->swinger && params->kick_range > 0 && fabs(err) < tol && ball_to_goal < range &&
        view->kick_ahead < SWING_REACH_CM && fabs(view->ball_side) < 3.0 && swinger_ready(attack, now))
        fire_swinger(attack, now);

    // otherwise carry it, slower when pointing wrong or running out of room
    double turn = clamp(params->hold_k * err, -params->hold_turn, params->hold_turn);
    double speed = params->v_carry * clamp(cos(err * 1.3), 0.3, 1.0);
    if (nose_gap < stop_dist + 25.0)
        speed *= clamp(nose_gap / (stop_dist + 25.0), 0.25, 1.0);

    Vec2 ahead = {self.x + view->cos_h * (TIP_F + 12.0), self.y + view->sin_h * (TIP_F + 12.0)};
    if (!inside(field, ahead, -3.0) &&
        fabs(ahead.y - field->mid_y) > 0.5 * 2 * field->goal_half_width * 0.5) {
        speed *= 0.45;
        turn = clamp(1.4 * turn + (turn >= 0 ? 0.08 : -0.08), -0.5, 0.5);
    }
    int in_front_of_goal = fabs(ball.y - field->mid_y) < field->goal_half_width;
    if (nose_gap < 1.0 && in_front_of_goal)
        speed = 0;

    // right at their goal, kick if roughly pointing in, otherwise turn with the ball
    if (nose_gap < 5.0 && in_front_of_goal && ball_to_goal < 30.0) {
        if (fabs(err) < fmax(tol, 0.30) && view->kick_ahead < SWING_REACH_CM + 0.5 && in->swinger &&
            swinger_ready(attack, now)) {
            fire_swinger(attack, now);
            return (Motion){0, 0};
        }
        if (nose_gap < 2.0 && fabs(err) >= 0.12)
            return attack_motion_from(0.0, err > 0 ? ALIGN_TURN : -ALIGN_TURN);
    }
    if (speed <= 0)
        return attack_motion_from(-0.35, turn);
    return attack_motion_from(speed, turn);
}

// work out the line we want to hit the ball on and how we sit relative to it
static void plan_approach(Attack *attack, AttackView *view) {
    const AttackIn *in = view->in;
    const Field *field = view->field;
    Vec2 self = view->self;

    // lead a rolling ball by the time it takes us to get there
    Vec2 lead = view->ball;
    view->ball_dist = dist(self, view->ball);
    double lead_time = clamp(view->ball_dist / 55.0, 0.0, view->params->lead_s);
    lead.x += in->ball_vel.x * lead_time;
    lead.y += in->ball_vel.y * lead_time;
    lead.x = clamp(lead.x, field->min.x + field->depth + BALL_RADIUS_CM,
                   field->max.x - field->depth - BALL_RADIUS_CM);
    lead.y = clamp(lead.y, field->min.y + BALL_RADIUS_CM, field->max.y - BALL_RADIUS_CM);
    view->lead = lead;

    view->shot_angle = shot_direction(field, lead, view->aim);
    view->shot_dir = (Vec2){cos(view->shot_angle), sin(view->shot_angle)};
    view->shot_left = (Vec2){-sin(view->shot_angle), cos(view->shot_angle)};
    view->along = (self.x - lead.x) * view->shot_dir.x + (self.y - lead.y) * view->shot_dir.y;
    view->lateral = (self.x - lead.x) * view->shot_left.x + (self.y - lead.y) * view->shot_left.y;

    // a robot that sits still is something to drive round, not someone to race
    view->parked = in->opp_valid && in->opp_still_s > 2.0;
    view->contested =
        in->opp_valid && dist(in->opp, lead) < 34.0 && dist(self, lead) < dist(in->opp, lead) + 40.0 &&
        !(view->parked &&
          dist(in->opp, (Vec2){lead.x - view->shot_dir.x * 28.0, lead.y - view->shot_dir.y * 28.0}) > 24.0);
    view->ball_running = (in->ball_vel.x - in->v * view->cos_h) * view->cos_h +
                         (in->ball_vel.y - in->v * view->sin_h) * view->sin_h;
}

// the funnel teeth need the ball near the middle, back off a touch if one is about to hit it
static int back_off_teeth(Attack *attack, const AttackView *view, Motion *out) {
    double ahead = view->ball_ahead, side = view->ball_side, now = view->now;
    if (attack->mode == 4) {
        if (ahead > TIP_F + 9.0 || fabs(side) < 1.2 || fabs(side) > 10.0 || view->ball_running > 15.0 ||
            now - attack->mode_t > 0.4) {
            attack->mode = 0;
            attack->mode_t = now;
        } else {
            *out = attack_motion_from(-0.55, 0.0);
            return 1;
        }
    }
    if (!(settings()->clash && view->contested) && ahead > 8.0 && ahead < TIP_F + 2.0 &&
        fabs(side) > view->params->lat_slow && fabs(side) < 8.5 && view->ball_running < 8.0 &&
        view->in->v > 5.0) {
        attack->mode = 4;
        attack->mode_t = now;
        *out = attack_motion_from(-0.55, 0.0);
        return 1;
    }
    return 0;
}

// ball just in front of their goal, only a square approach gets there without crossing the line
static int square_up_at_goal(Attack *attack, const AttackView *view, Motion *out) {
    const AttackIn *in = view->in;
    const AttackParams *params = view->params;
    const Field *field = view->field;
    Vec2 self = view->self, ball = view->ball;
    double toward = view->toward, heading = view->heading;
    double mouth_gap = (view->mouth_x - ball.x) * toward, off_y = fabs(ball.y - field->mid_y);
    if (!(mouth_gap < 18.0 && mouth_gap > -3.0 && off_y < 9.0 && !view->contested)) {
        attack->mouth_go = 0;
        return 0;
    }
    double goal_dir = toward > 0 ? 0.0 : M_PI, heading_err = wrap(goal_dir - heading);
    double ahead_x = (ball.x - self.x) * toward, side_y = ball.y - self.y;
    int square = fabs(heading_err) < (attack->mouth_go ? 0.40 : 0.22) &&
                 fabs(side_y) < (attack->mouth_go || ahead_x > 24.0 ? 6.0 : 3.5) && ahead_x > 7.0;
    attack->mouth_go = square;
    if (square) {
        // straight in gently and kick once it is in the pocket
        if (view->kick_ahead < SWING_REACH_CM + 0.5 && fabs(view->ball_side) < 4.0 && in->swinger &&
            swinger_ready(attack, view->now))
            fire_swinger(attack, view->now);
        double steer = clamp(0.8 * heading_err + 0.02 * side_y * toward, -0.12, 0.12);
        attack->mode = 0;
        *out = attack_motion_from(0.45, steer);
        return 1;
    }
    // otherwise get back to the spot square behind it
    Vec2 stage = {ball.x - toward * 36.0, clamp(ball.y, field->min.y + 14.0, field->max.y - 14.0)};
    double stage_x = stage.x - self.x, stage_y = stage.y - self.y, range = hypot(stage_x, stage_y);
    if (range < 6.0 || (ahead_x > 24.0 && fabs(side_y) < 6.0)) {
        *out = attack_motion_from(0.0, clamp(1.2 * heading_err, -ALIGN_TURN, ALIGN_TURN));
        return 1;
    }
    double bearing = atan2(stage_y, stage_x), forward_err = wrap(bearing - heading);
    attack->mode = 8;
    if (fabs(forward_err) > M_PI / 2)
        *out = attack_motion_curve(2.0 * sin(wrap(bearing - heading - M_PI)) / fmax(range, 14.0), 0.55,
                                   params->turn_max, 0);
    else
        *out = attack_motion_curve(2.0 * sin(forward_err) / fmax(range, 14.0), 0.55, params->turn_max, 1);
    return 1;
}

// the spot behind the ball is behind us and we already face the right way, so just reverse there
static int reverse_round(Attack *attack, const AttackView *view, Motion *out) {
    const AttackParams *params = view->params;
    const Field *field = view->field;
    Vec2 self = view->self, lead = view->lead, dir = view->shot_dir, left = view->shot_left;
    double heading = view->heading, now = view->now;

    // never reverse if the tail would sweep through the ball
    int tail_hit =
        view->ball_ahead < -2.0 && view->ball_ahead > -(BOT_REAR_CM + 12.0) && fabs(view->ball_side) < 15.0;

    double back = AXLE_TO_BALL_AT_COMB + params->rev_run;
    Vec2 stage = {
        clamp(lead.x - dir.x * back, field->min.x + field->depth + 18.0, field->max.x - field->depth - 18.0),
        clamp(lead.y - dir.y * back, field->min.y + 17.0, field->max.y - 17.0)};
    double off = fabs(wrap(atan2(stage.y - self.y, stage.x - self.x) - heading));
    int not_behind_yet = view->along > -back + 8.0 && dist(self, stage) > 14.0;
    int enter = !view->contested && !tail_hit && not_behind_yet && off > params->rev_deg * M_PI / 180.0 &&
                cos(wrap(heading - view->shot_angle)) > 0.0 && dist(self, stage) > 25.0;
    int stay = !view->contested && !tail_hit && attack->mode == 8 && not_behind_yet && off > 1.5 &&
               now - attack->mode_t < 4.0;
    if (enter || stay) {
        Vec2 to = stage;
        double dx = stage.x - self.x, dy = stage.y - self.y, len_sq = dx * dx + dy * dy;
        double q =
            len_sq > 1e-9 ? clamp(((lead.x - self.x) * dx + (lead.y - self.y) * dy) / len_sq, 0.0, 1.0) : 0.0;
        // the ball is on the way, pass beside it
        if (view->along > -6.0 && hypot(lead.x - self.x - q * dx, lead.y - self.y - q * dy) < 18.0) {
            double side = view->lateral >= 0 ? 1.0 : -1.0;
            Vec2 via = {lead.x - dir.x * 4.0 + left.x * side * params->clear_cm,
                        lead.y - dir.y * 4.0 + left.y * side * params->clear_cm};
            if (!inside(field, via, 14.0))
                via = (Vec2){lead.x - dir.x * 4.0 - left.x * side * params->clear_cm,
                             lead.y - dir.y * 4.0 - left.y * side * params->clear_cm};
            to = (Vec2){clamp(via.x, field->min.x + field->depth + 14.0, field->max.x - field->depth - 14.0),
                        clamp(via.y, field->min.y + 13.0, field->max.y - 13.0)};
        }
        Vec2 tail = {self.x - view->cos_h * 20.0, self.y - view->sin_h * 20.0};
        if (inside(field, tail, -2.0)) {
            if (attack->mode != 8) {
                attack->mode = 8;
                attack->mode_t = now;
            }
            double err = wrap(atan2(to.y - self.y, to.x - self.x) - (heading + M_PI));
            double curvature = 2.4 * sin(clamp(err, -1.57, 1.57)) / fmax(dist(self, to), 14.0);
            *out = attack_motion_curve(curvature, params->v_max, params->turn_max, 0);
            return 1;
        }
    }
    if (attack->mode == 8)
        attack->mode = 0;
    return 0;
}

// the point to aim the drive at and the heading we want to arrive with
static int pick_approach_target(Attack *attack, const AttackView *view, Vec2 *target,
                                double *arrive_heading) {
    const AttackIn *in = view->in;
    const AttackParams *params = view->params;
    const Field *field = view->field;
    Vec2 self = view->self, lead = view->lead, dir = view->shot_dir, left = view->shot_left;

    double off_angle = fabs(atan2(view->lateral, -view->along));
    double round_limit = params->side_cm * M_PI / 180.0 + (attack->mode == 1 ? -0.25 : 0.0);
    int round_mode = !view->contested && off_angle > round_limit && view->ball_dist < 60.0;

    *target =
        (Vec2){lead.x - dir.x * AXLE_TO_BALL_AT_COMB * 0.5, lead.y - dir.y * AXLE_TO_BALL_AT_COMB * 0.5};
    *arrive_heading = view->shot_angle;
    // we are on the wrong side, swing wide so our flank does not knock the ball back
    if (round_mode) {
        double side = view->lateral >= 0 ? 1.0 : -1.0;
        int wide = view->along > -6.0;
        double off_side = wide ? params->clear_cm : params->back_cm, off_back = wide ? 4.0 : params->back_cm;
        Vec2 via = {lead.x - dir.x * off_back + left.x * side * off_side,
                    lead.y - dir.y * off_back + left.y * side * off_side};
        if (!inside(field, via, 8.0)) {
            side = -side;
            via = (Vec2){lead.x - dir.x * off_back + left.x * side * off_side,
                         lead.y - dir.y * off_back + left.y * side * off_side};
        }
        via.x = clamp(via.x, field->min.x + field->depth + 13.0, field->max.x - field->depth - 13.0);
        via.y = clamp(via.y, field->min.y + 12.0, field->max.y - 12.0);
        *target = via;
        *arrive_heading = atan2(via.y - self.y, via.x - self.x);
    }
    // they are right there too, go nearly straight at the ball
    if (view->contested) {
        *target = (Vec2){lead.x - dir.x * 3.0, lead.y - dir.y * 3.0};
        double ball_bearing = atan2(lead.y - self.y, lead.x - self.x);
        *arrive_heading = ball_bearing + 0.35 * wrap(view->shot_angle - ball_bearing);
    }
    // a parked robot on the way, pass beside it
    if (view->parked && !view->contested) {
        double sx = target->x - self.x, sy = target->y - self.y, len_sq = sx * sx + sy * sy;
        double t = len_sq > 1.0
                       ? clamp(((in->opp.x - self.x) * sx + (in->opp.y - self.y) * sy) / len_sq, 0.0, 1.0)
                       : 0.0;
        Vec2 closest = {self.x + t * sx, self.y + t * sy};
        if (t > 0.05 && t < 0.95 && dist(closest, in->opp) < 25.0) {
            double nx = -sy / sqrt(len_sq), ny = sx / sqrt(len_sq);
            double side = (closest.x - in->opp.x) * nx + (closest.y - in->opp.y) * ny >= 0 ? 1.0 : -1.0;
            Vec2 beside = {in->opp.x + side * nx * 30.0, in->opp.y + side * ny * 30.0};
            if (!inside(field, beside, 12.0))
                beside = (Vec2){in->opp.x - side * nx * 30.0, in->opp.y - side * ny * 30.0};
            *target = (Vec2){
                clamp(beside.x, field->min.x + field->depth + 13.0, field->max.x - field->depth - 13.0),
                clamp(beside.y, field->min.y + 12.0, field->max.y - 12.0)};
            *arrive_heading = atan2(target->y - self.y, target->x - self.x);
        }
    }
    return round_mode;
}

// one smooth curve that arrives at the ball already pointing along the shot
static Motion drive_in(Attack *attack, const AttackView *view) {
    const AttackParams *params = view->params;
    const Field *field = view->field;
    Vec2 self = view->self, lead = view->lead, target;
    double arrive_heading, heading = view->heading;
    int round_mode = pick_approach_target(attack, view, &target, &arrive_heading);
    if (attack->mode != round_mode) {
        attack->mode = round_mode;
        attack->mode_t = view->now;
    }

    // curve toward the target so that we get there with the wanted heading
    double dx = target.x - self.x, dy = target.y - self.y, range = hypot(dx, dy), bearing = atan2(dy, dx);
    double arrive_err = wrap(arrive_heading - bearing), heading_err = wrap(heading - bearing);
    double curvature =
        -(1.0 / fmax(range, 10.0)) *
        (params->k_head * (heading_err - atan(-params->k_theta * arrive_err)) +
         (1.0 + params->k_theta / (1.0 + params->k_theta * params->k_theta * arrive_err * arrive_err)) *
             sin(heading_err));
    double peak = params->v_max;

    // close in, steer so the ball goes into the middle of the funnel
    if (!round_mode && view->ball_ahead > 0 && view->ball_dist < params->near_cm) {
        double near =
            clamp((params->near_cm - view->ball_ahead) / fmax(params->near_cm - TIP_F, 1.0), 0.0, 1.0);
        double ball_bearing = atan2(view->ball_side, fmax(view->ball_ahead, 6.0));
        curvature = (1.0 - near) * curvature +
                    near * (2.0 * sin(ball_bearing) / fmax(view->ball_dist, 12.0)) * params->curve_slow;
        peak = fmin(peak, params->v_near + fmax(0.0, params->v_max - params->v_near) * (1.0 - near));
        if (fabs(view->ball_side) > 2.0 && view->ball_ahead < TIP_F + 12.0)
            peak = fmin(peak,
                        fmax(params->v_floor, params->v_near * (1.0 - 0.08 * (fabs(view->ball_side) - 2.0))));
    }

    // about to leave the field, turn back toward the middle
    double look = clamp(fabs(view->in->v) * 0.35 + 13.0, 13.0, 45.0);
    Vec2 soon = {self.x + view->cos_h * look, self.y + view->sin_h * look};
    if (!inside(field, soon, -1.0) && !(dist(soon, lead) < 16.0) && !(view->ball_dist < 22.0)) {
        double to_mid =
            wrap(atan2(field->mid_y - self.y, 0.5 * (field->min.x + field->max.x) - self.x) - heading);
        curvature = (to_mid >= 0 ? 1.0 : -1.0) * 0.12;
        peak = fmin(peak, 0.55);
        Vec2 just_ahead = {self.x + view->cos_h * 14.0, self.y + view->sin_h * 14.0};
        if (!inside(field, just_ahead, -2.0) && fabs(to_mid) > 1.2)
            return attack_motion_from(-0.55, to_mid >= 0 ? -0.25 : 0.25);
    }

    if (cos(heading_err) < -0.3 && range < 45.0)
        curvature = (wrap(bearing - heading) >= 0 ? 1.0 : -1.0) * 0.5;
    return attack_motion_curve(curvature, peak, params->turn_max, 1);
}

// get behind the ball, carry it and shoot
static Motion attack_decide(Attack *attack, const AttackIn *in) {
    AttackView view = look_around(attack, in);
    Motion out;
    if (back_out_of_stall(attack, &view, &out))
        return out;

    int holding = view.ball_ahead > 5.0 && view.ball_ahead < TIP_F + 1.0 && fabs(view.ball_side) < 5.5;
    // once carrying, allow it to bounce around a bit inside the funnel
    if (attack->mode == 2 && view.ball_ahead > 4.0 && view.ball_ahead < TIP_F + 5.0 &&
        fabs(view.ball_side) < 7.5)
        holding = 1;

    // just released it, stand still so it can roll
    if (attack->mode == 3) {
        if (view.now - attack->release_t < 0.45)
            return (Motion){0, 0};
        attack->mode = 0;
        attack->mode_t = view.now;
    }
    if (holding)
        return carry_ball(attack, &view);

    plan_approach(attack, &view);
    if (back_off_teeth(attack, &view, &out) || square_up_at_goal(attack, &view, &out) ||
        reverse_round(attack, &view, &out))
        return out;
    return drive_in(attack, &view);
}

// is any corner of the robot inside a goal
static int corner_in_goal(const Field *field, Vec2 p, double heading, double margin) {
    static const double fs[4] = {15.0, 15.0, -16.0, -16.0}, ls[4] = {10.8, -10.8, 10.8, -10.8};
    for (int i = 0; i < 4; i++) {
        double x = p.x + fs[i] * cos(heading) - ls[i] * sin(heading),
               y = p.y + fs[i] * sin(heading) + ls[i] * cos(heading);
        if (fabs(y - field->mid_y) < field->goal_half_width + 1.0 &&
            (x < field->min.x + field->depth + margin || x > field->max.x - field->depth - margin))
            return i < 2 ? 1 : -1;
    }
    return 0;
}

// roll a move forward and see if a corner would enter a goal
static int goal_roll(const Field *field, Vec2 p, double a, double v_now, Motion motion, double margin) {
    double v = v_now * motion.v > 0 && fabs(v_now) > fabs(motion.v) ? v_now : motion.v;
    double horizon = PLAN_CMD_DELAY_S + fabs(v) / 250.0 + 0.05;
    for (int i = 1; i <= 6; i++) {
        double h = horizon / 6.0;
        a += motion.w * h;
        p.x += v * cos(a) * h;
        p.y += v * sin(a) * h;
        if (corner_in_goal(field, p, a, margin))
            return i;
    }
    return 0;
}

// we must never be inside a goal, so slow down or back off before we are
Motion attack_goal_guard(const Field *field, Vec2 self, double heading, double v_now, Motion motion) {
    int now_in = corner_in_goal(field, self, heading, 0.5);
    if (now_in)
        return attack_motion_from(now_in > 0 ? -0.45 : 0.45, 0.0);
    int hit = goal_roll(field, self, heading, v_now, motion, fmax(0.0, 0.15 * (fabs(v_now) - 15.0)));
    if (!hit)
        return motion;

    // try the same move slower
    for (double scale = 0.5; scale > 0.15; scale *= 0.7) {
        Motion slow = {motion.v * scale, motion.w * scale};
        if (!goal_roll(field, self, heading, fmin(fabs(v_now), fabs(slow.v) + 6.0) * (v_now < 0 ? -1 : 1),
                       slow, 2.0))
            return slow;
    }
    // then just the turn
    Motion turn_only = {0, motion.w};
    if (fabs(motion.w) > 0.3 && !goal_roll(field, self, heading, 0.0, turn_only, 0.5))
        return turn_only;

    if (hit <= 2)
        return attack_motion_from((fabs(motion.v) > 0.5 ? motion.v : v_now) > 0 ? -0.35 : 0.35, 0.0);
    if (fabs(v_now) > 8.0)
        return (Motion){0, 0};

    double away = self.x < 0.5 * (field->min.x + field->max.x) ? 1.0 : -1.0;
    Motion off = attack_motion_from(cos(heading) * away >= 0 ? 0.4 : -0.4, 0.0);
    if (!goal_roll(field, self, heading, 0.0, off, 0.0))
        return off;
    return (Motion){0, 0};
}

// decide the move and guard the goals
Motion attack_control(Attack *attack, const AttackIn *in) {
    return attack_goal_guard(&in->field, in->self, in->heading, in->v, attack_decide(attack, in));
}

// wall balls go to the wall routine instead
int attack_can_take(const Field *field, Vec2 ball, int holding) {
    double side = fmin(ball.y - field->min.y, field->max.y - ball.y);
    double end = fmin(ball.x - (field->min.x + field->depth), (field->max.x - field->depth) - ball.x);
    double give = holding ? 2.0 : 0.0;
    if (side < 10.0 - give)
        return 0;
    if (end < 13.0 - give && fabs(ball.y - field->mid_y) > 10.0 + give)
        return 0;
    return 1;
}
