// defence, get between the ball and our goal and then go take it

#include "geometry.h"
#include "skill_defend.h"
#include "skill_attack.h"
#include "ai_config.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

// clean start for the defence
void defend_init(Defend *defend) {
    memset(defend, 0, sizeof *defend);
    defend->gear = 1;
    // a fair guess at their speed until we have seen them move
    defend->opp_speed_seen = 40.0;
}

// rough time for a robot to reach a point
static double reach_time(Vec2 pos, double heading, int heading_ok, Vec2 p, double speed, int may_reverse) {
    double d = dist(pos, p);
    double turn = 0.5;
    if (heading_ok && d > 3.0) {
        double e = fabs(wrap(atan2(p.y - pos.y, p.x - pos.x) - heading));
        if (may_reverse && e > M_PI / 2)
            e = M_PI - e;
        turn = e / 5.0;
    }
    return 0.12 + turn + d / fmax(speed, 15.0);
}

// drive to a defending spot, forward or backward
static Motion go_to(Defend *defend, const DefendIn *in, Vec2 target, double peak, double hold_cm,
                    double face_heading, int lock_forward) {
    double dx = target.x - in->self.x, dy = target.y - in->self.y, range = hypot(dx, dy);
    double bearing = atan2(dy, dx);
    // already there, just turn to face the ball
    if (range < hold_cm) {
        double face_err = wrap(face_heading - in->heading);
        if (fabs(face_err) < 0.3)
            return (Motion){0, 0};
        return attack_motion_from(0.0, clamp(0.8 * face_err, -ALIGN_TURN, ALIGN_TURN));
    }
    double forward_err = wrap(bearing - in->heading), reverse_err = wrap(bearing + M_PI - in->heading);
    double ball_ahead =
        (in->ball.x - in->self.x) * cos(in->heading) + (in->ball.y - in->self.y) * sin(in->heading);
    double ball_side =
        -(in->ball.x - in->self.x) * sin(in->heading) + (in->ball.y - in->self.y) * cos(in->heading);
    // do not reverse away from a ball we are fighting them for
    if (settings()->clash && dist(in->self, in->opp) < OPP_CONTACT_CM && ball_ahead > 2.0 &&
        ball_ahead < 28.0 && fabs(ball_side) < 14.0)
        lock_forward = 1;

    // pick forward or reverse, whichever needs less turning
    int gear = defend->gear;
    if (lock_forward)
        gear = 1;
    else if (fabs(reverse_err) < fabs(forward_err) - 0.4)
        gear = -1;
    else if (fabs(forward_err) < fabs(reverse_err) - 0.4)
        gear = 1;
    if (gear != defend->gear && (lock_forward || !settings()->challenge || in->now - defend->gear_t > 0.4)) {
        defend->gear = gear;
        defend->gear_t = in->now;
    }
    double err = defend->gear > 0 ? forward_err : reverse_err;
    double curvature = 2.2 * sin(clamp(err, -1.57, 1.57)) / fmax(range, 14.0);

    // ease off near the spot
    double speed = peak * clamp((range - hold_cm * 0.5) / (settings()->challenge ? 14.0 : 28.0),
                                settings()->challenge || defend->care ? 0.6 : 0.3, 1.0);
    if (fabs(err) > 1.2)
        return settings()->challenge ? attack_motion_from(defend->gear * 0.30, err > 0 ? 0.65 : -0.65)
                                     : attack_motion_from(defend->gear * 0.15, err > 0 ? 0.45 : -0.45);
    Motion motion = attack_motion_curve(defend->gear * curvature, speed, settings()->challenge ? 0.75 : 0.5,
                                        defend->gear > 0);
    if (defend->gear < 0)
        motion.w = -motion.w;
    return motion;
}

// what the defence knows about this frame
typedef struct {
    const DefendIn *in;
    const Field *field;
    double now;
    Vec2 goal, ball, ball_vel;
    double inward; // 1 if our goal is at the low x end
    double ball_to_goal;
    int zone;                     // 0 ball far from our goal, 4 right at it
    double ball_ahead, ball_side; // ball relative to our nose
    int we_hold, they_hold;
    int shot_coming;
    Vec2 to_goal; // unit direction from the ball to our goal
} DefendView;

// notice a goal against us
static void count_conceded(Defend *defend, const DefendView *view) {
    const Field *field = view->field;
    int in_ours = view->in->ball_valid && (view->ball.x - view->goal.x) * view->inward < 0.5 &&
                  fabs(view->ball.y - field->mid_y) < field->goal_half_width;
    if (in_ours && !defend->ball_in_ours)
        defend->conceded++;
    defend->ball_in_ours = in_ours;
}

// keep track of how long they have sat still, how fast they are and where they point
static void watch_opponent(Defend *defend, const DefendIn *in) {
    double now = in->now;
    if (!in->opp_valid) {
        if (now - defend->opp_seen_t > 1.0)
            defend->opp_still_s = 0;
        return;
    }
    if (defend->opp_ref_t <= 0 || now - defend->opp_seen_t > 1.0 || dist(in->opp, defend->opp_ref) > 5.0) {
        defend->opp_ref = in->opp;
        defend->opp_ref_t = now;
    }
    defend->opp_seen_t = now;
    defend->opp_still_s = now - defend->opp_ref_t;

    // their speed comes from the soccer estimate, one that only went up once sat at 100
    if (in->opp_speed > 0)
        defend->opp_speed_seen = clamp(in->opp_speed, DEFEND_OPP_MIN_CMPS, DEFEND_OPP_MAX_CMPS);

    // the camera heading can be flipped, so use their motion to settle which end is the front
    if (hypot(in->opp_heading.x, in->opp_heading.y) <= 0.5)
        return;
    double heading = atan2(in->opp_heading.y, in->opp_heading.x);
    if (hypot(in->opp_vel.x, in->opp_vel.y) > 18.0) {
        if (cos(heading - atan2(in->opp_vel.y, in->opp_vel.x)) < 0)
            heading = wrap(heading + M_PI);
        defend->opp_angle_ok = 1;
    } else if (defend->opp_angle_ok && cos(heading - defend->opp_angle) < 0)
        heading = wrap(heading + M_PI);
    defend->opp_angle = heading;
}

// nobody has moved the ball in a long time, stop waiting and let the attack go get it
static int waited_too_long(Defend *defend, const DefendView *view) {
    double now = view->now;
    if (defend->still_since <= 0 || dist(view->ball, defend->still_ref) > 6.0) {
        defend->still_since = now;
        defend->still_ref = view->ball;
    } else if (defend->state != DEFEND_OFF && now - defend->still_since > DEFEND_PATIENCE_S) {
        defend->release_until = now + 3.0;
        defend->still_since = now;
    }
    return now < defend->release_until && hypot(view->ball_vel.x, view->ball_vel.y) < 25.0;
}

// we get more careful the closer the ball is to our goal, and more so after conceding
static int pick_zone(const Defend *defend, const DefendView *view) {
    const Field *field = view->field;
    double length = (field->max.x - field->depth) - (field->min.x + field->depth);
    double far_frac = clamp(view->ball_to_goal / length, 0.0, 1.0);
    double widen = 0.05 * fmin(defend->conceded, 2);
    return far_frac > 0.75 - widen   ? 0
           : far_frac > 0.55 - widen ? 1
           : far_frac > 0.40 - widen ? 2
           : far_frac > 0.22 - widen ? 3
                                     : 4;
}

// estimate who reaches the ball first
static void race_to_ball(Defend *defend, DefendView *view) {
    const DefendIn *in = view->in;
    const Field *field = view->field;
    Vec2 ball = view->ball;
    Vec2 lead = {ball.x + view->ball_vel.x * 0.3, ball.y + view->ball_vel.y * 0.3};
    view->ball_ahead = (ball.x - in->self.x) * cos(in->heading) + (ball.y - in->self.y) * sin(in->heading);
    view->ball_side = -(ball.x - in->self.x) * sin(in->heading) + (ball.y - in->self.y) * cos(in->heading);
    view->we_hold = view->ball_ahead > 4.0 && view->ball_ahead < 19.0 && fabs(view->ball_side) < 7.0;

    // we also need time to get round behind it, they only need to touch it
    Vec2 their_goal = {field->own_at_low_x ? field->max.x : field->min.x, field->mid_y};
    double shot_heading = atan2(their_goal.y - lead.y, their_goal.x - lead.x),
           our_heading = atan2(lead.y - in->self.y, lead.x - in->self.x);
    defend->t_us = reach_time(in->self, in->heading, 1, lead, 60.0, 0) +
                   0.45 * fabs(wrap(our_heading - shot_heading)) / M_PI * 2.0;
    defend->t_them = reach_time(in->opp, defend->opp_angle, defend->opp_angle_ok, lead,
                                DEFEND_OPP_FRAC * defend->opp_speed_seen, 1) -
                     14.0 / fmax(defend->opp_speed_seen, 20.0);
    view->they_hold = dist(in->opp, lead) < 24.0 &&
                      (!defend->opp_angle_ok ||
                       cos(defend->opp_angle - atan2(ball.y - in->opp.y, ball.x - in->opp.x)) > 0.5);
}

// the ball is rolling fast and will cross our goal mouth
static int ball_heading_in(const DefendView *view) {
    const Field *field = view->field;
    double toward_us = -view->ball_vel.x * view->inward;
    if (toward_us <= DEFEND_SHOT_V_CMPS)
        return 0;
    double time_to_line = (view->goal.x - view->ball.x) / view->ball_vel.x;
    double y_at_line = view->ball.y + view->ball_vel.y * time_to_line;
    return time_to_line > 0 && time_to_line < 2.5 &&
           fabs(y_at_line - field->mid_y) < field->goal_half_width + 10.0;
}

// ball close to our goal and we are on the wrong side of it, so we must not push it
static void check_keep_off(Defend *defend, const DefendView *view) {
    const DefendIn *in = view->in;
    Vec2 ball = view->ball;
    double now = view->now;
    double along = (in->self.x - ball.x) * view->to_goal.x + (in->self.y - ball.y) * view->to_goal.y;
    int parked = defend->opp_still_s > 2.0;
    int held = defend->care && parked;
    int want = DEFEND_CARE_CM > 0 && !view->we_hold &&
               view->ball_to_goal < DEFEND_CARE_CM + (held ? 5.0 : 0.0) && along < (held ? 9.0 : 6.0) &&
               !(parked && now < defend->care_off_until);
    // give up on this after a while if they are just sitting there
    if (want && (!defend->care || dist(ball, defend->care_ball) > 6.0)) {
        defend->care_since = now;
        defend->care_ball = ball;
    } else if (want && parked && now - defend->care_since > 5.0) {
        defend->care_off_until = now + 3.0;
        want = 0;
    }
    defend->care = want;
}

// defend when they beat us to the ball, or a shot is coming
static int should_defend(Defend *defend, const DefendView *view) {
    static const double margin_by_zone[5] = {-9.0, -0.5, -0.25, 0.0, 0.35};
    double now = view->now;
    double margin = margin_by_zone[view->zone] + settings()->defend_margin;
    int was = defend->state != DEFEND_OFF;
    int wanted = (!view->we_hold && defend->t_them < defend->t_us + margin + (was ? 0.25 : 0.0)) ||
                 (view->they_hold && view->zone >= 1 && !view->we_hold);
    if (view->shot_coming && !view->we_hold && defend->t_us > 0.3)
        wanted = 1;
    if (!view->they_hold && !view->shot_coming && defend->t_us < defend->t_them - 0.25)
        wanted = 0;
    if (!view->shot_coming && defend->opp_still_s > (view->zone >= 3 ? DEFEND_STALL_NEAR_S : DEFEND_STALL_S))
        wanted = 0;

    check_keep_off(defend, view);
    if (defend->care)
        wanted = 1;

    // wait a moment before giving up on defending so we do not flicker
    if (wanted != defend->engaged) {
        if (defend->flip_t <= 0)
            defend->flip_t = now;
        if (now - defend->flip_t < 0.3 && defend->engaged && !view->shot_coming && !defend->care &&
            settings()->challenge)
            wanted = 1;
        else {
            defend->engaged = wanted;
            defend->flip_t = 0;
        }
    } else
        defend->flip_t = 0;
    return wanted;
}

// a point beside the ball so we can get goal side without knocking it in
static Vec2 spot_round_ball(const DefendView *view) {
    const DefendIn *in = view->in;
    const Field *field = view->field;
    Vec2 ball = view->ball, to_goal = view->to_goal;
    double normal_x = -to_goal.y, normal_y = to_goal.x;
    double side = (in->self.x - ball.x) * normal_x + (in->self.y - ball.y) * normal_y >= 0 ? 1.0 : -1.0;
    Vec2 via = {ball.x + to_goal.x * 14.0 + side * normal_x * 27.0,
                ball.y + to_goal.y * 14.0 + side * normal_y * 27.0};
    if (via.y < field->min.y + 12.0 || via.y > field->max.y - 12.0)
        via = (Vec2){ball.x + to_goal.x * 14.0 - side * normal_x * 27.0,
                     ball.y + to_goal.y * 14.0 - side * normal_y * 27.0};
    via.x = clamp(via.x, field->min.x + field->depth + 13.0, field->max.x - field->depth - 13.0);
    via.y = clamp(via.y, field->min.y + 12.0, field->max.y - 12.0);
    return via;
}

// where along the rolling ball path we can beat it by the most
static Vec2 intercept_spot(const DefendView *view) {
    const DefendIn *in = view->in;
    const Field *field = view->field;
    Vec2 ball = view->ball, vel = view->ball_vel;
    double best_slack = -1e9, ball_speed = hypot(vel.x, vel.y);
    Vec2 spot = {view->goal.x + view->inward * 18.0, clamp(ball.y, field->mid_y - 14.0, field->mid_y + 14.0)};
    for (double t = 0.05; t < 2.5; t += 0.05) {
        // the ball slows down as it rolls
        double speed_then = fmax(0.0, ball_speed - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * ball_speed) * t);
        double travelled = 0.5 * (ball_speed + speed_then) * t;
        Vec2 at = {ball.x + vel.x / fmax(ball_speed, 1.0) * travelled,
                   ball.y + vel.y / fmax(ball_speed, 1.0) * travelled};
        if ((at.x - view->goal.x) * view->inward < 12.0 || at.y < 12.0 || at.y > field->max.y - 12.0)
            break;
        double slack = t - reach_time(in->self, in->heading, 1, at, 60.0, 1);
        if (slack > best_slack) {
            best_slack = slack;
            spot = at;
        }
        if (speed_then <= 0)
            break;
    }
    return spot;
}

// stand just in front of our goal, on the line from the ball
static Vec2 keeper_spot(const DefendView *view, Vec2 aim_ball) {
    const Field *field = view->field;
    Vec2 goal = view->goal;
    double line_x = goal.x + view->inward * DEFEND_KEEPER_CM;
    double dx = aim_ball.x - goal.x;
    double y = fabs(dx) > 1.0 ? goal.y + (aim_ball.y - goal.y) * (line_x - goal.x) / dx : aim_ball.y;
    return (Vec2){line_x, clamp(y, field->mid_y - 15.0, field->mid_y + 15.0)};
}

// get onto the line between the ball and our goal
static Vec2 block_spot(const DefendView *view, Vec2 aim_ball) {
    const DefendIn *in = view->in;
    Vec2 goal = view->goal;
    double aim_to_goal = dist(aim_ball, goal);
    double out_from_goal = clamp(aim_to_goal * 0.42, 26.0, 62.0);
    out_from_goal = fmin(out_from_goal, fmax(aim_to_goal - 22.0, 18.0));
    if (settings()->challenge) {
        // go to the closest point of that line instead of a fixed depth
        double ux = (aim_ball.x - goal.x) / fmax(aim_to_goal, 1.0),
               uy = (aim_ball.y - goal.y) / fmax(aim_to_goal, 1.0);
        double farthest = fmax(aim_to_goal - 20.0, 16.0);
        out_from_goal =
            clamp((in->self.x - goal.x) * ux + (in->self.y - goal.y) * uy, fmin(16.0, farthest), farthest);
    }
    return (Vec2){goal.x + (aim_ball.x - goal.x) / fmax(aim_to_goal, 1.0) * out_from_goal,
                  goal.y + (aim_ball.y - goal.y) / fmax(aim_to_goal, 1.0) * out_from_goal};
}

// we are goal side and on the line, so it is safe to go and take the ball
static int should_charge(const Defend *defend, const DefendView *view) {
    const DefendIn *in = view->in;
    const Field *field = view->field;
    Vec2 ball = view->ball, goal = view->goal;
    double self_to_goal = dist(in->self, goal), opp_to_goal = dist(in->opp, goal);
    int facing_us = defend->opp_angle_ok &&
                    cos(defend->opp_angle - atan2(in->self.y - in->opp.y, in->self.x - in->opp.x)) > 0.45;
    double off_line =
        fabs((in->self.x - goal.x) * (ball.y - goal.y) - (in->self.y - goal.y) * (ball.x - goal.x)) /
        fmax(view->ball_to_goal, 1.0);
    int goal_side = self_to_goal < opp_to_goal - 4.0 && self_to_goal < view->ball_to_goal + 4.0;
    int nose_on_ball = view->ball_ahead > 0 && fabs(atan2(view->ball_side, view->ball_ahead)) < 0.5;

    // head on contact is fine, hitting their side is not
    int ball_between = dist(in->self, ball) < dist(in->self, in->opp) - 4.0;
    int head_on = fabs(cos(defend->opp_angle - atan2(ball.y - in->self.y, ball.x - in->self.x))) > 0.5;
    int go;
    if (settings()->challenge) {
        int on_line = goal_side && off_line < (defend->state == DEFEND_CHALLENGE ? 20.0 : 14.0);
        go = on_line && (ball_between || head_on || !view->they_hold);
    } else
        go = goal_side && off_line < 14.0 && dist(in->self, ball) < 48.0 && nose_on_ball &&
             (facing_us || !view->they_hold);

    // already touching them with the ball in front, keep pushing
    if (settings()->challenge && goal_side && dist(in->self, in->opp) < OPP_CONTACT_CM && nose_on_ball &&
        view->ball_ahead < 28.0)
        go = 1;
    // not inside our own goal mouth
    if (settings()->challenge && go && fabs(ball.y - field->mid_y) < field->goal_half_width + 8.0 &&
        fabs(ball.x - goal.x) < 17.0)
        go = 0;
    return go;
}

// if they are in the way of the spot, aim beside them instead
static void steer_round_opponent(const DefendView *view, Vec2 *spot, double *hold) {
    const DefendIn *in = view->in;
    const Field *field = view->field;
    double path_x = spot->x - in->self.x, path_y = spot->y - in->self.y;
    double len_sq = path_x * path_x + path_y * path_y;
    double t = len_sq > 1.0
                   ? clamp(((in->opp.x - in->self.x) * path_x + (in->opp.y - in->self.y) * path_y) / len_sq,
                           0.0, 1.0)
                   : 0.0;
    Vec2 closest = {in->self.x + t * path_x, in->self.y + t * path_y};
    if (!(t > 0.05 && t < 0.95 && dist(closest, in->opp) < 27.0))
        return;
    double normal_x = -path_y / sqrt(len_sq), normal_y = path_x / sqrt(len_sq);
    double side = ((closest.x - in->opp.x) * normal_x + (closest.y - in->opp.y) * normal_y) >= 0 ? 1.0 : -1.0;
    *spot = (Vec2){clamp(in->opp.x + side * normal_x * 31.0, field->min.x + field->depth + 12.0,
                         field->max.x - field->depth - 12.0),
                   clamp(in->opp.y + side * normal_y * 31.0, field->min.y + 12.0, field->max.y - 12.0)};
    *hold = 0.0;
}

// note when the defence changes what it is doing
static void enter_state(Defend *defend, int state, double now) {
    if (defend->state != state) {
        defend->state = state;
        defend->since = now;
    }
}

// decide if they get there first, then block, keep, intercept or charge
int defend_step(Defend *defend, const DefendIn *in, Motion *out, Vec2 *target) {
    const Field *field = &in->field;
    DefendView view;
    memset(&view, 0, sizeof view);
    view.in = in;
    view.field = field;
    view.now = in->now;
    view.goal =
        (Vec2){field->own_at_low_x ? field->min.x + field->depth : field->max.x - field->depth, field->mid_y};
    view.inward = field->own_at_low_x ? 1.0 : -1.0;
    view.ball = in->ball;
    view.ball_vel = in->ball_vel;
    Vec2 ball = view.ball;

    count_conceded(defend, &view);
    watch_opponent(defend, in);
    // nothing to defend against, or the ball has been stuck too long
    if (!in->opp_valid || !in->ball_valid || waited_too_long(defend, &view)) {
        defend->state = DEFEND_OFF;
        return 0;
    }

    view.ball_to_goal = dist(ball, view.goal);
    view.zone = pick_zone(defend, &view);
    race_to_ball(defend, &view);
    view.shot_coming = ball_heading_in(&view);
    double goal_x = view.goal.x - ball.x, goal_y = view.goal.y - ball.y,
           goal_len = fmax(hypot(goal_x, goal_y), 1.0);
    view.to_goal = (Vec2){goal_x / goal_len, goal_y / goal_len};

    if (!should_defend(defend, &view)) {
        if (defend->state != DEFEND_OFF)
            defend->since = view.now;
        defend->state = DEFEND_OFF;
        return 0;
    }

    double face = atan2(ball.y - in->self.y, ball.x - in->self.x);
    if (defend->care && !view.shot_coming) {
        Vec2 via = spot_round_ball(&view);
        enter_state(defend, DEFEND_KEEPER, view.now);
        if (target)
            *target = via;
        *out = go_to(defend, in, via, 1.0, 3.0, face, 0);
        return 1;
    }

    // aim a little ahead of the ball, or of them if they have it
    Vec2 aim_ball = ball;
    if (settings()->challenge) {
        Vec2 lead_vel = view.they_hold ? in->opp_vel : view.ball_vel;
        aim_ball.x = clamp(ball.x + clamp(lead_vel.x, -60.0, 60.0) * 0.3, field->min.x + field->depth,
                           field->max.x - field->depth);
        aim_ball.y = clamp(ball.y + clamp(lead_vel.y, -60.0, 60.0) * 0.3, field->min.y, field->max.y);
    }

    int state = DEFEND_BLOCK;
    Vec2 spot;
    double peak = 1.0, hold = 6.0;
    int lock_forward = 0;
    if (view.shot_coming) {
        state = DEFEND_INTERCEPT;
        spot = intercept_spot(&view);
        hold = 3.0;
    } else if (view.zone >= 4 || view.ball_to_goal < 38.0) {
        state = DEFEND_KEEPER;
        spot = keeper_spot(&view, aim_ball);
        hold = 4.0;
    } else
        spot = block_spot(&view, aim_ball);

    int charge = should_charge(defend, &view);
    if (!view.shot_coming && charge) {
        state = DEFEND_CHALLENGE;
        spot = ball;
        peak = settings()->challenge ? 1.0 : view.they_hold ? 0.75 : 0.9;
        hold = 0.0;
        lock_forward = 1;
    }

    // keep the spot on the field, and further out when it is in front of our goal
    spot.x = clamp(spot.x, field->min.x + field->depth + 12.0, field->max.x - field->depth - 12.0);
    spot.y = clamp(spot.y, field->min.y + 12.0, field->max.y - 12.0);
    if (settings()->challenge && state != DEFEND_CHALLENGE &&
        fabs(spot.y - field->mid_y) < field->goal_half_width + 11.0)
        spot.x = clamp(spot.x, field->min.x + field->depth + 19.0, field->max.x - field->depth - 19.0);
    if (state != DEFEND_CHALLENGE)
        steer_round_opponent(&view, &spot, &hold);

    enter_state(defend, state, view.now);
    if (target)
        *target = spot;
    *out = go_to(defend, in, spot, peak, hold, face, lock_forward);
    return 1;
}
