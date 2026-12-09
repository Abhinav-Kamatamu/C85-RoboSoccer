// gets a ball off a wall by pressing it there and pivoting

#include "skill_wall.h"
#include "skills.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>

// the four corners of a robot sized box
static void box_corners(Vec2 c, double heading, double fwd, double back, double half_width, Vec2 *corners) {
    double cs = cos(heading), sn = sin(heading);
    double local[4][2] = {{fwd, half_width}, {fwd, -half_width}, {-back, -half_width}, {-back, half_width}};
    for (int i = 0; i < 4; i++) {
        corners[i] =
            (Vec2){c.x + local[i][0] * cs - local[i][1] * sn, c.y + local[i][0] * sn + local[i][1] * cs};
    }
}

// is a point inside the box
static int in_box(const Vec2 *q, Vec2 p) {
    int pos = 0, neg = 0;
    for (int i = 0; i < 4; i++) {
        Vec2 a = q[i], c = q[(i + 1) % 4];
        double cross = (c.x - a.x) * (p.y - a.y) - (c.y - a.y) * (p.x - a.x);
        if (cross > 0)
            pos = 1;
        else if (cross < 0)
            neg = 1;
    }
    return !(pos && neg);
}

// do two segments cross
static int seg_cross(Vec2 p, Vec2 q, Vec2 r, Vec2 s) {
    double side_r = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x),
           side_s = (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x);
    double side_p = (s.x - r.x) * (p.y - r.y) - (s.y - r.y) * (p.x - r.x),
           side_q = (s.x - r.x) * (q.y - r.y) - (s.y - r.y) * (q.x - r.x);
    return side_r * side_s < 0 && side_p * side_q < 0;
}

// space between two robot shaped boxes
static double box_gap(const Vec2 *a, const Vec2 *b) {
    double gap = 1e9;
    for (int i = 0; i < 4; i++) {
        if (in_box(b, a[i]) || in_box(a, b[i]))
            return 0.0;
        for (int j = 0; j < 4; j++) {
            if (seg_cross(a[i], a[(i + 1) % 4], b[j], b[(j + 1) % 4]))
                return 0.0;
            gap = fmin(gap, fmin(point_seg_dist(b[j], b[(j + 1) % 4], a[i]),
                                 point_seg_dist(a[j], a[(j + 1) % 4], b[i])));
        }
    }
    return gap;
}

// the box our own body covers
static void body_box(Vec2 p, double heading, Vec2 *corners) {
    box_corners(p, heading, BOT_FRONT_TIP_CM, BOT_REAR_CM, 0.5 * BOT_FULL_WIDTH_CM, corners);
}

// where we end up after pivoting on one wheel
static void pivot_pose(Vec2 p, double heading, double s, double angle, Vec2 *pos_out, double *heading_out) {
    Vec2 centre = {p.x + sin(heading) * s * 0.5 * BOT_TRACK_CM, p.y - cos(heading) * s * 0.5 * BOT_TRACK_CM};
    double a = s * angle, arm_x = p.x - centre.x, arm_y = p.y - centre.y;
    *pos_out = (Vec2){centre.x + arm_x * cos(a) - arm_y * sin(a), centre.y + arm_x * sin(a) + arm_y * cos(a)};
    *heading_out = heading + a;
}

// is the ball in or near our funnel
int ball_near_funnel(Vec2 ball, Vec2 self, double heading, double fwd_extra, double lat_extra) {
    double dx = ball.x - self.x, dy = ball.y - self.y;
    double fwd = dx * cos(heading) + dy * sin(heading), lat = fabs(-dx * sin(heading) + dy * cos(heading));
    return fwd >= BOT_COMB_FRONT_CM - 2.0 && fwd <= BOT_FRONT_TIP_CM + BALL_RADIUS_CM + fwd_extra &&
           lat <= 0.5 * BOT_FULL_WIDTH_CM + lat_extra;
}

// is the ball still with us
static int ball_carry_ok(Soccer *soccer, const World *world, Vec2 self, double heading, double now) {
    if (world->ball.valid) {
        if (!ball_near_funnel(world->ball.pos, self, heading, WALL_TRAP_CARRY_FWD_CM, WALL_TRAP_CARRY_LAT_CM))
            return 0;
        soccer->trap_near_t = now;
        return 1;
    }
    return now - soccer->trap_near_t < WALL_TRAP_CARRY_GRACE_S;
}

// has it been away from us too long
static int ball_carry_lost(Soccer *soccer, const World *world, Vec2 self, double heading, double now) {
    if (world->ball.valid &&
        ball_near_funnel(world->ball.pos, self, heading, WALL_TRAP_CARRY_AWAY_CM, WALL_TRAP_CARRY_AWAY_CM))
        soccer->trap_away_t = now;
    return now - soccer->trap_away_t > (world->ball.valid ? WALL_TRAP_CARRY_LOST_S : WALL_TRAP_CARRY_BLIND_S);
}

// their goal as a target for the carry
static Vec2 trap_goal_point(const Field *field) {
    return (Vec2){field->own_at_low_x ? field->max.x : field->min.x, field->mid_y};
}

// a point past their goal to steer at
static Vec2 trap_aim_point(const Field *field) {
    return (Vec2){field->own_at_low_x ? field->max.x + WALL_TRAP_CARRY_AIM_CM
                                      : field->min.x - WALL_TRAP_CARRY_AIM_CM,
                  field->mid_y};
}

// how far from the ball the trap may take us
double trap_leash(const Plan *plan, Vec2 ball) {
    return fmax(WALL_TRAP_LEASH_CM, dist(plan->strike_pos, ball) + 15.0);
}

// does this trap run along the wall
int trap_along_wall(const Plan *plan) {
    return plan->trap_kind == TRAP_SCOOP || plan->trap_kind == TRAP_CORNER;
}

// lined up well enough to commit to the trap
int trap_commit_ok(const Plan *plan, Vec2 self, double heading, Vec2 ball) {
    if (fabs(wrap(plan->approach_heading - heading)) > WALL_TRAP_COMMIT_RAD)
        return 0;
    if (trap_along_wall(plan))
        return 1;
    Vec2 dir = plan->push_dir, p = {ball.x + plan->line_off.x, ball.y + plan->line_off.y};
    return fabs((self.x - p.x) * dir.y - (self.y - p.y) * dir.x) < WALL_TRAP_COMMIT_LAT_CM;
}

// begin the trap itself
void trap_start_strike(Soccer *soccer, double now, Vec2 ball) {
    soccer->phase = PHASE_STRIKE;
    soccer->phase_t = now;
    soccer->strike_ball_start = ball;
    soccer->in_contact = 0;
    soccer->gear = 1;
    soccer->trap_stage = TRAP_STAGE_PRESS;
    soccer->trap_fix = 0;
}

// begin lining up again
void trap_start_fix(Soccer *soccer, double now, Vec2 self, double heading, int back) {
    soccer->phase = PHASE_ALIGN;
    soccer->phase_t = now;
    soccer->trap_fix = back;
    soccer->trap_fix_t = now;
    soccer->trap_fix_prog_t = now;
    soccer->trap_fix_heading = heading;
    soccer->trap_fix_pos = self;
    soccer->trap_fix_sign = 0;
    if (back)
        soccer->trap_tries++;
}

// begin taking the ball away
void trap_start_carry(Soccer *soccer, const Field *field, double now, Vec2 self) {
    soccer->trap_stage = TRAP_STAGE_CARRY;
    soccer->trap_t = now;
    soccer->trap_progress_t = now;
    soccer->trap_progress_dist = dist(self, trap_goal_point(field));
    soccer->trap_away_t = now;
}

// lined up badly, so back off and try the approach again
Motion trap_fix_step(Soccer *soccer, const Field *field, const World *world, Vec2 self, double heading,
                     Vec2 ball, double now) {
    Plan *plan = &soccer->plan;
    int max_tries = plan->trap_kind == TRAP_CORNER ? WALL_TRAP_CORNER_TRIES : WALL_TRAP_TRIES;
    double err = wrap(plan->approach_heading - heading);
    if (soccer->trap_fix_t < soccer->phase_t)
        trap_start_fix(soccer, now, self, heading, 0);
    // lined up well enough now, go
    if (soccer->trap_fix == 0 && trap_commit_ok(plan, self, heading, ball)) {
        trap_start_strike(soccer, now, ball);
        return (Motion){WALL_TRAP_ARC_V_CMPS, 0};
    }
    // too many retries, just poke at it
    if (soccer->trap_tries > max_tries) {
        soccer->phase = PHASE_STRIKE;
        soccer->phase_t = now;
        soccer->trap_stage = TRAP_STAGE_POKE;
        soccer->trap_t = now;
        return (Motion){0, 0};
    }
    if (dist(self, ball) > trap_leash(plan, ball) && soccer->trap_fix == 0) {
        soccer->have_plan = 0;
        return (Motion){0, 0};
    }
    // pick which way to turn, keeping our body between them and the ball
    if (soccer->trap_fix_sign == 0) {
        int s = err >= 0 ? 1 : -1;
        if (world->opp.valid && dist(world->opp.pos, ball) < WALL_TRAP_SHIELD_CM) {
            double v = soccer->trap_fix ? -WALL_TRAP_BACK_V_CMPS : WALL_TRAP_ARC_V_CMPS, gap[2];
            for (int k = 0; k < 2; k++) {
                double angle = heading + (k ? -1.0 : 1.0) * CTRL_W_MAX * 0.2;
                gap[k] = point_seg_dist(ball, world->opp.pos,
                                        (Vec2){self.x + v * 0.4 * cos(angle), self.y + v * 0.4 * sin(angle)});
            }
            if (fabs(gap[0] - gap[1]) > 3.0)
                s = gap[0] < gap[1] ? 1 : -1;
        }
        soccer->trap_fix_sign = s;
    }
    // turning on the spot, switch to backing off if we stop turning
    if (soccer->trap_fix == 0) {
        if (fabs(wrap(heading - soccer->trap_fix_heading)) > 2.0 * WALL_TRAP_MOVED_RAD) {
            soccer->trap_fix_heading = heading;
            soccer->trap_fix_prog_t = now;
        }
        if (now - soccer->trap_fix_prog_t > WALL_TRAP_FIX_STALL_S) {
            trap_start_fix(soccer, now, self, heading, 1);
            return (Motion){0, 0};
        }
        Vec2 nose = {self.x + cos(heading) * BOT_FRONT_TIP_CM, self.y + sin(heading) * BOT_FRONT_TIP_CM};
        double v =
            dist(self, ball) > BALL_RADIUS_CM + BOT_FRONT_TIP_CM + 4.0 && field_wall_dist(field, nose) > 3.0
                ? WALL_TRAP_ARC_V_CMPS
                : 0.0;
        return (Motion){v, soccer->trap_fix_sign * CTRL_W_MAX};
    }
    // backing off until there is room or something is behind us
    Vec2 rear = {self.x - cos(heading) * BOT_REAR_CM, self.y - sin(heading) * BOT_REAR_CM};
    int opp_behind =
        world->opp.valid && dist(world->opp.pos, self) < OPP_RADIUS_CM + BOT_RADIUS_CM + 8.0 &&
        (world->opp.pos.x - self.x) * cos(heading) + (world->opp.pos.y - self.y) * sin(heading) < 0;
    if (dist(self, soccer->trap_fix_pos) >= WALL_TRAP_BACK_MAX_CM ||
        now - soccer->trap_fix_t > WALL_TRAP_BACK_MAX_S || opp_behind || field_wall_dist(field, rear) < 3.0 ||
        dist(self, ball) > trap_leash(plan, ball)) {
        soccer->trap_fix = 0;
        soccer->trap_fix_t = now;
        soccer->trap_fix_prog_t = now;
        soccer->trap_fix_heading = heading;
        soccer->trap_fix_pos = self;
        return (Motion){0, 0};
    }
    return (Motion){-WALL_TRAP_BACK_V_CMPS, soccer->trap_fix_sign * 0.6 * CTRL_W_MAX};
}

// angle left to turn going one way round
static double turn_left(double target, double heading, double s) {
    double r = fmod(s * (target - heading), 2.0 * M_PI);
    return r < 0 ? r + 2.0 * M_PI : r;
}

// our footprint swept along a pivot, compared against the opponent box
typedef struct {
    int valid; // is there an opponent to avoid
    Vec2 box[4];
    double gap_now;
} OppBox;

// heading to arrive at when flicking toward their goal from beside it
static double nudge_heading(const Field *field, Vec2 self, double heading, Vec2 ball, double *sign,
                            int *flick) {
    Vec2 goal = field_goal_mouth_centre(field, 0);
    double inner = ball.y >= field->mid_y ? -M_PI / 2 : M_PI / 2, s = wrap(inner - heading) >= 0 ? 1.0 : -1.0;
    *flick = (int)s;
    *sign = s;
    return atan2(goal.y - self.y, goal.x - self.x) + s * M_PI / 4;
}

// off an end wall, flick toward goal if that is less than half a turn, else just turn out
static double end_wall_heading(const Field *field, Vec2 self, double heading, Vec2 ball, double *sign,
                               int *flick) {
    Vec2 goal = field_goal_mouth_centre(field, 0);
    double out = ball.y >= field->mid_y ? M_PI / 2 : -M_PI / 2, s = wrap(out - heading) >= 0 ? 1.0 : -1.0;
    double goal_angle = atan2(goal.y - self.y, goal.x - self.x);
    double flick_a = goal_angle + M_PI / 4, flick_b = goal_angle - M_PI / 4;
    double turn_a = turn_left(flick_a, heading, s), turn_b = turn_left(flick_b, heading, s);
    *sign = s;
    if (fmin(turn_a, turn_b) <= M_PI) {
        *flick = turn_a <= turn_b ? 1 : -1;
        return turn_a <= turn_b ? flick_a : flick_b;
    }
    *flick = 0;
    return out;
}

// does pivoting this far keep us off the walls and off them
static int pivot_is_clear(const Field *field, const OppBox *them, Vec2 self, double heading, double sign,
                          double turn) {
    Vec2 body[4];
    double wall_start = 1e9, wall_min = 1e9, opp_gap = 1e9;
    for (int i = 0; i <= 9; i++) {
        Vec2 pos;
        double at_heading;
        pivot_pose(self, heading, sign, turn * i / 9.0, &pos, &at_heading);
        body_box(pos, at_heading, body);
        for (int c = 0; c < 4; c++) {
            double wall_dist = field_wall_dist(field, body[c]);
            if (i == 0)
                wall_start = fmin(wall_start, wall_dist);
            else
                wall_min = fmin(wall_min, wall_dist);
        }
        if (i > 0 && them->valid)
            opp_gap = fmin(opp_gap, box_gap(body, them->box));
    }
    return wall_min >= fmin(wall_start, WALL_TRAP_WALL_CLEAR_CM) - 1.0 &&
           (them->gap_now >= WALL_TRAP_OPP_GAP_CM ||
            opp_gap >= fmin(them->gap_now, WALL_TRAP_OPP_CLEAR_CM) - 0.5);
}

// they are touching distance away, pick the turn that stays clearest of them if one is clearly better
static int side_away_from_them(const OppBox *them, Vec2 self, double heading, const double *along_wall) {
    Vec2 body[4];
    double gap[2] = {1e9, 1e9}, gap_end[2] = {0, 0};
    int ok[2];
    for (int k = 0; k < 2; k++) {
        double s = k ? -1.0 : 1.0, turn = turn_left(along_wall[k], heading, s);
        for (int i = 1; i <= 9; i++) {
            Vec2 pos;
            double at_heading;
            pivot_pose(self, heading, s, turn * i / 9.0, &pos, &at_heading);
            body_box(pos, at_heading, body);
            gap_end[k] = box_gap(body, them->box);
            gap[k] = fmin(gap[k], gap_end[k]);
        }
        ok[k] = gap[k] >= fmin(them->gap_now, WALL_TRAP_OPP_CLEAR_CM) - 0.5;
    }
    if (ok[0] == ok[1] && ok[0])
        return -1;
    if (ok[0] != ok[1])
        return ok[0] ? 0 : 1;
    if (fabs(gap[0] - gap[1]) > 0.5)
        return gap[0] > gap[1] ? 0 : 1;
    return gap_end[0] >= gap_end[1] ? 0 : 1;
}

// which way to pivot out, toward their goal if the body stays clear
static double trap_heading(const Field *field, const World *world, Vec2 self, double heading, Vec2 ball,
                           Vec2 dir, int corner, int nudge, double *sign, int *mid, int *flick) {
    *mid = 0;
    if (nudge)
        return nudge_heading(field, self, heading, ball, sign, flick);
    if (corner) {
        double side = fabs(dir.x) > 0.5 ? (ball.y >= field->mid_y ? M_PI / 2 : -M_PI / 2)
                                        : (ball.x >= 0.5 * (field->min.x + field->max.x) ? 0.0 : M_PI);
        *flick = 0;
        *sign = wrap(side - heading) >= 0 ? 1.0 : -1.0;
        return side;
    }
    if (fabs(dir.x) > 0.5)
        return end_wall_heading(field, self, heading, ball, sign, flick);

    // side wall, the two choices are to end up facing either way along it
    double x0 = field->min.x + field->depth, x1 = field->max.x - field->depth,
           along = (ball.x - x0) / (x1 - x0);
    double along_wall[2];
    for (int k = 0; k < 2; k++)
        along_wall[k] = cos(heading + (k ? -1.0 : 1.0) * M_PI / 2) >= 0 ? 0.0 : M_PI;
    *mid = along >= WALL_TRAP_END_FRAC && along <= 1.0 - WALL_TRAP_END_FRAC;
    double wanted_x = *mid ? field_inner_x(field, 0) - self.x : (along < 0.5 ? -1.0 : 1.0);

    OppBox them;
    them.valid = world->opp.valid;
    them.gap_now = 1e9;
    if (them.valid) {
        Vec2 body[4];
        box_corners(world->opp.pos, atan2(world->opp.heading.y, world->opp.heading.x), 0.5 * OPP_L_CM,
                    0.5 * OPP_L_CM, 0.5 * OPP_W_CM, them.box);
        body_box(self, heading, body);
        them.gap_now = box_gap(body, them.box);
    }

    // best case, flick it toward their goal
    Vec2 goal = field_goal_mouth_centre(field, 0);
    double goal_angle = atan2(goal.y - self.y, goal.x - self.x), flick_a = goal_angle + M_PI / 4,
           flick_b = goal_angle - M_PI / 4;
    double flick_target =
        cos(flick_a) * dir.x + sin(flick_a) * dir.y >= cos(flick_b) * dir.x + sin(flick_b) * dir.y ? flick_a
                                                                                                   : flick_b;
    double flick_sign = wrap(flick_target - heading) >= 0 ? 1.0 : -1.0;
    if (pivot_is_clear(field, &them, self, heading, flick_sign,
                       turn_left(flick_target, heading, flick_sign))) {
        *flick = flick_target == flick_a ? 1 : -1;
        *sign = flick_sign;
        return flick_target;
    }
    *flick = 0;

    if (*mid && them.valid && them.gap_now < WALL_TRAP_OPP_GAP_CM) {
        int k = side_away_from_them(&them, self, heading, along_wall);
        if (k >= 0) {
            *sign = k ? -1.0 : 1.0;
            return along_wall[k];
        }
    }
    int k = cos(along_wall[0]) * wanted_x >= cos(along_wall[1]) * wanted_x ? 0 : 1;
    *sign = k ? -1.0 : 1.0;
    return along_wall[k];
}

// end the trap
static void trap_follow_through(SoccerFrame *frame) {
    frame->soccer->phase = PHASE_FOLLOW;
    frame->soccer->phase_t = frame->now;
}

// out of retries, drive past the ball on the open side to knock it loose
static void trap_poke(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Field *field = &frame->field;
    Vec2 self = frame->self, ball = frame->ball;
    Vec2 to_ball = {ball.x - self.x, ball.y - self.y},
         centre = {0.5 * (field->min.x + field->max.x), field->mid_y};
    double len = fmax(hypot(to_ball.x, to_ball.y), 1e-6);
    Vec2 ahead = {to_ball.x / len, to_ball.y / len}, to_centre = {centre.x - ball.x, centre.y - ball.y};
    double along = to_centre.x * ahead.x + to_centre.y * ahead.y;
    Vec2 side = {to_centre.x - along * ahead.x, to_centre.y - along * ahead.y};
    double side_len = fmax(hypot(side.x, side.y), 1e-6);
    Vec2 aim = {ball.x + side.x / side_len * 6.0 + ahead.x * 20.0,
                ball.y + side.y / side_len * 6.0 + ahead.y * 20.0};
    frame->motion = steer_curve(self, frame->heading, aim, UNSTICK_V_CMPS, CTRL_CURVE_PIVOT_RAD);
    frame->info.target = aim;
    if (frame->now - soccer->trap_t > WALL_TRAP_POKE_S) {
        soccer->trap_tries = 0;
        trap_follow_through(frame);
        frame->motion = (Motion){0, 0};
    }
}

// scoop and corner traps drive along the wall, returns 0 once it is time to carry the ball
static int trap_run_along(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Field *field = &frame->field;
    const Plan *plan = &soccer->plan;
    double now = frame->now;
    Vec2 self = frame->self, ball = frame->ball;
    Vec2 dir = plan->push_dir,
         line_point = {soccer->plan_ball.x + plan->line_off.x, soccer->plan_ball.y + plan->line_off.y};
    double along = (self.x - line_point.x) * dir.x + (self.y - line_point.y) * dir.y;
    if (soccer->trap_progress_t < soccer->phase_t) {
        soccer->trap_progress_t = now;
        soccer->trap_progress_dist = along;
    }
    if (along > soccer->trap_progress_dist + WALL_TRAP_STALL_CM) {
        soccer->trap_progress_dist = along;
        soccer->trap_progress_t = now;
    }
    double left =
        plan->trap_kind == TRAP_CORNER ? fabs(ball.x - field_inner_x(field, 0)) : fabs(ball.y - field->mid_y);
    double turn_at = plan->trap_kind == TRAP_CORNER ? WALL_TRAP_CORNER_TURN_CM : field->goal_half_width;
    int stalled = now - soccer->trap_progress_t > WALL_TRAP_NOPROG_S;
    int at_funnel = frame->world->ball.valid &&
                    ball_near_funnel(frame->world->ball.pos, frame->self_meas, frame->heading_meas,
                                     WALL_TRAP_CARRY_START_CM, WALL_TRAP_CARRY_START_CM);
    if (at_funnel)
        soccer->trap_near_t = now;
    // close enough to their goal with the ball in front
    if (at_funnel && (left < turn_at || stalled)) {
        trap_start_carry(soccer, field, now, self);
        return 0;
    }
    if (stalled || now - soccer->phase_t > CTRL_STRIKE_TIMEOUT_S) {
        trap_start_fix(soccer, now, self, frame->heading, 1);
        frame->motion = (Motion){0, 0};
        return 1;
    }
    Vec2 look_ahead = {line_point.x + dir.x * (along + 25.0), line_point.y + dir.y * (along + 25.0)};
    frame->motion =
        steer_curve(self, frame->heading, look_ahead, WALL_TRAP_SCOOP_V_CMPS, CTRL_CURVE_PIVOT_RAD);
    frame->info.target = look_ahead;
    return 1;
}

// drive into the wall with the ball, returns 0 once we stop moving and should pivot
static int trap_press(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Field *field = &frame->field;
    const Plan *plan = &soccer->plan;
    double now = frame->now;
    Vec2 self = frame->self, ball = frame->ball;
    Vec2 away = {-plan->push_dir.x, -plan->push_dir.y};
    // how far we still are from the wall we are pushing into
    double wall_dist = away.y > 0.5 ? self.y - field->min.y
                                    : (away.y < -0.5 ? field->max.y - self.y
                                                     : (away.x > 0 ? self.x - (field->min.x + field->depth)
                                                                   : (field->max.x - field->depth) - self.x));
    if (soccer->trap_progress_t < soccer->phase_t) {
        soccer->trap_progress_t = now;
        soccer->trap_progress_dist = wall_dist;
    }
    if (wall_dist < soccer->trap_progress_dist - WALL_TRAP_STALL_CM) {
        soccer->trap_progress_dist = wall_dist;
        soccer->trap_progress_t = now;
    }
    if (now - soccer->trap_progress_t > WALL_TRAP_NOPROG_S) {
        soccer->trap_stage = TRAP_STAGE_PIVOT;
        soccer->trap_t = now;
        soccer->trap_turn_t = now;
        soccer->trap_last_heading = frame->heading;
        soccer->trap_target =
            trap_heading(field, frame->world, self, frame->heading, ball, plan->push_dir, plan->trap_corner,
                         plan->trap_nudge, &soccer->trap_sign, &soccer->trap_mid, &soccer->trap_flick);
        return 0;
    }
    Vec2 dir = plan->push_dir;
    Vec2 line_point = {ball.x + plan->line_off.x, ball.y + plan->line_off.y};
    double along = (self.x - line_point.x) * dir.x + (self.y - line_point.y) * dir.y;
    // still moving, keep driving down the line through the ball
    Vec2 look_ahead = {line_point.x + dir.x * (along + 30.0), line_point.y + dir.y * (along + 30.0)};
    frame->motion = steer_curve(self, frame->heading, look_ahead, WALL_TRAP_V_CMPS, CTRL_CURVE_PIVOT_RAD);
    frame->info.target = look_ahead;
    if (now - soccer->phase_t > CTRL_STRIKE_TIMEOUT_S) {
        trap_follow_through(frame);
        frame->motion = (Motion){0, 0};
    }
    return 1;
}

// the ball came with us, take it toward their goal and swing if lined up
static void trap_carry(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    const Field *field = &frame->field;
    double now = frame->now, heading = frame->heading;
    Vec2 self = frame->self, ball = frame->ball;
    Motion *motion = &frame->motion;
    Vec2 goal = trap_goal_point(field), target = trap_aim_point(field);
    double goal_dist = dist(self, goal);
    if (goal_dist < soccer->trap_progress_dist - WALL_TRAP_STALL_CM) {
        soccer->trap_progress_dist = goal_dist;
        soccer->trap_progress_t = now;
    }
    int carry_lost = ball_carry_lost(soccer, world, frame->self_meas, frame->heading_meas, now);
    int at_end = fabs(self.x - field_inner_x(field, 0)) < WALL_TRAP_CARRY_DONE_CM;
    // not getting anywhere, back off and retry
    if (!carry_lost && now - soccer->trap_progress_t > WALL_TRAP_CARRY_NOPROG_S && !at_end) {
        trap_start_fix(soccer, now, self, heading, 1);
        *motion = (Motion){0, 0};
        return;
    }
    if (carry_lost || now - soccer->trap_t > WALL_TRAP_DRIVE_MAX_S || at_end) {
        trap_follow_through(frame);
        *motion = (Motion){0, 0};
        return;
    }
    // swing if our heading would put it in the mouth
    if (soccer->swinger.stage == 0 && world->ball.valid) {
        double ball_fwd = (ball.x - self.x) * cos(heading) + (ball.y - self.y) * sin(heading);
        double ball_lat = -(ball.x - self.x) * sin(heading) + (ball.y - self.y) * cos(heading);
        double to_wall = field_inner_x(field, 0) - ball.x, y_hit = ball.y + to_wall * tan(heading);
        if (cos(heading) * to_wall > 0 && fabs(cos(heading)) > WALL_TRAP_KICK_MIN_COS &&
            fabs(y_hit - field->mid_y) < field->goal_half_width - BALL_RADIUS_CM &&
            ball_fwd <= SWING_TRIGGER_F_CM + WALL_TRAP_CARRY_START_CM && ball_fwd >= SWING_TRIGGER_MIN_F_CM &&
            fabs(ball_lat) <= SWING_LAT_CM + WALL_TRAP_CARRY_START_CM)
            swing_fire(soccer, now, 0);
    }
    double carry_v = WALL_TRAP_SCOOP_V_CMPS, carry_r = WALL_TRAP_CARRY_R_CM;
    *motion = steer_curve(self, heading, target, carry_v, CTRL_CURVE_PIVOT_RAD);
    // pivot if the nose is about to hit, otherwise keep the turn gentle so the ball stays in
    Vec2 nose = {self.x + cos(heading) * BOT_FRONT_TIP_CM, self.y + sin(heading) * BOT_FRONT_TIP_CM};
    double turn_err = wrap(atan2(target.y - self.y, target.x - self.x) - heading);
    if (field_wall_dist(field, nose) < 4.0 && fabs(turn_err) > 0.3) {
        *motion = (Motion){0, turn_err > 0 ? WALL_TRAP_W_RADPS : -WALL_TRAP_W_RADPS};
    } else {
        if (motion->v < fmin(carry_v, WALL_TRAP_ARC_V_CMPS))
            motion->v = fmin(carry_v, WALL_TRAP_ARC_V_CMPS);
        motion->w = clamp(motion->w, -motion->v / carry_r, motion->v / carry_r);
    }
    frame->info.target = target;
}

// swing our tail round to drag the ball off the wall
static void trap_pivot(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Field *field = &frame->field;
    Plan *plan = &soccer->plan;
    double now = frame->now, heading = frame->heading;
    Vec2 self = frame->self, ball = frame->ball;
    if (soccer->trap_flick) {
        Vec2 goal = field_goal_mouth_centre(field, 0);
        soccer->trap_target = atan2(goal.y - self.y, goal.x - self.x) + soccer->trap_flick * M_PI / 4;
    }
    if (fabs(wrap(heading - soccer->trap_last_heading)) > WALL_TRAP_MOVED_RAD) {
        soccer->trap_last_heading = heading;
        soccer->trap_turn_t = now;
    }
    int aimed = wrap(soccer->trap_target - heading) * soccer->trap_sign <= WALL_TRAP_AIM_TOL_RAD;
    if (!(aimed || now - soccer->trap_turn_t > WALL_TRAP_JAM_S ||
          now - soccer->trap_t > WALL_TRAP_PIVOT_MAX_S)) {
        frame->motion =
            (Motion){-WALL_TRAP_W_RADPS * 0.5 * BOT_TRACK_CM, soccer->trap_sign * WALL_TRAP_W_RADPS};
        frame->info.target =
            (Vec2){self.x + cos(soccer->trap_target) * 20.0, self.y + sin(soccer->trap_target) * 20.0};
        return;
    }

    // done turning or jammed, decide what comes next
    frame->motion = (Motion){0, 0};
    if (aimed && plan->trap_nudge &&
        ball_carry_ok(soccer, frame->world, frame->self_meas, frame->heading_meas, now))
        trap_start_carry(soccer, field, now, self);
    else if (aimed && !soccer->trap_flick && soccer->trap_mid &&
             cos(heading) * (field_inner_x(field, 0) - self.x) > 0) {
        // now pointing down the wall at their end, push it straight along
        plan->kind = PLAN_WALL_PUSH;
        plan->push_dir = (Vec2){cos(heading), sin(heading)};
        plan->approach_heading = heading;
        plan->line_off = (Vec2){0, 0};
        soccer->phase_t = now;
        soccer->strike_ball_start = ball;
        soccer->in_contact = 1;
        soccer->contact_t = now;
        soccer->gear = 1;
    } else
        trap_follow_through(frame);
}

// press the ball into the wall, pivot it out and carry it on
void wall_strike(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    if (soccer->trap_stage == TRAP_STAGE_POKE) {
        trap_poke(frame);
        return;
    }
    if (soccer->trap_stage == TRAP_STAGE_PRESS) {
        if (trap_along_wall(&soccer->plan) ? trap_run_along(frame) : trap_press(frame))
            return;
    }
    if (soccer->trap_stage == TRAP_STAGE_CARRY)
        trap_carry(frame);
    else
        trap_pivot(frame);
}
