// line up behind the ball, hit it once and leave it

#include "skill_kick.h"
#include "ai_config.h"
#include "skills.h"
#include "skill_attack.h"
#include "soccer_sense.h"
#include "tpath.h"
#include "plan.h"
#include "plantmap.h"
#include <math.h>
#include <string.h>

// clean start for the kick skills
void kick_init(Kick *kick) {
    memset(kick, 0, sizeof *kick);
    kick->self_t = -1e9;
    kick->ball_t = -1e9;
}

// tried trusting every frame, the camera sometimes sees a second ball on our own robot
static int believe_ball(Kick *kick, Vec2 seen) {
    if (!kick->have_ball || dist(seen, kick->ball) <= 8.0) {
        kick->jump_frames = 0;
        return 1;
    }
    if (kick->now - kick->ball_t > 1.0 && dist(seen, kick->self_seen) > 16.0)
        return 1;
    kick->jump_frames = dist(seen, kick->jump_ball) < 4.0 ? kick->jump_frames + 1 : 1;
    kick->jump_ball = seen;
    return kick->jump_frames >= 10 && dist(seen, kick->self_seen) > 16.0;
}

// update our pose and the ball from the camera
void kick_sense(Kick *kick, const World *seen) {
    World world = *seen;
    sanitize_agent(&world.self, 1);
    sanitize_agent(&world.ball, 0);
    kick->now = world.now;
    kick->field = field_from_world(&world);
    swinger_update(&kick->swinger, world.now);

    if (world.self.valid) {
        // the marker is behind the axle, then predict past the command delay
        kick->heading_seen = atan2(world.self.heading.y, world.self.heading.x) + HEADING_BIAS_RAD;
        kick->self_seen = (Vec2){world.self.pos.x + BLOB_BEHIND_AXLE_CM * cos(kick->heading_seen),
                                 world.self.pos.y + BLOB_BEHIND_AXLE_CM * sin(kick->heading_seen)};
        pose_predict_pose(&kick->pose, world.now, kick->self_seen, kick->heading_seen, &kick->self,
                          &kick->heading, NULL);
        kick->self_t = world.now;
    }
    // keep the last sighting, the ball often hides under our own nose
    if (world.ball.valid && believe_ball(kick, world.ball.pos)) {
        kick->ball = world.ball.pos;
        kick->ball_t = world.now;
        kick->have_ball = 1;
    }
}

// stop before we would drive into a goal
Motion kick_goal_guard(const Kick *kick, Motion motion) {
    return attack_goal_guard(&kick->field, kick->self, kick->heading, kick->sent.v, motion);
}

// distance from a point to the nearest wall
static double wall_room(const Field *field, Vec2 p, int sides_only) {
    double room = fmin(p.y - field->min.y, field->max.y - p.y);
    if (!sides_only)
        room = fmin(room, fmin(p.x - field->min.x - field->depth, field->max.x - field->depth - p.x));
    return room;
}

// if the leading end would soon be past a wall, stop and turn toward the middle instead
Motion kick_wall_guard(const Kick *kick, Motion motion, double look_s, int sides_only) {
    if (fabs(motion.v) < 1.0)
        return motion;
    double direction = motion.v > 0 ? 1.0 : -1.0, reach = motion.v > 0 ? BOT_FRONT_TIP_CM : BOT_REAR_CM;
    double cos_h = cos(kick->heading), sin_h = sin(kick->heading),
           soon_reach = reach + fabs(motion.v) * look_s;
    Vec2 end = {kick->self.x + direction * reach * cos_h, kick->self.y + direction * reach * sin_h};
    Vec2 soon = {kick->self.x + direction * soon_reach * cos_h,
                 kick->self.y + direction * soon_reach * sin_h};
    double room = wall_room(&kick->field, soon, sides_only);
    if (room > 1.0 || room >= wall_room(&kick->field, end, sides_only))
        return motion;
    Vec2 middle = {0.5 * (kick->field.min.x + kick->field.max.x), kick->field.mid_y};
    double to_middle = wrap(atan2(middle.y - kick->self.y, middle.x - kick->self.x) - kick->heading);
    return (Motion){0, to_middle > 0 ? 1.5 : -1.5};
}

// remember what we sent so the pose can be predicted
void kick_sent(Kick *kick, Motion motion) {
    kick->sent = motion;
    pose_observe(&kick->pose, kick->now, motion, kick->self_seen, kick->heading_seen);
}

// middle of the back of their goal
static Vec2 their_goal(const Field *field) {
    return (Vec2){field->own_at_low_x ? field->max.x : field->min.x, field->mid_y};
}

// does a run up along this direction fit on the field
static int try_line(Kick *kick, double angle, double standoff, double margin) {
    Vec2 dir = {cos(angle), sin(angle)};
    Vec2 start = {kick->ball.x - dir.x * standoff, kick->ball.y - dir.y * standoff};
    if (!field_robot_ok(&kick->field, start, margin))
        return 0;
    // turning on the spot near a goal would swing a corner into it
    const Field *field = &kick->field;
    if (fabs(start.y - field->mid_y) < field->goal_half_width + 19.0 &&
        !field_robot_ok(field, (Vec2){start.x, field->mid_y}, 20.0))
        return 0;
    kick->shot_dir = dir;
    kick->stage_point = start;
    return 1;
}

// how far the ball leaves off our line for a run up this many degrees from straight at the goal
static double deflection_deg(double angle_deg) {
    return PENALTY_DEFLECT_DEG * fmin(1.0, fabs(angle_deg) / PENALTY_DEFLECT_FULL_DEG);
}

// run up at a different angle so that the deflected ball goes at the goal, only for shots that are clearly angled
static double allow_for_deflection(const Kick *kick, double goal_angle) {
    double axis = their_goal(&kick->field).x > kick->ball.x ? 0.0 : M_PI;
    double want = wrap(goal_angle - axis) * 180.0 / M_PI;
    double weight = clamp((fabs(want) - 8.0) / 6.0, 0.0, 1.0);
    if (PENALTY_DEFLECT_DEG <= 0 || weight <= 0)
        return goal_angle;
    double run_up = want + 15.0;
    if (want < 0) {
        // find the angle that ends up at want, it lies between want and straight
        double low = want, high = 0.0;
        for (int i = 0; i < 40; i++) {
            run_up = 0.5 * (low + high);
            if (run_up - deflection_deg(run_up) < want)
                low = run_up;
            else
                high = run_up;
        }
    }
    return wrap(axis + (want + weight * (run_up - want)) * M_PI / 180.0);
}

// goal first with the longest run up, then closer to the wall, otherwise turn the line until it fits
static void pick_line(Kick *kick) {
    static const double aim_frac[5] = {0.0, -0.2, 0.2, -0.4, 0.4};
    static const double standoff[5] = {PENALTY_RUNUP_CM, 34.0, 28.0, 22.0, 19.0};
    static const double margin[2] = {TPATH_WALL_CM, 11.0};
    static const double turn_deg[5] = {20.0, 40.0, 65.0, 90.0, 130.0};
    Vec2 goal = their_goal(&kick->field);
    Vec2 mouth = {field_inner_x(&kick->field, 0), goal.y};
    for (int m = 0; m < 2; m++)
        for (int s = 0; s < 5; s++)
            for (int a = 0; a < 5; a++) {
                double y = mouth.y + aim_frac[a] * 0.5 * GOAL_SCORE_WIDTH_CM;
                if (try_line(kick, allow_for_deflection(kick, atan2(y - kick->ball.y, mouth.x - kick->ball.x)), standoff[s], margin[m]))
                    return;
            }
    double straight = atan2(goal.y - kick->ball.y, goal.x - kick->ball.x);
    for (int i = 0; i < 5; i++)
        for (int side = -1; side <= 1; side += 2)
            if (try_line(kick, straight + side * turn_deg[i] * M_PI / 180.0, 24.0, TPATH_WALL_CM - 1.5))
                return;

    // ball jammed somewhere awkward, come at it from the middle of the field
    Vec2 middle = {0.5 * (kick->field.min.x + kick->field.max.x), kick->field.mid_y};
    double angle = atan2(kick->ball.y - middle.y, kick->ball.x - middle.x);
    kick->shot_dir = (Vec2){cos(angle), sin(angle)};
    kick->stage_point = (Vec2){
        clamp(kick->ball.x - kick->shot_dir.x * 24.0, kick->field.min.x + kick->field.depth + 12.0,
              kick->field.max.x - kick->field.depth - 12.0),
        clamp(kick->ball.y - kick->shot_dir.y * 24.0, kick->field.min.y + 12.0, kick->field.max.y - 12.0)};
}

// pick the shot line and where to start the run up
void kick_plan(Kick *kick) {
    pick_line(kick);
    // correct for the swinger sending the ball off our nose
    kick->aim_heading = atan2(kick->shot_dir.y, kick->shot_dir.x) - PENALTY_HIT_OFFSET_DEG * M_PI / 180.0;
    kick->ball_at_plan = kick->ball;
    kick->aligned_frames = 0;
    kick->touched = 0;
    kick->kicked = 0;
}

// forget any earlier touch before a run up
void kick_start_strike(Kick *kick) {
    kick->ball_at_plan = kick->ball;
    kick->touched = 0;
    kick->kicked = 0;
}

// has the ball left where we planned for it
int kick_ball_moved(const Kick *kick) { return dist(kick->ball, kick->ball_at_plan) > 5.0; }

// told to move but neither moving nor turning for a while
int kick_stalled(Kick *kick) {
    int driving = fabs(kick->sent.v) > 5.0 || fabs(kick->sent.w) > 0.3;
    if (!driving || dist(kick->self_seen, kick->stall_ref) > 1.5 ||
        fabs(wrap(kick->heading_seen - kick->stall_heading)) > 0.1) {
        kick->stall_ref = kick->self_seen;
        kick->stall_heading = kick->heading_seen;
        kick->stall_t = kick->now;
        return 0;
    }
    return kick->now - kick->stall_t > 1.5;
}

// did it go in
int kick_ball_in_their_goal(const Kick *kick) {
    const Field *field = &kick->field;
    Vec2 goal = their_goal(field);
    double past_line = fabs(goal.x - kick->ball.x) - field->depth;
    return kick->have_ball && past_line < -1.0 && fabs(kick->ball.y - field->mid_y) < field->goal_half_width;
}

// ball position relative to a pose, ahead of the axle and to the side
static void ball_from(const Kick *kick, Vec2 self, double heading, double *ahead, double *side) {
    double dx = kick->ball.x - self.x, dy = kick->ball.y - self.y;
    *ahead = dx * cos(heading) + dy * sin(heading);
    *side = -dx * sin(heading) + dy * cos(heading);
}

// how far we sit beside the shot line, positive to the left of it
static double off_line(const Kick *kick) {
    return -(kick->self.x - kick->ball.x) * kick->shot_dir.y +
           (kick->self.y - kick->ball.y) * kick->shot_dir.x;
}

int kick_in_goal_end(const Kick *kick, double margin);

// drive to the spot, going round the ball, then let align turn us
static SkillStatus stage_plainly(Kick *kick, Motion *out) {
    if (dist(kick->self, kick->stage_point) < 6.0 && fabs(off_line(kick)) < PENALTY_LAT_CM - 1.0) {
        *out = (Motion){0, 0};
        return SKILL_DONE;
    }
    // a short run up puts the spot closer than we would normally pass the ball
    double keep = fmin(BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0, dist(kick->stage_point, kick->ball) - 1.0);
    PlanCircle ball = {kick->ball, keep};
    Vec2 waypoints[PLAN_MAX_WP];
    double length;
    int n = plan_path(&kick->field, kick->self, kick->stage_point, &ball, 1, 10.5, waypoints, PLAN_MAX_WP,
                      &length);
    Vec2 next = n > 0 ? waypoints[0] : kick->stage_point;
    int arrived;
    *out = steer_to_point(kick->self, kick->heading, next, &kick->gear, 0, PENALTY_STAGE_V, n > 1 ? 3.0 : 2.0,
                          &arrived);
    return SKILL_RUNNING;
}

// drive arcs to the start of the run up, facing the shot, without touching the ball
SkillStatus kick_stage(Kick *kick, Motion *out) {
    // too near a goal to turn, drive straight out until there is clearly room, or we flip every frame
    const Field *field = &kick->field;
    int in_mouth = fabs(kick->self.y - field->mid_y) < field->goal_half_width + 19.0;
    if (in_mouth && kick_in_goal_end(kick, 14.0))
        kick->backing_out = 1;
    else if (!in_mouth || !kick_in_goal_end(kick, 22.0))
        kick->backing_out = 0;
    if (kick->backing_out) {
        double away = kick->self.x < 0.5 * (field->min.x + field->max.x) ? 1.0 : -1.0;
        *out = (Motion){cos(kick->heading) * away >= 0 ? 22.0 : -22.0, 0};
        return SKILL_RUNNING;
    }
    // the arcs already failed once for this shot, take the plain way there
    if (kick->stage_fails > 0)
        return stage_plainly(kick, out);
    double line_angle = atan2(kick->shot_dir.y, kick->shot_dir.x);
    double heading_off = fabs(wrap(line_angle - kick->heading));
    if (dist(kick->self, kick->stage_point) < TPATH_GOAL_CM + 1.0 &&
        fabs(off_line(kick)) < TPATH_ENTRY_LAT_CM && heading_off < TPATH_ENTRY_HEAD_RAD) {
        *out = (Motion){0, 0};
        return SKILL_DONE;
    }

    int hold = (kick->arc_gear && kick->now - kick->arc_gear_t < TPATH_GEAR_HOLD_S) ? kick->arc_gear : 0;
    TpathIn path_in = {kick->field, kick->ball,          kick->shot_dir, 0,
                       {0, 0},      TPATH_STRAIGHT_ARCS, TPATH_GOAL_RAD, hold};
    TpathOut path;
    if (tpath_plan(&path_in, kick->self, kick->heading, kick->stage_point, line_angle, kick->sent, &path)) {
        *out = path.first;
        int gear = out->v > 0 ? 1 : -1;
        if (gear != kick->arc_gear || kick->now - kick->arc_gear_t > 2.0) {
            kick->arc_gear = gear;
            kick->arc_gear_t = kick->now;
        }
        return SKILL_RUNNING;
    }
    // no arc path, go straight there and let align sort out the heading
    int gear = 1, arrived;
    *out = steer_to_point(kick->self, kick->heading, kick->stage_point, &gear, 0, 25.0, 4.0, &arrived);
    return arrived ? SKILL_DONE : SKILL_RUNNING;
}

// turn on the spot to the aim heading
SkillStatus kick_align(Kick *kick, Motion *out) {
    double err = wrap(kick->aim_heading - kick->heading);
    double rate = clamp(CTRL_K_HEAD * fabs(err), PENALTY_SPIN_MIN, 2.0);
    *out = (Motion){0, fabs(err) <= PENALTY_ALIGN_TOL_RAD ? 0.0 : (err > 0 ? rate : -rate)};
    kick->aligned_frames = fabs(err) <= PENALTY_ALIGN_TOL_RAD ? kick->aligned_frames + 1 : 0;
    if (fabs(off_line(kick)) > PENALTY_LAT_CM && fabs(err) < 0.2)
        return SKILL_FAILED;
    return kick->aligned_frames >= PENALTY_ALIGN_FRAMES ? SKILL_DONE : SKILL_RUNNING;
}

// run into it, swing, and stop well before it would count as dragging
SkillStatus kick_strike(Kick *kick, double t_in_state, Motion *out) {
    double ahead, side;
    ball_from(kick, kick->self_seen, kick->heading_seen, &ahead, &side);
    int at_nose = ahead < BOT_FRONT_TIP_CM + BALL_RADIUS_CM - 0.5 && fabs(side) < 8.0;
    if (!kick->touched && (at_nose || (ahead < 24.0 && dist(kick->ball, kick->ball_at_plan) > 4.0))) {
        kick->touched = 1;
        kick->touch_t = kick->now;
    }
    if (!kick->kicked && kick->swinger.stage == 0 && ahead > 4.0 &&
        ahead <= SWING_REACH_CM + PENALTY_KICK_LEAD_CM && fabs(side) < 4.5) {
        swinger_fire(&kick->swinger, kick->now, SWING_POWER);
        kick->kicked = 1;
        kick->kick_t = kick->now;
    }

    int done = (kick->kicked && kick->now - kick->kick_t > PENALTY_AFTER_KICK_S) ||
               (kick->touched && kick->now - kick->touch_t > PENALTY_TOUCH_MAX_S) ||
               dist(kick->ball, kick->ball_at_plan) > 25.0 || t_in_state > PENALTY_STRIKE_MAX_S;
    if (done) {
        *out = (Motion){0, 0};
        return SKILL_DONE;
    }

    // hold the aim heading, easing back onto the line while still far from the ball
    double want = kick->aim_heading;
    if (ahead > 24.0)
        want -= clamp(0.03 * off_line(kick), -0.1, 0.1);
    // we pull to the right at speed, so lean against it and keep correcting until the swing
    double turn = PENALTY_PULL_W;
    if (!kick->kicked)
        turn += clamp(1.5 * wrap(want - kick->heading), -0.25, 0.25);
    Motion motion = {PENALTY_STRIKE_V, turn};
    *out = motion;
    return SKILL_RUNNING;
}

// drive straight at the ball, done once it is where the swinger can reach it
SkillStatus kick_chase(Kick *kick, Motion *out) {
    double ahead, side;
    ball_from(kick, kick->self_seen, kick->heading_seen, &ahead, &side);
    double range = dist(kick->self_seen, kick->ball);
    int reachable = ahead > 4.0 && ahead <= SWING_REACH_CM + PENALTY_KICK_LEAD_CM && fabs(side) < 6.0;
    double err = wrap(atan2(kick->ball.y - kick->self.y, kick->ball.x - kick->self.x) - kick->heading);
    if (fabs(err) > 0.7)
        *out = (Motion){0, clamp(CHASE_SPIN_GAIN * err, -CHASE_SPIN_MAX, CHASE_SPIN_MAX)};
    else {
        // slow for the last bit so the ball ends up centred
        double v = range < 35.0 || fabs(err) > 0.3 ? CHASE_NEAR_V : CHASE_V;
        *out = (Motion){v, PENALTY_PULL_W + clamp(CHASE_TURN_GAIN * err, -CHASE_TURN_MAX, CHASE_TURN_MAX)};
    }
    if (reachable && kick->swinger.stage == 0)
        return SKILL_DONE;
    // close but off to one side, turning would only push it round
    int beside = range < 18.0 && (fabs(side) >= 8.0 || ahead <= 4.0);
    return beside ? SKILL_FAILED : SKILL_RUNNING;
}

// swing and keep going just long enough for it to land
SkillStatus kick_swing(Kick *kick, double t_in_state, Motion *out) {
    if (!kick->kicked && kick->swinger.stage == 0) {
        swinger_fire(&kick->swinger, kick->now, SWING_POWER);
        kick->kicked = 1;
    }
    if (t_in_state > PENALTY_AFTER_KICK_S) {
        *out = (Motion){0, 0};
        return SKILL_DONE;
    }
    *out = (Motion){CHASE_NEAR_V, PENALTY_PULL_W};
    return SKILL_RUNNING;
}

// spins need far more power than the motion file says, so ask it for more to get the rate we want
Motion kick_spin_correct(Motion motion) {
    if (fabs(motion.v) >= 1.0 || fabs(motion.w) < 0.05 || pm_cal()->spin_gain <= 0)
        return motion;
    double power = SPIN_START_POWER + fabs(motion.w) / SPIN_RATE_PER_POWER;
    double ask = (power - pm_cal()->spin_db) * pm_cal()->spin_gain;
    return (Motion){0, motion.w > 0 ? ask : -ask};
}

// drive away for a moment
SkillStatus kick_back_off(Kick *kick, double t_in_state, Motion *out) {
    // drive the other way if there is a wall behind
    Vec2 tail = {kick->self.x - cos(kick->heading) * (BOT_REAR_CM + 6.0),
                 kick->self.y - sin(kick->heading) * (BOT_REAR_CM + 6.0)};
    *out = (Motion){field_wall_dist(&kick->field, tail) > 0.0 ? -22.0 : 18.0, 0};
    return t_in_state > PENALTY_BACK_OFF_S ? SKILL_DONE : SKILL_RUNNING;
}

// close to a goal, side walls do not count
int kick_in_goal_end(const Kick *kick, double margin) {
    const Field *field = &kick->field;
    if (fabs(kick->self.y - field->mid_y) > field->goal_half_width + 19.0)
        return 0;
    return kick->self.x < field->min.x + field->depth + margin ||
           kick->self.x > field->max.x - field->depth - margin;
}

// steer back out of a goal area
SkillStatus kick_leave_goal(Kick *kick, Motion *out) {
    const Field *field = &kick->field;
    Vec2 target = {
        clamp(kick->self.x, field->min.x + field->depth + 16.0, field->max.x - field->depth - 16.0),
        clamp(kick->self.y, field->min.y + 16.0, field->max.y - 16.0)};
    int gear = 1, arrived;
    *out = steer_to_point(kick->self, kick->heading, target, &gear, 0, 25.0, 3.0, &arrived);
    out->w = clamp(out->w, -2.0, 2.0);
    return kick_in_goal_end(kick, 10.0) ? SKILL_RUNNING : SKILL_DONE;
}
