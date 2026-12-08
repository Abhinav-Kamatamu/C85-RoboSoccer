// line up behind the ball, hit it once and leave it

#include "skill_kick.h"
#include "ai_config.h"
#include "skills.h"
#include "skill_attack.h"
#include "soccer_sense.h"
#include "tpath.h"
#include <math.h>
#include <string.h>

void kick_init(Kick *kick) {
    memset(kick, 0, sizeof *kick);
    kick->self_t = -1e9;
    kick->ball_t = -1e9;
}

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
    if (world.ball.valid) {
        kick->ball = world.ball.pos;
        kick->ball_t = world.now;
        kick->have_ball = 1;
    }
}

Motion kick_goal_guard(const Kick *kick, Motion motion) {
    return attack_goal_guard(&kick->field, kick->self, kick->heading, kick->sent.v, motion);
}

void kick_sent(Kick *kick, Motion motion) {
    kick->sent = motion;
    pose_observe(&kick->pose, kick->now, motion, kick->self_seen, kick->heading_seen);
}

static Vec2 their_goal(const Field *field) {
    return (Vec2){field->own_at_low_x ? field->max.x : field->min.x, field->mid_y};
}

// does a run up along this direction fit on the field
static int try_line(Kick *kick, double angle, double standoff, double margin) {
    Vec2 dir = {cos(angle), sin(angle)};
    Vec2 start = {kick->ball.x - dir.x * standoff, kick->ball.y - dir.y * standoff};
    if (!field_robot_ok(&kick->field, start, margin))
        return 0;
    kick->shot_dir = dir;
    kick->stage_point = start;
    return 1;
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
                if (try_line(kick, atan2(y - kick->ball.y, mouth.x - kick->ball.x), standoff[s], margin[m]))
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

void kick_plan(Kick *kick) {
    pick_line(kick);
    // the swinger sends the ball a few degrees off our nose
    kick->aim_heading = atan2(kick->shot_dir.y, kick->shot_dir.x) - HIT_OFFSET_DEG * M_PI / 180.0;
    kick->ball_at_plan = kick->ball;
    kick->aligned_frames = 0;
    kick->touched = 0;
    kick->kicked = 0;
}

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

// drive arcs to the start of the run up, facing the shot, without touching the ball
SkillStatus kick_stage(Kick *kick, Motion *out) {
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

SkillStatus kick_align(Kick *kick, Motion *out) {
    double err = wrap(kick->aim_heading - kick->heading);
    *out = pivot(err, PENALTY_ALIGN_TOL_RAD);
    kick->aligned_frames = fabs(err) <= PENALTY_ALIGN_TOL_RAD ? kick->aligned_frames + 1 : 0;
    if (fabs(off_line(kick)) > PENALTY_LAT_CM && fabs(err) < 0.2)
        return SKILL_FAILED;
    return kick->aligned_frames >= PENALTY_ALIGN_FRAMES ? SKILL_DONE : SKILL_RUNNING;
}

// run into it, swing, and stop well before it would count as dragging
SkillStatus kick_strike(Kick *kick, double t_in_state, Motion *out) {
    double ahead, side;
    ball_from(kick, kick->self_seen, kick->heading_seen, &ahead, &side);
    if (!kick->touched && (dist(kick->ball, kick->ball_at_plan) > 2.5 ||
                           (ahead < BOT_FRONT_TIP_CM + BALL_RADIUS_CM - 0.5 && fabs(side) < 8.0))) {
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
    if (ahead > 20.0)
        want -= clamp(0.03 * off_line(kick), -0.2, 0.2);
    Motion motion = {PENALTY_STRIKE_V, clamp(3.0 * wrap(want - kick->heading), -1.2, 1.2)};
    *out = motion;
    return SKILL_RUNNING;
}

SkillStatus kick_back_off(Kick *kick, double t_in_state, Motion *out) {
    // drive the other way if there is a wall behind
    Vec2 tail = {kick->self.x - cos(kick->heading) * (BOT_REAR_CM + 6.0),
                 kick->self.y - sin(kick->heading) * (BOT_REAR_CM + 6.0)};
    *out = (Motion){field_wall_dist(&kick->field, tail) > 0.0 ? -22.0 : 18.0, 0};
    return t_in_state > PENALTY_BACK_OFF_S ? SKILL_DONE : SKILL_RUNNING;
}

SkillStatus kick_leave_goal(Kick *kick, Motion *out) {
    const Field *field = &kick->field;
    Vec2 target = {
        clamp(kick->self.x, field->min.x + field->depth + 16.0, field->max.x - field->depth - 16.0),
        clamp(kick->self.y, field->min.y + 16.0, field->max.y - 16.0)};
    int gear = 1, arrived;
    *out = steer_to_point(kick->self, kick->heading, target, &gear, 0, 25.0, 3.0, &arrived);
    return field_robot_ok(field, kick->self, 10.0) ? SKILL_DONE : SKILL_RUNNING;
}
