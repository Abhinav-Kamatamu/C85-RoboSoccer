// planned shot, one function per phase

#include "skill_shot.h"
#include "skills.h"
#include "skill_wall.h"
#include "tpath.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>
#include <string.h>

// points along a smooth curve between two poses, 0 if any of them would hit something
static int curve_samples(const PlanIn *plan_in, Vec2 from, Vec2 from_tangent, Vec2 to, Vec2 to_tangent,
                         double tangent_len, Vec2 *samples) {
    double ball_clear = BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0, opp_clear = OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0;
    for (int q = 1; q <= CTRL_CURVE_SAMPLES; q++) {
        // hermite spline
        double t = (double)q / CTRL_CURVE_SAMPLES, t2 = t * t, t3 = t2 * t;
        double h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
        Vec2 at = {h00 * from.x + h10 * tangent_len * from_tangent.x + h01 * to.x +
                       h11 * tangent_len * to_tangent.x,
                   h00 * from.y + h10 * tangent_len * from_tangent.y + h01 * to.y +
                       h11 * tangent_len * to_tangent.y};
        if (hypot(at.x - plan_in->ball_pos.x, at.y - plan_in->ball_pos.y) < ball_clear ||
            !field_robot_ok(&plan_in->field, at, 9.0) ||
            (plan_in->opp_valid && hypot(at.x - plan_in->opp_pos.x, at.y - plan_in->opp_pos.y) < opp_clear))
            return 0;
        samples[q - 1] = at;
    }
    return 1;
}

// latest waypoint far enough back that we can still turn onto the shot line
static int find_curve_start(const Soccer *soccer, Vec2 strike, Vec2 shot_dir) {
    for (int j = soccer->n_path - 1; j >= 0; j--) {
        Vec2 from = soccer->path[j];
        double leg = hypot(strike.x - from.x, strike.y - from.y);
        if (leg < 1e-6)
            continue;
        double turn = acos(
            clamp(((strike.x - from.x) * shot_dir.x + (strike.y - from.y) * shot_dir.y) / leg, -1.0, 1.0));
        if (leg > fmax(15.0, CTRL_CURVE_R_CM * turn) && turn < CTRL_CURVE_MAX_TURN_RAD)
            return j;
    }
    return soccer->n_path - 1;
}

// bend the last leg so we arrive already pointing along the shot
static void curve_forward(Soccer *soccer, const PlanIn *plan_in, int curve_start, Vec2 strike, Vec2 shot_dir,
                          Vec2 leg_dir, double leg_len) {
    Vec2 from = soccer->path[curve_start], start_tangent = leg_dir;
    double heading_len = hypot(plan_in->self_heading.x, plan_in->self_heading.y);
    if (curve_start < soccer->n_path - 1 && curve_start > 0) {
        Vec2 next = {soccer->path[curve_start + 1].x - from.x, soccer->path[curve_start + 1].y - from.y};
        double next_len = hypot(next.x, next.y);
        if (next_len > 1e-6)
            start_tangent = (Vec2){next.x / next_len, next.y / next_len};
    }
    // starting from where we are, leave along our current heading if it is close
    if (curve_start == 0 && heading_len > 0.5) {
        Vec2 heading = {plan_in->self_heading.x / heading_len, plan_in->self_heading.y / heading_len};
        if (heading.x * leg_dir.x + heading.y * leg_dir.y > cos(1.75))
            start_tangent = heading;
    }
    Vec2 samples[CTRL_CURVE_SAMPLES];
    if (curve_samples(plan_in, from, start_tangent, strike, shot_dir,
                      fmin(CTRL_CURVE_TANGENT_K * leg_len, CTRL_CURVE_TMAX_CM), samples)) {
        soccer->n_path = curve_start + 1;
        for (int q = 0; q < CTRL_CURVE_SAMPLES - 1; q++)
            soccer->path[soccer->n_path++] = samples[q];
    }
}

// the shot points back the way we came, so drive this leg in reverse and end up facing it
static void curve_reverse(Soccer *soccer, const PlanIn *plan_in, Vec2 from, Vec2 strike, Vec2 shot_dir,
                          Vec2 leg_dir, double leg_len) {
    Vec2 start_tangent = leg_dir, end_tangent = {-shot_dir.x, -shot_dir.y};
    double heading_len = hypot(plan_in->self_heading.x, plan_in->self_heading.y);
    if (soccer->n_path == 1 && heading_len > 0.5) {
        Vec2 rear = {-plan_in->self_heading.x / heading_len, -plan_in->self_heading.y / heading_len};
        if (rear.x * leg_dir.x + rear.y * leg_dir.y > cos(1.75))
            start_tangent = rear;
    }
    Vec2 samples[CTRL_CURVE_SAMPLES];
    if (curve_samples(plan_in, from, start_tangent, strike, end_tangent, CTRL_CURVE_TANGENT_K * leg_len,
                      samples)) {
        soccer->reverse_in_from = soccer->n_path - 1;
        for (int q = 0; q < CTRL_CURVE_SAMPLES - 1; q++)
            soccer->path[soccer->n_path++] = samples[q];
        soccer->reverse_in = 1;
    }
}

// turn the plan waypoints into a smooth path, only for shots where that helps
static void build_curve(Soccer *soccer, const PlanIn *plan_in, const Plan *plan) {
    soccer->n_path = 0;
    soccer->path_seg = 0;
    soccer->curve_ok = 0;
    soccer->reverse_in = 0;
    soccer->reverse_in_from = 0;

    int opp_far = !plan_in->opp_valid || hypot(plan_in->opp_pos.x - plan_in->ball_pos.x,
                                               plan_in->opp_pos.y - plan_in->ball_pos.y) > CTRL_CURVE_OPP_CM;
    int trap_curve = plan->kind == PLAN_WALL_TRAP && WALL_TRAP_CURVE;
    if (plan->reverse || plan->nwp < 1 || !((plan->kind == PLAN_DIRECT && opp_far) || trap_curve))
        return;

    soccer->path[soccer->n_path++] = plan_in->self_pos;
    for (int i = 0; i < plan->nwp - 1; i++)
        soccer->path[soccer->n_path++] = plan->wp[i];
    Vec2 strike = plan->wp[plan->nwp - 1],
         shot_dir =
             trap_curve ? (Vec2){cos(plan->approach_heading), sin(plan->approach_heading)} : plan->push_dir;

    int curve_start = find_curve_start(soccer, strike, shot_dir);
    Vec2 from = soccer->path[curve_start];
    double leg_len = hypot(strike.x - from.x, strike.y - from.y);
    Vec2 leg_dir = {leg_len > 1e-9 ? (strike.x - from.x) / leg_len : 1.0,
                    leg_len > 1e-9 ? (strike.y - from.y) / leg_len : 0.0};
    double turn = acos(clamp(leg_dir.x * shot_dir.x + leg_dir.y * shot_dir.y, -1.0, 1.0));
    if (leg_len > 15.0 && turn < CTRL_CURVE_MAX_TURN_RAD)
        curve_forward(soccer, plan_in, curve_start, strike, shot_dir, leg_dir, leg_len);
    else if (!trap_curve && leg_len > 15.0 && (M_PI - turn) < 1.2)
        curve_reverse(soccer, plan_in, from, strike, shot_dir, leg_dir, leg_len);

    soccer->path[soccer->n_path++] = strike;
    soccer->curve_ok = 1;
    soccer->path_ext = 0;
    // run the path on past the strike spot so we do not slow down before the ball
    if (CTRL_CURVE_EXT_CM > 0 && !soccer->reverse_in && soccer->n_path < PLAN_MAX_WP + 12) {
        soccer->path[soccer->n_path++] =
            (Vec2){strike.x + shot_dir.x * CTRL_CURVE_EXT_CM, strike.y + shot_dir.y * CTRL_CURVE_EXT_CM};
        soccer->path_ext = CTRL_CURVE_EXT_CM;
    }
}

// a new plan that is nearly the old one, so we should not restart the approach
static int nearly_same_plan(const Soccer *soccer, const Plan *plan) {
    if (plan->kind != soccer->plan.kind || plan->reverse != soccer->plan.reverse ||
        plan->kind == PLAN_WALL_TRAP)
        return 0;
    double change = wrap(atan2(plan->push_dir.y, plan->push_dir.x) -
                         atan2(soccer->plan.push_dir.y, soccer->plan.push_dir.x));
    return fabs(change) < SOFTPLAN_ANGLE_RAD &&
           dist(plan->strike_pos, soccer->plan.strike_pos) < SOFTPLAN_DIST_CM;
}

// take a new plan and build a smooth approach curve
void new_plan(Soccer *soccer, const PlanIn *plan_in, Plan plan, int ok, double now) {
    int soft = soccer->have_plan && ok && nearly_same_plan(soccer, &plan);
    int kept_phase = soccer->phase, kept_gear = soccer->gear, kept_wp = soccer->wp_index,
        kept_align = soccer->align_ok, kept_contact = soccer->in_contact;
    double kept_phase_t = soccer->phase_t;

    soccer->plan_opp = plan_in->opp_pos;
    soccer->plan_opp_valid = plan_in->opp_valid;
    soccer->have_plan = ok;
    soccer->plan = plan;
    soccer->plan_ball = plan_in->ball_pos;
    soccer->plan_cost = plan.cost;
    soccer->plan_t = now;
    soccer->wp_index = 0;
    soccer->gear = 1;
    soccer->phase = PHASE_TRANSIT;
    soccer->phase_t = now;
    soccer->align_ok = 0;
    soccer->in_contact = 0;
    soccer->trap_stage = TRAP_STAGE_PRESS;
    soccer->trap_fix = 0;
    if (dist(plan_in->ball_pos, soccer->trap_try_ball) > WALL_TRAP_RETRY_RESET_CM) {
        soccer->trap_tries = 0;
        soccer->trap_try_ball = plan_in->ball_pos;
    }
    if (soft) {
        soccer->phase = kept_phase;
        soccer->phase_t = kept_phase_t;
        soccer->gear = kept_gear;
        soccer->wp_index = kept_wp < plan.nwp ? kept_wp : (plan.nwp > 0 ? plan.nwp - 1 : 0);
        soccer->align_ok = kept_align;
        soccer->in_contact = kept_contact;
    }
    if (ok)
        build_curve(soccer, plan_in, &plan);
    else {
        soccer->n_path = 0;
        soccer->path_seg = 0;
        soccer->curve_ok = 0;
        soccer->reverse_in = 0;
        soccer->reverse_in_from = 0;
    }
}

static void begin_strike(SoccerFrame *frame, int gear) {
    Soccer *soccer = frame->soccer;
    soccer->phase = PHASE_STRIKE;
    soccer->phase_t = frame->now;
    soccer->strike_ball_start = frame->ball;
    soccer->in_contact = 0;
    soccer->gear = gear;
}

static void begin_align(SoccerFrame *frame) {
    frame->soccer->phase = PHASE_ALIGN;
    frame->soccer->phase_t = frame->now;
    frame->soccer->align_ok = 0;
}

static void begin_follow(SoccerFrame *frame) {
    frame->soccer->phase = PHASE_FOLLOW;
    frame->soccer->phase_t = frame->now;
}

// the wall ball is already in our funnel, skip the approach
static int stage_grab_wall_ball(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Plan *plan = &soccer->plan;
    if (!(plan->kind == PLAN_WALL_TRAP && frame->world->ball.valid &&
          ball_near_funnel(frame->world->ball.pos, frame->self_meas, frame->heading_meas,
                           WALL_TRAP_CARRY_START_CM, WALL_TRAP_CARRY_START_CM)))
        return 0;
    trap_start_strike(soccer, frame->now, frame->ball);
    soccer->trap_near_t = frame->now;
    if (plan->trap_nudge || trap_along_wall(plan))
        trap_start_carry(soccer, &frame->field, frame->now, frame->self);
    frame->motion = (Motion){0, 0};
    return 1;
}

// forward shots drive arcs to a point behind the ball so there is no turning on the spot
static int stage_with_arcs(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    const Plan *plan = &soccer->plan;
    double now = frame->now, heading = frame->heading;
    Vec2 self = frame->self, ball = frame->ball;
    if (!((plan->kind == PLAN_DIRECT || plan->kind == PLAN_BANK) && !plan->reverse))
        return 0;

    // start the strike from closer if the usual spot does not fit
    Vec2 dir = plan->push_dir;
    double gate_cm = TPATH_GATE_CM;
    while (gate_cm > TPATH_GATE_MIN_CM &&
           !field_robot_ok(&frame->field, (Vec2){ball.x - dir.x * gate_cm, ball.y - dir.y * gate_cm},
                           TPATH_WALL_CM + 1.0))
        gate_cm -= 2.0;
    Vec2 ready = {ball.x - dir.x * gate_cm, ball.y - dir.y * gate_cm};
    double ready_heading = atan2(dir.y, dir.x), head_off = fabs(wrap(ready_heading - heading));
    double along = (self.x - ball.x) * dir.x + (self.y - ball.y) * dir.y,
           lat = fabs(-(self.x - ball.x) * dir.y + (self.y - ball.y) * dir.x);

    int at_ready = dist(self, ready) < TPATH_GOAL_CM + 1.0 && lat < TPATH_ENTRY_LAT_CM &&
                   head_off < fmin(TPATH_GOAL_RAD + 0.05, TPATH_ENTRY_HEAD_RAD);
    int on_line =
        along < -9.0 && along > -gate_cm - 6.0 && lat < TPATH_ENTRY_LAT_CM && head_off < TPATH_ENTRY_HEAD_RAD;
    if (at_ready || on_line) {
        begin_strike(frame, 1);
        frame->motion = (Motion){TPATH_V_SLOW, clamp(2.2 * wrap(ready_heading - heading), -2.0, 2.0)};
        return 1;
    }

    // keep the same direction for a moment so we do not flip back and forth
    int hold = (soccer->arc_gear && now - soccer->arc_gear_t < TPATH_GEAR_HOLD_S) ? soccer->arc_gear : 0;
    TpathIn tp_in = {frame->field,
                     ball,
                     dir,
                     world->opp.valid,
                     world->opp.pos,
                     TPATH_STRAIGHT_ARCS,
                     fmin(TPATH_GOAL_RAD, 0.8 * TPATH_ENTRY_HEAD_RAD),
                     hold};
    TpathOut tp_out;
    if (!tpath_plan(&tp_in, self, heading, ready, ready_heading, soccer->last_motion, &tp_out))
        return 0;
    frame->motion = tp_out.first;
    int gear_now = frame->motion.v > 0 ? 1 : -1;
    if (gear_now != soccer->arc_gear || now - soccer->arc_gear_t > 2.0) {
        soccer->arc_gear = gear_now;
        soccer->arc_gear_t = now;
    }
    frame->tpath_driving = 1;
    frame->info.target = tp_out.n > 3 ? tp_out.pts[3] : ready;
    return 1;
}

// follow the smooth path, then strike or line up depending on how we arrived
static void stage_follow_curve(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Plan *plan = &soccer->plan;
    double heading = frame->heading;
    Vec2 self = frame->self, ball = frame->ball;
    double rem = 0;
    double look_ahead = clamp(CTRL_CURVE_LOOK_MIN_CM + 0.4 * fabs(soccer->last_motion.v),
                              CTRL_CURVE_LOOK_MIN_CM, CTRL_CURVE_LOOK_MAX_CM);
    Vec2 carrot = path_carrot(soccer, self, look_ahead, &rem);
    frame->info.target = carrot;
    soccer->path_rem = rem;
    if (!(rem - soccer->path_ext < CTRL_CURVE_ARRIVE_CM)) {
        frame->motion = steer_curve_gear(soccer, self, heading, carrot, CTRL_V_CURVE, CTRL_CURVE_PIVOT_RAD);
        return;
    }
    if (plan->kind == PLAN_WALL_TRAP) {
        if (trap_commit_ok(plan, self, heading, ball)) {
            trap_start_strike(soccer, frame->now, ball);
            frame->motion = steer_curve(self, heading, carrot, WALL_TRAP_SCOOP_V_CMPS, CTRL_CURVE_PIVOT_RAD);
        } else {
            trap_start_fix(soccer, frame->now, self, heading, 0);
            frame->motion = (Motion){0, 0};
        }
        return;
    }
    Vec2 shot_dir = plan->push_dir;
    double lateral = fabs((self.x - ball.x) * shot_dir.y - (self.y - ball.y) * shot_dir.x);
    double heading_err = fabs(wrap(plan->approach_heading - heading));
    if (heading_err < (soccer->reverse_in ? 0.5 : CTRL_CURVE_ALIGN_RAD) &&
        lateral < (soccer->reverse_in ? 6.0 : CTRL_CURVE_LAT_CM)) {
        begin_strike(frame, 1);
        frame->motion = steer_curve(self, heading, carrot, CTRL_V_STRIKE, CTRL_CURVE_PIVOT_RAD);
    } else {
        begin_align(frame);
        frame->motion = (Motion){0, 0};
    }
}

// no smooth path, go waypoint by waypoint
static void stage_follow_waypoints(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Plan *plan = &soccer->plan;
    Vec2 self = frame->self;
    Vec2 target = plan->wp[soccer->wp_index];
    frame->info.target = target;
    if (dist(self, target) < CTRL_ARRIVE_CM + (soccer->wp_index + 1 < plan->nwp ? 4.0 : 0.0)) {
        if (soccer->wp_index + 1 < plan->nwp)
            soccer->wp_index++;
        else if (plan->kind != PLAN_WALL_TRAP)
            begin_align(frame);
        else if (trap_commit_ok(plan, self, frame->heading, frame->ball))
            trap_start_strike(soccer, frame->now, frame->ball);
        else
            trap_start_fix(soccer, frame->now, self, frame->heading, 0);
        target = plan->wp[soccer->wp_index];
    }
    int arrived;
    frame->motion = steer_to_point(self, frame->heading, target, &soccer->gear, 0, CTRL_V_TRANSIT,
                                   CTRL_ARRIVE_CM * 0.5, &arrived);
}

// get to the spot we shoot from
void skill_shot_stage(SoccerFrame *frame) {
    if (stage_grab_wall_ball(frame) || stage_with_arcs(frame))
        return;
    if (frame->soccer->curve_ok && frame->soccer->n_path >= 2)
        stage_follow_curve(frame);
    else
        stage_follow_waypoints(frame);
}

// turn to face the shot
void skill_shot_align(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Plan *plan = &soccer->plan;
    double now = frame->now;
    if (plan->kind == PLAN_WALL_TRAP) {
        frame->motion =
            trap_fix_step(soccer, &frame->field, frame->world, frame->self, frame->heading, frame->ball, now);
        frame->info.target = frame->ball;
        return;
    }
    double err = wrap(plan->approach_heading - frame->heading);
    frame->motion = pivot(err, align_tol());
    frame->info.target = plan->strike_pos;
    // drifted off the spot, drive back to it
    if (fabs(dist(frame->self, plan->strike_pos)) > 12.0) {
        soccer->phase = PHASE_TRANSIT;
        soccer->wp_index = plan->nwp - 1;
        soccer->phase_t = now;
        return;
    }
    if (fabs(err) <= align_tol())
        soccer->align_ok++;
    else
        soccer->align_ok = 0;

    // strike once steady, or if close enough and we have spent too long
    if (soccer->align_ok >= 4 || (now - soccer->phase_t > 3.0 && fabs(err) < 0.3) ||
        now - soccer->phase_t > ALIGN_MAX_S)
        begin_strike(frame, plan->reverse ? -1 : 1);
    else if (now - soccer->phase_t > 5.0)
        soccer->have_plan = 0;
}

// how this strike is being aimed
typedef struct {
    int swinger; // forward shot where the swinger can finish it
    int use_hit; // trust the learnt hit direction over our heading
    double hit_dir;
    double bias; // aim correction for the swinger
    double aim_heading;
} StrikeAim;

// drive down the line from the ball to the target
static StrikeAim strike_follow_line(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const Plan *plan = &soccer->plan;
    Vec2 self = frame->self, ball = frame->ball;
    StrikeAim aim = {0, 0, 0, 0, 0};

    // keep aiming from where the ball is now
    Vec2 dir = plan->push_dir;
    if (plan->kind == PLAN_DIRECT && !plan->reverse) {
        Vec2 to_aim = {plan->aim_point.x - ball.x, plan->aim_point.y - ball.y};
        double len = hypot(to_aim.x, to_aim.y);
        if (len > 15.0)
            dir = (Vec2){to_aim.x / len, to_aim.y / len};
    }
    aim.aim_heading = plan->reverse ? plan->approach_heading : atan2(dir.y, dir.x);

    Vec2 line_point = {ball.x + plan->line_off.x, ball.y + plan->line_off.y};
    double along = (self.x - line_point.x) * dir.x + (self.y - line_point.y) * dir.y;
    Vec2 on_line = {line_point.x + dir.x * along, line_point.y + dir.y * along};
    Vec2 look_ahead = {on_line.x + dir.x * 20.0, on_line.y + dir.y * 20.0};
    int gear = plan->reverse ? -1 : 1;
    aim.swinger = (plan->kind == PLAN_DIRECT || plan->kind == PLAN_BANK) && !plan->reverse;
    aim.use_hit = aim.swinger && hit_direction(soccer, frame->now, &aim.hit_dir);
    aim.bias = (aim.swinger && !aim.use_hit) ? SWING_AIM_BIAS_DEG * M_PI / 180.0 : 0.0;
    if (aim.swinger && aim.bias != 0.0) {
        double cos_bias = cos(aim.bias), sin_bias = sin(aim.bias);
        Vec2 biased = {dir.x * cos_bias - dir.y * sin_bias, dir.x * sin_bias + dir.y * cos_bias};
        look_ahead = (Vec2){on_line.x + biased.x * 20.0, on_line.y + biased.y * 20.0};
    }
    int arrived;
    frame->motion = steer_to_point(self, aim.use_hit ? aim.hit_dir : frame->heading, look_ahead, &gear, gear,
                                   (aim.swinger ? SWING_APPROACH_V : CTRL_V_STRIKE), 1.0, &arrived);
    frame->info.target = look_ahead;
    return aim;
}

// ball almost at the funnel, steer by heading alone so we do not swerve into it
static void strike_hold_heading(SoccerFrame *frame, const StrikeAim *aim, double ball_ahead,
                                double ball_side) {
    if (aim->swinger && STRIKE_HOLD_F_CM > 0.5 && ball_ahead > 5.0 && ball_ahead < STRIKE_HOLD_F_CM &&
        fabs(ball_side) < STRIKE_HOLD_LAT_CM) {
        double heading_err =
            wrap(aim->aim_heading + aim->bias - (aim->use_hit ? aim->hit_dir : frame->heading));
        frame->motion.v = SWING_APPROACH_V;
        frame->motion.w = clamp(STRIKE_HOLD_K * heading_err, -STRIKE_HOLD_WMAX, STRIKE_HOLD_WMAX);
    }
}

// get the ball to the middle of the funnel before pushing on
static void strike_centre_ball(SoccerFrame *frame, double ball_ahead, double ball_side) {
    Soccer *soccer = frame->soccer;
    // capture_state 0 not in yet, 1 held, 2 backing off a tooth
    if (soccer->capture_phase_t != soccer->phase_t) {
        soccer->capture_phase_t = soccer->phase_t;
        soccer->capture_state = 0;
    }
    double tip = CAPTURE_TIP_F_CM, lat_max = CAPTURE_LAT_CM;
    if (soccer->capture_state != 1 && ball_ahead > 4.0 && ball_ahead < tip - 1.0 && fabs(ball_side) < 5.0)
        soccer->capture_state = 1;
    if (soccer->capture_state == 1 && (ball_ahead > tip + 3.0 || fabs(ball_side) > 8.0))
        soccer->capture_state = 0;

    double clear = tip + CAPTURE_CLEAR_CM;
    if (soccer->capture_state == 0 && ball_ahead > 0 && ball_ahead < clear && fabs(ball_side) > lat_max + 0.7)
        soccer->capture_state = 2;
    if (soccer->capture_state == 2 && (ball_ahead > clear + 2.5 || fabs(ball_side) < 0.6 * lat_max))
        soccer->capture_state = 0;
    if (soccer->capture_state == 2)
        frame->motion = (Motion){-28.0, 0.0};
    else if (soccer->capture_state == 0 && ball_ahead > 0 && ball_ahead < CAPTURE_ZONE_F_CM) {
        double off = fmax(0.0, fabs(ball_side) - lat_max);
        double near = clamp((clear + 10.0 - ball_ahead) / 10.0, 0.0, 1.0);
        frame->motion.v = CAPTURE_V_CMPS * clamp(1.0 - near * off / CAPTURE_SLOW_CM, CAPTURE_VFLOOR, 1.0);
        frame->motion.w = clamp(CAPTURE_K * atan2(ball_side, ball_ahead), -3.0, 3.0);
    }
}

// fire the swinger once the ball is in reach and we point close enough
static void strike_try_swing(SoccerFrame *frame, const StrikeAim *aim) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    const Plan *plan = &soccer->plan;
    double now = frame->now, heading = frame->heading;
    Vec2 self = frame->self, ball = frame->ball;
    if (!(soccer->swing_stage == 0 &&
          (world->ball.valid || soccer->ball_mem.state == BALL_VISIBLE || soccer->ball_mem.age < 0.3)))
        return;

    double ball_fwd = world->ball.valid
                          ? (world->ball.pos.x - frame->self_meas.x) * cos(frame->heading_meas) +
                                (world->ball.pos.y - frame->self_meas.y) * sin(frame->heading_meas)
                          : (ball.x - self.x) * cos(heading) + (ball.y - self.y) * sin(heading);
    double ball_lat = -(ball.x - self.x) * sin(heading) + (ball.y - self.y) * cos(heading);

    // how far off we may point depends on how big the goal looks from here
    double shot_len = fmax(dist(ball, plan->aim_point), 10.0);
    double head_gate = clamp(SWING_HEAD_K * atan2(0.5 * GOAL_SCORE_WIDTH_CM - BALL_RADIUS_CM, shot_len),
                             SWING_HEAD_MIN_RAD, SWING_HEAD_MAX_RAD);

    // the longer we have carried it the less picky we get
    double age = soccer->in_contact ? now - soccer->contact_t : 0.0;
    double lat_gate = SWING_LAT_CM, relax = soccer->in_contact ? clamp((age - 0.5) / 0.8, 0.0, 1.0) : 0.0;
    int near_goal =
        soccer->in_contact && fabs(self.x - field_inner_x(&frame->field, 0)) < CTRL_CARRY_STOP_CM + 14.0;
    if (near_goal)
        relax = 1.0;
    double last = near_goal ? 1.0 : (soccer->in_contact ? clamp((age - SWING_LAST_S) / 0.4, 0.0, 1.0) : 0.0);
    lat_gate += relax * (SWING_LAT_RELAXED_CM - lat_gate);
    head_gate += relax * (SWING_HEAD_RELAX - 1.0) * head_gate;
    head_gate += last * fmax(0.0, SWING_HEAD_LAST_RAD - head_gate);

    double kick_err = fabs(wrap(aim->aim_heading + aim->bias - (aim->use_hit ? aim->hit_dir : heading)));
    if (!(ball_fwd <= SWING_TRIGGER_F_CM && ball_fwd >= SWING_TRIGGER_MIN_F_CM &&
          fabs(ball_lat) <= lat_gate && kick_err <= head_gate &&
          (plan->kind != PLAN_DIRECT || shot_len <= SWING_MAX_DIST_CM || last >= 0.99)))
        return;
    swing_fire(soccer, now, plan->kind == PLAN_BANK);
    // watch where the ball goes so we can learn our aim error
    if (plan->kind == PLAN_DIRECT) {
        soccer->kick_tracking = 1;
        soccer->kick_t = now;
        soccer->kick_aim = plan->aim_point;
        soccer->kick_head_err = wrap(aim->aim_heading - heading);
        soccer->kick_pred_dir = aim->use_hit ? aim->hit_dir : heading;
        soccer->kick_have_launch = 0;
        soccer->kick_have_prev = 0;
    }
    soccer->swing_carry_until = now + SWING_CARRY_S;
}

// we have run into them nose first
static int pushing_into_them(const SoccerFrame *frame) {
    const World *world = frame->world;
    Vec2 self = frame->self;
    double heading = frame->heading;
    return world->opp.valid && dist(self, world->opp.pos) < OPP_RADIUS_CM + BOT_RADIUS_CM - 3.0 &&
           (world->opp.pos.x - self.x) * cos(heading) + (world->opp.pos.y - self.y) * sin(heading) > 6.0 &&
           fabs(-(world->opp.pos.x - self.x) * sin(heading) + (world->opp.pos.y - self.y) * cos(heading)) <
               20.0;
}

// push or swing the ball at the target
void skill_shot_strike(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    double now = frame->now, heading = frame->heading;
    Vec2 self = frame->self, ball = frame->ball;
    if (soccer->plan.kind == PLAN_WALL_TRAP) {
        wall_strike(frame);
        return;
    }

    StrikeAim aim = strike_follow_line(frame);
    double ball_ahead = (ball.x - self.x) * cos(heading) + (ball.y - self.y) * sin(heading),
           ball_side = -(ball.x - self.x) * sin(heading) + (ball.y - self.y) * cos(heading);
    strike_hold_heading(frame, &aim, ball_ahead, ball_side);
    if (aim.swinger) {
        strike_centre_ball(frame, ball_ahead, ball_side);
        strike_try_swing(frame, &aim);
    }

    // swung a moment ago, or ran into them
    int swung = aim.swinger && soccer->swing_carry_until > 0 && now >= soccer->swing_carry_until;
    if (swung)
        soccer->swing_carry_until = 0;
    if (!swung && !soccer->in_contact && world->ball.valid &&
        dist(world->ball.pos, soccer->strike_ball_start) > 6.0) {
        soccer->in_contact = 1;
        soccer->contact_t = now;
    }
    if (swung || pushing_into_them(frame)) {
        begin_follow(frame);
        frame->motion = (Motion){0, 0};
        return;
    }

    // stop once the ball got away, we are close to their end, or we have carried long enough
    int release = 0;
    if (aim.swinger && soccer->in_contact)
        release = (world->ball.valid && (ball_ahead > 24.0 || ball_ahead < 3.0 || fabs(ball_side) > 9.0)) ||
                  fabs(self.x - field_inner_x(&frame->field, 0)) < CTRL_CARRY_STOP_CM ||
                  now - soccer->contact_t > SWING_CARRY_MAX_S;
    else if (soccer->in_contact)
        release = now - soccer->contact_t > CTRL_FOLLOW_S;
    if (release || now - soccer->phase_t > CTRL_STRIKE_TIMEOUT_S + (aim.swinger ? SWING_CARRY_MAX_S : 0.0))
        begin_follow(frame);
}

// short pause then plan again
void skill_follow_through(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    frame->motion = (Motion){0, 0};
    if (frame->now - soccer->phase_t > 0.25)
        soccer->have_plan = 0;
}
