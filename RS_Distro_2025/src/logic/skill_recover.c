// getting out of trouble, waiting and the kickoff charge

#include "skill_recover.h"
#include "skills.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>

// we cannot see ourselves, creep a little back toward the field
void skill_creep_back(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    Field field = frame->field;
    double now = frame->now;
    Motion *motion = &frame->motion;
    double lost_for = soccer->last_self_t >= 0 ? now - soccer->last_self_t : 0.0;
    int trap_hold =
        soccer->have_plan && soccer->plan.kind == PLAN_WALL_TRAP && lost_for < WALL_TRAP_SELF_LOST_HOLD_S;
    if (soccer->last_self_t >= 0 && lost_for < 0.3 &&
        !(trap_hold && soccer->phase == PHASE_ALIGN && soccer->trap_fix == 1)) {
        *motion = soccer->last_motion;
    } else if (trap_hold) {
        *motion = (Motion){0, 0};
    } else if (soccer->have_last_pose && lost_for < 3.0 && field_wall_dist(&field, soccer->last_pos) < 25.0) {
        double cycle = fmod(lost_for - 0.3, 1.5);
        if (cycle < 0.6) {
            double toward_centre =
                cos(soccer->last_heading) * (0.5 * (field.min.x + field.max.x) - soccer->last_pos.x) +
                sin(soccer->last_heading) * (field.mid_y - soccer->last_pos.y);
            motion->v = toward_centre >= 0 ? 18.0 : -18.0;
        }
        frame->info.recovering = 1;
        frame->info.recover_kind = 3;
    }
}

// we ended up in a goal area, get out
void skill_leave_goal(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    Field field = frame->field;
    Vec2 self = frame->self;
    // head for the closest point that is fully on the field
    Vec2 target = {clamp(self.x, field.min.x + field.depth + 16, field.max.x - field.depth - 16),
                   clamp(self.y, field.min.y + 16, field.max.y - 16)};
    int arrived;
    int gear = soccer->gear;
    frame->motion = steer_to_point(self, frame->heading, target, &gear, 0, 25.0, 3.0, &arrived);
    soccer->gear = gear;
    frame->info.recovering = 1;
    frame->info.recover_kind = 1;
    frame->info.target = target;
    soccer->last_override_t = frame->now;
}

// stalled, drive the other way for a moment
void skill_unstick(SoccerFrame *frame) {
    // the direction was fixed when the stall was noticed, otherwise it flips every frame
    frame->motion = (Motion){frame->soccer->recover_v, 0};
    frame->info.recovering = 1;
    frame->info.recover_kind = 2;
    frame->soccer->last_override_t = frame->now;
}

// if they are sitting on the ball we wait, but only for so long
static int wait_for_opponent(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    double now = frame->now;
    int opp_at_ball =
        world->opp.valid && dist(world->opp.pos, frame->ball) < OPP_RADIUS_CM + BOT_RADIUS_CM + 4.0;
    if (opp_at_ball && now > soccer->fallback_force_until) {
        if (soccer->fallback_hold_t0 == 0)
            soccer->fallback_hold_t0 = now;
        if (now - soccer->fallback_hold_t0 > 3.0) {
            soccer->fallback_force_until = now + 8.0;
            soccer->fallback_hold_t0 = 0;
        }
    }
    if (!opp_at_ball)
        soccer->fallback_hold_t0 = 0;
    return now <= soccer->fallback_force_until ? 0 : opp_at_ball;
}

// move the fallback to its next step
static void fallback_next(SoccerFrame *frame, int phase) {
    frame->soccer->fallback_phase = phase;
    frame->soccer->fallback_t = frame->now;
}

// drive to a spot beside the ball on the side nearest the middle of the field
static void fallback_get_beside(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    const Field *field = &frame->field;
    Vec2 self = frame->self, ball = frame->ball;
    Vec2 centre = {0.5 * (field->min.x + field->max.x), field->mid_y};
    Vec2 dir = {centre.x - ball.x, centre.y - ball.y};
    double len = hypot(dir.x, dir.y);
    if (len < 1e-6) {
        dir = (Vec2){1, 0};
        len = 1;
    }
    Vec2 beside = {ball.x + dir.x / len * 28.0, ball.y + dir.y / len * 28.0};
    beside.x = clamp(beside.x, field->min.x + field->depth + 14, field->max.x - field->depth - 14);
    beside.y = clamp(beside.y, field->min.y + 14, field->max.y - 14);

    // path there without hitting the ball or them
    PlanCircle obstacles[2];
    int n_obstacles = 0;
    obstacles[n_obstacles++] = (PlanCircle){ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (world->opp.valid)
        obstacles[n_obstacles++] = (PlanCircle){world->opp.pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    Vec2 waypoints[PLAN_MAX_WP];
    double path_len;
    int n_waypoints =
        plan_path(field, self, beside, obstacles, n_obstacles, 12.0, waypoints, PLAN_MAX_WP, &path_len);
    Vec2 target = n_waypoints > 0 ? waypoints[0] : beside;
    int is_last = (n_waypoints <= 1), arrived, gear = soccer->gear;
    frame->motion =
        steer_to_point(self, frame->heading, target, &gear, 0, CTRL_V_TRANSIT, is_last ? 7.0 : 3.0, &arrived);
    soccer->gear = gear;
    frame->info.target = target;
    if ((arrived && is_last) || frame->now - soccer->fallback_t > 6.0 || n_waypoints == 0)
        fallback_next(frame, 1);
}

// no plan, so go to the open side of the ball, nudge it and back off
void skill_no_plan(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    double now = frame->now;
    Vec2 self = frame->self, ball = frame->ball;
    int arrived;
    frame->info.fallback = 1;
    int opp_in_way = wait_for_opponent(frame);

    // keeps failing or they are on it, hold a blocking spot for a bit
    if (soccer->fallback_tries >= 3 || opp_in_way) {
        skill_hold_block(frame);
        if (now - soccer->fallback_t > 2.5) {
            soccer->fallback_tries = 0;
            fallback_next(frame, 0);
        }
    } else if (soccer->fallback_phase == 0) {
        fallback_get_beside(frame);
    } else if (soccer->fallback_phase == 1) {
        // nudge it
        int push_gear = 1;
        frame->motion = steer_to_point(self, frame->heading, ball, &push_gear, 1, 22.0, 9.0, &arrived);
        frame->info.target = ball;
        if (arrived || now - soccer->fallback_t > 1.6)
            fallback_next(frame, 2);
    } else {
        // back off and plan again
        frame->motion = (Motion){-25.0, 0};
        if (now - soccer->fallback_t > 0.8) {
            fallback_next(frame, 0);
            soccer->fallback_tries++;
            soccer->have_plan = 0;
        }
    }
}

// sit between the ball and our goal
void skill_hold_block(SoccerFrame *frame) {
    Vec2 self = frame->self, ball = frame->ball;
    int arrived;
    frame->motion = go_around(frame->soccer, &frame->field, frame->world, self, frame->heading,
                              frame->block_target, ball, 1, 4.0, &arrived, &frame->info.target);
    if (arrived)
        frame->motion = pivot(wrap(atan2(ball.y - self.y, ball.x - self.x) - frame->heading), 0.25);
}

// ball is lost, look where it probably is
void skill_search(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    Field field = frame->field;
    Vec2 self = frame->self;
    double heading = frame->heading;
    Motion *motion = &frame->motion;

    int arrived;
    if (soccer->ball_mem.state == BALL_UNDER_US) {
        *motion = (soccer->ball_mem.age < 1.0) ? (Motion){-20.0, 0} : pivot(0.8, 0.0);
        frame->info.target = self;
    } else {
        Vec2 target = soccer->ball_mem.est;
        *motion = go_around(soccer, &field, world, self, heading, target, target, 0, 15.0, &arrived,
                            &frame->info.target);
        if (arrived) {
            Vec2 centre = {0.5 * (field.min.x + field.max.x), field.mid_y};
            *motion = go_around(soccer, &field, world, self, heading, centre, centre, 0, 20.0, &arrived,
                                &frame->info.target);
        }
    }
}

// did play just start with the ball in the middle
int kickoff_active(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    Field field = frame->field;
    double now = frame->now;
    Vec2 self = frame->self;
    double heading = frame->heading;
    Vec2 ball = frame->ball;

    const double mid_x = 0.5 * (field.min.x + field.max.x);

    // only right after a start with the ball in the middle
    if (settings()->kickoff && !soccer->no_kickoff && soccer->kick_arm_t > 0) {
        if (now - soccer->kick_arm_t > 0.6)
            soccer->kick_arm_t = 0;
        else if (world->ball.valid && dist(ball, (Vec2){mid_x, field.mid_y}) < 25.0 &&
                 dist(self, ball) > 40.0) {
            soccer->charge_t0 = now;
            soccer->charge_ball = ball;
            soccer->kick_arm_t = 0;
        }
    }
    // stop charging once the ball is reached or moved
    if (soccer->charge_t0 > 0 &&
        (now - soccer->charge_t0 > 2.5 || dist(ball, soccer->charge_ball) > 6.0 || dist(self, ball) < 24.0 ||
         (world->opp.valid && dist(self, world->opp.pos) < OPP_CONTACT_CM)))
        soccer->charge_t0 = 0;

    return soccer->charge_t0 > 0;
}

// drive straight at the ball at full power
void skill_kickoff(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    Field field = frame->field;
    Vec2 self = frame->self, ball = frame->ball;
    double heading = frame->heading;
    double their_x = field.own_at_low_x ? field.max.x : field.min.x;
    double toward = their_x > 0.5 * (field.min.x + field.max.x) ? 1.0 : -1.0;
    // aim a little behind the ball so the hit sends it up field
    Vec2 target = {ball.x - toward * 4.0, ball.y};
    double e = wrap(atan2(target.y - self.y, target.x - self.x) - heading);
    Motion *motion = &frame->motion;
    if (fabs(e) > 1.4)
        *motion = attack_motion_from(0.35, e > 0 ? 0.65 : -0.65);
    else
        *motion = attack_motion_from(1.0, clamp(KICK_GAIN * e, -0.4, 0.4));
    *motion = attack_goal_guard(&field, self, heading, soccer->last_motion.v, *motion);
    frame->info.recover_kind = 4;
    frame->info.target = target;
}
