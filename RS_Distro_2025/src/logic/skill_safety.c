// safety checks on whatever a state asked for

#include "skill_safety.h"
#include "skill_wall.h"
#include "skills.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>

// keep the body off the ball while repositioning
static void filter_ball_clear(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    double now = frame->now;
    Vec2 self = frame->self;
    double heading = frame->heading;
    Vec2 ball = frame->ball;
    int confident = frame->confident;
    Motion *motion = &frame->motion;

    // only when we are not meant to be touching the ball
    int pushing = (soccer->phase == PHASE_STRIKE) || (frame->info.fallback && soccer->fallback_phase == 1);
    if (!pushing && !frame->tpath_driving && !soccer->attack_active && !soccer->defend_active &&
        !frame->info.recovering && (fabs(motion->v) > 1.0 || fabs(motion->w) > 0.05) &&
        (world->ball.valid || soccer->ball_mem.state == BALL_VISIBLE ||
         (confident && soccer->ball_mem.age < 2.0)) &&
        dist(self, ball) < 60.0) {
        Motion wanted = *motion;
        if (now >= soccer->clear_off_until) {
            *motion =
                ball_clear(self, heading, ball, world->ball.valid ? world->ball.vel : (Vec2){0, 0}, *motion);
            int changed = (motion->v != wanted.v || motion->w != wanted.w);
            frame->info.ball_clear_active = changed;
            // if it has been holding us still too long, let the move through for a moment
            if (!changed || soccer->clear_t0 <= 0 || dist(self, soccer->clear_ref) > 4.0) {
                soccer->clear_t0 = changed ? now : 0;
                soccer->clear_ref = self;
            } else if (now - soccer->clear_t0 > 1.2) {
                soccer->clear_off_until = now + 0.8;
                soccer->clear_t0 = 0;
                *motion = wanted;
            }
        }
    }
}

// hitting their side is a penalty, so slide round them
static void filter_overlap(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    double now = frame->now;
    Vec2 self = frame->self;
    double heading = frame->heading;
    Vec2 ball = frame->ball;
    Motion *motion = &frame->motion;

    if (world->opp.valid && !frame->info.recovering &&
        !(soccer->have_plan && soccer->plan.kind == PLAN_WALL_TRAP && soccer->phase == PHASE_STRIKE)) {
        double opp_dist = dist(self, world->opp.pos);
        double reach = OPP_RADIUS_CM + BOT_RADIUS_CM - 4.0;
        double turned = heading + motion->w * 0.3;
        Vec2 next = {self.x + cos(turned) * motion->v * 0.3, self.y + sin(turned) * motion->v * 0.3};

        // pushing nose first on the ball is fine, driving into their flank is not
        int side_hit_risk = 1;
        if (settings()->clash) {
            double ball_ahead = (ball.x - self.x) * cos(heading) + (ball.y - self.y) * sin(heading),
                   ball_side = -(ball.x - self.x) * sin(heading) + (ball.y - self.y) * cos(heading);
            double opp_len = vec2_len(world->opp.heading);
            int across = opp_len > 0.5 &&
                         fabs((world->opp.heading.x * cos(heading) + world->opp.heading.y * sin(heading)) /
                              opp_len) < 0.5;
            int ball_between = world->ball.valid && ball_ahead > 2.0 && fabs(ball_side) < 14.0 &&
                               dist(self, ball) < opp_dist - 4.0;
            side_hit_risk =
                across && !ball_between && motion->v > 3.0 && dist(next, world->opp.pos) < opp_dist - 0.5;
        }
        if (side_hit_risk && opp_dist < reach &&
            (dist(next, world->opp.pos) < opp_dist - 0.5 || opp_dist < reach - 6.0)) {
            double opp_ahead = (world->opp.pos.x - self.x) * world->self.heading.x +
                               (world->opp.pos.y - self.y) * world->self.heading.y;
            // slide along their side instead of stopping
            if (!settings()->clash && (opp_dist < reach - 6.0 || motion->v == 0)) {
                *motion = (Motion){opp_ahead > 0 ? -22.0 : 22.0, 0};
            } else {
                double radial = atan2(self.y - world->opp.pos.y, self.x - world->opp.pos.x),
                       travel = heading + (motion->v < 0 ? M_PI : 0.0);
                double side = wrap(travel - radial) >= 0 ? 1.0 : -1.0;
                *motion = (Motion){(motion->v < 0 ? -1.0 : 1.0) * fmin(fabs(motion->v), 28.0),
                                   2.5 * wrap(radial + side * 1.75 - travel)};
            }
            frame->info.overlap_active = 1;
            soccer->last_override_t = now;
        }
    }
}

// never back into the ball
static void filter_reverse(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    Field field = frame->field;
    Vec2 self = frame->self;
    double heading = frame->heading;
    Motion *motion = &frame->motion;

    if (world->ball.valid && motion->v < -3.0 && !(soccer->have_plan && soccer->plan.reverse)) {
        double ball_ahead =
            (world->ball.pos.x - self.x) * cos(heading) + (world->ball.pos.y - self.y) * sin(heading);
        double ball_side =
            -(world->ball.pos.x - self.x) * sin(heading) + (world->ball.pos.y - self.y) * cos(heading);
        if (ball_ahead < -3.0 && ball_ahead > -(BOT_REAR_CM + BALL_RADIUS_CM + 2.0 + 0.3 * fabs(motion->v)) &&
            fabs(ball_side) < 13.0)
            *motion =
                attack_goal_guard(&field, self, heading, 0.0, (Motion){18.0, ball_side > 0 ? 1.2 : -1.2});
    }
}

// never drive into a goal
static void filter_goal(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    Field field = frame->field;
    Vec2 self = frame->self;
    double heading = frame->heading;
    Motion *motion = &frame->motion;

    if (soccer->defend_active && !frame->info.recovering)
        *motion = attack_goal_guard(&field, self, heading, soccer->last_motion.v, *motion);
}

// slow down before a wall
static void filter_walls(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    Field field = frame->field;
    Vec2 self = frame->self;
    Motion *motion = &frame->motion;

    Vec2 ahead = {self.x + world->self.heading.x * motion->v * 0.35,
                  self.y + world->self.heading.y * motion->v * 0.35};
    double wall_ahead = field_wall_dist(&field, ahead), wall_now = field_wall_dist(&field, self);
    double limit =
        (soccer->phase == PHASE_STRIKE || soccer->phase == PHASE_ALIGN) ? PLAN_STRIKE_WALL_MARGIN_CM : 12.0;

    if (!soccer->attack_active && fabs(motion->v) > 1.0 &&
        wall_ahead < wall_now - (wall_now > limit - 4.0 ? 1.5 : 0.0) &&
        !(soccer->have_plan && soccer->plan.kind == PLAN_WALL_TRAP && soccer->phase == PHASE_STRIKE &&
          soccer->trap_stage != TRAP_STAGE_PIVOT)) {
        // slow enough to stop before the margin
        double v_cap = (wall_now - limit) / 0.30;
        if (v_cap < 12.0)
            v_cap = 12.0;
        if (fabs(motion->v) > v_cap) {
            motion->v = motion->v > 0 ? v_cap : -v_cap;
            frame->info.wall_limited = 1;
        }

        if (wall_now <= limit + 0.5) {
            motion->v = 0;
            frame->info.wall_limited = 2;
        }
    }
}

// every state goes through these before the motors see it
void safety_filters(SoccerFrame *frame) {
    filter_ball_clear(frame);
    filter_overlap(frame);
    filter_reverse(frame);
    filter_goal(frame);
    filter_walls(frame);
}
