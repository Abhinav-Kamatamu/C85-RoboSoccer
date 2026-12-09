// Everything we work out before choosing a state

#include "soccer_sense.h"
#include "skill_shot.h"
#include "skills.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>
#include <string.h>

// no bad numbers
static int vec_is_finite(Vec2 v) { return isfinite(v.x) && isfinite(v.y); }

// a bad number from the camera costs one frame instead of the whole match
void sanitize_agent(Agent *a, int robot) {
    if (!vec_is_finite(a->vel))
        a->vel = (Vec2){0, 0};
    if (a->valid && (!vec_is_finite(a->pos) ||
                     (robot && (!vec_is_finite(a->heading) || (a->heading.x == 0 && a->heading.y == 0))))) {
        a->valid = 0;
        a->lost_frames = a->lost_frames > 0 ? a->lost_frames : 1;
    }
}

// filter the heading, shift to the wheel axle and predict past the delay
void estimate_pose(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    double now = frame->now;

    // keep a short history of headings for aiming the swinger
    double heading = atan2(world->self.heading.y, world->self.heading.x);
    if (vec2_len(world->self.heading) < 1e-6)
        heading = 0;
    if (vec2_len(world->self.heading) >= 1e-6) {
        soccer->heading_hist_i = (soccer->heading_hist_i + 1) % HIT_HIST;
        soccer->heading_hist_t[soccer->heading_hist_i] = now;
        soccer->heading_hist[soccer->heading_hist_i] = heading;
    }
    heading += HEADING_BIAS_RAD;

    // blend the camera heading with what our turn commands should have done
    if (vec2_len(world->self.heading) >= 1e-6) {
        double dt = now - soccer->filt_t, w_cmd = 0;
        if (soccer->filt_t <= 0 || dt <= 0 || dt > 0.2) {
            soccer->filt_heading = heading;
            soccer->filt_var = 0.01;
        } else {
            double best = -1e18, want = now - PLAN_CMD_DELAY_S;
            for (int i = 0; i < HIT_HIST; i++)
                if (soccer->turn_hist_t[i] > 0 && soccer->turn_hist_t[i] <= want &&
                    soccer->turn_hist_t[i] > best) {
                    best = soccer->turn_hist_t[i];
                    w_cmd = soccer->turn_hist[i];
                }
            double pred = soccer->filt_heading + w_cmd * dt;
            double q = KF_Q_BASE * dt, qw = KF_Q_TURN * fabs(w_cmd) * dt;
            double p = soccer->filt_var + q * q + qw * qw;
            double innov = wrap(heading - pred), gain = p / (p + KF_R_RAD * KF_R_RAD);
            if (fabs(innov) > 0.5) {
                gain = 1.0;
                p = 0.01;
            }
            soccer->filt_heading = wrap(pred + gain * innov);
            soccer->filt_var = (1.0 - gain) * p;
        }
        soccer->filt_t = now;
        heading = soccer->filt_heading;
    }
    // the marker we see is behind the axle
    Vec2 self = world->self.pos;
    self.x += BLOB_BEHIND_AXLE_CM * cos(heading);
    self.y += BLOB_BEHIND_AXLE_CM * sin(heading);
    soccer->last_pos = self;
    soccer->last_heading = heading;
    soccer->have_last_pose = 1;

    // where we will be when the next command lands
    Vec2 self_meas = self;
    double heading_meas = heading;

    Vec2 pred_pos;
    double pred_heading, pred_w;
    pose_predict_pose(&soccer->pose, now, self, heading, &pred_pos, &pred_heading, &pred_w);
    self = pred_pos;
    heading = pred_heading;
    frame->self = self;
    frame->heading = heading;
    frame->self_meas = self_meas;
    frame->heading_meas = heading_meas;
}

// smooth velocities, bridge short dropouts and estimate their speed
void track_objects(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    Field field = frame->field;
    double now = frame->now;
    Vec2 self = frame->self;
    double heading = frame->heading;
    frame->world_pred = *world;
    frame->world_pred.self.pos = self;
    frame->world_pred.self.heading = (Vec2){cos(heading), sin(heading)};

    // smoother velocities than the frame to frame ones
    Vec2 filtered_pos;
    Vec2 ball_vel = ab_update(&soccer->ball_filter, now, world->ball.valid, world->ball.pos, &filtered_pos);
    if (world->ball.valid)
        frame->world_pred.ball.vel = ball_vel;
    Vec2 opp_vel = ab_update(&soccer->opp_filter, now, world->opp.valid, world->opp.pos, &filtered_pos);
    if (world->opp.valid)
        frame->world_pred.opp.vel = opp_vel;
    world = &frame->world_pred;

    // if they vanish for a moment assume they carried on
    frame->world_mem = *world;
    if (world->opp.valid) {
        soccer->opp_last = world->opp.pos;
        soccer->opp_last_vel = world->opp.vel;
        soccer->opp_last_t = now;
        soccer->opp_seen = 1;
    } else if (soccer->opp_seen && now - soccer->opp_last_t < 1.0) {
        double age = now - soccer->opp_last_t, speed = hypot(soccer->opp_last_vel.x, soccer->opp_last_vel.y);
        double extrapolate_t = speed > 1e-6 ? fmin(age, 0.5) : 0.0;
        frame->world_mem.opp.valid = 1;
        frame->world_mem.opp.pos = (Vec2){soccer->opp_last.x + soccer->opp_last_vel.x * extrapolate_t,
                                          soccer->opp_last.y + soccer->opp_last_vel.y * extrapolate_t};
        frame->world_mem.opp.vel = soccer->opp_last_vel;
    }
    world = &frame->world_mem;

    // their top speed, a median of three so one jump does not count
    double dt_est = soccer->opp_est_t > 0 ? now - soccer->opp_est_t : 0.0;
    soccer->opp_est_t = now;
    if (dt_est > 0 && dt_est < 1.0)
        soccer->opp_vmax *= exp(-dt_est / OPP_SPEED_DECAY_S);
    if (world->opp.valid) {
        if (soccer->opp_sample_t <= 0 || now - soccer->opp_sample_t > 2.0) {
            soccer->opp_sample_t = now;
            soccer->opp_sample_pos = world->opp.pos;
            soccer->opp_n_samples = 0;
        } else if (now - soccer->opp_sample_t >= 0.4) {
            double sample = dist(world->opp.pos, soccer->opp_sample_pos) / (now - soccer->opp_sample_t);
            if (sample > 120.0)
                sample = 120.0;
            soccer->opp_sample_t = now;
            soccer->opp_sample_pos = world->opp.pos;
            if (soccer->opp_n_samples < 3) {
                soccer->opp_speed_samples[soccer->opp_n_samples++] = sample;
            } else {
                soccer->opp_speed_samples[0] = soccer->opp_speed_samples[1];
                soccer->opp_speed_samples[1] = soccer->opp_speed_samples[2];
                soccer->opp_speed_samples[2] = sample;
            }
            if (soccer->opp_n_samples == 3) {
                double s0 = soccer->opp_speed_samples[0], s1 = soccer->opp_speed_samples[1],
                       s2 = soccer->opp_speed_samples[2];
                double median = fmax(fmin(s0, s1), fmin(fmax(s0, s1), s2));
                if (median > soccer->opp_vmax)
                    soccer->opp_vmax = median;
            }
        }
    }
    soccer->opp_speed = clamp(soccer->opp_vmax, OPP_SPEED_MIN_CMPS, OPP_SPEED_MAX_CMPS);

    // use the remembered ball when the camera loses it
    ballmem_update(&soccer->ball_mem, &field, now, world->ball.valid, world->ball.pos, world->ball.vel, self,
                   world->self.heading, world->opp.valid, world->opp.pos);
    Vec2 ball = soccer->ball_mem.est;
    int confident = (soccer->ball_mem.state == BALL_VISIBLE) || soccer->ball_mem.sigma < 25.0;
    frame->world = world;
    frame->ball = ball;
    frame->confident = confident;
}

// stuck means told to drive yet neither moving nor turning
void check_stall(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    double now = frame->now;
    Vec2 self = frame->self;
    double heading = frame->heading;

    // judge over a window since single frames are noisy
    soccer->stall_frames++;
    if (fabs(soccer->last_motion.v) > 10.0)
        soccer->stall_driving++;
    if (soccer->stall_t0 == 0 || now - soccer->stall_t0 > 1.5) {
        if (soccer->stall_t0 > 0 && fabs(soccer->last_motion.v) > 10.0 &&
            dist(self, soccer->stall_ref) < 2.0 && fabs(wrap(heading - soccer->stall_heading)) < 0.25 &&
            soccer->stall_driving * 10 >= soccer->stall_frames * 7 &&
            !(soccer->have_plan && soccer->plan.kind == PLAN_WALL_TRAP && soccer->phase != PHASE_TRANSIT)) {
            soccer->recover_until = now + 0.7;
            soccer->recover_v = soccer->last_motion.v >= 0 ? -25.0 : 25.0;
            soccer->have_plan = 0;
        }
        soccer->stall_t0 = now;
        soccer->stall_ref = self;
        soccer->stall_heading = heading;
        soccer->stall_frames = soccer->stall_driving = 0;
    }
}

// replan when the ball moves, but not in the middle of a shot
void update_plan(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    double now = frame->now;
    Vec2 ball = frame->ball;

    // always work out a fresh plan to compare with the current one
    PlanIn plan_in = plan_defaults(world);
    plan_in.ball_pos = ball;
    plan_in.opp_speed = soccer->opp_speed;
    Plan candidate;
    int plan_found = plan_shot(&plan_in, &candidate);
    int final_phase =
        (soccer->phase == PHASE_ALIGN || soccer->phase == PHASE_STRIKE || soccer->phase == PHASE_FOLLOW);
    int ball_moved = soccer->have_plan && dist(ball, soccer->plan_ball) > (final_phase ? 6.0 : 8.0);

    // while striking we are the ones moving the ball
    if (soccer->phase == PHASE_STRIKE && soccer->have_plan)
        ball_moved = 0;
    int timer_replan = !final_phase && now - soccer->plan_t > 1.5 && plan_found;
    if (!soccer->have_plan || ball_moved ||
        (!final_phase && plan_found && candidate.cost < 0.8 * soccer->plan_cost &&
         candidate.kind != soccer->plan.kind) ||
        timer_replan) {
        if (!(final_phase && soccer->have_plan && !ball_moved))
            new_plan(soccer, &plan_in, candidate, plan_found, now);
    }
}

// rough call on whether we attack, block or search
Role pick_role(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;
    Field field = frame->field;
    double now = frame->now;
    Vec2 self = frame->self;
    Vec2 ball = frame->ball;
    int confident = frame->confident;

    RoleIn role_in;
    memset(&role_in, 0, sizeof role_in);
    role_in.field = field;
    role_in.now = now;
    role_in.ball_valid = world->ball.valid;
    role_in.ball_confident = confident;
    role_in.ball = ball;
    role_in.self = self;
    role_in.opp_valid = world->opp.valid;
    role_in.opp = world->opp.pos;
    role_in.t_us = soccer->have_plan ? soccer->plan.t_us : 99.0;
    role_in.opp_speed = soccer->opp_speed;
    return role_step(&soccer->role, &role_in, &frame->block_target);
}
