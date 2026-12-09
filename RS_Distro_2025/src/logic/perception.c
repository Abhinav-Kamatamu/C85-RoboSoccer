// turns vision data into our world in cm

#include "perception.h"
#include "ai_config.h"
#include "geometry.h"
#include "drive.h"
#include "../roboAI.h"
#include <math.h>
#include <stdio.h>
#include <time.h>

extern const char *log_dir_get(void);

static double g_last_cmd_v = 0;
// remember which way we asked to drive, used to settle our heading
void perception_set_last_cmd_v(double v) { g_last_cmd_v = v; }

// only trust driving direction once we have been going the same way for a while
static double heading_cmd_scale(double now) {
    static double steady_sign = 0, steady_since = -1e9;
    double cmd_sign = (fabs(g_last_cmd_v) >= HEADING_CMD_V_MIN_CMPS) ? (g_last_cmd_v > 0 ? 1.0 : -1.0) : 0.0;
    if (cmd_sign != steady_sign) {
        steady_sign = cmd_sign;
        steady_since = now;
    }
    return (now - steady_since >= HEADING_CMD_STEADY_S) ? steady_sign : 0.0;
}

// turn one blob into a position, velocity and heading in cm
static void fill_agent(Agent *a, int seen, double cx, double cy, double vx_px, double vy_px, double dx,
                       double dy, double now, int *lost_counter, double *last_seen_t, Vec2 *last_good_heading,
                       int *heading_flip_streak, double heading_vel_scale, double px_per_cm_x,
                       double px_per_cm_y, double max_plausible_speed_cmps) {
    // a jump faster than anything on the field is a wrong blob
    if (seen && *last_seen_t >= 0) {
        double dt_check = now - *last_seen_t;
        if (dt_check > 0) {
            double implied_speed = vec2_len((Vec2){vx_px / px_per_cm_x, vy_px / px_per_cm_y}) / dt_check;
            if (implied_speed > max_plausible_speed_cmps)
                seen = 0;
        }
    }

    if (seen) {
        *lost_counter = 0;
        a->lost_frames = 0;
        a->valid = 1;
        a->pos.x = cx / px_per_cm_x;
        a->pos.y = cy / px_per_cm_y;
        double dt = (*last_seen_t < 0) ? (1.0 / 15.0) : (now - *last_seen_t);
        if (dt <= 0)
            dt = 1.0 / 15.0;
        *last_seen_t = now;
        a->vel.x = (vx_px / px_per_cm_x) / dt;
        a->vel.y = (vy_px / px_per_cm_y) / dt;
        // the blob axis has no front, work out which end it is
        if (last_good_heading) {
            Vec2 raw = vec2_normalize((Vec2){dx / px_per_cm_x, dy / px_per_cm_y});
            Vec2 vel_for_heading = vec2_scale(a->vel, heading_vel_scale);
            a->heading = fix_heading_sign(raw, vel_for_heading, HEADING_SIGN_TRUST_CMPS, last_good_heading,
                                          heading_flip_streak, HEADING_FLIP_CONFIRM_FRAMES, dt);
        } else {
            a->heading.x = 0;
            a->heading.y = 0;
        }
    } else {
        (*lost_counter)++;
        a->lost_frames = *lost_counter;
        a->valid = 0;
        a->pos.x = 0;
        a->pos.y = 0;
        a->vel.x = 0;
        a->vel.y = 0;
        a->heading = last_good_heading ? *last_good_heading : (Vec2){0, 0};
    }
}

static Vec2 self_last_heading = {0, 0};
static int self_flip_streak = 0;
static Vec2 g_self_pos_cm = {0, 0};
static double g_px_per_cm_x = 0, g_px_per_cm_y = 0;
static int g_have_self_pos = 0;

// set our front end after self identification
void perception_force_self_heading(Vec2 heading) {
    if (vec2_len(heading) > 1e-6) {
        if (g_have_self_pos && g_px_per_cm_x > 0 && g_px_per_cm_y > 0) {
            Vec2 raw_cm = {heading.x / g_px_per_cm_x, heading.y / g_px_per_cm_y};
            Vec2 centre = {field_w_cm() / 2.0, field_h_cm() / 2.0};
            Vec2 seed = heading_seed_inward(raw_cm, g_self_pos_cm, centre, HEADING_INWARD_MIN_COS,
                                            HEADING_INWARD_MIN_DIST_CM);
            if (vec2_len(seed) > 1e-6) {
                int agrees = vec2_dot(seed, vec2_normalize(raw_cm)) > 0;
                fprintf(stderr, "[heading] start rule picked the heading sign, self id %s\n",
                        agrees ? "agreed" : "disagreed");
                self_last_heading = seed;
                self_flip_streak = 0;
                return;
            }
        }
        self_last_heading = vec2_normalize(heading);
        self_flip_streak = 0;
    }
}

// turn the blobs into positions in cm
void world_from_ai(struct RoboAI *ai, int sx, int sy, double now, World *out) {
    static int self_lost = 0, opp_lost = 0, ball_lost = 0;
    static double self_last_seen = -1, opp_last_seen = -1, ball_last_seen = -1;
    static Vec2 opp_last_heading = {0, 0};
    static int opp_flip_streak = 0;

    out->now = now;

    double px_per_cm_x = sx / field_w_cm();
    double px_per_cm_y = sy / field_h_cm();

    int self_seen = ai->st.selfID && ai->st.self;

    // how fast we could be moving given what we sent recently
    static double peak_cmd_v = 0.0;
    static double peak_t = -1.0;
    double dt_peak = (peak_t < 0) ? 0.0 : fmax(0.0, now - peak_t);
    peak_t = now;
    peak_cmd_v = fmax(fabs(g_last_cmd_v), peak_cmd_v - 90.0 * dt_peak);
    double self_max_speed = fmin(MAX_PLAUSIBLE_SPEED_CMPS, fmax(50.0, peak_cmd_v * 1.5 + 25.0));
    if (self_seen && ai->st.self) {
        g_self_pos_cm = (Vec2){ai->st.self->cx / px_per_cm_x, ai->st.self->cy / px_per_cm_y};
        g_px_per_cm_x = px_per_cm_x;
        g_px_per_cm_y = px_per_cm_y;
        g_have_self_pos = 1;
    }

    // first sighting, robots start facing into the field
    if (self_seen && vec2_len(self_last_heading) < 1e-6) {
        Vec2 raw_cm = {ai->st.sdx / px_per_cm_x, ai->st.sdy / px_per_cm_y};
        Vec2 pos_cm = {ai->st.self->cx / px_per_cm_x, ai->st.self->cy / px_per_cm_y};
        Vec2 centre = {field_w_cm() / 2.0, field_h_cm() / 2.0};
        Vec2 seed =
            heading_seed_inward(raw_cm, pos_cm, centre, HEADING_INWARD_MIN_COS, HEADING_INWARD_MIN_DIST_CM);
        if (vec2_len(seed) > 1e-6) {
            self_last_heading = seed;
            self_flip_streak = 0;
        }
    }
    fill_agent(&out->self, self_seen, ai->st.self ? ai->st.self->cx : 0, ai->st.self ? ai->st.self->cy : 0,
               ai->st.svx, ai->st.svy, ai->st.sdx, ai->st.sdy, now, &self_lost, &self_last_seen,
               &self_last_heading, &self_flip_streak, heading_cmd_scale(now), px_per_cm_x, px_per_cm_y,
               self_max_speed);

    fill_agent(&out->opp, ai->st.oppID && ai->st.opp, ai->st.opp ? ai->st.opp->cx : 0,
               ai->st.opp ? ai->st.opp->cy : 0, ai->st.ovx, ai->st.ovy, ai->st.odx, ai->st.ody, now,
               &opp_lost, &opp_last_seen, &opp_last_heading, &opp_flip_streak, 1.0, px_per_cm_x, px_per_cm_y,
               MAX_PLAUSIBLE_SPEED_CMPS);

    fill_agent(&out->ball, ai->st.ballID && ai->st.ball, ai->st.ball ? ai->st.ball->cx : 0,
               ai->st.ball ? ai->st.ball->cy : 0, ai->st.bvx, ai->st.bvy, ai->st.bdx, ai->st.bdy, now,
               &ball_lost, &ball_last_seen, NULL, NULL, 1.0, px_per_cm_x, px_per_cm_y,
               MAX_PLAUSIBLE_SPEED_CMPS);

    // field size and which goal is ours
    out->field_min.x = 0;
    out->field_min.y = 0;
    out->field_max.x = field_w_cm();
    out->field_max.y = field_h_cm();
    out->goal_width_cm = DEFAULT_GOAL_WIDTH_CM;

    double mid_y = field_h_cm() / 2.0;
    out->own_goal.y = mid_y;
    out->their_goal.y = mid_y;
    if (ai->st.side == 0) {
        out->own_goal.x = 0;
        out->their_goal.x = field_w_cm();
    } else {
        out->own_goal.x = field_w_cm();
        out->their_goal.x = 0;
    }
}

// write one blob into the log
static void fprint_blob(FILE *f, const char *tag, struct blob *b) {
    if (b) {
        fprintf(f,
                "%s[cx=%.1f cy=%.1f dx=%.3f dy=%.3f mx=%.3f my=%.3f size=%d "
                "bbox=(%d,%d,%d,%d) HSV=(%.1f,%.3f,%.3f)] ",
                tag, b->cx, b->cy, b->dx, b->dy, b->mx, b->my, b->size, b->x1, b->y1, b->x2, b->y2, b->H,
                b->S, b->V);
    } else {
        fprintf(f, "%s[null] ", tag);
    }
}

// one line per frame so we can replay a game afterwards
void world_log_frame(struct RoboAI *ai, int own_col, int ai_mode, int state, const World *world,
                     Motion motion, Vec2 staging, Vec2 aim) {
    // one file per run, opened on the first frame
    static FILE *f = NULL;
    static int opened = 0;
    if (!opened) {
        opened = 1;
        char fname[320];
        const char *dir = log_dir_get();
        if (dir && dir[0])
            snprintf(fname, sizeof(fname), "%s/world.log", dir);
        else
            snprintf(fname, sizeof(fname), "positions_%d_%d_%ld.log", own_col, ai_mode, (long)time(NULL));
        f = fopen(fname, "w");
        if (!f) {
            fprintf(stderr, "world_log_frame(): could not open %s for writing\n", fname);
            return;
        }
        fprintf(stderr, "Logging per-frame object positions to %s\n", fname);
    }
    if (!f)
        return;

    // then one line with everything we saw and sent
    double sent_l, sent_r;
    drive_get_last_power(&sent_l, &sent_r);

    fprintf(f,
            "t=%.3f state=%d "
            "self[valid=%d lost=%d pos=(%.2f,%.2f) vel=(%.2f,%.2f) heading=(%.3f,%.3f)] "
            "opp[valid=%d lost=%d pos=(%.2f,%.2f) vel=(%.2f,%.2f) heading=(%.3f,%.3f)] "
            "ball[valid=%d lost=%d pos=(%.2f,%.2f) vel=(%.2f,%.2f) heading=(%.3f,%.3f)] "
            "motion[v=%.2f w=%.3f] plan[staging=(%.2f,%.2f) aim=(%.2f,%.2f)] "
            "sent[prev_l=%.0f prev_r=%.0f] top_motor=%d ",
            world->now, state, world->self.valid, world->self.lost_frames, world->self.pos.x,
            world->self.pos.y, world->self.vel.x, world->self.vel.y, world->self.heading.x,
            world->self.heading.y, world->opp.valid, world->opp.lost_frames, world->opp.pos.x,
            world->opp.pos.y, world->opp.vel.x, world->opp.vel.y, world->opp.heading.x, world->opp.heading.y,
            world->ball.valid, world->ball.lost_frames, world->ball.pos.x, world->ball.pos.y,
            world->ball.vel.x, world->ball.vel.y, world->ball.heading.x, world->ball.heading.y, motion.v,
            motion.w, staging.x, staging.y, aim.x, aim.y, sent_l, sent_r, drive_get_aux_motor_state());
    fprint_blob(f, "blob_self", ai->st.self);
    fprint_blob(f, "blob_opp", ai->st.opp);
    fprint_blob(f, "blob_ball", ai->st.ball);
    fprintf(f, "\n");
    fflush(f);
}
