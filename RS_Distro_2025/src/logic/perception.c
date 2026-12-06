#include "perception.h"
#include "../roboAI.h"
#include "config.h"
#include "vec2.h"
#include "gyro.h"
#include "drive.h"
#include <math.h>
#include <stdio.h>
#include <time.h>

static double g_last_cmd_v = 0;
void perception_set_last_cmd_v(double v) { g_last_cmd_v = v; }
// Sign of the commanded motion for the heading check, but only once that sign
// has been steady for HEADING_CMD_STEADY_S.
// 2026-12-04, from a real log: right after the brain reverses direction the
// robot is still moving the old way (delay + lag, 0.3-0.5 s), so velocity
// "disagreed" with the NEW command for >5 frames and the heading sign flipped;
// the brain then reversed again, and so on (179 flips in a 440 s run; the robot
// ran to the field edge at 50 cm/s while flip-flopping). Gating on steady
// commands cuts that to 16 on the same log (scripts/heading_sim.py).
static double heading_cmd_scale(double now) {
    static double steady_sign = 0, steady_since = -1e9;
    double cmd_sign = (fabs(g_last_cmd_v) >= HEADING_CMD_V_MIN_CMPS) ? (g_last_cmd_v > 0 ? 1.0 : -1.0) : 0.0;
    if (cmd_sign != steady_sign) {
        steady_sign = cmd_sign;
        steady_since = now;
    }
    return (now - steady_since >= HEADING_CMD_STEADY_S) ? steady_sign : 0.0;
}

// Gyro debug state for world_log_frame() - file-scope (not function-local
// to world_from_ai()) so the logger can read it without a second BT call
// (that would add MORE per-frame Bluetooth traffic, the opposite of what
// we want). use_gyro: env var opt-in. ready: synced to a trustworthy
// vision heading yet. last_read_ok: did THIS frame's gyro_read_rate()
// actually succeed (silent failures, e.g. the sanity-check rejection,
// were invisible before tonight). last_angle_deg: raw angle_s as-read,
// before GYRO_SIGN/offset are applied - lets us check the sign directly
// from logged data instead of guessing.
static int g_gyro_use = 0;
static int g_gyro_ready = 0;
static int g_gyro_last_read_ok = 0;
static double g_gyro_last_angle_deg = 0;
void perception_get_gyro_debug(int *use, int *ready, int *read_ok, double *raw_angle_deg) {
    *use = g_gyro_use;
    *ready = g_gyro_ready;
    *read_ok = g_gyro_last_read_ok;
    *raw_angle_deg = g_gyro_last_angle_deg;
}

void fill_agent(
    Agent *a, int seen, double cx, double cy, double vx_px,
    double vy_px, double dx, double dy, double now, int *lost_counter,
    double *last_seen_t, Vec2 *last_good_heading, int *heading_flip_streak,
    double heading_vel_scale, double px_per_cm_x, double px_per_cm_y,
    double max_plausible_speed_cmps
) {
    if (seen && *last_seen_t >= 0) {
        double dt_check = now - *last_seen_t;
        if (dt_check > 0) {
            double implied_speed =
                vec2_len((Vec2){vx_px / px_per_cm_x, vy_px / px_per_cm_y}) / dt_check;
            if (implied_speed > max_plausible_speed_cmps) seen = 0;
        }
    }

    if (seen) {
        // We've seen it, so this object is not lost
        *lost_counter = 0;
        a->lost_frames = 0;
        // We know where we are for this frame, so +1 to the counter
        a->valid = 1;
        // update our state variables using physics
        a->pos.x = cx / px_per_cm_x;
        a->pos.y = cy / px_per_cm_y;
        // vx_px/vy_px are the raw pixel delta since THIS agent was last
        // seen, which can span more than one frame if it was briefly lost. So
        // dt has to be "time since we last actually saw this agent," not
        // "time since the last call to world_from_ai"
        double dt = (*last_seen_t < 0) ? (1.0 / 15.0) : (now - *last_seen_t);
        if (dt <= 0) dt = 1.0 / 15.0; // bad/repeated timestamp guard
        *last_seen_t = now;
        // TODO: We might not always be able to trust this. Maybe we should
        // have some sort of small physics sim that predicts actions but accepts
        // corrections
        a->vel.x = (vx_px / px_per_cm_x) / dt;
        a->vel.y = (vy_px / px_per_cm_y) / dt;
        if (last_good_heading) {
            // dx/dy is the shape-axis direction in RECTIFIED PIXEL space,
            // but pos/vel/target bearings are in cm: the homography fills
            // the whole sx x sy frame whatever the field's aspect, so
            // px/cm differs in x and y (lab board: 7.5 vs 6.3). Convert the
            // direction into cm space too, or heading and bearing disagree
            // by up to several degrees everywhere off the axes.
            Vec2 raw = vec2_normalize((Vec2){dx / px_per_cm_x, dy / px_per_cm_y});
            // heading_vel_scale => +1 trust vel as-is, -1 we are reversing (vel
            // should be OPPOSITE heading), 0 don't trust vel at all.
            Vec2 vel_for_heading = vec2_scale(a->vel, heading_vel_scale);
            a->heading = fix_heading_sign(raw, vel_for_heading, HEADING_SIGN_TRUST_CMPS,
                                           last_good_heading, heading_flip_streak,
                                           HEADING_FLIP_CONFIRM_FRAMES, dt);
        } else {
            a->heading.x = 0;
            a->heading.y = 0;
        }
    } else {
        // We are in fact, lost
        (*lost_counter)++;
        a->lost_frames = *lost_counter;
        // So we have no valid frames where we know where we are
        a->valid = 0;
        // We know absolutely nothing about our bot this frame. Do not pretend to
        a->pos.x = 0;
        a->pos.y = 0;
        a->vel.x = 0;
        a->vel.y = 0;
        // Persist the last known heading through a dropout instead of
        // zeroing it.
        a->heading = last_good_heading ? *last_good_heading : (Vec2){0, 0};
    }
}

// self's heading-sign state, promoted to file scope (was function-local
// to world_from_ai() below) so id_bot() (roboAI.c) can force-correct it
// right after self-ID - see perception_force_self_heading()'s own
// comment for why that's needed. opp doesn't need this, stays local.
static Vec2 self_last_heading = {0, 0};
static int self_flip_streak = 0;

// id_bot() (roboAI.c, starter code marked DO NOT CHANGE) drives straight
// for exactly 5 frames to establish initial heading, but declares a set
// of oldX/oldY/dist variables for a position-delta check that the
// function never actually uses - heading comes entirely from the same
// per-frame fix_heading_sign() used in normal play, which needs
// HEADING_FLIP_CONFIRM_FRAMES (5) consecutive frames of velocity
// disagreement to correct a wrong first guess. Self-ID provides AT MOST
// 5 frames total (fewer once the first frame is spent just getting a
// position), so there's a genuine, confirmed-possible window where a bad
// coin-flip first guess (fix_heading_sign has no prior to check against
// on frame 1 - raw blob shape alone is +-180deg ambiguous) can never get
// corrected before self-ID calls itself done. Found 2026-12-03 from a
// real match: self drove in a straight, UN-ambiguous line the entire
// time (motion.v>0 continuously, no rotation), heading tracked smoothly
// with no internal discontinuity, yet stayed 180deg backward from real
// motion the whole time - consistent with a bad sign baked in at self-ID
// and never revisited since nothing about it ever looked discontinuous
// enough to trigger a correction.
//
// This does what id_bot()'s unused oldX/oldY/dist variables were clearly
// meant to: directly set the heading from the ACTUAL position delta
// over the whole straight-line drive (a real displacement, immune to
// the single-frame blob-shape ambiguity), bypassing the slow debounce
// entirely for this one foundational moment. id_bot() itself is starter
// code marked DO NOT CHANGE, so this lives here instead and gets called
// from roboAI.c right after self-ID completes.

// Last known self position (cm) and pixel scale, kept so
// perception_force_self_heading() can apply the inward-start rule (set in world_from_ai).
static Vec2 g_self_pos_cm = {0, 0};
static double g_px_per_cm_x = 0, g_px_per_cm_y = 0;
static int g_have_self_pos = 0;

void perception_force_self_heading(Vec2 heading) {
    if (vec2_len(heading) > 1e-6) {
        // 2026-12-04: the heading handed over by id_bot()'s check uses the
        // blob's motion vector, but the 5-frame nudge usually ends before the
        // robot has visibly moved (command delay ~0.12 s), so that sign is a
        // coin flip - and it OVERWROTE the inward-start prior seeded in
        // world_from_ai (found in the logs: in 5 of 6 ident runs started away
        // from a corner the logged heading pointed at the TAIL for the whole
        // run; the Dec 3 logs, before the prior existed, were mostly right).
        // Rule (user): at the start we always face inward. When that rule is
        // decisive at the current position it wins over the raw sign.
        if (g_have_self_pos && g_px_per_cm_x > 0 && g_px_per_cm_y > 0) {
            Vec2 raw_cm = {heading.x / g_px_per_cm_x, heading.y / g_px_per_cm_y};
            Vec2 centre = {field_w_cm() / 2.0, field_h_cm() / 2.0};
            Vec2 seed = heading_seed_inward(raw_cm, g_self_pos_cm, centre,
                                            HEADING_INWARD_MIN_COS, HEADING_INWARD_MIN_DIST_CM);
            if (vec2_len(seed) > 1e-6) {
                int agrees = vec2_dot(seed, vec2_normalize(raw_cm)) > 0;
                fprintf(stderr, "[heading] start rule (face inward) decides the heading sign; self-ID's own sign %s it\n",
                        agrees ? "agreed with" : "DISAGREED with (overridden)");
                self_last_heading = seed;
                self_flip_streak = 0;
                return;
            }
            fprintf(stderr, "[heading] start rule not decisive here (near the centre or sideways): "
                            "keeping self-ID's sign - the motion check will correct it after the first drive\n");
        }
        self_last_heading = vec2_normalize(heading);
        self_flip_streak = 0;
    }
}

void world_from_ai(struct RoboAI *ai, int sx, int sy, double now, World *out) {
    static int self_lost = 0, opp_lost = 0, ball_lost = 0;
    static double self_last_seen = -1, opp_last_seen = -1, ball_last_seen = -1;
    static Vec2 opp_last_heading = {0, 0};
    static int opp_flip_streak = 0;
    static double self_last_tick = -1;

    out->now = now;

    // Pixels per cm isn't a fixed camera property - the corner calibration
    // (imageCapture.c's homography) always rectifies the field to fill the
    // FULL captured frame (sx x sy), whatever that actually is, not a fixed
    // size. So this ratio is only ever correct if it's derived from the
    // same sx/sy/field-size the rest of the calibration already uses, not
    // a separately-chosen number - confirmed those had drifted ~6% out of
    // sync (sx/DEFAULT_FIELD_W_CM = 1280/160.9 = 7.96, vs the old hardcoded
    // 7.5), silently skewing every cm-based reading the AI makes. Deriving
    // it here also means a different field size or camera resolution is
    // just handled, not a second constant to remember to re-tune.
    double px_per_cm_x = sx / field_w_cm();
    double px_per_cm_y = sy / field_h_cm();

    int self_seen = ai->st.selfID && ai->st.self;
    double tick_dt = (self_last_tick < 0) ? 0 : (now - self_last_tick);
    self_last_tick = now;

    // Fill out the fields of our agents for each different object
    //
    // self's own plausibility ceiling scales with whatever speed was
    // actually commanded last frame (g_last_cmd_v), instead of the flat
    // MAX_PLAUSIBLE_SPEED_CMPS (150) used below for opp/ball. Found
    // 2026-12-03: that flat ceiling has to stay loose enough to allow
    // P_STRIKE's real ~100cm/s bursts, which made it USELESS for
    // catching a decoy-blob jump during any of the far slower states
    // (P_GOTO_STAGING tops out at 30) - confirmed directly from a real
    // log, a 123cm jump in 1.3s (~93.5cm/s, physically impossible at
    // GOTO_STAGING's real speed) sailed under the 150 ceiling and got
    // accepted as genuine, sending the AI off to navigate from a
    // fictitious position near the opposite corner of the field. Scaling
    // with g_last_cmd_v is mode-agnostic (no need to hardcode which
    // states count as "fast" - whichever mode's adapter last called
    // perception_set_last_cmd_v() already says so) and self-adjusts:
    // tight during slow states, automatically loosens for P_STRIKE/
    // P_UNSTICK's own real fast bursts.
    // 2026-12-03 (lab logs): this used to key off the LAST command only, with
    // a 20cm/s floor. Real speeds are now 30-55cm/s and the FSM cuts v to 0
    // for pivots/lost frames, so a robot still coasting at ~28cm/s (median
    // measured) was rejected as an "implausible jump" - 55% of all self-
    // dropouts in the lab logs (~588 of 1065 in 20261203_181510) were NORMAL
    // blobs (size 6000-7000) rejected this way. Use a decaying PEAK of the
    // recent command instead, with a floor that still catches the 94cm/s
    // decoy jump this check was added for.
    static double peak_cmd_v = 0.0;
    static double peak_t = -1.0;
    {
        double dt_peak = (peak_t < 0) ? 0.0 : fmax(0.0, now - peak_t);
        peak_t = now;
        peak_cmd_v = fmax(fabs(g_last_cmd_v), peak_cmd_v - 90.0 * dt_peak);   // decays at 90 cm/s per second
    }
    double self_max_speed = fmin(MAX_PLAUSIBLE_SPEED_CMPS,
                                  fmax(50.0, peak_cmd_v * 1.5 + 25.0));
    // Start-of-game prior: fix_heading_sign() has NO prior on the very first
    // call (last_good = {0,0}) and just takes the blob axis as-is, a coin flip
    // (a bad first sign stayed 180 deg backward for a whole match on
    // 2026-12-03). If there is no committed heading yet, seed it from the
    // inward-facing start rule; the normal velocity-disagreement debounce (and
    // perception_force_self_heading after self-ID) can still flip it if the
    // first real motion contradicts it.
    if (self_seen && ai->st.self) {
        g_self_pos_cm = (Vec2){ai->st.self->cx / px_per_cm_x, ai->st.self->cy / px_per_cm_y};
        g_px_per_cm_x = px_per_cm_x;
        g_px_per_cm_y = px_per_cm_y;
        g_have_self_pos = 1;
    }
    if (self_seen && vec2_len(self_last_heading) < 1e-6) {
        Vec2 raw_cm = {ai->st.sdx / px_per_cm_x, ai->st.sdy / px_per_cm_y};
        Vec2 pos_cm = {ai->st.self->cx / px_per_cm_x, ai->st.self->cy / px_per_cm_y};
        Vec2 centre = {field_w_cm() / 2.0, field_h_cm() / 2.0};
        Vec2 seed = heading_seed_inward(raw_cm, pos_cm, centre, HEADING_INWARD_MIN_COS, HEADING_INWARD_MIN_DIST_CM);
        if (vec2_len(seed) > 1e-6) {
            self_last_heading = seed;
            self_flip_streak = 0;
        }
    }
    fill_agent(
        &out->self, self_seen,
        ai->st.self ? ai->st.self->cx : 0,
        ai->st.self ? ai->st.self->cy : 0,
        ai->st.svx, ai->st.svy, ai->st.sdx,
        ai->st.sdy, now, &self_lost, &self_last_seen, &self_last_heading,
        &self_flip_streak,
        heading_cmd_scale(now),
        px_per_cm_x, px_per_cm_y, self_max_speed
    );

    // Gyro wired up 2026-12-03 (physical port 3). Was opt-in-only and
    // used ONLY as a fallback during a vision dropout - BT_read_gyro()
    // used to have no socket timeout, so with no gyro connected every
    // call hung the one serialized BT thread forever. That root cause is
    // now fixed at the socket level (API/btcomm.c's BT_open(), same
    // night), so this is safe to lean on harder. More importantly: the
    // dropout-only fallback never touched the DOMINANT real bug all
    // night - fix_heading_sign() picking the wrong sign of a still-
    // VALID (self.valid=1) vision reading, not a dropout. A gyro sidesteps
    // that whole problem: it measures real rotation directly, with no
    // 180-degree blob-axis ambiguity to resolve every frame. Still
    // opt-in via ROBOSOCCER_USE_GYRO=1 (no gyro before tonight).
    static int use_gyro = -1;
    if (use_gyro < 0) {
        const char *e = getenv("ROBOSOCCER_USE_GYRO");
        use_gyro = (e && e[0] == '1') ? 1 : 0;
        g_gyro_use = use_gyro;
    }
    (void)tick_dt; // no longer used for manual rate-integration below
    static int gyro_ready = 0;
    static double gyro_heading_deg_at_reset = 0;
    if (use_gyro && !gyro_ready && self_seen) {
        // Sync once a trustworthy vision heading exists (not a fake
        // (0,0) dropout heading) - zero the gyro's reference right here
        // so its *angle_s* becomes "degrees turned since this instant,"
        // then anchor that to whatever vision currently (correctly, we
        // assume) reports as the absolute heading.
        gyro_zero();
        gyro_heading_deg_at_reset = rad_to_deg(angle_of(out->self.heading));
        gyro_ready = 1;
        g_gyro_ready = 1;
    }
    if (use_gyro && gyro_ready) {
        double angle_s;
        double rate_deg_s;
        g_gyro_last_read_ok = gyro_read_rate(&angle_s, &rate_deg_s);
        if (g_gyro_last_read_ok) {
            g_gyro_last_angle_deg = angle_s;
            double heading_deg = gyro_heading_deg_at_reset + GYRO_SIGN * angle_s;
            out->self.heading = (Vec2){cos(deg_to_rad(heading_deg)), sin(deg_to_rad(heading_deg))};
            self_last_heading = out->self.heading; // keep fix_heading_sign's prior in sync
            self_flip_streak = 0; // streak was counted against the now-stale prior
        }
    }

    fill_agent(
        &out->opp, ai->st.oppID && ai->st.opp,
        ai->st.opp ? ai->st.opp->cx : 0,
        ai->st.opp ? ai->st.opp->cy : 0,
        ai->st.ovx, ai->st.ovy, ai->st.odx,
        ai->st.ody, now, &opp_lost, &opp_last_seen, &opp_last_heading,
        &opp_flip_streak, 1.0, px_per_cm_x, px_per_cm_y,
        MAX_PLAUSIBLE_SPEED_CMPS
    );

    fill_agent(
        &out->ball, ai->st.ballID && ai->st.ball,
        ai->st.ball ? ai->st.ball->cx : 0,
        ai->st.ball ? ai->st.ball->cy : 0,
        ai->st.bvx, ai->st.bvy, ai->st.bdx,
        ai->st.bdy, now, &ball_lost, &ball_last_seen, NULL, NULL, 1.0,
        px_per_cm_x, px_per_cm_y, MAX_PLAUSIBLE_SPEED_CMPS
    );

    // This is our model of the field
    out->field_min.x = 0;
    out->field_min.y = 0;
    out->field_max.x = field_w_cm();
    out->field_max.y = field_h_cm();
    out->goal_width_cm = DEFAULT_GOAL_WIDTH_CM;

    double mid_y = field_h_cm() / 2.0;
    out->own_goal.y = mid_y;
    out->their_goal.y = mid_y;
    // Store where the position of our goal and the opposing teams goal is
    // based on what side of the field our goal is on
    if (ai->st.side == 0) {
        out->own_goal.x = 0;
        out->their_goal.x = field_w_cm();
    } else {
        out->own_goal.x = field_w_cm();
        out->their_goal.x = 0;
    }
}

// Raw blob data (shape-axis direction dx/dy, motion-vector
// direction mx/my, pixel position/size/bbox/colour) for one agent, raw
// relative to fix_heading_sign(), which is what turns dx/dy into World's
// heading. "null" if this agent has no current blob (not seen this frame).
void fprint_blob(FILE *f, const char *tag, struct blob *b) {
    if (b) {
        fprintf(f,
            "%s[cx=%.1f cy=%.1f dx=%.3f dy=%.3f mx=%.3f my=%.3f size=%d "
            "bbox=(%d,%d,%d,%d) HSV=(%.1f,%.3f,%.3f)] ",
            tag, b->cx, b->cy, b->dx, b->dy, b->mx, b->my, b->size,
            b->x1, b->y1, b->x2, b->y2, b->H, b->S, b->V);
    } else {
        fprintf(f, "%s[null] ", tag);
    }
}

// Declared in imagecapture/imageCapture.h; forward-declared here directly
// instead of including that header, which pulls in GL/video capture deps
// this file has no other reason to need.
extern const char *log_dir_get(void);

static WorldLogBrain g_log_brain;
static int g_log_brain_set = 0;
void world_log_set_brain(const WorldLogBrain *b) {
    g_log_brain = *b;
    g_log_brain_set = 1;
}

void world_log_frame(struct RoboAI *ai, int own_col, int ai_mode, int state,
                      const World *w, Motion motion, Vec2 staging, Vec2 aim,
                      Vec2 push_dir, Vec2 steer_to, int committed, int dubins) {
    static FILE *f = NULL;
    static int opened = 0;
    if (!opened) {
        opened = 1;
        char fname[320];
        const char *dir = log_dir_get();
        if (dir && dir[0]) {
            // Lives next to this run's camera frames (.local/logs/<timestamp>/),
            // not the process's working directory - one run, one directory,
            // one world.log, nothing to overwrite or hunt for separately.
            snprintf(fname, sizeof(fname), "%s/world.log", dir);
        } else {
            // Fallback for anything that calls this without having gone through
            // imageCaptureStartup() first (e.g. a future standalone test).
            snprintf(fname, sizeof(fname), "positions_%d_%d_%ld.log", own_col, ai_mode,
                     (long)time(NULL));
        }
        f = fopen(fname, "w");
        if (!f) {
            fprintf(stderr, "world_log_frame(): could not open %s for writing\n", fname);
            return;
        }
        fprintf(stderr, "Logging per-frame object positions to %s\n", fname);
    }
    if (!f) return;

    // Wheel powers actually sent for the previous frame (this frame's are not
    // decided until drive_set(), which runs right after this call).
    double sent_l, sent_r;
    drive_get_last_power(&sent_l, &sent_r);

    fprintf(f,
        "t=%.3f state=%d "
        "self[valid=%d lost=%d pos=(%.2f,%.2f) vel=(%.2f,%.2f) heading=(%.3f,%.3f)] "
        "opp[valid=%d lost=%d pos=(%.2f,%.2f) vel=(%.2f,%.2f) heading=(%.3f,%.3f)] "
        "ball[valid=%d lost=%d pos=(%.2f,%.2f) vel=(%.2f,%.2f) heading=(%.3f,%.3f)] "
        "raw_self[sdx=%.3f sdy=%.3f smx=%.3f smy=%.3f] "
        "raw_opp[odx=%.3f ody=%.3f omx=%.3f omy=%.3f] "
        "raw_ball[bdx=%.3f bdy=%.3f bmx=%.3f bmy=%.3f] "
        "motion[v=%.2f w=%.3f] plan[staging=(%.2f,%.2f) aim=(%.2f,%.2f)] "
        "plan2[push_dir=(%.3f,%.3f) steer_to=(%.2f,%.2f) committed=%d dubins=%d] "
        "sent[prev_l=%.0f prev_r=%.0f] top_motor=%d "
        "gyro[use=%d ready=%d read_ok=%d raw_angle_deg=%.2f] ",
        w->now, state,
        w->self.valid, w->self.lost_frames, w->self.pos.x, w->self.pos.y,
        w->self.vel.x, w->self.vel.y, w->self.heading.x, w->self.heading.y,
        w->opp.valid, w->opp.lost_frames, w->opp.pos.x, w->opp.pos.y,
        w->opp.vel.x, w->opp.vel.y, w->opp.heading.x, w->opp.heading.y,
        w->ball.valid, w->ball.lost_frames, w->ball.pos.x, w->ball.pos.y,
        w->ball.vel.x, w->ball.vel.y, w->ball.heading.x, w->ball.heading.y,
        ai->st.sdx, ai->st.sdy, ai->st.smx, ai->st.smy,
        ai->st.odx, ai->st.ody, ai->st.omx, ai->st.omy,
        ai->st.bdx, ai->st.bdy, ai->st.bmx, ai->st.bmy,
        motion.v, motion.w, staging.x, staging.y, aim.x, aim.y,
        push_dir.x, push_dir.y, steer_to.x, steer_to.y, committed, dubins,
        sent_l, sent_r, drive_get_aux_motor_state(),
        g_gyro_use, g_gyro_ready, g_gyro_last_read_ok, g_gyro_last_angle_deg
    );
    fprint_blob(f, "blob_self", ai->st.self);
    fprint_blob(f, "blob_opp", ai->st.opp);
    fprint_blob(f, "blob_ball", ai->st.ball);
    if (g_log_brain_set) {
        const WorldLogBrain *b = &g_log_brain;
        fprintf(f,
            "brain[defence=%s role=%d phase=%d zone=%d own_low_x=%d pushing=%d ball_est=(%.2f,%.2f) "
            "ball_vf=(%.2f,%.2f) opp_vf=(%.2f,%.2f) self_pred=(%.2f,%.2f) psi_pred=%.3f opp_speed=%.1f "
            "target=(%.2f,%.2f) steer=(%.2f,%.2f)] ",
            b->defence_name ? b->defence_name : "?", b->role, b->phase, b->zone, b->own_at_low_x, b->pushing,
            b->ball_est.x, b->ball_est.y, b->ball_vel_filt.x, b->ball_vel_filt.y, b->opp_vel_filt.x, b->opp_vel_filt.y,
            b->self_pred.x, b->self_pred.y, b->psi_pred, b->opp_speed, b->target.x, b->target.y,
            b->defence_steer.x, b->defence_steer.y);
        fprintf(f, "diag[%s] ", b->diag);
    }
    fprintf(f, "\n");
    fflush(f);
}
