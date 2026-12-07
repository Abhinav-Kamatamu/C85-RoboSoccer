/***************************************************
 CSC C85 RoboSoccer, perception

 Builds a World out of struct AI_data for one frame. Pixels -> cm here -
 derived from sx/sy (the actual captured resolution) and
 DEFAULT_FIELD_W_CM/H_CM (config.h), not a separate hardcoded ratio:
 the corner calibration's homography always rectifies the field to fill
 the full captured frame, so that's the only conversion that's ever
 actually correct for whatever resolution/field size is in play.

 struct RoboAI is forward-declared, not included, so this header stays
 cheap to include from geometry/skills callers that only need World.
***************************************************/

#ifndef LOGIC_PERCEPTION_H
#define LOGIC_PERCEPTION_H

#include "world.h"
#include "config.h"

struct RoboAI;

// `now` is a seconds timestamp (use maintenant()), used simultaneously
// to turn per-frame pixel deltas into cm/s and as World.now for
// timeouts/dwell elsewhere.
// Tell perception what forward speed (cm/s, signed) was last commanded, so
// heading-sign disambiguation only trusts measured velocity while the bot is
// actually driving. Call from each adapter after the FSM step.
void perception_set_last_cmd_v(double v);

// Forces self's persistent heading-sign state (fix_heading_sign()'s own
// last_good_heading/flip_streak in world_from_ai(), NOT exposed
// otherwise) to the given direction. Built for id_bot()'s self-ID
// completion check (roboAI.c, AI_main()) - see that call site's own
// comment for why the existing dx/dy flip there doesn't actually reach
// anything persistent. No-op on a near-zero vector.
void perception_force_self_heading(Vec2 heading);

void world_from_ai(struct RoboAI *ai, int sx, int sy, double now, World *out);

// Appends one line per frame to "positions_<own_col>_<ai_mode>.log" (whuich is opened
// lazily on first call, in the process's current directory, and flushed every
// line) with EVERYTHING that might matter for diagnosing bad steering.
// Call once per frame from each mode's adapter, right after
// world_from_ai() and after the FSM step. own_col/
// ai_mode just tag the filename so different
// `roboSoccer <dev> <own_col> <ai_mode>` runs don't overwrite each other.
// Do note, MEGABYTES have been lost here, but it is what helped me see why
// we just kept rotationg previously. BUT the logs ARE a pain to read, so only
// use it as a LAST RESORT
// push_dir/steer_to/committed/dubins added 2026-12-01 - mode_soccer's own
// internal aim/plan state (same accessors fuzz_soccer.c's TraceEntry
// already uses in sim), so a REAL run's log can show what plan_ball_
// approach is actually targeting, not just where self ends up - added
// specifically to debug a real orbit-around-a-stale-target case where
// self circled ~60-70cm from the ball's actual (correctly tracked)
// position. mode_penalty/mode_chase pass {0,0}/{0,0}/0/0 (not a concept
// they have).
void world_log_frame(struct RoboAI *ai, int own_col, int ai_mode, int state,
                      const World *w, Motion motion, Vec2 staging, Vec2 aim,
                      Vec2 push_dir, Vec2 steer_to, int committed, int dubins);

// Brain state to append to the next world_log_frame() line (set it right before calling that).
typedef struct {
    int defence, role, phase, zone, own_at_low_x, pushing;
    const char *defence_name;
    Vec2 ball_est, ball_vel_filt, opp_vel_filt, self_pred, defence_steer, target;
    double psi_pred, opp_speed;
    char diag[420];                // full description of every state (brain_describe)
} WorldLogBrain;
void world_log_set_brain(const WorldLogBrain *b);

// Use this in the adapters instead of calling world_log_frame() directly, so
// the whole log can be switched off with ENABLE_FRAME_LOG (config.h).
#if ENABLE_FRAME_LOG
#define WORLD_LOG_FRAME(...) world_log_frame(__VA_ARGS__)
#else
#define WORLD_LOG_FRAME(...) ((void)0)
#endif

#endif
