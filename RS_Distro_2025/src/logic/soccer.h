/***************************************************
 CSC C85 RoboSoccer - soccer brain (NewPlan): world -> ballmem -> role -> plan -> controller -> Motion

 Pure (no BT, no I/O): brain_step() takes the World and returns the Motion for this frame, so the whole chain runs offline against a toy
 robot (.local/new/tests/test_brain_sim.c). Controller constants are PLACEHOLDERS (config.h "controllers") until the calibration run.
 Phases of an attack: TRANSIT (follow the planned waypoints, forward or reverse legs) -> ALIGN (pivot to the approach heading at the strike pose)
 -> STRIKE (pure pursuit along the shot line, contact detected from the ball moving) -> FOLLOW (brief stop) -> replan.
***************************************************/
#ifndef LOGIC_SOCCER_H
#define LOGIC_SOCCER_H

#include "world.h"
#include "plan.h"
#include "ballmem.h"
#include "role.h"
#include "mpc.h"
#include "abfilter.h"
#include "defence.h"
#include "blitz.h"
#include "guard.h"

typedef enum { PHASE_TRANSIT = 0, PHASE_ALIGN, PHASE_STRIKE, PHASE_FOLLOW } Phase;

// NOTE: the field order is the original one (only names and grouping comments changed), so the memory layout is unchanged.
typedef struct {
    RoleState role;
    BallMem ball_mem;

    // ---- current plan ----
    Plan plan;
    int have_plan;
    Vec2 plan_ball;               // ball position the plan was made for
    double plan_cost, plan_t;

    // ---- attack phase state ----
    Phase phase;
    double phase_t;               // time the current phase started
    int wp_index;                 // waypoint being driven to (waypoint driver)
    int gear;                     // +1 forward, -1 reverse
    int align_ok;                 // consecutive aligned frames in PHASE_ALIGN
    Vec2 strike_ball_start;       // ball position when the strike started (contact = it moved)
    int in_contact;
    double contact_t;

    // ---- wall trap (ball pinned against a wall) ----
    int trap_stage, trap_mid, trap_flick;
    double trap_sign, trap_target, trap_t, trap_progress_dist, trap_progress_t, trap_last_psi, trap_turn_t;

    // ---- smooth approach path (self -> waypoints -> gate -> strike pose), followed with a leading carrot point ----
    Vec2 path[PLAN_MAX_WP + 12];
    int n_path, path_seg, curve_ok;
    double path_ext;              // length of the virtual extension beyond the strike pose
    double path_rem;              // path length left
    int orbit_sign;               // latched orbit direction of the vector field (+1/-1, 0 = not chosen)
    int reverse_in;               // the last leg is driven backwards into the strike pose
    int reverse_in_from;          // path segment where the reverse-in leg starts

    // ---- stall recovery ----
    Vec2 stall_ref;
    double stall_t0, recover_until;
    double stall_heading;

    double last_self_t;
    Motion last_motion;

    // ---- opponent ----
    double opp_speed;             // opponent speed assumed by the planner / roles (cm/s): estimated from what the opponent
                                  // has actually done (opp_vmax) unless fixed by ROBO_OPP_SPEED
    int opp_speed_fixed;
    // adaptive speed estimate state
    double opp_vmax, opp_sample_t;
    Vec2 opp_sample_pos;
    double opp_speed_samples[3];
    int opp_n_samples;
    double opp_est_t;
    // memory through short vision dropouts
    Vec2 opp_last, opp_last_vel;
    double opp_last_t;
    int opp_seen;

    // ---- online gain adaptation ----
    // v_gain / w_gain = achieved / commanded (forward speed, turn rate); commands are divided by them
    // (clamped), so a wrong calibration constant (or battery drift) is corrected from measured motion.
    // Running regression of achieved vs lag-filtered command over clean frames, with forgetting.
    double v_gain, w_gain;
    int adapt_on;
    double last_override_t;
    Vec2 last_pos;
    double last_psi;
    int have_last_pose;
    double v_cmd_filt, w_cmd_filt;
    double sum_vv, sum_va, sum_ww, sum_wa;
    // pose history (last 5 frames) for central differences
    double hist_t[5];
    Vec2 hist_pos[5];
    double hist_psi[5];
    int hist_count;
    double hist_last_t;

    // ---- no-plan fallback patience: after holding off because the opponent is on the ball, try anyway ----
    double fallback_hold_t0, fallback_force_until;

    // ---- swinger ----
    int swing_stage;              // 0 idle, 1 kicking, 2 pause, 3 returning home
    int swing_out;                // power to send when swing_new (modes.c sends it to the swinger motor)
    int swing_new;
    double swing_t, swing_carry_until;
#define HIT_HIST 24
    // heading history for the launch-direction estimate (hit_direction): raw vision heading and commanded turn rate
    double vh_t[HIT_HIST], vh_psi[HIT_HIST], cw_t[HIT_HIST], cw_w[HIT_HIST];
    int vh_i, cw_i, hit_off_init;
    double hit_off_deg, kick_pred_dir;
    int tp_gear;            // time-optimal planner: committed gear (+1/-1) and since when
    double fire_relax;      // how far the kick gates had been relaxed when the last kick was commanded (0 strict .. 1)
    double tp_handover, tp_handover_off;   // time of the last planner hand-over to STRIKE and the heading offset it believed it had
    double cap_phase_t; int cap_state;   // capture through the funnel tips: 0 centring, 1 inside, 2 backing off
    Blitz blitz; int blitz_active;
    Guard guard; int guard_active;
    double recover_v;                  // back-off speed, fixed when the stall is detected
    int stall_frames, stall_driving;   // frames in the stall window / with a real drive command
    // ---- kickoff charge (soccer.c) ----
    double last_step_t;           // last brain_step: a gap means play was just (re)started
    double kick_arm_t, charge_t0; Vec2 charge_ball;
    double kf_psi, kf_p, kf_t;   // heading Kalman filter (motor commands + camera)
    int tp_calls, tp_found; // how often it was asked, and how often it found a route (a planner that silently fails falls back to the old approach)
    double tp_gear_t;

    Vec2 plan_opp;                // opponent position the plan was made for
    Vec2 clear_ref;               // ball-clear watchdog: where the robot was when the filter started overriding

    // ---- adaptive swinger aim bias: tracking of the last direct kick ----
    Vec2 kick_aim, kick_launch_pos, kick_prev_pos;
    double swing_bias;            // current bias estimate (degrees)
    double kick_t, kick_head_err, kick_launch_t, kick_prev_t;
    int swing_bias_init, kick_tracking, kick_have_launch, kick_have_prev;

    int plan_opp_valid;
    int plan_category;            // debug: 1 curved, 2 leg too short, 3 turn too big, 4 samples blocked, 5 reverse-in

    // ---- ball-clear deadlock watchdog ----
    double clear_t0, clear_off_until;

    AbFilter ab_ball, ab_opp;     // alpha-beta trackers: smoothed velocity of the ball / opponent
    MpcState mpc;                 // receding-horizon approach controller state (command history / modelled speed)

    // ---- no-plan fallback: GOTO -> PUSH -> BACK (never idle) ----
    int fallback_phase;
    double fallback_t;
    int fallback_tries;

    // ---- defence FSM (defence.c) ----
    DefenceFsm defence;
    int defence_was_active;

    int trap_fix, trap_fix_sign, trap_tries;
    double trap_fix_t, trap_fix_prog_t, trap_fix_psi, trap_near_t, trap_away_t;
    Vec2 trap_fix_pos, trap_try_ball;
} Brain;

typedef struct {
    Role role;
    Phase phase;
    PlanKind plan_kind;
    BallState ball_state;
    int zone;
    int recovering;
    int fallback;
    int defence;                  // DefenceStateId (DEF_IDLE = not defending)
    Vec2 target;
    // extra frame-log info
    Vec2 ball_est;                // ball estimate used by the brain (ballmem)
    Vec2 ball_vel_filt;           // alpha-beta filtered ball velocity
    Vec2 opp_vel_filt;
    Vec2 self_pred;               // predicted axle position used for control
    double psi_pred;              // predicted heading used for control
    int own_at_low_x;             // 1: our goal is at the low-x end
    double opp_speed;             // opponent speed assumed this frame
    Vec2 defence_steer;           // point the defence FSM actually steered at
    int defence_pushing;
    // per-frame diagnostics of every other state / filter
    int approach;                 // TRANSIT driver: 0 none, 1 MPC, 2 vector field, 3 curved path, 4 waypoints, 5 time path
    int recover_kind;             // 0 none, 1 outside allowed area, 2 stall recovery, 3 lost-self recovery
    int ball_clear_active;        // ball-clear filter changed the command
    int overlap_active;           // body-overlap reflex fired
    int wall_limited;             // wall safety filter: 1 speed capped, 2 stopped
    int swing_stage, trap_stage, fallback_phase, fallback_tries;
    int trap_kind, trap_tries, trap_fix;
    double plan_t_us, ball_sigma, ball_age, v_gain, w_gain;
} BrainDbg;

void brain_init(Brain *b);
void brain_step(Brain *b, const World *w, Motion *out, BrainDbg *dbg);

// One-line description of EVERY discrete state of the brain this frame (role, zone, ball belief, plan kind,
// attack phase, TRANSIT driver, fallback, wall trap, defence FSM, recovery, swinger, active safety filters).
// Only discrete values, so the string changes exactly when some state changes.
void brain_describe(const BrainDbg *d, char *buf, int n);

#endif
