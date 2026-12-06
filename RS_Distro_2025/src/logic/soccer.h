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

typedef enum { PH_TRANSIT = 0, PH_ALIGN, PH_STRIKE, PH_FOLLOW } Phase;

typedef struct {
    RoleState role; BallMem mem;
    Plan plan; int have_plan; Vec2 plan_ball; double plan_cost, plan_t;
    Phase phase; double phase_t; int wp_i, gear, align_ok;
    Vec2 strike_ball0; int contact; double contact_t;
    int trap_stage, trap_mid, trap_flick; double trap_sign, trap_target, trap_t, trap_prog_d, trap_prog_t, trap_last_psi, trap_turn_t;
    Vec2 path[PLAN_MAX_WP + 12]; int npath, seg, curve_ok; double path_ext, path_rem; int orb_sign, rev_in, rev_from;   // orb_sign: latched orbit direction of the vector field (+1/-1, 0 = not chosen)   // smooth approach path (self -> waypoints -> gate -> strike pose), followed with a leading carrot point
    Vec2 stall_ref; double stall_t0, recover_until; double stall_heading;
    double last_self_t; Motion last_motion;
    double opp_speed;     // opponent speed assumed by the planner / roles (cm/s): estimated from what the opponent has actually done (opp_vmax) unless fixed by ROBO_OPP_SPEED
    int opp_speed_fixed; double opp_vmax, opp_s0t; Vec2 opp_s0p; double opp_vs[3]; int opp_nvs; double opp_est_t;   // adaptive estimate state
    Vec2 opp_last, opp_last_vel; double opp_last_t; int opp_seen;   // opponent memory through short vision dropouts
    // online gain adaptation: kv/kw = achieved / commanded (forward speed, turn rate); commands are divided by them (clamped), so a wrong calibration constant
    // (or battery drift) is corrected from measured motion. Running regression of achieved vs lag-filtered command over clean frames, with forgetting.
    double kv, kw; int adapt_on;
    double last_override_t; Vec2 last_pos; double last_psi; int have_last_pose; double v_f, w_f, S_vv, S_va, S_ww, S_wa; double h_t[5]; Vec2 h_p[5]; double h_psi[5]; int h_n; double h_last_t;
    double fb_hold_t0, fb_force_until;          // patience: after holding off because the opponent is on the ball, try anyway
    int swing_stage, swing_out, swing_new; double swing_t, swing_carry_until; Vec2 plan_opp, bc_ref, kk_aim, kk_p0, kk_pp; double sb_deg, kk_t, kk_he, kk_t0, kk_pt; int sb_init, kk_on, kk_have0, kk_pv;   // adaptive swinger bias state
     int plan_opp_valid, plan_cat; double bc_t0, bc_off_until;   // bc_*: ball-clear deadlock watchdog   // plan_cat (debug): 1 curved, 2 leg too short, 3 turn too big, 4 samples blocked   // swinger sequence: 0 idle, 1 kicking, 2 pause, 3 returning home; swing_out = power to send when swing_new (modes.c sends it to the swinger motor)
    AbFilter ab_ball, ab_opp;                   // alpha-beta trackers: smoothed velocity of the ball / opponent
    MpcState mpc;                               // receding-horizon approach controller state (command history / modelled speed)
    int fb_phase; double fb_t; int fb_tries;   // no-plan fallback: GOTO -> PUSH -> BACK (never idle)
} Brain;

typedef struct { Role role; Phase phase; PlanKind plan_kind; BallState ball_state; int zone; int recovering; int fallback; Vec2 target; } BrainDbg;

void brain_init(Brain *b);
void brain_step(Brain *b, const World *w, Motion *out, BrainDbg *dbg);

#endif
