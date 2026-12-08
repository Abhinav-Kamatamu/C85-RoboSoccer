/***************************************************
 CSC C85 RoboSoccer - configuration (NewPlan)
 Lean replacement for the old 1,400-line ai_config.h (still available on the
 NousSommesLesIdiots branch). Every value here is either a hardware fact, a
 measurement from the real-robot logs, or an inherited perception tunable.
***************************************************/
#ifndef LOGIC_CONFIG_H
#define LOGIC_CONFIG_H

#include <stdlib.h>

// ---- drive / plant (MEASURED from world.log, 2026-12-03; see .local/new/HANDOFF.md) ----
#define MOTOR_TRIM_L              0
#define MOTOR_TRIM_R              0
#define MAX_POWER                 100
#define MAX_POWER_STEP_PER_FRAME  25     // open-loop ramp cap per frame
#define SPIN_TRANSLATE_MAX_POWER  4      // below this |translate| a command is an in-place spin
#define PLANT_POWER_TO_CMPS       0.5    // LEGACY (unused by drive_shape_power since 2026-12-04: see plantmap.h, the measured V5 map)
#define PLANT_POWER_TO_RADPS      0.05   // LEGACY (unused, see plantmap.h)
#define MIN_SPIN_POWER            20.0   // in-place spin dead zone
#define MIN_MOVE_POWER            25.0   // floor so a command actually moves the bot
#define MAX_W_RADPS               2.8
#define SPEED_API_TO_CMPS_GAIN    1.65   // regulated-speed (ROBO_REGULATED=1) mode only
#define SPEED_API_TO_DEGPS_GAIN   2.1

// ---- drive gearing ----
// plantmap.h was measured with the 40:24 drive train (5:3). 2026-12-07 afternoon: 36 -> 12 (idler) -> 20 = 1.8:1, so 1.8 / 1.667 = 1.08. (10:3 was tried and slipped.) A motion.cal from a calibration run replaces this.
// env ROBO_GEAR overrides.
#define DRIVE_GEAR_FACTOR         1.08     // 
#include "plantmap.h"   // pm_cal(): a calibration file may carry its own gear factor
static inline double drive_gear(void) {
    const char *env = getenv("ROBO_GEAR");
    double g = env ? atof(env) : (pm_cal()->gear > 0 ? pm_cal()->gear : DRIVE_GEAR_FACTOR);
    return (g > 0.4 && g < 4.0) ? g : DRIVE_GEAR_FACTOR;
}

// ---- swinger (auxiliary motor) ----
// Same port the old top roller used: MOTOR_C (0x04, API/btcomm.h). Power, swing
// duration and range are NOT measured yet - use drive_set_aux_motor(SWINGER_PORT, p).
#define SWINGER_PORT              0x04

// ---- perception ----
#define BOT_MIN_BLOB_SIZE_PX      2000
#define BOT_MIN_BLOB_V            0.32   // mean brightness a jersey blob must have (real jerseys 0.62-0.76; our own dark body parts read 0.22-0.26)
#define MAX_PLAUSIBLE_SPEED_CMPS  150.0
#define LOST_FRAMES               18     // consecutive missed frames before self counts as lost
#define HEADING_SIGN_TRUST_CMPS   10.0
#define HEADING_FLIP_CONFIRM_FRAMES 5
#define HEADING_DEADBAND_COS      0.259
#define HEADING_CMD_V_MIN_CMPS    8.0
#define HEADING_CMD_STEADY_S      0.5    // velocity may only flip the heading sign after the commanded direction has been steady this long (the robot takes 0.3-0.5 s to follow a reversal)
// Start-of-game prior (user rule, 2026-12-04): at a start we always face INWARD, i.e. the angle between the facing
// direction and the direction to the board centre is smaller than for the opposite direction: dot(heading, to_centre) > 0.
// Used ONLY to pick the sign of the first heading (the blob axis is 180-degree ambiguous). Not applied when the axis is
// nearly sideways to the centre direction (|cos| < MIN_COS) or the robot is close to the centre (direction meaningless).
#define HEADING_INWARD_MIN_COS    0.17   // ~80 deg
#define HEADING_INWARD_MIN_DIST_CM 30.0
#define GYRO_SIGN                 1.0

// ---- field (lab board; override at runtime for another board) ----
#define DEFAULT_FIELD_W_CM        170.0
#define DEFAULT_FIELD_H_CM        115.0
#define DEFAULT_GOAL_WIDTH_CM     40.0

// ---- planning geometry / assumptions (PLACEHOLDERS until measured; see .local/new/IDENT_HOWTO.md ruler list) ----
#define PROTRUSION_DEPTH_CM       4.5    // goal protrusion depth beyond the end wall (user estimate, unmeasured)
// ---- V5 body geometry (user ruler + photos 2026-12-04; all distances from the WHEEL AXLE midpoint, which is also the pivot point) ----
#define BOT_FRONT_TIP_CM          14.5     // axle to the tips of the teeth: front 11.5 cm + teeth 3 cm (user, 2026-12-07 evening build)
#define BOT_REAR_CM               16.0     // axle to the back (user, 2026-12-07 afternoon build)
#define BOT_PLATE_OVERHANG_CM     2.7    // licence plate sticks out behind the body (user): in reverse it, not the body, meets the ball first
#define BOT_FULL_WIDTH_CM         21.6   // widest point (arm tips, user)
#define BOT_TRACK_CM              13.8     // wheel centre to wheel centre (user, 2026-12-07 evening build)
#define BOT_COMB_FRONT_CM         6.0      // ball-pushing face (swinger fingers) ahead of the axle (user, 2026-12-07 evening build)
// Tracked blob (red jersey) vs axle, MEASURED from in-place spins (circle fit, 36 spins: blob circles the pivot at 8.4 cm, pivot 7.85 cm toward the nose, 0.2 cm sideways)
// and straight drives (blob axis is 2.6 deg off the drive direction in BOTH forward and reverse = a mounting angle): see .local/new/scripts/geom_check.py
// 2026-12-07 rebuild: the jersey moved 1 cm forward (its front edge is now 2 cm ahead of the wheel, was 1 cm), so 7.85 - 1.0. VERIFY with the calibration spins.
#define BLOB_BEHIND_AXLE_CM       8.1      // measured from the in-place spins of the 2026-12-07 14:55 and 15:01 calibration runs (8.0-8.2). Check again if the jersey or axle moves.
#define HEADING_BIAS_RAD          0.0449 // true drive axis = blob axis + this (2.57 deg)
#define BOT_RADIUS_CM             17.0   // swept circle about the axle: arm-tip corner sqrt(13.5^2 + 10.8^2) = 17.3, rear 15.5
#define BALL_RADIUS_CM            3.5
#define BANK_MIN_DIST_CM          60.0   // no wall-bounce shot when the ball is closer than this to their goal
#define OPP_RADIUS_CM             15.0
#define OPP_CONTACT_CM            36.0   // their jersey this close to our axle: the two robots are touching or about to
#define PLAN_STANDOFF_CM          40.0   // ball centre -> strike pose distance (robot axle behind the ball)
#define PLAN_STANDOFF_MIN_CM      24.0   // must exceed BALL_R+BOT_R+3 so the strike pose lies outside the ball obstacle
#define PLAN_V_NOM_CMPS           38.0   // nominal drive speed for time estimates (calibration: ident run A)
#define PLAN_W_NOM_RADPS          1.5    // nominal turn rate for time estimates (calibration: ident run A)
#define PLAN_BALL_LAUNCH_CMPS     45.0   // ball speed after our strike = 1.0 x robot speed at contact (ident run P, 30..100 power, ratio 0.95-1.1); equals CTRL_V_STRIKE
#define PLAN_AIM_SIGMA_RAD        0.17   // ball launch direction scatter with the funnel (ident run P, ~10 deg std, n~13: rough)
#define PLAN_AIM_SIGMA_REV_RAD    0.25   // reverse strikes (plate clips the ball, no funnel): ASSUMED
#ifndef UNSTICK_BAND_CM
#define UNSTICK_BAND_CM 10.0   // ball centre this close to a wall (outside the goal mouth) = pinned: plan a glancing push off the wall
#endif
#ifndef UNSTICK_CENTRE_CM
#define UNSTICK_CENTRE_CM 13.5   // scoop: the robot drives along the wall with its centre line this far from it (arm tips 10.8 cm out + a little)
#endif
#ifndef UNSTICK_CARRY_DEG
#define UNSTICK_CARRY_DEG 38.0   // scoop: after contact curve this far away from the wall (carrying the ball in the funnel) ...
#endif
#ifndef UNSTICK_CARRY_CLEAR_CM
#define UNSTICK_CARRY_CLEAR_CM 30.0   // ... until the ball is this far from every wall, then let it go
#endif
#ifndef UNSTICK_CARRY_MAX_S
#define UNSTICK_CARRY_MAX_S 2.0
#endif
#ifndef UNSTICK_V_CMPS
#define UNSTICK_V_CMPS 32.0   // speed of that push (slow: the robot must not carry on into the wall)
#endif
#define UNSTICK_CONTACT_MARGIN_CM 13.0   // axle at contact (16 cm behind the ball) at least this far from every wall: the arms are 10.8 cm out and the robot coasts a few cm
#define UNSTICK_RESTITUTION       0.58   // ball bounce off a (full-height, flat) wall: run D 2026-12-05, e_n median 0.58, n=52
#define PLAN_STRIKE_WALL_MARGIN_CM 8.5   // axle may come this close to a wall while striking (safety filter band is wider elsewhere)
#define PLAN_COMB_REACH_CM        12.0   // the comb meets the ball this far before the axle reaches the strike pose (so run-up = standoff - this)
#define PLAN_ACCEL_TAU_S          0.15   // speed lag while accelerating from rest (measured 0.06-0.17 s)
#define PLAN_CMD_DELAY_S          0.16   // command -> motion delay: fitted from wheel powers and camera poses in the 2026-12-05/06 logs (held-out prediction error halved with it; was 0.12)
#define PLAN_SHORT_COST_PER_CM    0.08   // planner cost (s) per cm a shot is predicted to fall short of the goal line
#define PLAN_MISS_COST_S          8.0    // planner cost of a shot that misses the mouth, in seconds (placeholder)
#define PLAN_OPP_SPEED_CMPS       40.0   // worst-case opponent speed; set per opponent before the game (or estimated, see below)
#define CTRL_OPP_ADAPT            1      // estimate the opponent speed from its observed motion (env ROBO_OPP_ADAPT=0 keeps PLAN_OPP_SPEED_CMPS; ROBO_OPP_SPEED=<n> fixes it)
#define OPP_SPEED_MIN_CMPS        8.0    // never assume it is slower than this (it can start moving)
#define OPP_SPEED_MAX_CMPS        45.0
#define OPP_SPEED_INIT_CMPS       30.0   // before it has been seen moving
#define OPP_SPEED_DECAY_S         6.0    // the estimate forgets its fastest recent burst with this time constant

// ---- wall trap: N/S and E/W walls, drive the ball into the wall, then pivot on one wheel ----
#define OPP_L_CM                  25.0
#define OPP_W_CM                  20.0
#define WALL_TRAP_BAND_CM         10.0
#define WALL_TRAP_END_FRAC        0.1875
#define WALL_TRAP_V_CMPS          35.0
#define WALL_TRAP_NOPROG_S        0.3
#define WALL_TRAP_STALL_CM        1.0
#define WALL_TRAP_W_RADPS         4.0
#define WALL_TRAP_AIM_TOL_RAD     0.09
#define WALL_TRAP_MOVED_RAD       0.05
#define WALL_TRAP_JAM_S           0.6
#define WALL_TRAP_PIVOT_MAX_S     1.5
#define WALL_TRAP_OPP_GAP_CM      5.0
#define WALL_TRAP_OPP_CLEAR_CM    2.0
#define WALL_TRAP_WALL_CLEAR_CM   2.0
#define WALL_TRAP_EW_CORNER_FRAC  0.1
#define WALL_TRAP_EW_GOAL_FRAC    0.3
#define WALL_TRAP_CORNER_PAD_CM   1.2
#define WALL_TRAP_DRIVE_MAX_S     3.0
#define WALL_TRAP_CURVE           1
#define WALL_TRAP_COMMIT_RAD      0.6
#define WALL_TRAP_COMMIT_LAT_CM   8.0
#define WALL_TRAP_SCOOP_V_CMPS    40.0
#define WALL_TRAP_SCOOP_MIN_RUN_CM 8.0
#define WALL_TRAP_SCOOP_ENTRY_RAD 1.3
#define WALL_TRAP_SCOOP_CATCH_CM  12.0
#define WALL_TRAP_SCOOP_MARGIN_CM 18.0
#define WALL_TRAP_SCOOP_LEAD_CM   16.0
#define WALL_TRAP_CARRY_START_CM  3.0
#define WALL_TRAP_CARRY_R_CM      18.0
#define WALL_TRAP_CARRY_AIM_CM    20.0
#define WALL_TRAP_KICK_MIN_COS    0.3
#define WALL_TRAP_CORNER_TURN_CM  12.0
#define WALL_TRAP_ARC_V_CMPS      25.0
#define WALL_TRAP_BACK_V_CMPS     35.0
#define WALL_TRAP_BACK_MAX_CM     10.0
#define WALL_TRAP_BACK_MAX_S      0.4
#define WALL_TRAP_FIX_STALL_S     0.4
#define WALL_TRAP_TRIES           4
#define WALL_TRAP_CORNER_TRIES    2
#define WALL_TRAP_RETRY_RESET_CM  10.0
#define WALL_TRAP_LEASH_CM        40.0
#define WALL_TRAP_SHIELD_CM       60.0
#define WALL_TRAP_POKE_S          0.8
#define WALL_TRAP_CARRY_FWD_CM    8.0
#define WALL_TRAP_CARRY_LAT_CM    4.0
#define WALL_TRAP_CARRY_GRACE_S   0.5
#define WALL_TRAP_CARRY_AWAY_CM   6.0
#define WALL_TRAP_CARRY_LOST_S    0.25
#define WALL_TRAP_CARRY_BLIND_S   0.6
#define WALL_TRAP_CARRY_NOPROG_S  0.6
#define WALL_TRAP_CARRY_DONE_CM   9.0
#define WALL_TRAP_SELF_LOST_HOLD_S 1.5

// ---- roles / zones / lost ball (PLACEHOLDERS: roll friction + wall bounce come from ident run D) ----
#define ZONE_S4_MAX               0.12   // normalised distance of the ball from our goal (0 = our end wall, 1 = their end wall)
#define ZONE_S3_MAX               0.25
#define ZONE_S2_MAX               0.50
#define ZONE_S1_MAX               0.70
#define ZONE_HYST                 0.03
#define ROLE_MIN_DWELL_S          0.7
#define ATTACK_QUOTA_S            6.0    // if we have not attacked for this long (and it is safe), force an attack
#define ROLL_C0_CMPS2             10.15  // ball rolling deceleration: dv/dt = -(c0 + c1*v): run D 2026-12-05 (1229 free-roll samples): 10.15 + 0.083 v (the old placeholder 8 + 0.05 v rolled too far)
#define ROLL_C1_PER_S             0.083
#define BANK_E_NORMAL             0.31   // wall rebound at BANK speeds/angles (ball arrives at ~60 cm/s, 50-70 deg to the wall): normal restitution 0.23-0.37, mean 0.31 (log 20261205_174343, 4 kicks, y-low wall)
#define BANK_E_TANGENT            0.57   // ... and the ALONG-wall speed is NOT kept either: 0.39-0.68, mean 0.57 (friction / spin). The ball leaves at only ~38% of its arrival speed.
#define WALL_RESTITUTION          0.58   // run D 2026-12-05: normal restitution median 0.58 (x-low 0.59 n=29, y-low 0.51 n=15; a few high-side points were unreliable)

// ---- controllers (PLACEHOLDERS: set from ident runs A/C: min continuous spin, delay, coast) ----
#ifndef CTRL_K_HEAD
#define CTRL_K_HEAD 2.2    // rad/s of turn rate per rad of heading error
#endif
#ifndef CTRL_W_MAX
#define CTRL_W_MAX 4.0   // was 2.5 (about a third of what the wheels can do): align faster
#endif
#ifndef CTRL_W_FLOOR
#define CTRL_W_FLOOR 0.9    // smallest turn rate we command while turning (drive layer floors tiny commands to MIN_MOVE_POWER anyway)
#endif
#ifndef CTRL_ALIGN_TOL_RAD
#define CTRL_ALIGN_TOL_RAD 0.12   // ~7 deg: "aligned"
#endif
#define CTRL_PIVOT_ERR_RAD        0.55   // above this heading error: stop and pivot instead of arcing
#define CTRL_V_TRANSIT            42.0
#define CTRL_V_STRIKE             50.0
#define CTRL_ALIGN_SKIP_RAD       0.0    // arriving at the strike pose within this heading error of the push direction skips the stop-and-pivot (0 = always pivot)
#define CTRL_CARRY                0      // keep pushing the ball along the shot line after contact (see soccer.c); env ROBO_CARRY=0/1 overrides
#define CTRL_CARRY_DETACH_CM      30.0   // ball this far ahead of the axle = it has left the comb
#define CTRL_CARRY_STOP_CM        34.0   // brake when the axle is this close to their goal line (never enter the goal protrusion)
#define CTRL_CARRY_MAX_S          2.5
#define CTRL_CURVE                0      // smooth curved approach (soccer.c new_plan/path_carrot); env ROBO_CURVE=0/1 overrides
#define CTRL_V_CURVE              40.0   // approach speed on the curve
#define CTRL_CURVE_SAMPLES        8      // points sampled on the final Hermite curve
#define CTRL_CURVE_TANGENT_K      1.4    // Hermite tangent length as a multiple of the segment length
#define CTRL_CURVE_TMAX_CM        1000.0 // cap on the Hermite tangent length (cm); env ROBO_CURVE_TMAX
#define CTRL_FOLLOW_DIST_CM       55.0   // use the heading-tracking follower when the remaining path (incl. the 30 cm extension) is shorter than this; pure pursuit before
#define CTRL_FOLLOW               1      // heading-tracking (Stanley-style) path follower on the curve instead of pure pursuit; env ROBO_FOLLOW=0/1
#define CTRL_CURVE_R_CM           24.0   // curve start: the chord to the strike pose must be at least R * (turn angle in rad) long (a 126 deg turn needs ~53 cm), else merge legs / go straight
#define CTRL_CURVE_MAX_TURN_RAD   3.2    // use the curve only if the last segment is within ~100 deg of the shot direction (else it would loop)
#define CTRL_CURVE_LOOK_MIN_CM    14.0   // carrot look-ahead (speed dependent)
#define CTRL_CURVE_LOOK_MAX_CM    30.0
#define CTRL_CURVE_OPP_CM         60.0   // use the curved approach only if the opponent is farther than this from the ball (0 = always); env ROBO_CURVE_OPP_CM
#define CTRL_CURVE_ARC_V          25.0   // creep speed (cm/s) while turning at full rate instead of a stop-and-spin on the curve (0 = old behaviour); env ROBO_CURVE_ARC_V
#define CTRL_CURVE_ARC_MAX_RAD    2.3    // ...used up to this heading error (rad); above it the carrot is behind the robot and a pivot is still used
#define CTRL_CURVE_PIVOT_RAD      0.9    // turn in place only above this heading error while following the curve
#define CTRL_CURVE_EXT_CM         30.0   // carrot path is extended this far beyond the strike pose along the shot line (env ROBO_CURVE_EXT)
#define CTRL_CURVE_ARRIVE_CM      8.0    // path length left at which the strike/align decision is made
#define CTRL_CURVE_ALIGN_RAD      0.20   // strike without stopping if within this heading error (11 deg) of the push direction...
#define CTRL_CURVE_LAT_CM         4.0    // ...and this far off the shot line
#define CTRL_FIELD                0      // vector-field approach (soccer.c field_heading); env ROBO_FIELD=0/1 overrides
#define CTRL_FIELD_ORBIT_CM       36.0   // orbit radius around the ball (ball + robot sweep + margin)
#define CTRL_FIELD_ORBIT_V        32.0   // speed while orbiting
#define CTRL_FIELD_SECTOR_RAD     0.9    // behind-sector half-angle (~52 deg) inside which the robot follows the shot line
#define CTRL_FIELD_FAR_CM         70.0   // farther than this with a clear straight line to the standoff pose: head straight there
#define CTRL_FIELD_ALIGN_RAD      0.12   // on the shot line + this aligned -> start the strike without stopping
#define CTRL_FIELD_LAT_CM         3.0
#define CTRL_FIELD_OPP_CLEAR_CM   75.0   // opponent this near the ball: use the planned (obstacle-aware) path instead
#define CTRL_ARRIVE_CM            6.0
#define CTRL_STRIKE_TIMEOUT_S     2.8
#define CTRL_FOLLOW_S             0.35

// ---- logging ----
#ifndef ENABLE_FRAME_LOG
#define ENABLE_FRAME_LOG          1
#endif


#ifndef CTRL_PRED_COAST_S
#define CTRL_PRED_COAST_S         0.0    // D term: steer from the heading the robot would STOP at (predicted heading + turn rate x this); the spin coasts ~tau after a stop command (6 deg at 0.9 rad/s). env ROBO_COAST_S overrides
#endif
#define CTRL_SOFTPLAN             0      // continue the current routine when a re-plan is the same shot. env ROBO_SOFTPLAN
#define SOFTPLAN_ANGLE_RAD        0.45   // 'same shot': push direction within this ...
#define SOFTPLAN_DIST_CM          20.0   // ... and the strike pose within this
#define CTRL_BLITZ                0      // one continuous attack controller (blitz.c). env ROBO_BLITZ=1 (2 = also replaces the BLOCK role)
#define CTRL_KF                   1      // heading Kalman filter (motor commands + camera). env ROBO_KF=0
#define KF_Q_BASE                 0.35   // model error, rad/s ...
#define KF_Q_TURN                 1.0   // ... plus this fraction of the commanded turn rate (closed-loop sim: 0.25 trusted the motor model too much in hard turns)
#define KF_R_RAD                  0.021  // camera heading noise (1.2 deg)
#define CTRL_GUARD                0      // new defence (guard.c). env ROBO_GUARD=1 together with ROBO_DEFENCE=0
#define CTRL_GOALGUARD            1      // brake before any corner crosses a goal mouth line (defence; blitz always does). env ROBO_GOALGUARD=0
#define BRAKE_DECEL_CMPS2         220.0  // how hard the robot can slow (assumed until measured on the new gearing)
// GUARD_CARE_CM now lives in settings.h (default 22 cm)
#define CTRL_PREDICT              1      // steer from the pose predicted one command-delay ahead (soccer.c); env ROBO_PREDICT=0/1 overrides

// ---- receding-horizon approach controller (mpc.c): env ROBO_MPC=0/1 overrides CTRL_MPC ----
#define CTRL_MPC                  0
#define MPC_HORIZON_STEPS_NOTE   0   // (horizon = MPC_STEPS * MPC_DT = 6 s, see mpc.c)
#define MPC_TAU_S                 0.12   // speed / turn-rate lag used in the rollouts (ident: 0.06 slow .. 0.17 fast)
#define MPC_MEAS_GAIN             0.12   // per-frame pull of the modelled speed / turn rate toward the measured one
#define MPC_READY_LAT_CM          3.0    // "strike-ready": this close to the shot line...
#define MPC_READY_HEAD_RAD        0.12   // ...heading within this of the push direction...
#define MPC_READY_NEAR_CM         4.0    // ...no closer to the ball than (standoff - this) (never inside the ball circle, 24 cm)...
#define MPC_READY_FAR_EXTRA_CM    15.0   // ...and at most (standoff + this) behind it...
#define MPC_READY_V_CMPS          22.0   // ...and already moving at least this fast
#define MPC_DUBINS_R_CM           20.0   // turning radius assumed by the cost-to-go (speed 38 / turn rate 1.9)
#define MPC_PEN_BALL              6.0    // rollout penalties, in seconds-equivalent per step per 10 cm of intrusion (soft ramps) ...
#define MPC_PEN_BALL_HARD         6.0    // ...plus this per step when really touching (ball/opponent body, wall)
#define MPC_BALL_HARD_CM          19.0   // axle-to-ball distance below which the body touches the ball
#define MPC_PEN_OPP               1.5
#define MPC_PEN_WALL              2.0
#define MPC_WALL_MARGIN_CM        12.0   // = the safety filter band in soccer.c (a wall closer than this stops forward motion toward it)
#define MPC_FILTER_BAND_CM        12.0
#define MPC_COMMIT_S              0.4    // bonus (s) for keeping the previous best command pair
#define MPC_FLIP_S                0.6    // extra cost for reversing the turn direction frame to frame
#define MPC_REV_S                 0.5    // extra cost for starting a reverse manoeuvre (it is for backing out, not for turning round)
#define MPC_POLICY_BONUS_S        0.2    // bonus (s) for simply following the base policy
#define MPC_SWITCH_CM             14.0   // base policy: switch to the next waypoint this close to it
#define MPC_MERGE_GAIN            0.8    // base policy: look-ahead along the shot line per cm of lateral error
#define MPC_PIVOT_RAD             1.0    // base policy: turn on the spot only above this heading error
#define MPC_CARROT_CM             20.0   // base policy: carrot distance along the Dubins path
#define MPC_CHATTER_S             0.25   // cost of changing the command (anti-chatter)


// ---- alpha-beta velocity filter for the ball and the opponent (abfilter.h): the vision velocity is a 1-frame difference (stationary ball reads median 5-7, p90 12-15, max 57-109 cm/s) ----
#define CTRL_ABFILTER             1      // env ROBO_ABFILTER=0/1
#ifndef AB_ALPHA
#define AB_ALPHA                  0.50   // position gain while the target moves smoothly
#endif
#ifndef AB_BETA
#define AB_BETA                   0.12   // velocity gain (per-frame, scaled by dt*30)
#endif
#ifndef AB_ALPHA_MAN
#define AB_ALPHA_MAN              1.00   // gains used when the innovation is big (a strike, a bounce: the velocity just changed)
#endif
#ifndef AB_BETA_MAN
#define AB_BETA_MAN               0.90
#endif
#ifndef AB_GATE_LO_CM
#define AB_GATE_LO_CM             0.4    // innovation below this: steady gains; above AB_GATE_HI_CM: maneuver gains; linear in between
#endif
#ifndef AB_GATE_HI_CM
#define AB_GATE_HI_CM             1.2
#endif
#define AB_JUMP_CM                12.0   // innovation above this is a glitch (ignored) unless the next frame confirms it (then it is a teleport / hand-placed ball: restart)
#define AB_GAP_S                  0.5    // not seen for this long: restart the filter


// ---- swinger shot (soccer.c, modes.c): measured 2026-12-05 (20261205_155112): launch speed ~22 + 0.4*|power| cm/s (-40: 38, -60: 48, -80: 53, -100: 58), direction +-6-10 deg, arm travel ~85-93 encoder
// counts per swing for |power| <= 80 and 110-130 at 100 (the gears slip: do not use 100), home returns with +25 for 0.8 s. Launches from a STANDSTILL, so no run-up is needed. env ROBO_SWING=1 enables.
#define CTRL_SWING                0
#define SWING_LAUNCH_DIRECT_CMPS  80.0   // ball launch speed the planner assumes for a swinger kick with the ball touching the comb: real log 20261205_172007 (24 kicks, power 70): peak 74-127, median 94 (2-frame differences read ~15 high) -> 80
#define SWING_LAUNCH_BANK_CMPS    90.0   // same at the bank power (90): median peak 109 -> 90
#define SWING_BANK_POWER          90     // bank shots need the hardest kick (launch ~22+0.4*P = 58 cm/s); the arm gears slipped on a few swings at -100, so stay below it
#define ALIGN_MAX_S               1.0    // the stop-and-turn line-up ends after this whatever the angle
#define SWING_ALIGN_TOL_RAD       0.30   // pivot-complete tolerance when the swinger is on (17 deg): the strike phase keeps steering while it drives in, so ending the pivot sooner saves ~0.7 s per goal (sim: 7.9 -> 7.2 s, contact heading unchanged); the kick itself still needs 0.10 rad. env ROBO_ALIGN_TOL overrides
#define SWING_POWER               70     // magnitude; the swinger kicks with NEGATIVE power
#define SWING_CARRY_S             0.40   // keep driving this long after the kick command (BT latency ~0.2 s + arm travel): the ball must still be on the comb when the fingers arrive
#define SWING_TRIGGER_F_CM        10.2   // swing when the ball centre is at most this far ahead of the (predicted) axle (comb face 6.0 + ball radius 3.5 = 9.5 when touching) ...
#define SWING_TRIGGER_MIN_F_CM    6.0
// ---- time-optimal approach without pivots (tpath.c) ----
#define CTRL_TPATH                0      // env ROBO_TPATH=1 replaces the waypoint/curve approach for direct and bank shots
#define TPATH_V_FAST              45.0   // arc speeds (cm/s)
#define TPATH_V_SLOW              28.0
#define TPATH_V_REV               32.0
#define TPATH_GATE_CM             32.0   // "ready to shoot": axle this far behind the ball on the shot line, facing it, moving forward
#define TPATH_GATE_MIN_CM         22.0   // shortest run-up the gate may shrink to near a wall
#define TPATH_ENTRY_LAT_CM        5.5    // enter STRIKE only this close to the shot line; env ROBO_TPATH_LAT
#define TPATH_STRAIGHT_ARCS       0      // BROKEN above 0 (2026-12-06): the search keeps one route per cell, so a straight-ending one is usually pruned: routes found 560/600 -> 39/600. To straighten out, use a longer TPATH_GATE_CM
#define TPATH_ENTRY_HEAD_RAD      0.30   // enter STRIKE only if pointing within this of the shot line; env ROBO_TPATH_HEAD
#define TPATH_GOAL_CM             5.0
#define TPATH_GOAL_RAD            0.16
#define TPATH_WALL_CM             12.5   // stay inside the wall-safety filter's band, or it would zero our commands
#define TPATH_BALL_CM             21.0   // axle-to-ball keep-out: the funnel corners reach 17.3 cm, plus the ball radius
#define TPATH_GEAR_HOLD_S         0.7    // minimum time in one gear
#define TPATH_SWITCH_PENALTY_S    1.0    // extra cost of starting against the committed gear (replaces a second, unrestricted search)
#define TPATH_GEAR_COST_S         0.35   // cost of switching between forward and reverse
#define SWING_CARRY_MAX_S         2.5    // after first contact, keep pushing this long at most while waiting for the kick gate
#define SWING_HEAD_MIN_RAD        0.030  // distance-scaled kick heading gate: lower and upper bounds
#define SWING_HEAD_MAX_RAD        0.13
#define SWING_MAX_DIST_CM         999.0  // carry the ball until the aim point is this close before kicking. env ROBO_SWING_DIST
#define SWING_HEAD_K              0.30   // strict kick heading tolerance = K x the angle that still fits the scoring slot (was 0.7)
#define SWING_HEAD_RELAX          1.4    // after 0.5-1.3 s of pushing: tolerance x this
#define SWING_LAST_S              1.5    // last resort: from this long after contact (or near the goal line) open to SWING_HEAD_LAST_RAD
#define SWING_HEAD_LAST_RAD       0.13
#define STRIKE_HOLD_F_CM          28.0   // ball closer ahead than this -> steer the heading onto the shot (0.001 = off). env ROBO_STRIKE_HOLD
#define STRIKE_HOLD_LAT_CM        6.0
// Capture through the inward tips at the arm ends (gap ~11 cm for a 6.7 cm ball, so the ball must be within ~2 cm of centre when they reach it). env ROBO_CAPTURE=1
#define CTRL_CAPTURE              0
// Throttle (env ROBO_FULL=1): fraction of full wheel power per stage (0 = leave the code's own speed). env ROBO_M_FAR / NEAR / CAPTURE / AIM / REV
#define CTRL_FULL                 0
#define THROTTLE_FAR              1.0    // more than THROTTLE_NEAR_CM from the ball
#define THROTTLE_NEAR             0.85
#define THROTTLE_NEAR_CM          35.0
#define THROTTLE_CAPTURE          0.0    // final push before the ball is inside the funnel
#define THROTTLE_AIM              0.0    // ball inside, lining up the kick
#define THROTTLE_REV              0.9
#define THROTTLE_W_MAX            3.5    // rad/s: never scale the turn rate beyond this
#define CAPTURE_ZONE_F_CM         32.0   // ball this close ahead: steer to centre on it
#define CAPTURE_TIP_F_CM          14.5     // where the tips are, ahead of the axle
#define CAPTURE_LAT_CM            3.5      // allowed offset at the tips (opening 14.5 cm, ball 6.7 -> +-3.9 physical); more -> back off and try again
#define CAPTURE_V_CMPS            30.0
#define CAPTURE_CLEAR_CM          2.0    // ball farther than tips + this: turn in; nearer and off-centre: back off
#define CAPTURE_SLOW_CM           3.0    // slow down as the offset still to remove reaches this, near the tips
#define CAPTURE_VFLOOR            0.05   // slowest forward fraction while turning in
#define CAPTURE_K                 6.0
#define STRIKE_HOLD_K             5.0
#define STRIKE_HOLD_WMAX          3.0
#define SWING_LAT_RELAXED_CM      4.5    // lateral gate after waiting / near the goal
#define SWING_LAT_CM              2.0     // ... within this of the robot's axis ...
#define SWING_AIM_BIAS_DEG        4.6    // swinger aim calibration: the robot must point this many degrees (+ = same sense as psi) BEYOND the shot direction for the ball to leave on it. Lab log 20261205_203541 (20 kicks): ball direction error = -6.4 deg - 1.4 x heading error (r = -0.75) -> offset = 6.4/1.4. PER ROBOT BUILD: re-measure with scripts/swing_bias.py after any change to the arm/funnel; env ROBO_SWING_BIAS_DEG
#define CTRL_HIT_EST              1      // kick aiming on the predicted LAUNCH direction (soccer.c hit_direction); env ROBO_HIT_EST=0 = old (psi + swing bias)
#define HIT_FIT_S                 0.35   // vision-heading line fit window (s)
#define HIT_LEAD_S                0.28   // seconds of commanded turning still to happen before the ball is hit (measured command->ball motion 0.23 s)
#define HIT_OFFSET_DEG            -3.1   // ball direction minus (heading fit + lead): -2.1 heading offset and -1.0 launch mean (71 kicks, 2026-12-05); adapts in play
#define GOAL_SCORE_WIDTH_CM       20.0   // the part of the goal that COUNTS: the innermost slot at the back of the protrusion (user estimate 2026-12-06; the 40 cm mouth and its curved sides do not count). MEASURE. env ROBO_GOAL_SCORE_CM
#define SWING_HEAD_RAD            0.07   // ... and the heading within this of the shot direction
#define SWING_APPROACH_V          32.0   // final approach speed (cm/s)
#define SWING_KICK_S              0.22     // swinger now 40 -> 16 (2.5:1, was 36:20 = 1.8): 0.30 x 1.8/2.5, same arm travel
#define SWING_RETURN_S            0.85\

static inline double field_w_cm(void) {
    const char *e = getenv("ROBOSOCCER_FIELD_W");
    return (e && atof(e) > 10.0) ? atof(e) : DEFAULT_FIELD_W_CM;
}
static inline double field_h_cm(void) {
    const char *e = getenv("ROBOSOCCER_FIELD_H");
    return (e && atof(e) > 10.0) ? atof(e) : DEFAULT_FIELD_H_CM;
}


// ---- defence FSM (defence.c) - PLACEHOLDERS, tune on the robot ----
// Three equal thirds of the board, Z3 = ours (nearest our goal), Z1 = nearest theirs
#define DEF_ENABLE                1      // env ROBO_DEFENCE=0/1 overrides
#define DEF_RAM_ENABLE            0      // charge an opponent in our third (contact penalty risk). env ROBO_DEF_RAM=1
#define DEF_ZONE_Z3_MAX           0.3333 // normalised distance from our goal (same scale as ZONE_S*_MAX)
#define DEF_ZONE_Z2_MAX           0.6667
// Defence starts when (ball-to-opponent) / (ball-to-us) drops below this; per ball zone [Z1, Z2, Z3]
#define DEF_RATIO_Z1              0.35
#define DEF_RATIO_Z2              0.45
#define DEF_RATIO_Z3              0.60
#define DEF_RATIO_HYST            1.25   // defence ends when the ratio rises above (start ratio * this)
// Opponent counts as "aiming at our goal" when |opp heading - opp->goal| is below this; per OPPONENT zone [Z1, Z2, Z3] (deg)
#define DEF_AIM_DEG_Z1            10.0
#define DEF_AIM_DEG_Z2            18.0
#define DEF_AIM_DEG_Z3            30.0
#define DEF_V_MAX_CMPS            50.0   // "full speed, no turn" run to the block point
#define DEF_V_TAKE_CMPS           35.0   // speed while taking the ball off the opponent
#define DEF_V_RAM_CMPS            50.0
#define DEF_ARRIVE_CM             5.0
#define DEF_MIN_GOAL_STANDOFF_CM  30.0   // closest the block point may be to the goal mouth centre
#define DEF_OPP_CLEAR_CM          6.0    // extra gap kept between the block point and the opponent body
#define DEF_BLOCK_SLACK_S         0.20   // we must beat the opponent to the block point by this much
#define DEF_GRAB_GAP_CM           12.0   // ball surface to opponent surface gap that counts as "grabbable"
#define DEF_TAKE_DONE_CM          22.0   // ball this close to the axle = we have it
#define DEF_SHOT_MIN_SPEED_CMPS   60.0   // filtered ball speed that counts as a shot
#define DEF_SHOT_MAX_ETA_S        3.0
#define DEF_SHOT_MOUTH_MARGIN_CM  8.0
#define DEF_SHOT_CONFIRM_FRAMES   2      // consecutive frames before a shot is believed (noise guard)
#define DEF_RAM_COOLDOWN_S        1.5
#define DEF_RAM_MAX_S             3.0
#define DEF_MIN_DWELL_S           0.3    // anti-flicker: stay in a state at least this long (SHOT_GUARD excepted)
#define DEF_BLOCK_WALL_MARGIN_CM  10.0   // block-point candidates must be this far inside the walls
#define DEF_BLOCK_BOX_MARGIN_CM   12.0   // final block point is clamped this far inside the robot box
#define DEF_BLOCK_SCAN_STEP_CM    2.0    // step along the opponent->goal line when searching for the block point
#define DEF_BLOCK_FALLBACK_CM     45.0   // block point distance from the mouth when nothing is feasible
#define DEF_TARGET_SMOOTH         0.5    // weight of the new block point vs the previous one (1 = no smoothing)
#define DEF_FACE_TOL_RAD          0.25   // facing the ball while holding
#define DEF_HOLD_ARRIVE_FACTOR    1.5    // HOLD tolerance = this * DEF_ARRIVE_CM (hysteresis vs INTERCEPT)
#define DEF_INTERCEPT_MAX_S       5.0
#define DEF_HOLD_TAKE_DELAY_S     0.2    // on the line this long before TAKE_BALL
#define DEF_TAKE_ARRIVE_CM        4.0
#define DEF_TAKE_LOST_FRAC        0.6    // TAKE_BALL fails when the gap falls below this * DEF_GRAB_GAP_CM
#define DEF_TAKE_MAX_S            3.0
#define DEF_RAM_LEAD_S            0.3    // aim this far ahead of the opponent's velocity
#define DEF_RAM_CONTACT_PAD_CM    3.0    // contact = centre distance < radii + this
#define DEF_RAM_CONTACT_S         0.4    // contact this long = rammed
#define DEF_SHOT_SCAN_STEP_S      0.05
#define DEF_SHOT_WALL_MARGIN_CM   8.0
#define DEF_SHOT_REACH_MARGIN_S   0.10   // we must be on the ball's path this much before the ball
#define DEF_SHOT_FALLBACK_CM      24.0   // fallback guard point in front of the mouth
#define DEF_SHOT_HOLD_S           0.4    // shot considered over this long after the last shot frame
#define DEF_SHOT_GUARD_MAX_S      2.5
#define DEF_AIM_HYST              1.5    // the aim angle must exceed limit * this to count as "no longer aimed"
#define DEF_EXIT_DEBOUNCE_S       0.30   // the reason to defend must be gone this long before returning to IDLE
#define DEF_AVOID_PAD_CM          3.0    // extra clearance around the opponent while running to a point
#define DEF_SHOT_LINE_CM          35.0   // shot-guard defence line: this far in front of the end wall
#define DEF_SHOT_MIN_STANDOFF_CM  20.0   // do not move along x if the ball is nearer than this
#define DEF_SHOT_ARRIVE_CM        7.0
#define DEF_ENTRY_CONFIRM_S       0.15   // a new INTERCEPT/RAM candidate must persist this long before we commit (one-frame blips)
#define DEF_HOLD_MAX_S            4.0    // holding the line this long without a TAKE_BALL: yield to the normal logic
#define DEF_BLOCK_COOLDOWN_S      3.0    // after an INTERCEPT/HOLD timeout, no re-entry for this long

#endif
