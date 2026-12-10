// RoboSoccer tunable constants, every hardware and tuning number lives here

#ifndef LOGIC_AI_CONFIG_H
#define LOGIC_AI_CONFIG_H

#include <stdlib.h>

// **** motors ****
#define MOTOR_TRIM_L 0
#define MOTOR_TRIM_R 0
#define MAX_POWER 100
#define MAX_POWER_STEP_PER_FRAME 25 // ramp so the wheels do not skid
#define SPIN_TRANSLATE_MAX_POWER 4  // less forward power than this counts as spinning
#define STUCK_BOOST_POWER 45.0      // floor used for a moment when told to move but not moving
#define MIN_MOVE_POWER 25.0         // below this the wheels do not turn
#define MAX_W_RADPS 2.8
#define DRIVE_GEAR_FACTOR 1.08 // current gearing over the one the motor map was measured on

#include "plantmap.h"
static inline double drive_gear(void) {
    double g = pm_cal()->gear > 0 ? pm_cal()->gear : DRIVE_GEAR_FACTOR;
    return (g > 0.4 && g < 4.0) ? g : DRIVE_GEAR_FACTOR;
}

// **** swinger ****
#define SWINGER_PORT 0x04
#define SWING_POWER 70
#define SWING_BANK_POWER 90 // bank shots need the hardest kick
#define SWING_REACH_CM 13.0 // ball this far ahead of the axle can be hit
#define SWING_KICK_S 0.22
#define SWING_RETURN_S 0.85
#define SWING_CARRY_S 0.40 // keep driving this long after the kick
#define SWING_CARRY_MAX_S 2.5
#define SWING_TRIGGER_F_CM 10.2
#define SWING_TRIGGER_MIN_F_CM 6.0
#define SWING_APPROACH_V 32.0
#define SWING_ALIGN_TOL_RAD 0.30
#define SWING_HEAD_MIN_RAD 0.030 // heading tolerance before a kick, tighter from far away
#define SWING_HEAD_MAX_RAD 0.13
#define SWING_HEAD_K 0.30
#define SWING_HEAD_RELAX 1.4 // loosen a bit once we have been pushing for a while
#define SWING_HEAD_LAST_RAD 0.13
#define SWING_LAST_S 1.5
#define SWING_LAT_CM 2.0
#define SWING_LAT_RELAXED_CM 4.5
#define SWING_MAX_DIST_CM 999.0
#define SWING_AIM_BIAS_DEG 4.6 // the swinger sends the ball a bit to one side
#define SWING_LAUNCH_DIRECT_CMPS 80.0
#define SWING_LAUNCH_BANK_CMPS 90.0
#define HIT_FIT_S 0.35 // heading history used to guess where a kick goes
#define HIT_LEAD_S 0.28
#define HIT_OFFSET_DEG -3.1

// **** vision ****
#define BOT_MIN_BLOB_SIZE_PX 2000 // smaller than this is not a robot
#define BOT_MIN_BLOB_V 0.32       // jerseys are bright, our wheels are not
#define MAX_PLAUSIBLE_SPEED_CMPS 150.0
#define HEADING_SIGN_TRUST_CMPS 10.0
#define HEADING_FLIP_CONFIRM_FRAMES 5
#define HEADING_DEADBAND_COS 0.259
#define HEADING_CMD_V_MIN_CMPS 8.0
#define HEADING_CMD_STEADY_S 0.5    // velocity only counts after driving one way this long
#define HEADING_INWARD_MIN_COS 0.17 // about 80 degrees
#define HEADING_INWARD_MIN_DIST_CM 30.0
#define HEADING_BIAS_RAD 0.0449 // the jersey sits slightly twisted on the robot
#define BLOB_BEHIND_AXLE_CM 8.1 // measured from spinning on the spot
#ifndef ENABLE_FRAME_LOG
#define ENABLE_FRAME_LOG 1
#endif

// **** field ****
#define DEFAULT_FIELD_W_CM 170.0
#define DEFAULT_FIELD_H_CM 115.0
#define DEFAULT_GOAL_WIDTH_CM 40.0
#define GOAL_SCORE_WIDTH_CM 20.0 // only the inner part of the goal counts
#define PROTRUSION_DEPTH_CM 4.5  // the goals stick into the field this much
#define BALL_RADIUS_CM 3.5

static inline double field_w_cm(void) {
    const char *e = getenv("ROBOSOCCER_FIELD_W");
    return (e && atof(e) > 10.0) ? atof(e) : DEFAULT_FIELD_W_CM;
}
static inline double field_h_cm(void) {
    const char *e = getenv("ROBOSOCCER_FIELD_H");
    return (e && atof(e) > 10.0) ? atof(e) : DEFAULT_FIELD_H_CM;
}

// **** our robot, measured from the middle of the wheel axle ****
#define BOT_FRONT_TIP_CM 14.5
#define BOT_REAR_CM 16.0
#define BOT_PLATE_OVERHANG_CM 2.7
#define BOT_FULL_WIDTH_CM 21.6
#define BOT_TRACK_CM 13.8
#define BOT_COMB_FRONT_CM 6.0
#define BOT_RADIUS_CM 17.0

// **** the other robot ****
#define OPP_RADIUS_CM 15.0
#define OPP_L_CM 25.0
#define OPP_W_CM 20.0
#define OPP_CONTACT_CM 36.0 // this close and we are touching
#define OPP_SPEED_MIN_CMPS 8.0
#define OPP_SPEED_MAX_CMPS 45.0
#define OPP_SPEED_INIT_CMPS 30.0
#define OPP_SPEED_DECAY_S 6.0 // forget their fastest burst over this long

// **** ball and walls ****
#define ROLL_C0_CMPS2 10.15 // measured rolling friction
#define ROLL_C1_PER_S 0.083
#define BANK_E_NORMAL 0.31 // walls soak up a lot, so a bank leaves flatter
#define BANK_E_TANGENT 0.57
#define BANK_MIN_DIST_CM 60.0
#define WALL_RESTITUTION 0.58
#define UNSTICK_RESTITUTION 0.58
#define UNSTICK_V_CMPS 32.0

// **** shot planner ****
#define PLAN_STANDOFF_CM 40.0
#define PLAN_STANDOFF_MIN_CM 24.0
#define PLAN_V_NOM_CMPS 38.0
#define PLAN_W_NOM_RADPS 1.5
#define PLAN_BALL_LAUNCH_CMPS 45.0
#define PLAN_AIM_SIGMA_RAD 0.17
#define PLAN_AIM_SIGMA_REV_RAD 0.25
#define PLAN_STRIKE_WALL_MARGIN_CM 8.5
#define PLAN_COMB_REACH_CM 12.0
#define PLAN_ACCEL_TAU_S 0.15
#define PLAN_CMD_DELAY_S 0.16 // from sending a command to the wheels moving, fitted from logs
#define PLAN_SHORT_COST_PER_CM 0.08
#define PLAN_MISS_COST_S 8.0
#define PLAN_OPP_SPEED_CMPS 40.0

// **** driving ****
#define CTRL_K_HEAD 2.2 // turn rate per radian of heading error
#define CTRL_W_MAX 4.0  // faster than before so we line up quicker
#define CTRL_W_FLOOR 0.9
#define CTRL_ALIGN_TOL_RAD 0.12
#define CTRL_PIVOT_ERR_RAD 0.55 // above this error we turn on the spot
#define CTRL_V_TRANSIT 42.0
#define CTRL_V_STRIKE 50.0
#define CTRL_V_CURVE 40.0
#define CTRL_ARRIVE_CM 6.0
#define CTRL_STRIKE_TIMEOUT_S 2.8
#define CTRL_FOLLOW_S 0.35
#define CTRL_CARRY_STOP_CM 34.0
#define CTRL_PRED_COAST_S 0.0
#define BRAKE_DECEL_CMPS2 220.0
#define ALIGN_MAX_S 1.0 // never spend longer than this lining up

// **** smooth approach curve ****
#define CTRL_CURVE_SAMPLES 8
#define CTRL_CURVE_TANGENT_K 1.4
#define CTRL_CURVE_TMAX_CM 1000.0
#define CTRL_CURVE_R_CM 24.0
#define CTRL_CURVE_MAX_TURN_RAD 3.2
#define CTRL_CURVE_LOOK_MIN_CM 14.0
#define CTRL_CURVE_LOOK_MAX_CM 30.0
#define CTRL_CURVE_OPP_CM 60.0 // plain waypoints when they are this close to the ball
#define CTRL_CURVE_ARC_V 25.0
#define CTRL_CURVE_ARC_MAX_RAD 2.3
#define CTRL_CURVE_PIVOT_RAD 0.9
#define CTRL_CURVE_EXT_CM 30.0
#define CTRL_CURVE_ARRIVE_CM 8.0
#define CTRL_CURVE_ALIGN_RAD 0.20
#define CTRL_CURVE_LAT_CM 4.0
#define CTRL_FOLLOW_DIST_CM 55.0
#define SOFTPLAN_ANGLE_RAD 0.45 // a new plan this close to the old one just carries on
#define SOFTPLAN_DIST_CM 20.0

// **** arc search, drive in without stopping to pivot ****
#define TPATH_V_FAST 45.0
#define TPATH_V_SLOW 28.0
#define TPATH_V_REV 32.0
#define TPATH_GATE_CM 40.0 // line up this far behind the ball
#define TPATH_GATE_MIN_CM 22.0
#define TPATH_ENTRY_LAT_CM 5.5
#define TPATH_ENTRY_HEAD_RAD 0.45
#define TPATH_STRAIGHT_ARCS 0 // tried more, the search got stuck
#define TPATH_GOAL_CM 5.0
#define TPATH_GOAL_RAD 0.16
#define TPATH_WALL_CM 12.5
#define TPATH_BALL_CM 21.0
#define TPATH_GEAR_HOLD_S 0.7
#define TPATH_GEAR_COST_S 0.35
#define TPATH_SWITCH_PENALTY_S 1.0

// **** getting the ball through the funnel ****
#define STRIKE_HOLD_F_CM 14.0
#define STRIKE_HOLD_LAT_CM 6.0
#define STRIKE_HOLD_K 5.0
#define STRIKE_HOLD_WMAX 3.0
#define CAPTURE_ZONE_F_CM 32.0
#define CAPTURE_TIP_F_CM 14.5
#define CAPTURE_LAT_CM 3.5
#define CAPTURE_V_CMPS 30.0
#define CAPTURE_CLEAR_CM 2.0
#define CAPTURE_SLOW_CM 3.0
#define CAPTURE_VFLOOR 0.05
#define CAPTURE_K 6.0

// **** wall balls, press then pivot ****
#define WALL_TRAP_BAND_CM 10.0
#define WALL_TRAP_END_FRAC 0.1875
#define WALL_TRAP_V_CMPS 35.0
#define WALL_TRAP_NOPROG_S 0.3
#define WALL_TRAP_STALL_CM 1.0
#define WALL_TRAP_W_RADPS 4.0
#define WALL_TRAP_AIM_TOL_RAD 0.09
#define WALL_TRAP_MOVED_RAD 0.05
#define WALL_TRAP_JAM_S 0.6
#define WALL_TRAP_PIVOT_MAX_S 1.5
#define WALL_TRAP_OPP_GAP_CM 5.0
#define WALL_TRAP_OPP_CLEAR_CM 2.0
#define WALL_TRAP_WALL_CLEAR_CM 2.0
#define WALL_TRAP_EW_CORNER_FRAC 0.1
#define WALL_TRAP_EW_GOAL_FRAC 0.3
#define WALL_TRAP_CORNER_PAD_CM 1.2
#define WALL_TRAP_DRIVE_MAX_S 3.0
#define WALL_TRAP_CURVE 1
#define WALL_TRAP_COMMIT_RAD 0.6
#define WALL_TRAP_COMMIT_LAT_CM 8.0
#define WALL_TRAP_SCOOP_V_CMPS 40.0
#define WALL_TRAP_SCOOP_MIN_RUN_CM 8.0
#define WALL_TRAP_SCOOP_ENTRY_RAD 1.3
#define WALL_TRAP_SCOOP_CATCH_CM 12.0
#define WALL_TRAP_SCOOP_MARGIN_CM 18.0
#define WALL_TRAP_SCOOP_LEAD_CM 16.0
#define WALL_TRAP_CARRY_START_CM 3.0
#define WALL_TRAP_CARRY_R_CM 18.0
#define WALL_TRAP_CARRY_AIM_CM 20.0
#define WALL_TRAP_KICK_MIN_COS 0.3
#define WALL_TRAP_CORNER_TURN_CM 12.0
#define WALL_TRAP_ARC_V_CMPS 25.0
#define WALL_TRAP_BACK_V_CMPS 35.0
#define WALL_TRAP_BACK_MAX_CM 10.0
#define WALL_TRAP_BACK_MAX_S 0.4
#define WALL_TRAP_FIX_STALL_S 0.4
#define WALL_TRAP_TRIES 4
#define WALL_TRAP_CORNER_TRIES 2
#define WALL_TRAP_RETRY_RESET_CM 10.0
#define WALL_TRAP_LEASH_CM 40.0
#define WALL_TRAP_SHIELD_CM 60.0
#define WALL_TRAP_POKE_S 0.8
#define WALL_TRAP_CARRY_FWD_CM 8.0
#define WALL_TRAP_CARRY_LAT_CM 4.0
#define WALL_TRAP_CARRY_GRACE_S 0.5
#define WALL_TRAP_CARRY_AWAY_CM 6.0
#define WALL_TRAP_CARRY_LOST_S 0.25
#define WALL_TRAP_CARRY_BLIND_S 0.6
#define WALL_TRAP_CARRY_NOPROG_S 0.6
#define WALL_TRAP_CARRY_DONE_CM 9.0
#define WALL_TRAP_SELF_LOST_HOLD_S 1.5

// **** attack or defend zones ****
#define ZONE_S4_MAX 0.12
#define ZONE_S3_MAX 0.25
#define ZONE_S2_MAX 0.50
#define ZONE_S1_MAX 0.70
#define ZONE_HYST 0.03
#define ROLE_MIN_DWELL_S 0.7
#define ATTACK_QUOTA_S 6.0 // never go longer than this without attacking

// **** defence ****
#define DEFEND_OPP_FRAC 0.75 // share of their top speed we expect them to use
#define DEFEND_OPP_MIN_CMPS 25.0
#define DEFEND_OPP_MAX_CMPS 55.0
#define DEFEND_SHOT_V_CMPS 35.0 // faster than this toward our goal is a shot
#define DEFEND_STALL_S 2.0      // stop waiting on a robot that sits still
#define DEFEND_STALL_NEAR_S 5.0
#define DEFEND_CARE_CM 22.0 // go goal side before touching a ball this close to our goal
#define DEFEND_KEEPER_CM 22.0
#define DEFEND_PATIENCE_S 999.0

// **** match moves ****
#define KICK_GAIN 1.1       // steering during the kickoff charge
#define CLEAR_DEPTH_CM 40.0 // only bounce it away when it is this deep in our half
#define CLEAR_OPP_CM 40.0
#define CLEAR_ANGLE_RAD 0.75
#define ALIGN_TURN 0.45 // power share used to turn on the spot

// **** heading and velocity filters ****
#define KF_Q_BASE 0.35
#define KF_Q_TURN 1.0
#define KF_R_RAD 0.021
#define POSE_TAU_S 0.12
#define POSE_MEAS_GAIN 0.12
#define AB_ALPHA 0.50
#define AB_BETA 0.12
#define AB_ALPHA_MAN 1.00
#define AB_BETA_MAN 0.90
#define AB_GATE_LO_CM 0.4
#define AB_GATE_HI_CM 1.2
#define AB_JUMP_CM 12.0
#define AB_GAP_S 0.5

// **** penalty ****
#define PENALTY_READY_FRAMES 5     // frames in a row we must see ourselves and the ball
#define PENALTY_STAGE_V 35.0       // speed for the plain approach
#define PENALTY_STAGE_MAX_S 5.0    // back off and try the plain way if staging takes this long
#define PENALTY_ALIGN_TOL_RAD 0.06 // heading error that counts as aimed
#define PENALTY_ALIGN_FRAMES 9     // long enough still for the camera to confirm we are aimed
#define PENALTY_ALIGN_MAX_S 4.0    // then take the shot with what we have
#define PENALTY_ABORT_RAD 0.17     // this far off aim we will not strike
#define PENALTY_LAT_CM 5.5         // allowed distance beside the shot line
#define PENALTY_RUNUP_CM 46.0      // start this far behind the ball when there is room
#define PENALTY_HIT_OFFSET_DEG 0.0 // measured on four shots, the ball leaves straight off our nose
// a ball hit from an angled run up leaves about this many degrees off our line, seen on 7 shots, 0 turns it off
#define PENALTY_DEFLECT_DEG 20.0
#define PENALTY_DEFLECT_FULL_DEG 15.0 // the run up angle where it is that big
#define PENALTY_PULL_W -0.05       // our right wheel runs about 6 percent slow, measured on the motors
#define PENALTY_STRIKE_V 42.0      // run up speed, slower left the ball short of the goal
#define PENALTY_KICK_LEAD_CM 3.0   // swing this early to cover the delay
#define PENALTY_AFTER_KICK_S 0.15  // keep pushing this long after swinging
#define PENALTY_TOUCH_MAX_S 0.5    // never push the ball longer than this, or it is dragging
#define PENALTY_STRIKE_MAX_S 3.0   // give up on a strike that never reaches the ball
#define PENALTY_BACK_OFF_S 0.7
// spinning measured from our robot logs, it needs this much power to start and gives this per extra unit
#define SPIN_START_POWER 22.0
#define SPIN_RATE_PER_POWER 0.049
#define PENALTY_SPIN_MIN 0.6 // slowest spin while lining up
#define CHASE_SPIN_GAIN 2.2
#define CHASE_SPIN_MAX 2.0
#define CHASE_TURN_GAIN 2.8 // steering while driving at the ball
#define CHASE_TURN_MAX 1.8
#define CHASE_V 42.0      // speed on the way to the ball
#define CHASE_NEAR_V 30.0 // speed for the last stretch and the kick
#define CHASE_WATCH_S 0.4 // let the ball roll before going after it

// **** switches that can be set from the terminal on match day ****
typedef struct {
    int kickoff;          // charge at the ball when play starts
    int clash;            // never back off from the other robot
    int challenge;        // defence charges the ball once in line
    int clear;            // bounce it off a wall when pressed
    int one_defender;     // wait less around wall balls
    int spin_reg;         // turn using the wheel encoders
    double spin_reg_gain; // turn rate per percent of wheel speed
    double defend_margin; // negative defends less
} Settings;

static inline double settings_env(const char *name, double dflt) {
    const char *e = getenv(name);
    return e && *e ? atof(e) : dflt;
}

static inline const Settings *settings(void) {
    static Settings s;
    static int loaded = 0;
    if (!loaded) {
        loaded = 1;
        s.kickoff = settings_env("ROBO_KICKOFF", 1) != 0;
        s.clash = settings_env("ROBO_CLASH", 1) != 0;
        s.challenge = settings_env("ROBO_CHALLENGE", 1) != 0;
        s.clear = settings_env("ROBO_CLEAR", 1) != 0;
        s.one_defender = settings_env("ROBO_ONE_DEF", 0) != 0;
        s.spin_reg = settings_env("ROBO_SPIN_REG", 0) != 0;
        s.spin_reg_gain = settings_env("ROBO_SPIN_REG_GAIN", 0.15);
        if (s.spin_reg_gain < 0.05)
            s.spin_reg_gain = 0.15;
        s.defend_margin = settings_env("GUARD_MARGIN", 0.0);
    }
    return &s;
}

#endif
