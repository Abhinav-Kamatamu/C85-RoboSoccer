// RoboSoccer soccer mode, states 1 to 99

#ifndef LOGIC_MODE_SOCCER_H
#define LOGIC_MODE_SOCCER_H

#include "world.h"
#include "plan.h"
#include "ballmem.h"
#include "role.h"
#include "pose.h"
#include "abfilter.h"
#include "skill_attack.h"
#include "skill_defend.h"

enum SoccerState {
    S_IDENTIFY = 0,          // provided, id_bot() in roboAI.c
    S_READY = 1,             // first frame after identification
    S_KICKOFF = 5,           // charge the ball at the start
    S_ATTACK_STAGE = 10,     // planned shot, get behind the ball
    S_ATTACK_RUN = 15,       // smooth attack straight in
    S_ATTACK_ALIGN = 20,     // turn to face the shot
    S_ATTACK_STRIKE = 30,    // push or swing the ball
    S_FOLLOW_THROUGH = 40,   // short pause then plan again
    S_RECOVER = 50,          // no plan, work the ball loose
    S_LEAVE_GOAL = 60,       // get out of a goal area
    S_UNSTICK = 70,          // stalled, back away
    S_DEFEND_POSITION = 80,  // get between the ball and our goal
    S_HOLD_BLOCK = 81,       // wait on the blocking spot
    S_DEFEND_KEEP = 85,      // stay in front of our goal
    S_DEFEND_INTERCEPT = 86, // cut off a rolling ball
    S_DEFEND_CHARGE = 88,    // go and take the ball
    S_SEARCH = 91,           // look where the ball probably is
    S_LOST = 95,             // cannot see ourselves
};

typedef enum { PHASE_TRANSIT = 0, PHASE_ALIGN, PHASE_STRIKE, PHASE_FOLLOW } Phase;

typedef struct {
    RoleState role;
    BallMem ball_mem;

    // current shot plan
    Plan plan;
    int have_plan;
    Vec2 plan_ball; // ball position the plan was made for
    double plan_cost, plan_t;

    // where we are in carrying it out
    Phase phase;
    double phase_t;         // when this phase started
    int wp_index;           // waypoint we are driving to
    int gear;               // which way we are driving
    int align_ok;           // frames in a row we have been aimed
    Vec2 strike_ball_start; // ball position when the strike began
    int in_contact;
    double contact_t;

    // wall trap
    int trap_stage, trap_mid, trap_flick;
    double trap_sign, trap_target, trap_t, trap_progress_dist, trap_progress_t, trap_last_heading,
        trap_turn_t;

    // smooth approach path
    Vec2 path[PLAN_MAX_WP + 12];
    int n_path, path_seg, curve_ok;
    double path_ext;
    double path_rem;
    int reverse_in; // last leg is driven backwards
    int reverse_in_from;

    // stall detection
    Vec2 stall_ref;
    double stall_t0, recover_until;
    double stall_heading;

    double last_self_t;
    Motion last_motion;

    // how fast the opponent is
    double opp_speed;
    double opp_vmax, opp_sample_t;
    Vec2 opp_sample_pos;
    double opp_speed_samples[3];
    int opp_n_samples;
    double opp_est_t;

    Vec2 opp_last, opp_last_vel;
    double opp_last_t;
    int opp_seen;

    double last_override_t;
    Vec2 last_pos;
    double last_heading;
    int have_last_pose;

    double fallback_hold_t0, fallback_force_until;

    // swinger
    int swing_stage; // 0 idle, 1 kicking, 2 pause, 3 returning
    int swing_out;   // power to send to the swinger
    int swing_new;
    double swing_t, swing_carry_until;
#define HIT_HIST 24

    double heading_hist_t[HIT_HIST], heading_hist[HIT_HIST], turn_hist_t[HIT_HIST], turn_hist[HIT_HIST];
    int heading_hist_i, turn_hist_i, hit_offset_set;
    double hit_offset_deg, kick_pred_dir;
    int arc_gear;
    double capture_phase_t;
    int capture_state; // 0 not in yet, 1 held, 2 backing off
    Attack attack;
    int attack_active;
    Defend defend;
    int defend_active;
    double recover_v; // back off speed, fixed when the stall is seen
    int stall_frames, stall_driving;

    double last_step_t; // a gap means play just restarted
    double kick_arm_t, charge_t0;
    Vec2 charge_ball;
    double filt_heading, filt_var, filt_t; // filtered heading, its variance and time
    double arc_gear_t;

    Vec2 plan_opp; // opponent position the plan was made for
    Vec2 clear_ref;

    Vec2 kick_aim, kick_launch_pos, kick_prev_pos;
    double kick_t, kick_head_err, kick_launch_t, kick_prev_t;
    int kick_tracking, kick_have_launch, kick_have_prev;

    int plan_opp_valid;

    double clear_t0, clear_off_until;

    AbFilter ball_filter, opp_filter;
    PoseModel pose;

    int fallback_phase;
    double fallback_t;
    int fallback_tries;

    int trap_fix, trap_fix_sign, trap_tries;
    double trap_fix_t, trap_fix_prog_t, trap_fix_heading, trap_near_t, trap_away_t;
    Vec2 trap_fix_pos, trap_try_ball;
    int no_kickoff; // penalty and chase never charge
    int quiet;      // penalty and chase print their own state names
    int state;
} Soccer;

typedef struct {
    int state;
    Vec2 target;
    int recovering;
    int fallback;
    int recover_kind;
    int ball_clear_active;
    int overlap_active;
    int wall_limited;
} SoccerInfo;

typedef struct {
    Soccer *soccer;
    const World *world;
    World world_pred, world_mem;
    Field field;
    double now;
    Vec2 self, self_meas, ball, block_target;
    double heading, heading_meas;
    int confident;
    int tpath_driving;
    Motion motion;
    SoccerInfo info;
} SoccerFrame;

struct RoboAI;
struct blob;

void mode_soccer_step(struct RoboAI *ai, struct blob *blobs);
void mode_adapter_init_battery(void);
void mode_adapter_boost_if_stuck(const World *world, Motion motion);

void soccer_init(Soccer *soccer);
void soccer_step(Soccer *soccer, const World *world, Motion *out, SoccerInfo *info);
void soccer_play_alone(Soccer *soccer, const World *world, Motion *out, SoccerInfo *info);

#endif
