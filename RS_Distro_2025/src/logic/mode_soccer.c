// RoboSoccer mode 0, every frame we pick a state, run it and then apply the safety checks

#include "mode_soccer.h"
#include "fsm.h"
#include "soccer_sense.h"
#include "skills.h"
#include "skill_shot.h"
#include "skill_wall.h"
#include "skill_recover.h"
#include "skill_safety.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>
#include <string.h>

// the frame the current state is working on
static SoccerFrame *g_frame;

// clean start for a match
void soccer_init(Soccer *soccer) {
    memset(soccer, 0, sizeof *soccer);
    role_init(&soccer->role);
    ballmem_init(&soccer->ball_mem);
    attack_init(&soccer->attack);
    defend_init(&soccer->defend);
    soccer->gear = 1;
    soccer->opp_speed = PLAN_OPP_SPEED_CMPS;
    soccer->opp_vmax = OPP_SPEED_INIT_CMPS;
    soccer->last_self_t = -1;
    soccer->state = S_READY;
}

// ask the defence if it wants this frame, it picks the spot and the move together
static int try_defend(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;

    DefendIn defend_in;
    memset(&defend_in, 0, sizeof defend_in);
    defend_in.field = frame->field;
    defend_in.now = frame->now;
    defend_in.self = frame->self;
    defend_in.heading = frame->heading;
    defend_in.v = soccer->last_motion.v;
    defend_in.ball_valid = world->ball.valid || frame->confident;
    defend_in.ball = frame->ball;
    defend_in.ball_vel = world->ball.vel;
    defend_in.opp_valid = world->opp.valid;
    defend_in.opp = world->opp.pos;
    defend_in.opp_vel = world->opp.vel;
    defend_in.opp_heading = world->opp.heading;
    defend_in.opp_speed = fmax(soccer->opp_vmax, 1.0);

    Motion defend_motion;
    soccer->defend_active = defend_step(&soccer->defend, &defend_in, &defend_motion, &frame->info.target);
    if (!soccer->defend_active)
        return 0;
    // drop any shot we were setting up
    frame->motion = defend_motion;
    soccer->have_plan = 0;
    soccer->phase = PHASE_TRANSIT;
    soccer->fallback_phase = 0;
    return 1;
}

// the attack takes any ball it can get behind, walls are left to the shot states
static int attack_applies(SoccerFrame *frame, Role role) {
    Soccer *soccer = frame->soccer;
    int wall_pivot =
        soccer->have_plan && soccer->plan.kind == PLAN_WALL_TRAP && soccer->phase == PHASE_STRIKE;
    return frame->confident && role != ROLE_SEARCH && !wall_pivot &&
           attack_can_take(&frame->field, frame->ball, soccer->attack_active);
}

// hand the frame to the smooth attack and fire the swinger when it asks
static void attack_frame(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;

    AttackIn attack_in;
    memset(&attack_in, 0, sizeof attack_in);
    attack_in.field = frame->field;
    attack_in.now = frame->now;
    attack_in.self = frame->self;
    attack_in.heading = frame->heading;
    attack_in.v = soccer->last_motion.v;
    attack_in.ball_valid = world->ball.valid;
    attack_in.ball = frame->ball;
    attack_in.ball_vel = world->ball.vel;
    attack_in.opp_valid = world->opp.valid;
    attack_in.opp = world->opp.pos;
    attack_in.opp_vel = world->opp.vel;
    attack_in.swinger = 1;
    attack_in.opp_still_s = soccer->defend.opp_still_s;
    attack_in.seen_ok = world->ball.valid;
    attack_in.self_seen = frame->self_meas;
    attack_in.heading_seen = frame->heading_meas;

    // just taking over, forget what it was doing last time
    if (!soccer->attack_active) {
        soccer->attack.mode = 0;
        soccer->attack.stall_t0 = 0;
        soccer->attack.mode_t = frame->now;
    }
    frame->motion = attack_control(&soccer->attack, &attack_in);
    if (soccer->attack.kick) {
        soccer->attack.kick = 0;
        if (soccer->swinger.stage == 0)
            swing_fire(soccer, frame->now, 0);
    }
    soccer->have_plan = 0;
    soccer->phase = PHASE_TRANSIT;
    soccer->fallback_phase = 0;
    soccer->attack_active = 1;
    frame->info.target = frame->ball;
}

// which defence state matches what the defence decided to do
static int defend_state(const Soccer *soccer) {
    if (soccer->defend.state == DEFEND_KEEPER)
        return S_DEFEND_KEEP;
    if (soccer->defend.state == DEFEND_INTERCEPT)
        return S_DEFEND_INTERCEPT;
    return soccer->defend.state == DEFEND_CHALLENGE ? S_DEFEND_CHARGE : S_DEFEND_POSITION;
}

// a planned shot, which is also how wall balls are handled, the shot phase says which step we are on
static int shot_state(SoccerFrame *frame, int attacking) {
    Soccer *soccer = frame->soccer;
    int wall_busy = soccer->plan.kind == PLAN_WALL_TRAP &&
                    (soccer->phase == PHASE_ALIGN ||
                     (soccer->phase == PHASE_STRIKE && soccer->trap_stage >= TRAP_STAGE_PIVOT) ||
                     dist(frame->self, frame->ball) < trap_leash(&soccer->plan, frame->ball));
    if (!(attacking || wall_busy) || !soccer->have_plan || soccer->plan.kind == PLAN_NONE)
        return 0;
    static const int step[] = {S_ATTACK_STAGE, S_ATTACK_ALIGN, S_ATTACK_STRIKE, S_FOLLOW_THROUGH};
    return step[soccer->phase];
}

// the next state to go to, based on order of importance
static int choose_state(SoccerFrame *frame) {
    Soccer *soccer = frame->soccer;
    const World *world = frame->world;

    // against the other robot a stall is just pushing, so forget it
    if (settings()->clash && world->opp.valid && dist(frame->self, world->opp.pos) < OPP_CONTACT_CM) {
        soccer->recover_until = 0;
        soccer->stall_t0 = 0;
    }
    // safety first, these skip planning altogether
    if (!field_robot_ok(&frame->field, frame->self, 6.0))
        return S_LEAVE_GOAL;
    if (frame->now < soccer->recover_until)
        return S_UNSTICK;

    check_stall(frame);
    update_plan(frame);
    Role role = pick_role(frame);

    // defence goes first
    if (try_defend(frame)) {
        soccer->attack_active = 0;
        return defend_state(soccer);
    }
    if (role == ROLE_BLOCK && settings()->one_defender)
        role = ROLE_CONTEST;
    if (attack_applies(frame, role))
        return S_ATTACK_RUN;
    soccer->attack_active = 0;

    int attacking = role == ROLE_ATTACK || role == ROLE_CONTEST || role == ROLE_CLEAR;
    int shot = shot_state(frame, attacking);
    if (shot)
        return shot;
    if (attacking)
        return S_RECOVER;
    return role == ROLE_BLOCK ? S_HOLD_BLOCK : S_SEARCH;
}

// hand the skill result back to the table
static SkillStatus frame_motion(Motion *out) {
    *out = g_frame->motion;
    return SKILL_RUNNING;
}

// *** State functions that call a skill ***

static SkillStatus run_kickoff(World *world, Motion *out) {
    (void)world;
    skill_kickoff(g_frame);
    return frame_motion(out);
}

// drive behind the ball
static SkillStatus run_attack_stage(World *world, Motion *out) {
    (void)world;
    SkillStatus status = skill_shot_stage(g_frame);
    *out = g_frame->motion;
    return status;
}

// curve straight in and carry it
static SkillStatus run_attack_run(World *world, Motion *out) {
    (void)world;
    attack_frame(g_frame);
    return frame_motion(out);
}

// turn to face the shot
static SkillStatus run_attack_align(World *world, Motion *out) {
    (void)world;
    SkillStatus status = skill_shot_align(g_frame);
    *out = g_frame->motion;
    return status;
}

// push or swing
static SkillStatus run_attack_strike(World *world, Motion *out) {
    (void)world;
    SkillStatus status = skill_shot_strike(g_frame);
    *out = g_frame->motion;
    return status;
}

// brief pause after a shot
static SkillStatus run_follow_through(World *world, Motion *out) {
    (void)world;
    SkillStatus status = skill_follow_through(g_frame);
    *out = g_frame->motion;
    return status;
}

// no plan so nudge the ball loose
static SkillStatus run_recover(World *world, Motion *out) {
    (void)world;
    skill_no_plan(g_frame);
    return frame_motion(out);
}

// get out of a goal area
static SkillStatus run_leave_goal(World *world, Motion *out) {
    (void)world;
    skill_leave_goal(g_frame);
    return frame_motion(out);
}

// back away from a stall
static SkillStatus run_unstick(World *world, Motion *out) {
    (void)world;
    skill_unstick(g_frame);
    return frame_motion(out);
}

// the defence already produced its move while deciding
static SkillStatus run_defend(World *world, Motion *out) {
    (void)world;
    return frame_motion(out);
}

// wait between the ball and our goal
static SkillStatus run_hold_block(World *world, Motion *out) {
    (void)world;
    skill_hold_block(g_frame);
    return frame_motion(out);
}

// look where the ball should be
static SkillStatus run_search(World *world, Motion *out) {
    (void)world;
    skill_search(g_frame);
    return frame_motion(out);
}

// creep while we cannot see ourselves
static SkillStatus run_lost(World *world, Motion *out) {
    (void)world;
    skill_creep_back(g_frame);
    return frame_motion(out);
}

// set up the strike phase
static void start_strike(SoccerFrame *frame, int gear) {
    Soccer *soccer = frame->soccer;
    soccer->phase = PHASE_STRIKE;
    soccer->phase_t = frame->now;
    soccer->strike_ball_start = frame->ball;
    soccer->in_contact = 0;
    soccer->gear = gear;
}

// Make sure that you are actually aligned before striking.
static int next_after_stage(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status == SKILL_DONE) {
        start_strike(g_frame, 1);
        return S_ATTACK_STRIKE;
    }
    if (status == SKILL_FAILED) {
        g_frame->soccer->phase = PHASE_ALIGN;
        g_frame->soccer->phase_t = g_frame->now;
        g_frame->soccer->align_ok = 0;
        return S_ATTACK_ALIGN;
    }
    return S_ATTACK_STAGE;
}

// After aligning, we strike. Else, we go back to the staging phase.
static int next_after_align(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    Soccer *soccer = g_frame->soccer;
    if (status == SKILL_DONE) {
        start_strike(g_frame, soccer->plan.reverse ? -1 : 1);
        return S_ATTACK_STRIKE;
    }
    if (status == SKILL_FAILED) {
        soccer->phase = PHASE_TRANSIT;
        soccer->wp_index = soccer->plan.nwp - 1;
        soccer->phase_t = g_frame->now;
        return S_ATTACK_STAGE;
    }
    return S_ATTACK_ALIGN;
}

// once the strike is over we follow through
static int next_after_strike(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status != SKILL_DONE)
        return S_ATTACK_STRIKE;
    g_frame->soccer->phase = PHASE_FOLLOW;
    g_frame->soccer->phase_t = g_frame->now;
    return S_FOLLOW_THROUGH;
}

// the shot is over, drop the plan so a new one starts from staging
static int next_after_follow(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status != SKILL_DONE)
        return S_FOLLOW_THROUGH;
    g_frame->soccer->have_plan = 0;
    return S_ATTACK_STAGE;
}

// no steps of its own, what happens next is picked from what we see next frame
static int next_reselect(World *world, SkillStatus status, double t) {
    (void)world;
    (void)status;
    (void)t;
    return g_frame->info.state;
}

// nothing to do yet
static SkillStatus run_ready(World *world, Motion *out) {
    (void)world;
    return frame_motion(out);
}

static const StateDef g_soccer_states[] = {
    {S_READY, "S_READY", run_ready, next_reselect},
    {S_KICKOFF, "S_KICKOFF", run_kickoff, next_reselect},
    {S_ATTACK_STAGE, "S_ATTACK_STAGE", run_attack_stage, next_after_stage},
    {S_ATTACK_RUN, "S_ATTACK_RUN", run_attack_run, next_reselect},
    {S_ATTACK_ALIGN, "S_ATTACK_ALIGN", run_attack_align, next_after_align},
    {S_ATTACK_STRIKE, "S_ATTACK_STRIKE", run_attack_strike, next_after_strike},
    {S_FOLLOW_THROUGH, "S_FOLLOW_THROUGH", run_follow_through, next_after_follow},
    {S_RECOVER, "S_RECOVER", run_recover, next_reselect},
    {S_LEAVE_GOAL, "S_LEAVE_GOAL", run_leave_goal, next_reselect},
    {S_UNSTICK, "S_UNSTICK", run_unstick, next_reselect},
    {S_DEFEND_POSITION, "S_DEFEND_POSITION", run_defend, next_reselect},
    {S_HOLD_BLOCK, "S_HOLD_BLOCK", run_hold_block, next_reselect},
    {S_DEFEND_KEEP, "S_DEFEND_KEEP", run_defend, next_reselect},
    {S_DEFEND_INTERCEPT, "S_DEFEND_INTERCEPT", run_defend, next_reselect},
    {S_DEFEND_CHARGE, "S_DEFEND_CHARGE", run_defend, next_reselect},
    {S_SEARCH, "S_SEARCH", run_search, next_reselect},
    {S_LOST, "S_LOST", run_lost, next_reselect},
};
#define N_SOCCER_STATES (int)(sizeof(g_soccer_states) / sizeof(g_soccer_states[0]))

// run one row of the table, then let it move on if it has finished its step
static void soccer_run_state(SoccerFrame *frame, int state) {
    const StateDef *row = fsm_find(g_soccer_states, N_SOCCER_STATES, state);
    World world = *frame->world;
    Motion out;
    g_frame = frame;
    SkillStatus status = row->run(&world, &out);
    frame->motion = out;
    frame->info.state = state;
    row->next(&world, status, 0);
}

// one frame of soccer
void soccer_step(Soccer *soccer, const World *seen, Motion *out, SoccerInfo *info_out) {
    SoccerFrame frame;
    memset(&frame, 0, sizeof frame);
    frame.soccer = soccer;

    // clean up the camera data
    World world = *seen;
    sanitize_agent(&world.self, 1);
    sanitize_agent(&world.opp, 0);
    sanitize_agent(&world.ball, 0);
    if (!isfinite(world.now))
        world.now = soccer->have_plan ? soccer->plan_t : 0.0;
    double now = world.now;

    // first frame or play resumed after a pause
    if (soccer->last_step_t <= 0 || now - soccer->last_step_t > 1.0 || now < soccer->last_step_t) {
        soccer->kick_arm_t = now > 0 ? now : 1e-9;
        soccer->charge_t0 = 0;
        soccer->recover_until = 0;
        soccer->stall_t0 = 0;
    }
    soccer->last_step_t = now;
    swinger_update(&soccer->swinger, now);
    swing_adapt_update(soccer, &world, now);
    frame.world = &world;
    frame.now = now;
    frame.field = field_from_world(&world);

    // without our own position there is nothing to steer
    if (world.self.valid) {
        soccer->last_self_t = now;
        estimate_pose(&frame);
        track_objects(&frame);
        soccer_run_state(&frame, choose_state(&frame));
        safety_filters(&frame);
        // a kickoff overrides whatever was chosen
        if (kickoff_active(&frame))
            soccer_run_state(&frame, S_KICKOFF);
        // remember what we sent for the heading and pose estimates
        soccer->last_motion = frame.motion;
        soccer->turn_hist_i = (soccer->turn_hist_i + 1) % HIT_HIST;
        soccer->turn_hist_t[soccer->turn_hist_i] = now;
        soccer->turn_hist[soccer->turn_hist_i] = frame.motion.w;
        pose_observe(&soccer->pose, now, frame.motion, frame.self_meas, frame.heading_meas);
    } else {
        soccer_run_state(&frame, S_LOST);
    }

    if (frame.info.state != soccer->state) {
        fsm_log_transition(g_soccer_states, N_SOCCER_STATES, soccer->state, frame.info.state, now,
                           frame.info.state == S_KICKOFF || frame.info.state == S_LOST ? "pre-empt" : "next");
        soccer->state = frame.info.state;
    }
    *out = frame.motion;
    if (info_out)
        *info_out = frame.info;
}
