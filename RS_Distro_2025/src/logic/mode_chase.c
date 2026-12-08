// RoboSoccer mode 2, kick the ball and chase it around the field

#include "mode_chase.h"
#include "ai_config.h"
#include "fsm.h"
#include "geometry.h"
#include "skills.h"
#include <math.h>

static Kick g_kick;
static int g_ready_frames;
static double g_entered_t;

// every new kick starts from a fresh line
static int go_again(void) {
    g_kick.restages = 0;
    kick_plan(&g_kick);
    return C_STAGE;
}

// wait for a clear view
static SkillStatus run_ready(World *world, Motion *out) {
    (void)out;
    g_ready_frames = world->self.valid && world->ball.valid ? g_ready_frames + 1 : 0;
    return g_ready_frames >= PENALTY_READY_FRAMES ? SKILL_DONE : SKILL_RUNNING;
}

static int next_ready(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    return status == SKILL_DONE ? go_again() : C_READY;
}

// drive behind the ball
static SkillStatus run_stage(World *world, Motion *out) {
    (void)world;
    return kick_stage(&g_kick, out);
}

static int next_stage(World *world, SkillStatus status, double t) {
    (void)world;
    if (kick_ball_moved(&g_kick))
        return go_again();
    if (status == SKILL_DONE) {
        g_kick.aligned_frames = 0;
        return C_ALIGN;
    }
    return kick_stalled(&g_kick) || t > PENALTY_STAGE_MAX_S ? C_REPOSITION : C_STAGE;
}

// turn until aimed
static SkillStatus run_align(World *world, Motion *out) {
    (void)world;
    return kick_align(&g_kick, out);
}

static int next_align(World *world, SkillStatus status, double t) {
    (void)world;
    if (kick_ball_moved(&g_kick))
        return go_again();
    if (status == SKILL_FAILED && g_kick.restages < 1) {
        g_kick.restages++;
        return C_STAGE;
    }
    // chasing wants to keep moving, so we settle for less
    return status == SKILL_DONE || t > CHASE_ALIGN_MAX_S ? C_STRIKE : C_ALIGN;
}

// hit it
static SkillStatus run_strike(World *world, Motion *out) {
    return kick_strike(&g_kick, world->now - g_entered_t, out);
}

static int next_strike(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    return status == SKILL_DONE ? C_FOLLOW_THROUGH : C_STRIKE;
}

// stand still while the ball rolls away
static SkillStatus run_watch(World *world, Motion *out) {
    (void)out;
    return world->now - g_entered_t > CHASE_WATCH_S ? SKILL_DONE : SKILL_RUNNING;
}

static int next_watch(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status != SKILL_DONE)
        return C_FOLLOW_THROUGH;
    // too close to line up from here
    return dist(g_kick.self, g_kick.ball) < 22.0 ? C_REPOSITION : go_again();
}

// back off and retry
static SkillStatus run_reposition(World *world, Motion *out) {
    return kick_back_off(&g_kick, world->now - g_entered_t, out);
}

static int next_reposition(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    return status == SKILL_DONE ? go_again() : C_REPOSITION;
}

// get back out
static SkillStatus run_leave_goal(World *world, Motion *out) {
    (void)world;
    return kick_leave_goal(&g_kick, out);
}

static int next_leave_goal(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    return status == SKILL_DONE ? go_again() : C_LEAVE_GOAL;
}

// drive to the last sighting then turn to look
static SkillStatus run_search(World *world, Motion *out) {
    if (kick_ball_in_their_goal(&g_kick))
        return SKILL_RUNNING;
    int gear = 1, arrived;
    *out = steer_to_point(g_kick.self, g_kick.heading, g_kick.ball, &gear, 0, 25.0, 25.0, &arrived);
    if (arrived)
        *out = pivot(0.8, 0.0);
    return world->ball.valid ? SKILL_DONE : SKILL_RUNNING;
}

static int next_search(World *world, SkillStatus status, double t) {
    (void)status;
    (void)t;
    return world->ball.valid && !kick_ball_in_their_goal(&g_kick) ? go_again() : C_SEARCH;
}

// wait until we see ourselves
static SkillStatus run_hold(World *world, Motion *out) {
    (void)world;
    (void)out;
    return SKILL_RUNNING;
}

static int next_lost(World *world, SkillStatus status, double t) {
    (void)status;
    (void)t;
    return world->self.valid ? go_again() : C_LOST;
}

static const StateDef g_chase_states[] = {
    {C_READY, "C_READY", run_ready, next_ready},
    {C_STAGE, "C_STAGE", run_stage, next_stage},
    {C_ALIGN, "C_ALIGN", run_align, next_align},
    {C_STRIKE, "C_STRIKE", run_strike, next_strike},
    {C_FOLLOW_THROUGH, "C_FOLLOW_THROUGH", run_watch, next_watch},
    {C_REPOSITION, "C_REPOSITION", run_reposition, next_reposition},
    {C_LEAVE_GOAL, "C_LEAVE_GOAL", run_leave_goal, next_leave_goal},
    {C_SEARCH, "C_SEARCH", run_search, next_search},
    {C_LOST, "C_LOST", run_hold, next_lost},
};
#define N_CHASE_STATES (int)(sizeof(g_chase_states) / sizeof(g_chase_states[0]))

void mode_chase_reset(void) {
    kick_init(&g_kick);
    g_ready_frames = 0;
}

Kick *mode_chase_kick(void) { return &g_kick; }

// states that can interrupt any other
static int preempt(int state) {
    if (state == C_READY)
        return state;
    if (g_kick.now - g_kick.self_t > 0.3)
        return C_LOST;
    if (state != C_STRIKE && state != C_LOST && !field_robot_ok(&g_kick.field, g_kick.self, 6.0))
        return C_LEAVE_GOAL;
    // the ball has been gone a while or is sitting in their goal
    if (state != C_STRIKE && state != C_LOST && state != C_LEAVE_GOAL &&
        (g_kick.now - g_kick.ball_t > 1.0 || kick_ball_in_their_goal(&g_kick)))
        return C_SEARCH;
    return state;
}

int mode_chase_fsm_step(World *world, int state, Motion *out) {
    static int last_state = -1;
    kick_sense(&g_kick, world);
    int now_state = preempt(state);
    if (now_state != state)
        fsm_log_transition(g_chase_states, N_CHASE_STATES, state, now_state, world->now, "pre-empt");
    if (now_state != last_state)
        g_entered_t = world->now;
    last_state = now_state;

    int next_id = fsm_step(g_chase_states, N_CHASE_STATES, world, now_state, out);
    // a camera dropout for a few frames, carry on with the last command
    if (!world->self.valid && now_state != C_LOST) {
        *out = g_kick.sent;
        next_id = now_state;
    }
    if (now_state != C_LEAVE_GOAL)
        *out = kick_goal_guard(&g_kick, *out);
    kick_sent(&g_kick, *out);
    return next_id;
}
