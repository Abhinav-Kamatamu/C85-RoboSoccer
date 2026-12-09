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

// every new kick starts fresh
static int go_again(void) {
    g_kick.kicked = 0;
    return C_CHASE;
}

// wait for a clear view
static SkillStatus run_ready(World *world, Motion *out) {
    (void)out;
    g_ready_frames = world->self.valid && world->ball.valid ? g_ready_frames + 1 : 0;
    return g_ready_frames >= PENALTY_READY_FRAMES ? SKILL_DONE : SKILL_RUNNING;
}

// start once we see clearly
static int next_ready(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    return status == SKILL_DONE ? go_again() : C_READY;
}

// drive to the ball
static SkillStatus run_chase(World *world, Motion *out) {
    (void)world;
    return kick_chase(&g_kick, out);
}

// in reach we kick, stuck or too slow we back off
static int next_chase(World *world, SkillStatus status, double t) {
    (void)world;
    if (status == SKILL_DONE)
        return C_KICK;
    if (status == SKILL_FAILED || kick_stalled(&g_kick) || t > PENALTY_STAGE_MAX_S)
        return C_REPOSITION;
    return C_CHASE;
}

// kick it
static SkillStatus run_kick(World *world, Motion *out) {
    return kick_swing(&g_kick, world->now - g_entered_t, out);
}

// after the swing we watch
static int next_kick(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    return status == SKILL_DONE ? C_FOLLOW_THROUGH : C_KICK;
}

// stand still while the ball rolls away
static SkillStatus run_watch(World *world, Motion *out) {
    (void)out;
    return world->now - g_entered_t > CHASE_WATCH_S ? SKILL_DONE : SKILL_RUNNING;
}

// then go after it again
static int next_watch(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status != SKILL_DONE)
        return C_FOLLOW_THROUGH;
    return go_again();
}

// back off and retry
static SkillStatus run_reposition(World *world, Motion *out) {
    return kick_back_off(&g_kick, world->now - g_entered_t, out);
}

// plan again from the new spot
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

// once out we carry on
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

// ball back in sight, chase it
static int next_search(World *world, SkillStatus status, double t) {
    (void)status;
    (void)t;
    (void)world;
    return g_kick.now - g_kick.ball_t < 0.2 && !kick_ball_in_their_goal(&g_kick) ? go_again() : C_SEARCH;
}

// wait until we see ourselves
static SkillStatus run_hold(World *world, Motion *out) {
    (void)world;
    (void)out;
    return SKILL_RUNNING;
}

// carry on when we see ourselves again
static int next_lost(World *world, SkillStatus status, double t) {
    (void)status;
    (void)t;
    return world->self.valid ? go_again() : C_LOST;
}

static const StateDef g_chase_states[] = {
    {C_READY, "C_READY", run_ready, next_ready},
    {C_CHASE, "C_CHASE", run_chase, next_chase},
    {C_KICK, "C_KICK", run_kick, next_kick},
    {C_FOLLOW_THROUGH, "C_FOLLOW_THROUGH", run_watch, next_watch},
    {C_REPOSITION, "C_REPOSITION", run_reposition, next_reposition},
    {C_LEAVE_GOAL, "C_LEAVE_GOAL", run_leave_goal, next_leave_goal},
    {C_SEARCH, "C_SEARCH", run_search, next_search},
    {C_LOST, "C_LOST", run_hold, next_lost},
};
#define N_CHASE_STATES (int)(sizeof(g_chase_states) / sizeof(g_chase_states[0]))

// forget the last chase
void mode_chase_reset(void) {
    kick_init(&g_kick);
    g_ready_frames = 0;
}

// the kick memory, the adapter needs its swinger
Kick *mode_chase_kick(void) { return &g_kick; }

// states that can interrupt any other
static int preempt(int state) {
    if (state == C_READY)
        return state;
    if (g_kick.now - g_kick.self_t > 0.3)
        return C_LOST;
    if (state != C_KICK && state != C_LOST && kick_in_goal_end(&g_kick, 6.0))
        return C_LEAVE_GOAL;
    // the ball has been gone a while or is sitting in their goal
    if (state != C_KICK && state != C_LOST && state != C_LEAVE_GOAL &&
        (g_kick.now - g_kick.ball_t > 1.0 || kick_ball_in_their_goal(&g_kick)))
        return C_SEARCH;
    return state;
}

// one frame of chase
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
    // close to the ball we let the nose reach it, even beside a wall
    double look_s = dist(g_kick.self, g_kick.ball) > 30.0 ? 0.25 : 0.05;
    *out = kick_wall_guard(&g_kick, *out, look_s, 0);
    // the pose model is told the turn we expect, the motors get the corrected spin
    kick_sent(&g_kick, *out);
    *out = kick_spin_correct(*out);
    return next_id;
}
