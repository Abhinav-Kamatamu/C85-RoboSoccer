// RoboSoccer mode 1, penalty shot

#include "mode_penalty.h"
#include "ai_config.h"
#include "fsm.h"
#include "geometry.h"
#include <math.h>

static Kick g_kick;
static int g_ready_frames;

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
    if (status != SKILL_DONE)
        return P_READY;
    g_kick.restages = 0;
    g_kick.stage_fails = 0;
    g_kick.backing_out = 0;
    kick_plan(&g_kick);
    return P_STAGE;
}

// drive behind the ball
static SkillStatus run_stage(World *world, Motion *out) {
    (void)world;
    return kick_stage(&g_kick, out);
}

// in position we align, too slow we back off
static int next_stage(World *world, SkillStatus status, double t) {
    (void)world;
    if (kick_ball_moved(&g_kick)) {
        kick_plan(&g_kick);
        return P_STAGE;
    }
    if (status == SKILL_DONE) {
        g_kick.aligned_frames = 0;
        return P_ALIGN;
    }
    if (!kick_stalled(&g_kick) && t <= PENALTY_STAGE_MAX_S)
        return P_STAGE;
    g_kick.stage_fails++;
    return P_REPOSITION;
}

// turn until aimed
static SkillStatus run_align(World *world, Motion *out) {
    (void)world;
    return kick_align(&g_kick, out);
}

// aimed we strike, badly off at the deadline we retry
static int next_align(World *world, SkillStatus status, double t) {
    (void)world;
    if (kick_ball_moved(&g_kick)) {
        kick_plan(&g_kick);
        return P_STAGE;
    }
    if (status == SKILL_FAILED && g_kick.restages < 2) {
        g_kick.restages++;
        return P_STAGE;
    }
    // careful alignment counts, but do not stand there forever
    if (status == SKILL_DONE) {
        kick_start_strike(&g_kick);
        return P_STRIKE;
    }
    if (t <= PENALTY_ALIGN_MAX_S)
        return P_ALIGN;
    // out of time and still badly off, back off and line up again rather than miss
    if (fabs(wrap(g_kick.aim_heading - g_kick.heading)) > PENALTY_ABORT_RAD && g_kick.restages < 3) {
        g_kick.restages++;
        return P_REPOSITION;
    }
    kick_start_strike(&g_kick);
    return P_STRIKE;
}

// hit it once
static double g_strike_t;

// run up and swing
static SkillStatus run_strike(World *world, Motion *out) {
    return kick_strike(&g_kick, world->now - g_strike_t, out);
}

// done once the ball was reached, otherwise retry
static int next_strike(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status != SKILL_DONE)
        return P_STRIKE;
    // never reached it, so the shot has not been taken yet
    return g_kick.touched || g_kick.kicked ? P_SHOT_DONE : P_REPOSITION;
}

// back off and retry
static double g_back_t;

// back away before another try
static SkillStatus run_reposition(World *world, Motion *out) {
    return kick_back_off(&g_kick, world->now - g_back_t, out);
}

// plan again from the new spot
static int next_reposition(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status != SKILL_DONE)
        return P_REPOSITION;
    kick_plan(&g_kick);
    return P_STAGE;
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
    if (status != SKILL_DONE)
        return P_LEAVE_GOAL;
    kick_plan(&g_kick);
    return P_STAGE;
}

// shot done and lost both stand still
static SkillStatus run_hold(World *world, Motion *out) {
    (void)world;
    (void)out;
    return SKILL_RUNNING;
}

// one shot only, stay here
static int next_done(World *world, SkillStatus status, double t) {
    (void)world;
    (void)status;
    (void)t;
    return P_SHOT_DONE;
}

// carry on when we see ourselves again
static int next_lost(World *world, SkillStatus status, double t) {
    (void)status;
    (void)t;
    if (!world->self.valid)
        return P_LOST;
    kick_plan(&g_kick);
    return P_STAGE;
}

static const StateDef g_penalty_states[] = {
    {P_READY, "P_READY", run_ready, next_ready},
    {P_STAGE, "P_STAGE", run_stage, next_stage},
    {P_ALIGN, "P_ALIGN", run_align, next_align},
    {P_STRIKE, "P_STRIKE", run_strike, next_strike},
    {P_REPOSITION, "P_REPOSITION", run_reposition, next_reposition},
    {P_LEAVE_GOAL, "P_LEAVE_GOAL", run_leave_goal, next_leave_goal},
    {P_SHOT_DONE, "P_SHOT_DONE", run_hold, next_done},
    {P_LOST, "P_LOST", run_hold, next_lost},
};
#define N_PENALTY_STATES (int)(sizeof(g_penalty_states) / sizeof(g_penalty_states[0]))

// forget the last shot
void mode_penalty_reset(void) {
    kick_init(&g_kick);
    g_ready_frames = 0;
}

// the kick memory, the adapter needs its swinger
Kick *mode_penalty_kick(void) { return &g_kick; }

// states that can interrupt any other
static int preempt(int state) {
    if (state == P_SHOT_DONE || state == P_READY)
        return state;
    if (g_kick.now - g_kick.self_t > 0.3)
        return state == P_STRIKE && g_kick.touched ? P_SHOT_DONE : P_LOST;
    if (state != P_STRIKE && state != P_LOST && kick_in_goal_end(&g_kick, 6.0))
        return P_LEAVE_GOAL;
    return state;
}

// one frame of penalty
int mode_penalty_fsm_step(World *world, int state, Motion *out) {
    static int last_state = -1;
    kick_sense(&g_kick, world);
    int now_state = preempt(state);
    if (now_state != state)
        fsm_log_transition(g_penalty_states, N_PENALTY_STATES, state, now_state, world->now, "pre-empt");
    // time the strike and the back off from when they start
    if (now_state != last_state && now_state == P_STRIKE)
        g_strike_t = world->now;
    if (now_state != last_state && now_state == P_REPOSITION)
        g_back_t = world->now;
    last_state = now_state;

    int next_id = fsm_step(g_penalty_states, N_PENALTY_STATES, world, now_state, out);
    // a camera dropout for a few frames, carry on with the last command
    if (!world->self.valid && now_state != P_LOST && now_state != P_SHOT_DONE) {
        *out = g_kick.sent;
        next_id = now_state;
    }
    if (now_state != P_LEAVE_GOAL)
        *out = kick_goal_guard(&g_kick, *out);
    *out = kick_wall_guard(&g_kick, *out, dist(g_kick.self, g_kick.stage_point) < 20.0 ? 0.0 : 0.25,
                           now_state == P_STRIKE);
    // the pose model is told the turn we expect, the motors get the corrected spin
    kick_sent(&g_kick, *out);
    *out = kick_spin_correct(*out);
    return next_id;
}
