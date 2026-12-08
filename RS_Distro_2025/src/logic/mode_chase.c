// RoboSoccer mode 2, chase the ball and keep kicking it at the goal

#include "mode_chase.h"
#include "fsm.h"

static Soccer *g_soccer;
static SoccerInfo *g_info;

// chasing is the soccer attack skills with nobody else on the field
static SkillStatus run_chase(World *world, Motion *out) {
    soccer_play_alone(g_soccer, world, out, g_info);
    return SKILL_RUNNING;
}

static int next_chase(World *world, SkillStatus status, double t);

static const StateDef g_chase_states[] = {
    {C_READY, "C_READY", run_chase, next_chase, 0},
    {C_ATTACK_STAGE, "C_ATTACK_STAGE", run_chase, next_chase, 0},
    {C_ATTACK_RUN, "C_ATTACK_RUN", run_chase, next_chase, 0},
    {C_ATTACK_ALIGN, "C_ATTACK_ALIGN", run_chase, next_chase, 0},
    {C_ATTACK_STRIKE, "C_ATTACK_STRIKE", run_chase, next_chase, 0},
    {C_FOLLOW_THROUGH, "C_FOLLOW_THROUGH", run_chase, next_chase, 0},
    {C_RECOVER, "C_RECOVER", run_chase, next_chase, 0},
    {C_LEAVE_GOAL, "C_LEAVE_GOAL", run_chase, next_chase, 0},
    {C_UNSTICK, "C_UNSTICK", run_chase, next_chase, 0},
    {C_HOLD_BLOCK, "C_HOLD_BLOCK", run_chase, next_chase, 0},
    {C_SEARCH, "C_SEARCH", run_chase, next_chase, 0},
    {C_LOST, "C_LOST", run_chase, next_chase, 0},
};
#define N_CHASE_STATES (int)(sizeof(g_chase_states) / sizeof(g_chase_states[0]))

// follow whichever skill was picked this frame
static int next_chase(World *world, SkillStatus status, double t) {
    (void)world;
    (void)status;
    (void)t;
    int next = 200 + g_info->state;
    return fsm_find(g_chase_states, N_CHASE_STATES, next) ? next : C_SEARCH;
}

int mode_chase_fsm_step(Soccer *soccer, World *world, int state, Motion *out_motion, SoccerInfo *info) {
    g_soccer = soccer;
    g_info = info;
    return fsm_step(g_chase_states, N_CHASE_STATES, world, state, out_motion);
}
