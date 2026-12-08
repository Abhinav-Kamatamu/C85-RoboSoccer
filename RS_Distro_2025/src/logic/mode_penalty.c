// RoboSoccer mode 1, penalty shot

// tried a separate line up and push routine, the soccer attack scored more often so we reuse it

#include "mode_penalty.h"
#include "ai_config.h"
#include "fsm.h"
#include "geometry.h"
#include <math.h>

static Soccer *g_soccer;
static SoccerInfo *g_info;
static int g_ready_frames;

static int in_their_goal(const World *world) {
    Field field = field_from_world(world);
    double their_x = field.own_at_low_x ? field.max.x : field.min.x;
    double past_line = their_x > 0.5 * (field.min.x + field.max.x)
                           ? world->ball.pos.x - (their_x - field.depth)
                           : (their_x + field.depth) - world->ball.pos.x;
    return world->ball.valid && past_line > 1.0 &&
           fabs(world->ball.pos.y - field.mid_y) < field.goal_half_width;
}

static SkillStatus run_ready(World *world, Motion *out) {
    (void)out;
    g_ready_frames = world->self.valid && world->ball.valid ? g_ready_frames + 1 : 0;
    return g_ready_frames >= PENALTY_READY_FRAMES ? SKILL_DONE : SKILL_RUNNING;
}

static int next_ready(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    return status == SKILL_DONE ? P_ATTACK_STAGE : P_READY;
}

// the soccer skills aim, carry the ball for speed and swing for the last push
static SkillStatus run_shot(World *world, Motion *out) {
    soccer_play_alone(g_soccer, world, out, g_info);
    return in_their_goal(world) ? SKILL_DONE : SKILL_RUNNING;
}

static int next_shot(World *world, SkillStatus status, double t);

static SkillStatus run_done(World *world, Motion *out) {
    (void)world;
    (void)out;
    return SKILL_DONE;
}

static int next_done(World *world, SkillStatus status, double t) {
    (void)world;
    (void)status;
    (void)t;
    return P_SHOT_DONE;
}

static const StateDef g_penalty_states[] = {
    {P_READY, "P_READY", run_ready, next_ready, 0},
    {P_ATTACK_STAGE, "P_ATTACK_STAGE", run_shot, next_shot, 0},
    {P_ATTACK_RUN, "P_ATTACK_RUN", run_shot, next_shot, 0},
    {P_ATTACK_ALIGN, "P_ATTACK_ALIGN", run_shot, next_shot, 0},
    {P_ATTACK_STRIKE, "P_ATTACK_STRIKE", run_shot, next_shot, 0},
    {P_FOLLOW_THROUGH, "P_FOLLOW_THROUGH", run_shot, next_shot, 0},
    {P_RECOVER, "P_RECOVER", run_shot, next_shot, 0},
    {P_LEAVE_GOAL, "P_LEAVE_GOAL", run_shot, next_shot, 0},
    {P_UNSTICK, "P_UNSTICK", run_shot, next_shot, 0},
    {P_HOLD_BLOCK, "P_HOLD_BLOCK", run_shot, next_shot, 0},
    {P_SEARCH, "P_SEARCH", run_shot, next_shot, 0},
    {P_LOST, "P_LOST", run_shot, next_shot, 0},
    {P_SHOT_DONE, "P_SHOT_DONE", run_done, next_done, 0},
};
#define N_PENALTY_STATES (int)(sizeof(g_penalty_states) / sizeof(g_penalty_states[0]))

// follow whichever skill was picked this frame until the ball is in
static int next_shot(World *world, SkillStatus status, double t) {
    (void)world;
    (void)t;
    if (status == SKILL_DONE)
        return P_SHOT_DONE;
    int next = 100 + g_info->state;
    return fsm_find(g_penalty_states, N_PENALTY_STATES, next) ? next : P_SEARCH;
}

int mode_penalty_fsm_step(Soccer *soccer, World *world, int state, Motion *out_motion, SoccerInfo *info) {
    g_soccer = soccer;
    g_info = info;
    return fsm_step(g_penalty_states, N_PENALTY_STATES, world, state, out_motion);
}
