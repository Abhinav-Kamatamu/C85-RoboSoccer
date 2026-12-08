// RoboSoccer state tables, one table per mode

#ifndef LOGIC_FSM_H
#define LOGIC_FSM_H

#include "world.h"

typedef struct StateDef {
    int id;
    const char *name;
    // runs every frame we are in this state and says what to do
    SkillStatus (*run)(World *w, Motion *out);
    // picks the next state from the status and the time spent here
    int (*next)(World *w, SkillStatus s, double t_in_state);
    // longest we expect to stay, 0 for no limit
    double timeout_s;
} StateDef;

const StateDef *fsm_find(const StateDef *table, int count, int id);

// Print a state change so we can follow the arrows while testing
void fsm_log_transition(const StateDef *table, int count, int from_id, int to_id, double now,
                        const char *reason);

// Run one frame of a table and return the next state id
int fsm_step(const StateDef *table, int count, World *world, int state, Motion *out);

#endif
