#include "fsm.h"
#include <stdio.h>

// find the state with this id
const StateDef *fsm_find(const StateDef *table, int count, int id) {
    for (int i = 0; i < count; i++)
        if (table[i].id == id)
            return &table[i];
    return NULL;
}

// print a state change
void fsm_log_transition(const StateDef *table, int count, int from_id, int to_id, double now,
                        const char *reason) {
    const StateDef *f = fsm_find(table, count, from_id);
    const StateDef *t = fsm_find(table, count, to_id);
    fprintf(stderr, "t=%.2f %d %s -> %d %s (%s)\n", now, from_id, f ? f->name : "start", to_id,
            t ? t->name : "?", reason);
}

// run the current state and move to the next one
int fsm_step(const StateDef *table, int count, World *world, int state, Motion *out) {
    static int prev_state = -1;
    static double t_entered = 0;
    if (state != prev_state) {
        prev_state = state;
        t_entered = world->now;
    }
    const StateDef *row = fsm_find(table, count, state);
    out->v = 0;
    out->w = 0;
    if (!row)
        return state;
    SkillStatus s = row->run(world, out);
    int next_id = row->next(world, s, world->now - t_entered);
    if (next_id != state)
        fsm_log_transition(table, count, state, next_id, world->now, "state");
    return next_id;
}
