// pose prediction

#ifndef LOGIC_POSE_H
#define LOGIC_POSE_H

#include "world.h"

#define POSE_RING 24

typedef struct {
    int inited;
    double t_prev;
    double v, w;
    double cmd_t[POSE_RING];
    Motion cmd[POSE_RING];
    int cmd_count, cmd_next;
    double prev_heading;
    int have_psi;
} PoseModel;

void pose_reset(PoseModel *s);
void pose_observe(PoseModel *s, double now, Motion executed, Vec2 pos, double heading);
void pose_predict_pose(const PoseModel *s, double now, Vec2 pos, double heading, Vec2 *pos_out,
                       double *heading_out, double *w_out);

#endif
