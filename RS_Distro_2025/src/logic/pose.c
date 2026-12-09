// predicts where we will be once the last commands have taken effect

#include "pose.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>
#include <string.h>

#define MODEL_H (1.0 / 60.0)

// the command that was active at a given time
static double cmd_at(const PoseModel *s, double tau, Motion *m) {
    double sent_by = tau - PLAN_CMD_DELAY_S;
    int best = -1;
    double best_t = -1e18;
    for (int i = 0; i < s->cmd_count; i++) {
        if (s->cmd_t[i] <= sent_by + 1e-9 && s->cmd_t[i] > best_t) {
            best_t = s->cmd_t[i];
            best = i;
        }
    }
    if (best < 0) {
        m->v = 0;
        m->w = 0;
        return 0;
    }
    *m = s->cmd[best];
    return best_t;
}

// step the motion model forward
static void model_advance(PoseModel *s, double to) {
    if (!s->inited)
        return;
    // speed follows the command with a first order lag
    double lag_gain = 1.0 - exp(-MODEL_H / POSE_TAU_S);
    for (double t = s->t_prev; t < to - 1e-9; t += MODEL_H) {
        Motion motion;
        cmd_at(s, t + 0.5 * MODEL_H, &motion);
        s->v += (motion.v - s->v) * lag_gain;
        s->w += (motion.w - s->w) * lag_gain;
    }
    if (to > s->t_prev)
        s->t_prev = to;
}

// forget the motion history
void pose_reset(PoseModel *s) { memset(s, 0, sizeof *s); }

// remember what we sent and learn how fast we are really moving
void pose_observe(PoseModel *s, double now, Motion executed, Vec2 pos, double heading) {
    static Vec2 prev_pos;
    static double prev_t = -1;

    if (!s->inited || now - s->t_prev > 0.5) {
        pose_reset(s);
        s->inited = 1;
        s->t_prev = now;
        prev_t = -1;
    }
    model_advance(s, now);

    // correct the model with what the camera says we did
    if (prev_t > 0 && now - prev_t > 0.02 && now - prev_t < 0.2) {
        double dt = now - prev_t;
        double v_meas = ((pos.x - prev_pos.x) * cos(heading) + (pos.y - prev_pos.y) * sin(heading)) / dt;
        double w_meas = s->have_psi ? wrap(heading - s->prev_heading) / dt : s->w;
        s->v += POSE_MEAS_GAIN * (v_meas - s->v);
        s->w += POSE_MEAS_GAIN * (clamp(w_meas, -6, 6) - s->w);
    }
    prev_pos = pos;
    prev_t = now;
    s->prev_heading = heading;
    s->have_psi = 1;

    // keep the command since it takes a while to act
    int i = s->cmd_next;
    s->cmd_t[i] = now;
    s->cmd[i] = executed;
    s->cmd_next = (i + 1) % POSE_RING;
    if (s->cmd_count < POSE_RING)
        s->cmd_count++;
}

// play the commands still in flight forward
void pose_predict_pose(const PoseModel *s, double now, Vec2 pos, double heading, Vec2 *pos_out,
                       double *heading_out, double *w_out) {
    if (w_out)
        *w_out = 0;
    if (!s->inited) {
        *pos_out = pos;
        *heading_out = heading;
        return;
    }
    // step a copy of the model through the commands still on their way
    PoseModel model = *s;
    model_advance(&model, now);
    double x = pos.x, y = pos.y, v = model.v, w = model.w;
    double lag_gain = 1.0 - exp(-MODEL_H / POSE_TAU_S);
    for (double t = now; t < now + PLAN_CMD_DELAY_S - 1e-9; t += MODEL_H) {
        Motion cmd;
        cmd_at(&model, t + 0.5 * MODEL_H, &cmd);
        v += (cmd.v - v) * lag_gain;
        w += (cmd.w - w) * lag_gain;
        heading += w * MODEL_H;
        x += v * cos(heading) * MODEL_H;
        y += v * sin(heading) * MODEL_H;
    }
    pos_out->x = x;
    pos_out->y = y;
    *heading_out = heading;
    if (w_out)
        *w_out = w;
}
