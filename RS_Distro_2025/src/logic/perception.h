// RoboSoccer perception, builds a World in cm from the vision data each frame

#ifndef LOGIC_PERCEPTION_H
#define LOGIC_PERCEPTION_H

#include "world.h"
#include "ai_config.h"

struct RoboAI;

// The forward speed we last asked for, used to settle the heading sign
void perception_set_last_cmd_v(double v);

// Set our heading after self identification
void perception_force_self_heading(Vec2 heading);

void world_from_ai(struct RoboAI *ai, int sx, int sy, double now, World *out);

// One line per frame into world.log, very handy when something looks off
void world_log_frame(struct RoboAI *ai, int own_col, int ai_mode, int state, const World *world,
                     Motion motion, Vec2 staging, Vec2 aim);

// Lets the whole log be switched off from ai_config.h
#if ENABLE_FRAME_LOG
#define WORLD_LOG_FRAME(...) world_log_frame(__VA_ARGS__)
#else
#define WORLD_LOG_FRAME(...) ((void)0)
#endif

#endif
