/***************************************************
 CSC C85 RoboSoccer - AI mode entry points (NewPlan)
 AI_main() (roboAI.c) calls exactly one of these per frame, depending on
 ai->st.state: soccer 1-99, penalty 101-199, chase 201-299.
***************************************************/
#ifndef LOGIC_MODES_H
#define LOGIC_MODES_H

#include "states.h"
#include "world.h"

struct RoboAI;
struct blob;

void mode_soccer_step(struct RoboAI *ai, struct blob *blobs);
void mode_penalty_step(struct RoboAI *ai, struct blob *blobs);
void mode_chase_step(struct RoboAI *ai, struct blob *blobs);

#endif
