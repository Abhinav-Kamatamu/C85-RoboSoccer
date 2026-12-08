// planned shot

#ifndef LOGIC_SKILL_SHOT_H
#define LOGIC_SKILL_SHOT_H

#include "mode_soccer.h"

void new_plan(Soccer *soccer, const PlanIn *plan_in, Plan plan, int ok, double now);
void skill_shot_stage(SoccerFrame *frame);
void skill_shot_align(SoccerFrame *frame);
void skill_shot_strike(SoccerFrame *frame);
void skill_follow_through(SoccerFrame *frame);

#endif
