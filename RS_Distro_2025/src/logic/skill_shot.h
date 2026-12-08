// planned shot

#ifndef LOGIC_SKILL_SHOT_H
#define LOGIC_SKILL_SHOT_H

#include "mode_soccer.h"

void new_plan(Soccer *soccer, const PlanIn *plan_in, Plan plan, int ok, double now);
SkillStatus skill_shot_stage(SoccerFrame *frame);
SkillStatus skill_shot_align(SoccerFrame *frame);
SkillStatus skill_shot_strike(SoccerFrame *frame);
SkillStatus skill_follow_through(SoccerFrame *frame);

#endif
