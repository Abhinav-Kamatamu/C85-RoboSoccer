// getting out of trouble, waiting and the kickoff charge

#ifndef LOGIC_SKILL_RECOVER_H
#define LOGIC_SKILL_RECOVER_H

#include "mode_soccer.h"

void skill_creep_back(SoccerFrame *frame);
void skill_leave_goal(SoccerFrame *frame);
void skill_unstick(SoccerFrame *frame);
void skill_no_plan(SoccerFrame *frame);
void skill_hold_block(SoccerFrame *frame);
void skill_search(SoccerFrame *frame);
int kickoff_active(SoccerFrame *frame);
void skill_kickoff(SoccerFrame *frame);

#endif
