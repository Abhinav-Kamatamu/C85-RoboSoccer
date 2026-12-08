// everything we work out before choosing a state

#ifndef LOGIC_SOCCER_SENSE_H
#define LOGIC_SOCCER_SENSE_H

#include "mode_soccer.h"

void sanitize_agent(Agent *a, int robot);
void estimate_pose(SoccerFrame *frame);
void track_objects(SoccerFrame *frame);
void check_stall(SoccerFrame *frame);
void update_plan(SoccerFrame *frame);
Role pick_role(SoccerFrame *frame);

#endif
