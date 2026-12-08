// wall balls

#ifndef LOGIC_SKILL_WALL_H
#define LOGIC_SKILL_WALL_H

#include "mode_soccer.h"

// what a wall trap is doing once it has committed
enum { TRAP_STAGE_PRESS = 0, TRAP_STAGE_PIVOT, TRAP_STAGE_CARRY, TRAP_STAGE_POKE };

int ball_near_funnel(Vec2 ball, Vec2 self, double heading, double fwd_extra, double lat_extra);
double trap_leash(const Plan *plan, Vec2 ball);
int trap_along_wall(const Plan *plan);
int trap_commit_ok(const Plan *plan, Vec2 self, double heading, Vec2 ball);
void trap_start_strike(Soccer *soccer, double now, Vec2 ball);
void trap_start_fix(Soccer *soccer, double now, Vec2 self, double heading, int back);
void trap_start_carry(Soccer *soccer, const Field *field, double now, Vec2 self);
Motion trap_fix_step(Soccer *soccer, const Field *field, const World *world, Vec2 self, double heading,
                     Vec2 ball, double now);
void wall_strike(SoccerFrame *frame);

#endif
