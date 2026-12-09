// This is a set of basic moves that we are going to be porting everywhere for eventual 'epic' use

#ifndef LOGIC_SKILLS_H
#define LOGIC_SKILLS_H

#include "mode_soccer.h"
#include "ai_config.h"

static inline double align_tol(void) { return SWING_ALIGN_TOL_RAD; }

Motion pivot(double err, double tol);
Motion steer_to_point(Vec2 pos, double heading, Vec2 target, int *gear_state, int lock_gear, double v_max,
                      double stop_r, int *arrived);
int hit_direction(Soccer *soccer, double now, double *out);
void swing_adapt_update(Soccer *soccer, const World *world, double now);
void swing_fire(Soccer *soccer, double now, int bank);
Vec2 path_carrot(Soccer *soccer, Vec2 pos, double look_ahead, double *remaining);
Motion steer_curve(Vec2 pos, double heading, Vec2 carrot, double v_max, double pivot_rad);
Motion steer_curve_gear(Soccer *soccer, Vec2 pos, double heading, Vec2 carrot, double v_max,
                        double pivot_rad);
Motion ball_clear(Vec2 self, double heading, Vec2 ball, Vec2 ball_vel, Motion motion);
Motion go_around(Soccer *soccer, const Field *field, const World *world, Vec2 self, double heading,
                 Vec2 target, Vec2 ball, int avoid_ball, double stop_r, int *arrived, Vec2 *dbg_target);

#endif
