/***************************************************
 CSC C85 RoboSoccer - basic steering controllers (implemented in soccer.c)

 Shared by the brain and the defence FSM.
***************************************************/
#ifndef LOGIC_STEER_H
#define LOGIC_STEER_H

#include "world.h"

// Turn in place toward heading error `err` (rad); zero motion inside `tol`.
Motion pivot(double err, double tol);

// Drive toward `target`. gear: +1 forward / -1 reverse (the rear leads); lock_gear != 0 forces it.
// *arrived is set when within stop_r.
Motion steer_to_point(Vec2 pos, double psi, Vec2 target, int *gear_state, int lock_gear, double v_max,
                      double stop_r, int *arrived);

#endif
