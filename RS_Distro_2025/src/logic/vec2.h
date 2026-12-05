/***************************************************
 CSC C85 RoboSoccer - vector/angle helpers (NewPlan)
 Angle convention: atan2(dy, dx), field cm, y DOWN.
***************************************************/
#ifndef LOGIC_VEC2_H
#define LOGIC_VEC2_H

#include "world.h"

Vec2   vec2_add(Vec2 a, Vec2 b);
Vec2   vec2_sub(Vec2 a, Vec2 b);
Vec2   vec2_scale(Vec2 a, double s);
double vec2_len(Vec2 a);
Vec2   vec2_normalize(Vec2 a);
double vec2_dot(Vec2 a, Vec2 b);
double vec2_dist(Vec2 a, Vec2 b);
double angle_of(Vec2 v);                    // atan2(v.y, v.x), radians
double angle_diff_rad(double a, double b);  // a-b wrapped to (-pi, pi]
double rad_to_deg(double r);
double deg_to_rad(double d);
double clampd(double v, double lo, double hi);
Vec2   clamp_to_field(Vec2 p, Vec2 field_min, Vec2 field_max, double margin);
double seg_point_dist(Vec2 a, Vec2 b, Vec2 p);
// Resolve the 180-degree sign ambiguity of a blob axis against a committed
// direction / velocity. See vec2.c for the long history comment.
// Sign-resolved first heading from the inward-facing start rule; returns (0,0) when the rule cannot decide (axis nearly
// perpendicular to the centre direction, robot too close to the centre, or degenerate input).
Vec2 heading_seed_inward(Vec2 raw, Vec2 pos, Vec2 centre, double min_abs_cos, double min_dist_cm);
Vec2 fix_heading_sign(Vec2 raw, Vec2 vel, double trust_speed_cmps, Vec2 *last_good,
                       int *flip_streak, int confirm_frames, double dt);

#endif
