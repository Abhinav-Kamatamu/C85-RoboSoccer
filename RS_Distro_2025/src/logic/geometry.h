// vectors, angles and the field

#ifndef LOGIC_GEOMETRY_H
#define LOGIC_GEOMETRY_H

#include "world.h"
#include <math.h>

Vec2 vec2_add(Vec2 a, Vec2 b);
Vec2 vec2_sub(Vec2 a, Vec2 b);
Vec2 vec2_scale(Vec2 a, double s);
double vec2_len(Vec2 a);
Vec2 vec2_normalize(Vec2 a);
double vec2_dot(Vec2 a, Vec2 b);

Vec2 heading_seed_inward(Vec2 raw, Vec2 pos, Vec2 centre, double min_abs_cos, double min_dist_cm);
Vec2 fix_heading_sign(Vec2 raw, Vec2 vel, double trust_speed_cmps, Vec2 *last_good, int *flip_streak,
                      int confirm_frames, double dt);

typedef struct {
    Vec2 min, max;
    double depth;
    double goal_half_width;
    double mid_y;
    int own_at_low_x;
} Field;

Field field_from_world(const World *world);

Vec2 field_goal_mouth_centre(const Field *field, int ours);

double field_inner_x(const Field *field, int ours);

int field_robot_ok(const Field *field, Vec2 p, double margin);

int field_ball_in_play(const Field *field, Vec2 p, double r);

double field_wall_dist(const Field *field, Vec2 p);

static inline double wrap(double a) {
    while (a > M_PI)
        a -= 2 * M_PI;
    while (a < -M_PI)
        a += 2 * M_PI;
    return a;
}
static inline double dist(Vec2 a, Vec2 b) { return hypot(a.x - b.x, a.y - b.y); }
static inline double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

static inline double point_seg_dist(Vec2 a, Vec2 b, Vec2 c) {
    Vec2 ab = {b.x - a.x, b.y - a.y};
    double len_sq = ab.x * ab.x + ab.y * ab.y;
    double t = len_sq > 1e-9 ? ((c.x - a.x) * ab.x + (c.y - a.y) * ab.y) / len_sq : 0;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    return hypot(c.x - (a.x + t * ab.x), c.y - (a.y + t * ab.y));
}

#endif
