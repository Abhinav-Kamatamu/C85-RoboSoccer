#include "field.h"
#include "config.h"
#include "vec2.h"
#include <math.h>
#include <stdlib.h>

Field field_from_world(const World *w) {
    Field f;
    f.min = w->field_min; f.max = w->field_max;
    const char *e = getenv("ROBOSOCCER_PROTRUSION_CM");
    f.depth = (e && atof(e) >= 0) ? atof(e) : PROTRUSION_DEPTH_CM;
    f.goal_half_width = 0.5 * w->goal_width_cm;
    f.mid_y = 0.5 * (f.min.y + f.max.y);
    f.own_at_low_x = (w->own_goal.x < 0.5 * (f.min.x + f.max.x));
    return f;
}

double field_inner_x(const Field *f, int ours) {
    int low = ours ? f->own_at_low_x : !f->own_at_low_x;
    return low ? f->min.x + f->depth : f->max.x - f->depth;
}

Vec2 field_goal_mouth_centre(const Field *f, int ours) { return (Vec2){field_inner_x(f, ours), f->mid_y}; }

int field_robot_ok(const Field *f, Vec2 p, double margin) {
    return p.x >= f->min.x + f->depth + margin && p.x <= f->max.x - f->depth - margin &&
           p.y >= f->min.y + margin && p.y <= f->max.y - margin;
}

int field_in_protrusion(const Field *f, Vec2 p) {
    if (fabs(p.y - f->mid_y) > f->goal_half_width) return 0;
    return p.x < f->min.x + f->depth || p.x > f->max.x - f->depth;
}

int field_ball_in_play(const Field *f, Vec2 p, double r) {
    return p.x >= f->min.x + f->depth + r && p.x <= f->max.x - f->depth - r &&
           p.y >= f->min.y + r && p.y <= f->max.y - r;
}

int field_ball_scored(const Field *f, Vec2 p, int ours) {
    int low = ours ? f->own_at_low_x : !f->own_at_low_x;
    if (fabs(p.y - f->mid_y) > f->goal_half_width) return 0;
    return low ? p.x <= f->min.x : p.x >= f->max.x;
}

double field_wall_dist(const Field *f, Vec2 p) {
    double d = p.x - (f->min.x + f->depth);
    d = fmin(d, (f->max.x - f->depth) - p.x);
    d = fmin(d, p.y - f->min.y);
    d = fmin(d, f->max.y - p.y);
    return d;
}
