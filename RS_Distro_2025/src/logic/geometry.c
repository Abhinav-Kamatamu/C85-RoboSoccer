// vectors, angles and the field

#include "geometry.h"
#include "ai_config.h"
#include <math.h>
#include <stdlib.h>

// plain vector math
Vec2 vec2_add(Vec2 a, Vec2 b) {
    Vec2 r = {a.x + b.x, a.y + b.y};
    return r;
}

// a minus b
Vec2 vec2_sub(Vec2 a, Vec2 b) {
    Vec2 r = {a.x - b.x, a.y - b.y};
    return r;
}

// stretch a vector
Vec2 vec2_scale(Vec2 a, double s) {
    Vec2 r = {a.x * s, a.y * s};
    return r;
}

// dot product
double vec2_dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }

// length of a vector
double vec2_len(Vec2 a) { return sqrt(vec2_dot(a, a)); }

// same direction with length one
Vec2 vec2_normalize(Vec2 a) {
    double l = vec2_len(a);
    if (l < 1e-9) {
        Vec2 z = {0, 0};
        return z;
    }
    return vec2_scale(a, 1.0 / l);
}

// at the start we face into the field, use that to pick the heading sign
Vec2 heading_seed_inward(Vec2 raw, Vec2 pos, Vec2 centre, double min_abs_cos, double min_dist_cm) {
    Vec2 zero = {0, 0};
    Vec2 c = vec2_sub(centre, pos);
    if (vec2_len(raw) < 1e-6 || vec2_len(c) < fmax(min_dist_cm, 1e-6))
        return zero;
    Vec2 r = vec2_normalize(raw);
    double d = vec2_dot(r, vec2_normalize(c));
    if (fabs(d) < min_abs_cos)
        return zero;
    return d > 0 ? r : vec2_scale(r, -1.0);
}

// the blob axis has no front, so flip it only after motion disagrees for a few frames
Vec2 fix_heading_sign(Vec2 raw, Vec2 vel, double trust_speed_cmps, Vec2 *last_good, int *flip_streak,
                      int confirm_frames, double dt) {
    // after a long gap we could have turned round, so only motion can tell
    int gap_too_long = (MAX_W_RADPS * dt) >= (M_PI / 2.0);

    Vec2 aligned = raw;
    if (!gap_too_long) {
        // pick the end closest to last frame
        if (vec2_len(*last_good) > 1e-6 && vec2_len(raw) > 1e-6) {
            double dot = vec2_dot(vec2_normalize(raw), vec2_normalize(*last_good));

            if (fabs(dot) < HEADING_DEADBAND_COS) {
                *flip_streak = 0;
                return *last_good;
            }
            if (dot < 0)
                aligned = vec2_scale(raw, -1);
        }

        // driving the other way for a few frames means we had the front wrong
        if (vec2_len(vel) > trust_speed_cmps && vec2_dot(aligned, vel) < 0) {
            (*flip_streak)++;
            if (*flip_streak >= confirm_frames) {
                aligned = vec2_scale(aligned, -1);
                *flip_streak = 0;
            }
        } else {
            *flip_streak = 0;
        }
    } else {
        *flip_streak = 0;
        if (vec2_len(vel) > trust_speed_cmps && vec2_dot(raw, vel) < 0)
            aligned = vec2_scale(raw, -1);
    }

    *last_good = aligned;
    return aligned;
}

// field limits and which end is ours
Field field_from_world(const World *world) {
    Field field;
    field.min = world->field_min;
    field.max = world->field_max;
    field.depth = PROTRUSION_DEPTH_CM;
    field.goal_half_width = 0.5 * world->goal_width_cm;
    field.mid_y = 0.5 * (field.min.y + field.max.y);
    field.own_at_low_x = (world->own_goal.x < 0.5 * (field.min.x + field.max.x));
    return field;
}

// x of the goal line at either end
double field_inner_x(const Field *field, int ours) {
    int low = ours ? field->own_at_low_x : !field->own_at_low_x;
    return low ? field->min.x + field->depth : field->max.x - field->depth;
}

// middle of either goal mouth
Vec2 field_goal_mouth_centre(const Field *field, int ours) {
    return (Vec2){field_inner_x(field, ours), field->mid_y};
}

// can the robot sit here without touching a wall or a goal
int field_robot_ok(const Field *field, Vec2 p, double margin) {
    return p.x >= field->min.x + field->depth + margin && p.x <= field->max.x - field->depth - margin &&
           p.y >= field->min.y + margin && p.y <= field->max.y - margin;
}

// is a ball of this size inside the field
int field_ball_in_play(const Field *field, Vec2 p, double r) {
    return p.x >= field->min.x + field->depth + r && p.x <= field->max.x - field->depth - r &&
           p.y >= field->min.y + r && p.y <= field->max.y - r;
}

// distance to the nearest wall or goal
double field_wall_dist(const Field *field, Vec2 p) {
    double d = p.x - (field->min.x + field->depth);
    d = fmin(d, (field->max.x - field->depth) - p.x);
    d = fmin(d, p.y - field->min.y);
    d = fmin(d, field->max.y - p.y);
    return d;
}
