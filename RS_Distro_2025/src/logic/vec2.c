#include "vec2.h"
#include "config.h"
#include <math.h>

// Extracted from the old geometry.c on the NewPlan branch (2026-12-04): only the
// small vector/angle helpers and fix_heading_sign() that perception.c needs.



Vec2 vec2_add(Vec2 a, Vec2 b) {
    Vec2 r = {a.x + b.x, a.y + b.y};
    return r;
}


Vec2 vec2_sub(Vec2 a, Vec2 b) {
    Vec2 r = {a.x - b.x, a.y - b.y};
    return r;
}


Vec2 vec2_scale(Vec2 a, double s) {
    Vec2 r = {a.x * s, a.y * s};
    return r;
}


double vec2_dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}


double vec2_len(Vec2 a) {
    return sqrt(vec2_dot(a, a));
}


double vec2_dist(Vec2 a, Vec2 b) {
    return vec2_len(vec2_sub(a, b));
}


Vec2 vec2_normalize(Vec2 a) {
    double l = vec2_len(a);
    if (l < 1e-9) {
        Vec2 z = {0, 0};
        return z;
    }
    return vec2_scale(a, 1.0 / l);
}


double angle_of(Vec2 v) {
    return atan2(v.y, v.x);
}


double angle_diff_rad(double a, double b) {
    double d = fmod(a - b + M_PI, 2.0 * M_PI);
    if (d < 0.0)
        d += 2.0 * M_PI;
    return d - M_PI;
}


double rad_to_deg(double r) {
    return r * 180.0 / M_PI;
}


double deg_to_rad(double d) {
    return d * M_PI / 180.0;
}


double clampd(double v, double lo, double hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}


Vec2 clamp_to_field(Vec2 p, Vec2 field_min, Vec2 field_max, double margin) {
    Vec2 r;
    r.x = clampd(p.x, field_min.x + margin, field_max.x - margin);
    r.y = clampd(p.y, field_min.y + margin, field_max.y - margin);
    return r;
}


// distance from point p to the segment a-b
double seg_point_dist(Vec2 a, Vec2 b, Vec2 p) {
    Vec2 ab = vec2_sub(b, a);
    double l2 = vec2_dot(ab, ab);;
    double t = (l2 < 1e-9) ? 0.0 : vec2_dot(vec2_sub(p, a), ab) / l2;
    t = fmax(0.0, fmin(1.0, t));
    return vec2_dist(p, vec2_add(a, vec2_scale(ab, t)));
}


Vec2 heading_seed_inward(Vec2 raw, Vec2 pos, Vec2 centre, double min_abs_cos, double min_dist_cm) {
    Vec2 zero = {0, 0};
    Vec2 c = vec2_sub(centre, pos);
    if (vec2_len(raw) < 1e-6 || vec2_len(c) < fmax(min_dist_cm, 1e-6)) return zero;
    Vec2 r = vec2_normalize(raw);
    double d = vec2_dot(r, vec2_normalize(c));
    if (fabs(d) < min_abs_cos) return zero;
    return d > 0 ? r : vec2_scale(r, -1.0);
}

Vec2 fix_heading_sign(
    Vec2 raw, Vec2 vel, double trust_speed_cmps, Vec2 *last_good,
    int *flip_streak, int confirm_frames, double dt
) {
    // Gap too long to trust continuity if real rotation since last_good
    // was set could plausibly have exceeded 90deg (see geometry.h's
    // comment for the real-hardware incident this fixes) - independent of
    // whether a prior even exists yet (dt is always small on the very
    // first call, since there's no earlier timestamp to have a gap from).
    int gap_too_long = (MAX_W_RADPS * dt) >= (M_PI / 2.0);

    Vec2 aligned = raw;
    if (!gap_too_long) {
        // Resolve raw's 180deg ambiguity against the committed direction
        // first instead of vel (only meaningful once a prior exists -
        // last_good starts at {0,0}, so the dot product is 0 and this is
        // a no-op on the very first call, same as before).
        if (vec2_len(*last_good) > 1e-6 && vec2_len(raw) > 1e-6) {
            double dot = vec2_dot(vec2_normalize(raw), vec2_normalize(*last_good));
            // Dead zone around the +/-90deg crossing (see ai_config.h's
            // HEADING_DEADBAND_COS comment) - right there, ordinary
            // shape-axis measurement noise is enough to flip this dot
            // product's sign and snap the output 180deg the wrong way.
            // Hold the previous output instead of guessing; the method
            // genuinely can't tell the two candidates apart this close to
            // the boundary.
            if (fabs(dot) < HEADING_DEADBAND_COS) {
                *flip_streak = 0;
                return *last_good;
            }
            if (dot < 0)
                aligned = vec2_scale(raw, -1);
        }

        // Only sustained (HEADING_FLIP_CONFIRM_FRAMES consecutive)
        // disagreement from vel is allowed to actually change the
        // committed direction. A single frame's vel is too noisy in
        // DIRECTION to trust on its own, even past trust_speed_cmps in
        // magnitude.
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
        // Gap too long to trust continuity. No debounce here either -
        // confirm_frames exists to protect an already-trustworthy
        // committed value from single-frame vel noise, and there isn't
        // one to protect right now. Trust vel immediately if it's fast
        // enough (a real position delta over this same, possibly large,
        // dt - not subject to raw's single-frame shape ambiguity);
        // otherwise take raw as-is, the same honest "best guess" the
        // no-prior-yet case below already uses.
        *flip_streak = 0;
        if (vec2_len(vel) > trust_speed_cmps && vec2_dot(raw, vel) < 0)
            aligned = vec2_scale(raw, -1);
    }

    *last_good = aligned;
    return aligned;
}
