// basic moves, the swinger and path following

#include "skills.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>
#include <string.h>

// turn on the spot toward an error
Motion pivot(double err, double tol) {
    Motion motion = {0, 0};
    if (fabs(err) <= tol)
        return motion;
    double w = CTRL_K_HEAD * err;
    double rate = clamp(fabs(w), CTRL_W_FLOOR, CTRL_W_MAX);
    motion.w = err > 0 ? rate : -rate;
    return motion;
}

// drive at a point, backwards if that is quicker
Motion steer_to_point(Vec2 pos, double heading, Vec2 target, int *gear_state, int lock_gear, double v_max,
                      double stop_r, int *arrived) {
    Motion motion = {0, 0};
    double d = dist(pos, target);
    if (arrived)
        *arrived = d < stop_r;
    if (d < stop_r)
        return motion;

    // only switch direction when the other way is clearly better
    double bearing = atan2(target.y - pos.y, target.x - pos.x);
    double err_fwd = wrap(bearing - heading), err_rev = wrap(bearing + M_PI - heading);
    if (lock_gear)
        *gear_state = lock_gear;
    else if (*gear_state >= 0 && fabs(err_rev) < fabs(err_fwd) - 0.35)
        *gear_state = -1;
    else if (*gear_state < 0 && fabs(err_fwd) < fabs(err_rev) - 0.35)
        *gear_state = 1;

    double err = *gear_state > 0 ? err_fwd : err_rev;
    if (fabs(err) > CTRL_PIVOT_ERR_RAD)
        return pivot(err, align_tol());

    // ease off close to the target and while pointing wrong
    double slow = clamp(d / 25.0, 0.35, 1.0);
    double c = cos(err);
    c = c < 0 ? 0 : c;
    motion.v = *gear_state * v_max * slow * c * c;
    motion.w = clamp(CTRL_K_HEAD * err, -CTRL_W_MAX, CTRL_W_MAX);
    if (fabs(motion.v) < 1.0 && fabs(err) <= align_tol())
        motion.w = 0;
    return motion;
}

// start a stage of the swing
static void swing_set(Soccer *soccer, int stage, int power, double now) {
    soccer->swing_stage = stage;
    soccer->swing_out = power;
    soccer->swing_new = 1;
    soccer->swing_t = now;
}

// kick, pause and return, always finishes the sequence
void swing_update(Soccer *soccer, double now) {
    if (soccer->swing_stage == 1 && now - soccer->swing_t >= SWING_KICK_S)
        swing_set(soccer, 2, 0, now);
    else if (soccer->swing_stage == 2 && now - soccer->swing_t >= 0.05)
        swing_set(soccer, 3, 25, now);
    else if (soccer->swing_stage == 3 && now - soccer->swing_t >= SWING_RETURN_S)
        swing_set(soccer, 0, 0, now);
}

static double hit_offset_deg(Soccer *soccer) {
    if (!soccer->hit_offset_set) {
        soccer->hit_offset_deg = HIT_OFFSET_DEG;
        soccer->hit_offset_set = 1;
    }
    return soccer->hit_offset_deg;
}

// where the ball will leave if we kick now, from the last few headings
int hit_direction(Soccer *soccer, double now, double *out) {
    double ref = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, newest = -1e18;
    int n = 0;
    for (int i = 0; i < HIT_HIST; i++)
        if (soccer->heading_hist_t[i] > newest) {
            newest = soccer->heading_hist_t[i];
            ref = soccer->heading_hist[i];
        }
    // fit a line to recent headings to see which way we are turning
    for (int i = 0; i < HIT_HIST; i++) {
        double x = soccer->heading_hist_t[i] - now;
        if (soccer->heading_hist_t[i] <= 0 || x < -HIT_FIT_S || x > 0.001)
            continue;
        double y = wrap(soccer->heading_hist[i] - ref);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        n++;
    }
    if (n < 4)
        return 0;
    double den = n * sxx - sx * sx, slope = den > 1e-9 ? (n * sxy - sx * sy) / den : 0.0,
           at_now = ref + (sy - slope * sx) / n;
    double w_sum = 0;
    int wn = 0;
    for (int i = 0; i < HIT_HIST; i++)
        if (soccer->turn_hist_t[i] > 0 && now - soccer->turn_hist_t[i] <= 0.25) {
            w_sum += soccer->turn_hist[i];
            wn++;
        }
    *out = wrap(at_now + HIT_LEAD_S * (wn ? w_sum / wn : 0.0) + hit_offset_deg(soccer) * M_PI / 180.0);
    return 1;
}

// watch each kick and nudge the aim correction
void swing_adapt_update(Soccer *soccer, const World *world, double now) {
    if (!soccer->kick_tracking)
        return;
    if (now - soccer->kick_t > 2.0) {
        soccer->kick_tracking = 0;
        return;
    }
    if (!world->ball.valid)
        return;
    Vec2 ball = world->ball.pos;

    // find the moment the ball leaves, then see which way it went
    if (!soccer->kick_have_launch) {
        if (soccer->kick_have_prev && now - soccer->kick_prev_t > 0 && now - soccer->kick_prev_t < 0.1) {
            double speed = dist(ball, soccer->kick_prev_pos) / (now - soccer->kick_prev_t);
            if (speed > 45 && speed < 170) {
                soccer->kick_launch_pos = soccer->kick_prev_pos;
                soccer->kick_launch_t = soccer->kick_prev_t;
                soccer->kick_have_launch = 1;
            }
        }
        soccer->kick_prev_pos = ball;
        soccer->kick_prev_t = now;
        soccer->kick_have_prev = 1;
    } else if (now - soccer->kick_launch_t >= 0.3) {
        double ball_dir = atan2(ball.y - soccer->kick_launch_pos.y, ball.x - soccer->kick_launch_pos.x);
        double aim_dir = atan2(soccer->kick_aim.y - soccer->kick_launch_pos.y,
                               soccer->kick_aim.x - soccer->kick_launch_pos.x);
        double err_deg = wrap(ball_dir - aim_dir) * 57.29578;

        double residual = wrap(ball_dir - soccer->kick_pred_dir) * 57.29578;
        if (fabs(err_deg) < 25.0 && fabs(residual) < 15.0 && dist(ball, soccer->kick_launch_pos) > 12.0) {
            soccer->hit_offset_deg = clamp(hit_offset_deg(soccer) + 0.10 * residual, -8.0, 3.0);
        }
        soccer->kick_tracking = 0;
    }
}

// kick with the swinger
void swing_fire(Soccer *soccer, double now, int bank) {
    swing_set(soccer, 1, -(int)(bank ? SWING_BANK_POWER : SWING_POWER), now);
}

// a point a bit further along the path to aim at
Vec2 path_carrot(Soccer *soccer, Vec2 pos, double look_ahead, double *remaining) {
    int n = soccer->n_path;
    for (;;) {
        Vec2 a = soccer->path[soccer->path_seg], c = soccer->path[soccer->path_seg + 1];
        Vec2 ac = {c.x - a.x, c.y - a.y};
        double len_sq = ac.x * ac.x + ac.y * ac.y;
        double t = len_sq > 1e-9 ? ((pos.x - a.x) * ac.x + (pos.y - a.y) * ac.y) / len_sq : 1.0;
        if (t >= 1.0 && soccer->path_seg < n - 2) {
            soccer->path_seg++;
            continue;
        }
        if (t < 0)
            t = 0;
        if (t > 1)
            t = 1;

        Vec2 proj = {a.x + t * ac.x, a.y + t * ac.y};
        double rem = hypot(c.x - proj.x, c.y - proj.y);
        for (int k = soccer->path_seg + 1; k < n - 1; k++)
            rem +=
                hypot(soccer->path[k + 1].x - soccer->path[k].x, soccer->path[k + 1].y - soccer->path[k].y);
        if (remaining)
            *remaining = rem;

        double left = look_ahead;
        Vec2 cur = proj;
        for (int k = soccer->path_seg + 1; k < n; k++) {
            double seg_len = hypot(soccer->path[k].x - cur.x, soccer->path[k].y - cur.y);
            if (seg_len >= left && seg_len > 1e-9) {
                return (Vec2){cur.x + (soccer->path[k].x - cur.x) * left / seg_len,
                              cur.y + (soccer->path[k].y - cur.y) * left / seg_len};
            }
            left -= seg_len;
            cur = soccer->path[k];
        }
        return soccer->path[n - 1];
    }
}

// follow a moving point without slowing down
Motion steer_curve(Vec2 pos, double heading, Vec2 carrot, double v_max, double pivot_rad) {
    Motion motion = {0, 0};
    double bearing = atan2(carrot.y - pos.y, carrot.x - pos.x), err = wrap(bearing - heading);
    if (fabs(err) > pivot_rad) {
        if (fabs(err) < CTRL_CURVE_ARC_MAX_RAD) {
            motion.v = CTRL_CURVE_ARC_V;
            motion.w = err > 0 ? CTRL_W_MAX : -CTRL_W_MAX;
            return motion;
        }
        return pivot(err, align_tol());
    }
    double c = cos(err);
    c = c < 0 ? 0 : c;
    motion.v = v_max * c * c;
    if (motion.v < 12.0)
        motion.v = 12.0;
    motion.w = clamp(CTRL_K_HEAD * err, -CTRL_W_MAX, CTRL_W_MAX);
    return motion;
}

// follow the path heading so we arrive straight
static Motion steer_stanley(Soccer *soccer, Vec2 pos, double heading, double v_max) {
    int n = soccer->n_path, seg = soccer->path_seg;
    if (seg > n - 2)
        seg = n - 2;
    if (seg < 0)
        seg = 0;

    Vec2 a = soccer->path[seg], c = soccer->path[seg + 1];
    double seg_len = hypot(c.x - a.x, c.y - a.y);
    if (seg_len < 1e-6)
        seg_len = 1e-6;
    double seg_angle = atan2(c.y - a.y, c.x - a.x);
    double t = ((pos.x - a.x) * (c.x - a.x) + (pos.y - a.y) * (c.y - a.y)) / (seg_len * seg_len);
    t = t < 0 ? 0 : (t > 1 ? 1 : t);

    double tangent = seg_angle, curvature = 0.0;
    if (seg + 2 < n) {
        Vec2 d = soccer->path[seg + 2];
        double next_len = hypot(d.x - c.x, d.y - c.y);
        if (next_len > 1e-6) {
            double next_angle = atan2(d.y - c.y, d.x - c.x), turn = wrap(next_angle - seg_angle);
            tangent = seg_angle + t * turn;
            curvature = turn / (0.5 * (seg_len + next_len));
        }
    }

    Vec2 proj = {a.x + t * (c.x - a.x), a.y + t * (c.y - a.y)};

    double cross_track = -(pos.x - proj.x) * sin(seg_angle) + (pos.y - proj.y) * cos(seg_angle);
    const double k_cross = 5.0;
    double v_ref = fmax(12.0, v_max);
    double desired = tangent - atan(k_cross * cross_track / (0.5 * v_ref + 8.0));
    double err = wrap(desired - heading);

    Motion motion = {0, 0};
    double cos_err = cos(err);
    cos_err = cos_err < 0 ? 0 : cos_err;
    double v = v_max * cos_err * cos_err;
    if (fabs(curvature) > 1e-4) {
        double v_limit = 0.8 * CTRL_W_MAX / fabs(curvature);
        if (v > v_limit)
            v = v_limit;
    }
    if (v < 12.0)
        v = 12.0;
    motion.v = v;
    motion.w = clamp(CTRL_K_HEAD * err + v * curvature, -CTRL_W_MAX, CTRL_W_MAX);
    return motion;
}

// same as steer_curve but backwards
static Motion steer_curve_rev(Vec2 pos, double heading, Vec2 carrot, double v_max, double pivot_rad) {
    Motion motion = {0, 0};
    double bearing = atan2(carrot.y - pos.y, carrot.x - pos.x), err = wrap(bearing + M_PI - heading);
    if (fabs(err) > pivot_rad) {
        if (fabs(err) < CTRL_CURVE_ARC_MAX_RAD) {
            motion.v = -CTRL_CURVE_ARC_V;
            motion.w = err > 0 ? CTRL_W_MAX : -CTRL_W_MAX;
            return motion;
        }
        return pivot(err, align_tol());
    }
    double c = cos(err);
    c = c < 0 ? 0 : c;
    motion.v = -v_max * c * c;
    if (motion.v > -12.0)
        motion.v = -12.0;
    motion.w = clamp(CTRL_K_HEAD * err, -CTRL_W_MAX, CTRL_W_MAX);
    return motion;
}

// pick forward or reverse for the path
Motion steer_curve_gear(Soccer *soccer, Vec2 pos, double heading, Vec2 carrot, double v_max,
                        double pivot_rad) {
    if (soccer->reverse_in && soccer->path_seg >= soccer->reverse_in_from) {
        soccer->gear = -1;
        return steer_curve_rev(pos, heading, carrot, 0.85 * v_max, pivot_rad);
    }

    double bearing = atan2(carrot.y - pos.y, carrot.x - pos.x);
    double err_fwd = wrap(bearing - heading), err_rev = wrap(bearing + M_PI - heading);
    if (soccer->plan.kind == PLAN_WALL_TRAP)
        soccer->gear = 1;
    else if (soccer->gear >= 0 && fabs(err_rev) < fabs(err_fwd) - 0.35)
        soccer->gear = -1;
    else if (soccer->gear < 0 && fabs(err_fwd) < fabs(err_rev) - 0.35)
        soccer->gear = 1;

    if (soccer->gear < 0) {
        int gear = -1, reached;
        Motion motion = steer_to_point(pos, heading, carrot, &gear, -1, v_max, 0.0, &reached);
        return motion;
    }

    if (soccer->curve_ok && soccer->n_path >= 2 && fabs(err_fwd) < pivot_rad &&
        soccer->path_rem < CTRL_FOLLOW_DIST_CM)
        return steer_stanley(soccer, pos, heading, v_max);
    return steer_curve(pos, heading, carrot, v_max, pivot_rad);
}

// distance from a point to our outline, the funnel is open
static double footprint_dist(double fwd, double left) {
    double comb_front = BOT_COMB_FRONT_CM;
    double dx = fwd < -15.5 ? -15.5 - fwd : (fwd > comb_front ? fwd - comb_front : 0.0);
    double dy = fabs(left) > 10.8 ? fabs(left) - 10.8 : 0.0;
    double d = hypot(dx, dy);
    for (int side = -1; side <= 1; side += 2) {
        double beam_dist =
            point_seg_dist((Vec2){comb_front, side * 2.85}, (Vec2){13.5, side * 10.8}, (Vec2){fwd, left});
        if (beam_dist < d)
            d = beam_dist;
    }
    return d;
}

static double body_ball_dist(Vec2 p, double heading, Vec2 ball) {
    double dx = ball.x - p.x, dy = ball.y - p.y;
    return footprint_dist(dx * cos(heading) + dy * sin(heading), -dx * sin(heading) + dy * cos(heading));
}

// do not sweep the body into the ball when we are not trying to touch it
Motion ball_clear(Vec2 self, double heading, Vec2 ball, Vec2 ball_vel, Motion motion) {
    double ball_speed = hypot(ball_vel.x, ball_vel.y);
    double dist_now = body_ball_dist(self, heading, ball), limit = BALL_RADIUS_CM + 0.5;
    // try the move as asked, then without turning, then without driving
    Motion tests[3] = {motion, {motion.v, 0.0}, {0.0, motion.w}};

    for (int k = 0; k < 3; k++) {
        if (k > 0 && ((k == 1 && fabs(motion.w) < 1e-6) || (k == 2 && fabs(motion.v) < 1e-6)))
            continue;

        if (k > 0 && fabs(tests[k].v) < 1.0 && fabs(tests[k].w) < 0.05)
            continue;

        // play the next half second forward for us and the ball
        double x = self.x, y = self.y, at_heading = heading, worst = 1e9;
        for (int i = 1; i <= 10; i++) {
            double t = 0.05 * i;
            double v = tests[k].v * (1.0 - exp(-t / 0.12)), w = tests[k].w * (1.0 - exp(-t / 0.12));
            at_heading += w * 0.05;
            x += v * cos(at_heading) * 0.05;
            y += v * sin(at_heading) * 0.05;

            double ball_t = fmin(t, ball_speed / ROLL_C0_CMPS2);
            double ball_travel_t =
                ball_speed > 1e-6 ? (ball_t - 0.5 * ROLL_C0_CMPS2 * ball_t * ball_t / ball_speed) : 0.0;
            Vec2 ball_pos = {ball.x + ball_vel.x * ball_travel_t, ball.y + ball_vel.y * ball_travel_t};
            double d = body_ball_dist((Vec2){x, y}, at_heading, ball_pos);
            if (d < worst)
                worst = d;
        }

        if (worst >= limit || worst >= dist_now - 0.3)
            return tests[k];
    }

    double ball_ahead = (ball.x - self.x) * cos(heading) + (ball.y - self.y) * sin(heading);
    return (Motion){ball_ahead >= 0 ? -25.0 : 25.0, 0.0};
}

// drive to a target around the other robot and the ball
Motion go_around(Soccer *soccer, const Field *field, const World *world, Vec2 self, double heading,
                 Vec2 target, Vec2 ball, int avoid_ball, double stop_r, int *arrived, Vec2 *dbg_target) {
    PlanCircle obstacles[2];
    int n_obstacles = 0;
    if (avoid_ball)
        obstacles[n_obstacles++] = (PlanCircle){ball, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (world->opp.valid)
        obstacles[n_obstacles++] = (PlanCircle){world->opp.pos, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};

    Vec2 wp[PLAN_MAX_WP];
    double path_len;
    int n_wp = plan_path(field, self, target, obstacles, n_obstacles, 12.0, wp, PLAN_MAX_WP, &path_len);
    Vec2 next = n_wp > 0 ? wp[0] : target;
    int is_last = (n_wp <= 1);
    if (dbg_target)
        *dbg_target = next;

    int reached = 0;
    int gear = soccer->gear;
    Motion motion =
        steer_to_point(self, heading, next, &gear, 0, CTRL_V_TRANSIT, is_last ? stop_r : 3.0, &reached);
    soccer->gear = gear;
    if (arrived)
        *arrived = reached && is_last;
    return motion;
}
