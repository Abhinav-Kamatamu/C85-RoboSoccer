// picks where to shoot and how to get there

#include "plan.h"
#include "ai_config.h"
#include "geometry.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define WALL_MARGIN_CM 12.0
#define MAX_NODES 40
#define INF 1e18

// walls soak up speed so the ball leaves flatter than it came in
static double bank_e(void) { return BANK_E_NORMAL / BANK_E_TANGENT; }

// speed kept squared after bouncing off a wall
static double bank_speed_ratio2(double into_wall) {
    return BANK_E_TANGENT * BANK_E_TANGENT * (1.0 - into_wall * into_wall) +
           BANK_E_NORMAL * BANK_E_NORMAL * into_wall * into_wall;
}

// half of the part of the goal that counts
static double score_half_width(const Field *field) {
    const double width = GOAL_SCORE_WIDTH_CM;
    return fmin(field->goal_half_width, 0.5 * width);
}
// squash any number into 0 to 1
static double sigmoid(double x) { return 1.0 / (1.0 + exp(-x)); }

// speed left after rolling a distance
static double roll_speed_after(double v, double d) {
    for (; d > 0 && v > 0; d -= 1.0) {
        double step = d < 1.0 ? d : 1.0;
        double v_sq = v * v - 2.0 * (ROLL_C0_CMPS2 + ROLL_C1_PER_S * v) * step;
        v = v_sq > 4.0 ? sqrt(v_sq) : 0.0;
    }
    return v;
}

// how far a ball rolls from this speed
static double roll_range(double v) {
    double x = 0;
    for (; v > 2.0 && x < 600.0; x += 1.0)
        v = roll_speed_after(v, 1.0);
    return x;
}

// how far along a segment the closest point to p is
static double seg_t(Vec2 a, Vec2 b, Vec2 p) {
    Vec2 ab = {b.x - a.x, b.y - a.y};
    double len_sq = ab.x * ab.x + ab.y * ab.y;
    if (len_sq < 1e-12)
        return 0;
    double t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / len_sq;
    return t < 0 ? 0 : (t > 1 ? 1 : t);
}

// distance from a point to a segment
static double seg_dist(Vec2 a, Vec2 b, Vec2 p) {
    double t = seg_t(a, b, p);
    Vec2 closest = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
    return dist(closest, p);
}

// fill in the planner inputs from what we see
PlanIn plan_defaults(const World *world) {
    PlanIn in;
    memset(&in, 0, sizeof in);
    in.field = field_from_world(world);
    in.self_pos = world->self.pos;
    in.self_heading = world->self.heading;
    in.ball_pos = world->ball.pos;
    in.opp_valid = world->opp.valid;
    in.opp_pos = world->opp.pos;
    in.opp_vel = world->opp.vel;
    in.opp_speed = PLAN_OPP_SPEED_CMPS;
    in.v_nom = PLAN_V_NOM_CMPS;
    in.w_nom = PLAN_W_NOM_RADPS;
    in.ball_launch = PLAN_BALL_LAUNCH_CMPS;
    return in;
}

// does this straight leg miss every circle
static int seg_free(Vec2 a, Vec2 b, const PlanCircle *obstacles, int n_obstacles) {
    for (int i = 0; i < n_obstacles; i++) {
        double start_dist = dist(a, obstacles[i].c);
        if (start_dist < obstacles[i].r - 1e-6) {
            Vec2 dir = {b.x - a.x, b.y - a.y}, from_centre = {a.x - obstacles[i].c.x, a.y - obstacles[i].c.y};
            if (dir.x * from_centre.x + dir.y * from_centre.y < 0)
                return 0;
            if (seg_dist(a, b, obstacles[i].c) < start_dist - 1e-6)
                return 0;
            continue;
        }
        if (seg_dist(a, b, obstacles[i].c) < obstacles[i].r - 1e-6)
            return 0;
    }
    return 1;
}

// shortest path round the circles in the way
int plan_path(const Field *field, Vec2 from, Vec2 to, const PlanCircle *obstacles, int n_obstacles,
              double wall_margin, Vec2 *waypoints, int max_waypoints, double *len) {
    Vec2 node[MAX_NODES];
    int n_nodes = 0, usable[MAX_NODES];
    node[n_nodes++] = from;
    node[n_nodes++] = to;
    // eight points around each circle to go round it
    for (int i = 0; i < n_obstacles && n_nodes + 8 <= MAX_NODES; i++) {
        for (int k = 0; k < 8; k++) {
            double angle = k * M_PI / 4 + 0.19, r = obstacles[i].r * 1.08 + 1.0;
            node[n_nodes++] = (Vec2){obstacles[i].c.x + r * cos(angle), obstacles[i].c.y + r * sin(angle)};
        }
    }
    for (int i = 0; i < n_nodes; i++)
        usable[i] = (i < 2) || field_robot_ok(field, node[i], wall_margin);

    if (!field_robot_ok(field, to, wall_margin))
        return 0;
    for (int i = 0; i < n_obstacles; i++) {
        if (dist(to, obstacles[i].c) < obstacles[i].r - 1e-6)
            return 0;
    }

    // dijkstra over the points
    double best[MAX_NODES];
    int prev[MAX_NODES], done[MAX_NODES];
    for (int i = 0; i < n_nodes; i++) {
        best[i] = INF;
        prev[i] = -1;
        done[i] = 0;
    }
    best[0] = 0;
    for (int iter = 0; iter < n_nodes; iter++) {
        int nearest = -1;
        for (int i = 0; i < n_nodes; i++) {
            if (!done[i] && usable[i] && (nearest < 0 || best[i] < best[nearest]))
                nearest = i;
        }
        if (nearest < 0 || best[nearest] >= INF)
            break;
        done[nearest] = 1;
        if (nearest == 1)
            break;
        for (int next = 0; next < n_nodes; next++) {
            if (done[next] || !usable[next] || next == nearest)
                continue;
            if (!seg_free(node[nearest], node[next], obstacles, n_obstacles))
                continue;
            double candidate = best[nearest] + dist(node[nearest], node[next]);
            if (candidate < best[next]) {
                best[next] = candidate;
                prev[next] = nearest;
            }
        }
    }
    if (best[1] >= INF)
        return 0;

    // walk back from the goal to get the waypoints in order
    Vec2 reversed[MAX_NODES];
    int m = 0;
    for (int next = 1; next != 0 && m < MAX_NODES; next = prev[next])
        reversed[m++] = node[next];
    if (m > max_waypoints)
        return 0;
    for (int i = 0; i < m; i++)
        waypoints[i] = reversed[m - 1 - i];
    if (len)
        *len = best[1];
    return m;
}

// rough time to drive a path
double plan_time(Vec2 pos, double heading, const Vec2 *waypoints, int n_waypoints, double final_heading,
                 double v, double w) {
    double t = 0, facing = heading;
    Vec2 p = pos;
    for (int i = 0; i < n_waypoints; i++) {
        double leg = dist(p, waypoints[i]);
        if (leg < 1e-6)
            continue;
        double bearing = atan2(waypoints[i].y - p.y, waypoints[i].x - p.x);
        double turn_fwd = fabs(wrap(bearing - facing)), turn_rev = fabs(wrap(bearing + M_PI - facing));

        double cost_fwd = turn_fwd / w + leg / v, cost_rev = (turn_rev / w) * 1.0 + 1.2 * leg / v;
        if (cost_fwd <= cost_rev) {
            t += cost_fwd;
            facing = bearing;
        } else {
            t += cost_rev;
            facing = wrap(bearing + M_PI);
        }
        p = waypoints[i];
    }
    t += fabs(wrap(final_heading - facing)) / w;
    return t;
}

typedef struct {
    Vec2 a, b;
} Seg;

// how likely they are to get in the way
static double intercept_prob(const PlanIn *in, const Seg *segs, int n_segs, double *slack) {
    if (slack)
        *slack = -3.0;
    if (!in->opp_valid)
        return 0;
    double worst = -1e9, travelled = 0;
    for (int i = 0; i < n_segs; i++) {
        double seg_len = dist(segs[i].a, segs[i].b);
        int steps = (int)(seg_len / 4.0) + 1;
        for (int k = 0; k <= steps; k++) {
            double s = seg_len * k / steps, t = seg_len > 1e-9 ? s / seg_len : 0;
            Vec2 q = {segs[i].a.x + t * (segs[i].b.x - segs[i].a.x),
                      segs[i].a.y + t * (segs[i].b.y - segs[i].a.y)};
            double ball_t = (travelled + s) / in->ball_launch;
            double opp_t =
                fmax(0.0, dist(in->opp_pos, q) - (OPP_RADIUS_CM + BALL_RADIUS_CM)) / fmax(in->opp_speed, 1.0);
            if (ball_t - opp_t > worst)
                worst = ball_t - opp_t;
        }
        travelled += seg_len;
    }
    if (slack)
        *slack = worst;
    return sigmoid(worst / 0.25);
}

// everything one planning call shares between the candidates
typedef struct {
    const PlanIn *in;
    PlanCircle obs[2];
    int nobs;
    Plan *best;
    int n_cand, n_feasible;
} PlanSearch;

// one shot we are thinking about
typedef struct {
    PlanKind kind;
    int reverse;
    Vec2 push_dir, aim, bounce;
    const Seg *segs; // path the ball takes
    int n_segs;
    double aim_off;     // extra cost for how poor the aim is
    const Vec2 *strike; // fixed starting spot, or empty to try the standoffs
} Candidate;

// where our centre is when we first touch the ball
static Vec2 contact_point(const PlanIn *in, const Candidate *shot) {
    double contact_dist = shot->reverse ? BOT_REAR_CM + BOT_PLATE_OVERHANG_CM + BALL_RADIUS_CM : 16.0;
    return (Vec2){in->ball_pos.x - shot->push_dir.x * contact_dist,
                  in->ball_pos.y - shot->push_dir.y * contact_dist};
}

// how fast the ball leaves us after the run up, or after the swinger
static double launch_speed(const Candidate *shot, double run_up) {
    double v_max = CTRL_V_STRIKE, t = PLAN_CMD_DELAY_S, launch = 0;
    while (t < 3.0) {
        double v = v_max * (1.0 - exp(-(t - PLAN_CMD_DELAY_S) / PLAN_ACCEL_TAU_S));
        double x = v_max * ((t - PLAN_CMD_DELAY_S) -
                            PLAN_ACCEL_TAU_S * (1.0 - exp(-(t - PLAN_CMD_DELAY_S) / PLAN_ACCEL_TAU_S)));
        if (x >= run_up) {
            launch = v;
            break;
        }
        t += 0.005;
        if (t >= 3.0)
            launch = v_max;
    }
    if (!shot->reverse) {
        double swing = shot->kind == PLAN_DIRECT ? SWING_LAUNCH_DIRECT_CMPS
                                                 : (shot->kind == PLAN_BANK ? SWING_LAUNCH_BANK_CMPS : 0.0);
        if (launch < swing)
            launch = swing;
    }
    return launch < 8.0 ? 8.0 : launch;
}

// closest our path comes to them
static double path_clearance(const PlanIn *in, const Vec2 *waypoints, int n_waypoints) {
    double clearance = 1e9;
    if (!in->opp_valid)
        return clearance;
    Vec2 p = in->self_pos;
    for (int i = 0; i < n_waypoints; i++) {
        double d = seg_dist(p, waypoints[i], in->opp_pos) - (OPP_RADIUS_CM + BOT_RADIUS_CM);
        if (d < clearance)
            clearance = d;
        p = waypoints[i];
    }
    return clearance;
}

// cost of the shot missing the mouth or stopping short of it
static double accuracy_cost(const PlanIn *in, const Candidate *shot, double launch) {
    const Seg *segs = shot->segs;
    int banked = shot->kind == PLAN_BANK && shot->n_segs == 2;
    double total_len = 0;
    for (int i = 0; i < shot->n_segs; i++)
        total_len += dist(segs[i].a, segs[i].b);

    // a bounce adds error and loses speed, so it counts as a longer shot
    double bank_extra_sigma = 0;
    if (banked) {
        double len1 = dist(segs[0].a, segs[0].b), len2 = dist(segs[1].a, segs[1].b);
        double into_wall = len1 > 1e-6 ? fabs(segs[0].b.y - segs[0].a.y) / len1 : 0.0;
        total_len = len1 + len2 / fmax(bank_speed_ratio2(into_wall), 0.05);
        bank_extra_sigma = 0.08 * len2;
    }

    // chance the ball ends up inside the mouth given how well we aim
    double sigma = (shot->reverse ? PLAN_AIM_SIGMA_REV_RAD : PLAN_AIM_SIGMA_RAD) * fmax(total_len, 10.0) +
                   1.0 + bank_extra_sigma;
    double half_width = fmax(score_half_width(&in->field) - BALL_RADIUS_CM - 1.0, 1.0),
           aim_offset = shot->aim.y - in->field.mid_y;
    double p_in = 0.5 * (erf((half_width - aim_offset) / (sigma * 1.41421356)) -
                         erf((-half_width - aim_offset) / (sigma * 1.41421356)));
    double cost = PLAN_MISS_COST_S * (1.0 - p_in);

    // how far short of the goal the ball would stop
    double short_cm;
    if (banked) {
        double len1 = dist(segs[0].a, segs[0].b), len2 = dist(segs[1].a, segs[1].b);
        double v_at_wall = roll_speed_after(launch, len1);
        double into_wall = len1 > 1e-6 ? fabs(segs[0].b.y - segs[0].a.y) / len1 : 0.0;
        short_cm = v_at_wall <= 0 ? (len1 - roll_range(launch)) + len2 + 8.0
                                  : (len2 + 8.0) - roll_range(v_at_wall * sqrt(bank_speed_ratio2(into_wall)));
    } else
        short_cm = total_len + 8.0 - roll_range(launch);
    if (short_cm > 0)
        cost += PLAN_SHORT_COST_PER_CM * short_cm;
    return cost;
}

// score one shot and keep it if it is the best so far
static void consider(PlanSearch *search, const Candidate *shot) {
    const PlanIn *in = search->in;
    Plan *best = search->best;
    PlanKind kind = shot->kind;
    int reverse = shot->reverse, wall_kind = kind == PLAN_WALL_PUSH || kind == PLAN_WALL_TRAP;
    Vec2 dir = shot->push_dir;
    static const double standoffs[2] = {PLAN_STANDOFF_CM, PLAN_STANDOFF_MIN_CM};

    search->n_cand++;
    for (int standoff_i = 0; standoff_i < (shot->strike ? 1 : 2); standoff_i++) {
        Vec2 strike = shot->strike ? *shot->strike
                                   : (Vec2){in->ball_pos.x - dir.x * standoffs[standoff_i],
                                            in->ball_pos.y - dir.y * standoffs[standoff_i]};
        Vec2 waypoints[PLAN_MAX_WP];
        double path_len;
        int n_waypoints = plan_path(&in->field, in->self_pos, strike, search->obs, search->nobs,
                                    WALL_MARGIN_CM, waypoints, PLAN_MAX_WP, &path_len);
        if (!n_waypoints)
            continue;
        // the robot has to fit both where it starts and where it hits
        Vec2 contact = contact_point(in, shot);
        if (!wall_kind && (!field_robot_ok(&in->field, strike, PLAN_STRIKE_WALL_MARGIN_CM + 0.5) ||
                           !field_robot_ok(&in->field, contact, PLAN_STRIKE_WALL_MARGIN_CM + 0.5)))
            continue;

        double final_heading = atan2(dir.y, dir.x) + (reverse ? M_PI : 0);
        double start_heading = atan2(in->self_heading.y, in->self_heading.x);
        double t_us = plan_time(in->self_pos, start_heading, waypoints, n_waypoints, final_heading, in->v_nom,
                                in->w_nom);

        PlanIn launch_in = *in;
        launch_in.ball_launch =
            launch_speed(shot, fmax(0.0, dist(strike, in->ball_pos) - PLAN_COMB_REACH_CM));
        double slack;
        double p_int = intercept_prob(&launch_in, shot->segs, shot->n_segs, &slack);

        // how close we pass them on the way and when we hit
        double clearance = path_clearance(in, waypoints, n_waypoints);
        double risk = in->opp_valid ? fmax(0.0, 25.0 - clearance) / 25.0 : 0.0;
        if (in->opp_valid && kind != PLAN_BANK) {
            double contact_to_opp = dist(contact, in->opp_pos);
            if (contact_to_opp < OPP_RADIUS_CM + BOT_RADIUS_CM - 2.0 && kind != PLAN_WALL_TRAP)
                continue;
            risk += fmax(0.0, (OPP_RADIUS_CM + BOT_RADIUS_CM + 12.0) - contact_to_opp) / 14.0;
        }
        double t_opp_ball =
            in->opp_valid ? fmax(0.0, dist(in->opp_pos, in->ball_pos) - OPP_RADIUS_CM - BALL_RADIUS_CM) /
                                fmax(in->opp_speed, 1.0)
                          : 1e9;
        double p_lose = in->opp_valid ? sigmoid((t_us - t_opp_ball) / 0.5) : 0.0;

        // everything is in seconds so the parts can be added up
        double cost = t_us + 5.0 * fmax(-1.0, fmin(3.0, slack)) + 2.0 * risk + 2.0 * p_lose +
                      (kind == PLAN_BANK ? 4.0 : 0.0) + (kind == PLAN_WALL_PUSH ? 3.0 : 0.0) +
                      (reverse ? 1.5 : 0.0) + 0.6 * shot->aim_off;
        if (!wall_kind)
            cost += accuracy_cost(in, shot, launch_in.ball_launch);

        search->n_feasible++;
        if (best->kind == PLAN_NONE || cost < best->cost) {
            best->kind = kind;
            best->reverse = reverse;
            best->line_off = (Vec2){0, 0};
            best->strike_pos = strike;
            best->push_dir = dir;
            best->approach_heading = wrap(final_heading);
            memcpy(best->wp, waypoints, sizeof(Vec2) * n_waypoints);
            best->nwp = n_waypoints;
            best->aim_point = shot->aim;
            best->bounce_point = shot->bounce;
            best->t_us = t_us;
            best->p_intercept = p_int;
            best->opp_early_s = slack;
            best->p_lose_ball = p_lose;
            best->min_opp_clear = clearance;
            best->cost = cost;
            best->launch_v = launch_in.ball_launch;
        }
    }
}

// where a pushed ball would end up
static Vec2 ball_rest(const Field *field, Vec2 p, Vec2 dir, double v0, int *scored, int their_at_high_x) {
    Vec2 vel = {dir.x * v0, dir.y * v0};
    const double dt = 0.02;
    *scored = 0;
    double min_x = field->min.x + field->depth + BALL_RADIUS_CM,
           max_x = field->max.x - field->depth - BALL_RADIUS_CM;
    // roll it forward with friction until it nearly stops
    for (int i = 0; i < 400; i++) {
        double speed = hypot(vel.x, vel.y);
        if (speed < 4.0)
            break;
        double new_speed = fmax(0.0, speed - (ROLL_C0_CMPS2 + ROLL_C1_PER_S * speed) * dt);
        vel.x *= new_speed / speed;
        vel.y *= new_speed / speed;
        p.x += vel.x * dt;
        p.y += vel.y * dt;

        // bounce off walls, stop if it goes in a goal
        int in_mouth = fabs(p.y - field->mid_y) < field->goal_half_width - 2.0;
        if (p.x < min_x && !in_mouth) {
            p.x = min_x;
            vel.x = -UNSTICK_RESTITUTION * vel.x;
        }
        if (p.x > max_x && !in_mouth) {
            p.x = max_x;
            vel.x = -UNSTICK_RESTITUTION * vel.x;
        }
        if (p.y < field->min.y + BALL_RADIUS_CM) {
            p.y = field->min.y + BALL_RADIUS_CM;
            vel.y = -UNSTICK_RESTITUTION * vel.y;
        }
        if (p.y > field->max.y - BALL_RADIUS_CM) {
            p.y = field->max.y - BALL_RADIUS_CM;
            vel.y = -UNSTICK_RESTITUTION * vel.y;
        }
        if (in_mouth && p.x < field->min.x + field->depth - 1.0) {
            *scored = their_at_high_x ? -1 : 1;
            break;
        }
        if (in_mouth && p.x > field->max.x - field->depth + 1.0) {
            *scored = their_at_high_x ? 1 : -1;
            break;
        }
    }
    return p;
}

// how bad it is for the ball to end up there
static double rest_cost(const Field *field, Vec2 rest, int scored, Vec2 their_mouth) {
    double extra = 0.02 * hypot(rest.x - their_mouth.x, rest.y - their_mouth.y);
    if (scored == 1)
        return extra - 6.0;
    if (scored == -1)
        return extra + 12.0;
    if (field_wall_dist(field, rest) < 12.0)
        extra += 6.0;
    if (fabs(rest.x - field_inner_x(field, 1)) < 40.0)
        extra += 2.0;
    return extra;
}

// a wall trap candidate, returns 1 if it can be driven
static int try_trap(PlanSearch *search, Vec2 push_dir, Vec2 ball_goes, const Vec2 *strike) {
    Seg seg = {search->in->ball_pos, ball_goes};
    Candidate shot = {PLAN_WALL_TRAP, 0, push_dir, ball_goes, ball_goes, &seg, 1, 0.0, strike};
    consider(search, &shot);
    return search->best->kind == PLAN_WALL_TRAP;
}

// room our body needs beside a wall
static double trap_side_room(void) { return 0.5 * BOT_FULL_WIDTH_CM + WALL_TRAP_CORNER_PAD_CM; }

// the part of an end wall between the corner and the goal
static int beside_their_mouth(double y_frac) {
    return (y_frac >= WALL_TRAP_EW_CORNER_FRAC && y_frac <= WALL_TRAP_EW_GOAL_FRAC) ||
           (y_frac >= 1.0 - WALL_TRAP_EW_GOAL_FRAC && y_frac <= 1.0 - WALL_TRAP_EW_CORNER_FRAC);
}

// ball in a corner at their end, run along the side wall into it
static int corner_trap(PlanSearch *search) {
    const PlanIn *in = search->in;
    const Field *field = &in->field;
    Plan *out = search->best;
    double dist_north = in->ball_pos.y - field->min.y, dist_south = field->max.y - in->ball_pos.y;
    int their_low = !field->own_at_low_x;
    double dist_their = their_low ? in->ball_pos.x - (field->min.x + field->depth)
                                  : (field->max.x - field->depth) - in->ball_pos.x;
    double wall_len = (field->max.x - field->depth) - (field->min.x + field->depth),
           height = field->max.y - field->min.y;
    if (!(dist_their < WALL_TRAP_END_FRAC * wall_len &&
          fmin(dist_north, dist_south) < WALL_TRAP_EW_CORNER_FRAC * height))
        return 0;
    Vec2 to_their = {their_low ? -1.0 : 1.0, 0};
    double inward_y = dist_north < dist_south ? 1.0 : -1.0,
           line_y = (inward_y > 0 ? field->min.y : field->max.y) + inward_y * trap_side_room();
    Vec2 strike = {in->ball_pos.x - to_their.x * PLAN_STANDOFF_MIN_CM, line_y},
         ball_goes = {field_inner_x(field, 0), in->ball_pos.y};
    if (!try_trap(search, to_their, ball_goes, &strike))
        return 0;
    out->line_off = (Vec2){0, line_y - in->ball_pos.y};
    out->trap_corner = 1;
    out->trap_kind = TRAP_CORNER;
    return 1;
}

// ball on their end wall beside the mouth, scoop it along the wall toward the goal
static int scoop_trap(PlanSearch *search) {
    const PlanIn *in = search->in;
    const Field *field = &in->field;
    Plan *out = search->best;
    int their_low = !field->own_at_low_x;
    double dist_their = their_low ? in->ball_pos.x - (field->min.x + field->depth)
                                  : (field->max.x - field->depth) - in->ball_pos.x;
    double y_frac = (in->ball_pos.y - field->min.y) / (field->max.y - field->min.y);
    if (!(dist_their < WALL_TRAP_BAND_CM && beside_their_mouth(y_frac)))
        return 0;
    Vec2 to_their = {their_low ? -1.0 : 1.0, 0};
    double up = in->ball_pos.y < field->mid_y ? 1.0 : -1.0, room = trap_side_room();
    double line_x = field_inner_x(field, 0) - to_their.x * room;
    double run = up > 0 ? in->ball_pos.y - (field->min.y + room) : (field->max.y - room) - in->ball_pos.y;
    // come in at an angle and catch the ball a little before reaching it
    Vec2 entry = {to_their.x * sin(WALL_TRAP_SCOOP_ENTRY_RAD), up * cos(WALL_TRAP_SCOOP_ENTRY_RAD)};
    Vec2 catch_pt = {line_x, in->ball_pos.y - up * WALL_TRAP_SCOOP_CATCH_CM};
    Vec2 strike = {catch_pt.x - entry.x * WALL_TRAP_SCOOP_LEAD_CM,
                   catch_pt.y - entry.y * WALL_TRAP_SCOOP_LEAD_CM};
    if (!(run >= WALL_TRAP_SCOOP_MIN_RUN_CM && field_robot_ok(field, strike, WALL_TRAP_SCOOP_MARGIN_CM)))
        return 0;
    Vec2 push_dir = {0, up}, ball_goes = {in->ball_pos.x, field->mid_y};
    if (!try_trap(search, push_dir, ball_goes, &strike))
        return 0;
    out->approach_heading = atan2(entry.y, entry.x);
    out->line_off = (Vec2){line_x - in->ball_pos.x, 0};
    out->trap_nudge = 1;
    out->trap_kind = TRAP_SCOOP;
    return 1;
}

// ball on a side wall, go straight into it and pull it out
static int side_wall_trap(PlanSearch *search) {
    const PlanIn *in = search->in;
    const Field *field = &in->field;
    double dist_north = in->ball_pos.y - field->min.y, dist_south = field->max.y - in->ball_pos.y;
    if (!(fmin(dist_north, dist_south) < WALL_TRAP_BAND_CM && in->ball_pos.x > field->min.x + field->depth &&
          in->ball_pos.x < field->max.x - field->depth))
        return 0;
    Vec2 inward = {0, dist_north < dist_south ? 1.0 : -1.0}, push_dir = {0, -inward.y};
    Vec2 ball_goes = {in->ball_pos.x, in->ball_pos.y + inward.y * 20.0};
    return try_trap(search, push_dir, ball_goes, NULL);
}

// same for an end wall, either side of a goal
static int end_wall_trap(PlanSearch *search) {
    const PlanIn *in = search->in;
    const Field *field = &in->field;
    Plan *out = search->best;
    double dist_west = in->ball_pos.x - (field->min.x + field->depth),
           dist_east = (field->max.x - field->depth) - in->ball_pos.x;
    double y_frac = (in->ball_pos.y - field->min.y) / (field->max.y - field->min.y);
    if (!(fmin(dist_west, dist_east) < WALL_TRAP_BAND_CM && beside_their_mouth(y_frac)))
        return 0;
    Vec2 inward = {dist_west < dist_east ? 1.0 : -1.0, 0}, push_dir = {-inward.x, 0};
    Vec2 ball_goes = {in->ball_pos.x + inward.x * 20.0, in->ball_pos.y};
    if (!try_trap(search, push_dir, ball_goes, NULL))
        return 0;
    out->trap_nudge = (dist_west < dist_east) != field->own_at_low_x;
    out->trap_kind = TRAP_EW;
    return 1;
}

// corners the cases above missed, at our end we come from the field side
static int end_corner_trap(PlanSearch *search) {
    const PlanIn *in = search->in;
    const Field *field = &in->field;
    Plan *out = search->best;
    double dist_west = in->ball_pos.x - (field->min.x + field->depth),
           dist_east = (field->max.x - field->depth) - in->ball_pos.x;
    double y_frac = (in->ball_pos.y - field->min.y) / (field->max.y - field->min.y);
    if (!(fmin(dist_west, dist_east) < WALL_TRAP_BAND_CM &&
          (y_frac < WALL_TRAP_EW_CORNER_FRAC || y_frac > 1.0 - WALL_TRAP_EW_CORNER_FRAC)))
        return 0;
    int low = dist_west < dist_east;
    double room = trap_side_room();
    Vec2 away, line_off, strike;
    // at our end come from the field side, at theirs from across
    if (low == field->own_at_low_x) {
        double y = fmin(fmax(in->ball_pos.y, field->min.y + room), field->max.y - room);
        away = (Vec2){low ? 1.0 : -1.0, 0};
        line_off = (Vec2){0, y - in->ball_pos.y};
        strike = (Vec2){in->ball_pos.x + away.x * PLAN_STANDOFF_MIN_CM, y};
    } else {
        double x = fmin(fmax(in->ball_pos.x, field->min.x + field->depth + room),
                        field->max.x - field->depth - room);
        away = (Vec2){0, y_frac < 0.5 ? 1.0 : -1.0};
        line_off = (Vec2){x - in->ball_pos.x, 0};
        strike = (Vec2){x, in->ball_pos.y + away.y * PLAN_STANDOFF_MIN_CM};
    }
    Vec2 push_dir = {-away.x, -away.y},
         ball_goes = {in->ball_pos.x + away.x * 20.0, in->ball_pos.y + away.y * 20.0};
    if (!try_trap(search, push_dir, ball_goes, &strike))
        return 0;
    out->line_off = line_off;
    out->trap_corner = 1;
    out->trap_kind = TRAP_EW;
    return 1;
}

// shoot straight at points across their mouth, forward or backing into the ball
static void direct_shots(PlanSearch *search, double back_x, double aim_half_width) {
    const PlanIn *in = search->in;
    static const double aim_fractions[7] = {-0.85, -0.55, -0.25, 0.0, 0.25, 0.55, 0.85};
    for (int k = 0; k < 7; k++) {
        Vec2 aim = {back_x, in->field.mid_y + aim_fractions[k] * aim_half_width};
        Vec2 to_aim = {aim.x - in->ball_pos.x, aim.y - in->ball_pos.y};
        double length = hypot(to_aim.x, to_aim.y);
        if (length < 1.0)
            continue;
        Vec2 push_dir = {to_aim.x / length, to_aim.y / length};
        Seg seg = {in->ball_pos, aim};
        for (int rev = 0; rev < 2; rev++) {
            Candidate shot = {rev ? PLAN_REVERSE_DIRECT : PLAN_DIRECT,
                              rev,
                              push_dir,
                              aim,
                              aim,
                              &seg,
                              1,
                              fabs(aim_fractions[k]),
                              NULL};
            consider(search, &shot);
        }
    }
}

// only worth bouncing off a wall if the straight shot is blocked from far enough out
static void bank_shots(PlanSearch *search, double back_x, double aim_half_width) {
    const PlanIn *in = search->in;
    const Field *field = &in->field;
    const Plan *best = search->best;
    if (best->kind != PLAN_NONE) {
        int blocked = in->opp_valid && seg_dist(in->ball_pos, best->aim_point, in->opp_pos) <
                                           OPP_RADIUS_CM + BALL_RADIUS_CM + 2.0;
        if (!blocked || fabs(back_x - in->ball_pos.x) < BANK_MIN_DIST_CM)
            return;
    }
    // try a few aim points off each side wall
    static const double bank_aim_fractions[3] = {-0.5, 0.0, 0.5};
    double bounce_y[2] = {field->min.y + BALL_RADIUS_CM, field->max.y - BALL_RADIUS_CM};
    for (int wall = 0; wall < 2; wall++) {
        for (int k = 0; k < 3; k++) {
            Vec2 aim = {field_inner_x(field, 0), field->mid_y + bank_aim_fractions[k] * aim_half_width};
            double ball_to_wall = fabs(bounce_y[wall] - in->ball_pos.y),
                   wall_to_aim = fabs(bounce_y[wall] - aim.y);
            if (ball_to_wall < 1e-6)
                continue;
            double bounce_frac = ball_to_wall / (ball_to_wall + wall_to_aim / bank_e());
            if (bounce_frac < 0.12 || bounce_frac > 0.88)
                continue;

            // where it must hit the wall to end up at the aim point
            Vec2 bounce = {in->ball_pos.x + (aim.x - in->ball_pos.x) * bounce_frac, bounce_y[wall]};
            if (!field_ball_in_play(field, bounce, 0.0) &&
                !(bounce.x >= field->min.x + field->depth && bounce.x <= field->max.x - field->depth))
                continue;
            Vec2 to_bounce = {bounce.x - in->ball_pos.x, bounce.y - in->ball_pos.y};
            double length = hypot(to_bounce.x, to_bounce.y);
            Vec2 push_dir = {to_bounce.x / length, to_bounce.y / length};
            Seg segs[2] = {{in->ball_pos, bounce}, {bounce, aim}};
            Candidate shot = {PLAN_BANK, 0, push_dir, aim, bounce, segs, 2, fabs(bank_aim_fractions[k]),
                              NULL};
            consider(search, &shot);
        }
    }
}

// last resort, just nudge the ball whichever way leaves it somewhere good
static void wall_pushes(PlanSearch *search) {
    const PlanIn *in = search->in;
    const Field *field = &in->field;
    Vec2 their_mouth = field_goal_mouth_centre(field, 0), own_mouth = field_goal_mouth_centre(field, 1);
    double min_x = field->min.x + field->depth + WALL_MARGIN_CM,
           max_x = field->max.x - field->depth - WALL_MARGIN_CM;
    double min_y = field->min.y + WALL_MARGIN_CM, max_y = field->max.y - WALL_MARGIN_CM;
    for (int k = 0; k < 8; k++) {
        Vec2 wanted_dir = {cos(k * M_PI / 4), sin(k * M_PI / 4)};
        for (int standoff_i = 0; standoff_i < 2; standoff_i++) {
            double standoff = standoff_i ? PLAN_STANDOFF_MIN_CM : PLAN_STANDOFF_CM;
            Vec2 strike = {in->ball_pos.x - wanted_dir.x * standoff,
                           in->ball_pos.y - wanted_dir.y * standoff};
            strike.x = strike.x < min_x ? min_x : (strike.x > max_x ? max_x : strike.x);
            strike.y = strike.y < min_y ? min_y : (strike.y > max_y ? max_y : strike.y);

            // the clamped spot has to still push roughly the way we wanted
            Vec2 to_ball = {in->ball_pos.x - strike.x, in->ball_pos.y - strike.y};
            double length = hypot(to_ball.x, to_ball.y);
            if (length < PLAN_STANDOFF_MIN_CM - 1e-6 || length > standoff + 8.0)
                continue;
            Vec2 dir = {to_ball.x / length, to_ball.y / length};
            if (dir.x * wanted_dir.x + dir.y * wanted_dir.y < 0.9)
                continue;
            Vec2 ahead = {in->ball_pos.x + dir.x * 18.0, in->ball_pos.y + dir.y * 18.0};
            if (!field_ball_in_play(field, ahead, 0.0))
                continue;
            Vec2 target = {in->ball_pos.x + dir.x * 40.0, in->ball_pos.y + dir.y * 40.0};
            if (in->opp_valid &&
                seg_dist(in->ball_pos, target, in->opp_pos) < OPP_RADIUS_CM + BALL_RADIUS_CM + 8.0)
                continue;

            double toward_theirs =
                dir.x * (their_mouth.x - in->ball_pos.x) + dir.y * (their_mouth.y - in->ball_pos.y);
            double toward_ours =
                dir.x * (own_mouth.x - in->ball_pos.x) + dir.y * (own_mouth.y - in->ball_pos.y);
            double aim_penalty = (toward_theirs > 0 ? 0.0 : 1.0) + (toward_ours > 0 ? 1.5 : 0.0);
            int scored;
            Vec2 rest = ball_rest(field, in->ball_pos, dir, 35.0, &scored, !field->own_at_low_x);
            aim_penalty += rest_cost(field, rest, scored, their_mouth);

            Seg seg = {in->ball_pos, target};
            Candidate shot = {PLAN_WALL_PUSH, 0, dir, target, target, &seg, 1, aim_penalty, &strike};
            consider(search, &shot);
            break;
        }
    }
}

// try wall, direct and bank shots and keep the cheapest
int plan_shot(const PlanIn *in, Plan *out) {
    memset(out, 0, sizeof *out);
    PlanSearch search;
    memset(&search, 0, sizeof search);
    search.in = in;
    search.best = out;

    // the ball and the opponent are in the way of our path
    search.obs[search.nobs++] = (PlanCircle){in->ball_pos, BALL_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    if (in->opp_valid) {
        double opp_speed = hypot(in->opp_vel.x, in->opp_vel.y);
        double look_ahead = opp_speed > 1e-6 ? fmin(0.4, 0.4 * in->opp_speed / opp_speed) : 0.0;
        Vec2 opp_centre = {in->opp_pos.x + in->opp_vel.x * look_ahead,
                           in->opp_pos.y + in->opp_vel.y * look_ahead};
        search.obs[search.nobs++] = (PlanCircle){opp_centre, OPP_RADIUS_CM + BOT_RADIUS_CM + 3.0};
    }

    // a ball against a wall needs its own approach, take the first that works
    if (!(corner_trap(&search) || scoop_trap(&search) || side_wall_trap(&search) || end_wall_trap(&search) ||
          end_corner_trap(&search))) {
        const Field *field = &in->field;
        double their_wall_x = field_inner_x(field, 0);
        double aim_half_width = fmax(score_half_width(field) - BALL_RADIUS_CM - 2.0, 0.0);
        double back_x = their_wall_x +
                        (their_wall_x < 0.5 * (field->min.x + field->max.x) ? -field->depth : field->depth);
        direct_shots(&search, back_x, aim_half_width);
        bank_shots(&search, back_x, aim_half_width);
        if (field_wall_dist(field, in->ball_pos) < 16.0 || search.n_feasible == 0)
            wall_pushes(&search);
    }

    out->n_cand = search.n_cand;
    out->n_feasible = search.n_feasible;
    return out->kind != PLAN_NONE;
}
