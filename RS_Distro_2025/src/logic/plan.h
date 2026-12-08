// shot planner

#ifndef LOGIC_PLAN_H
#define LOGIC_PLAN_H

#include "geometry.h"

typedef enum {
    PLAN_NONE = 0,
    PLAN_DIRECT,
    PLAN_BANK,
    PLAN_REVERSE_DIRECT,
    PLAN_WALL_PUSH,
    PLAN_WALL_TRAP
} PlanKind;

typedef enum { TRAP_NS = 0, TRAP_EW, TRAP_SCOOP, TRAP_CORNER } TrapKind;

typedef struct {
    Vec2 c;
    double r;
} PlanCircle;

typedef struct {
    Field field;
    Vec2 self_pos, self_heading;
    Vec2 ball_pos;
    int opp_valid;
    Vec2 opp_pos, opp_vel;
    double opp_speed;
    double v_nom, w_nom, ball_launch;
} PlanIn;

#define PLAN_MAX_WP 10
typedef struct {
    PlanKind kind;
    Vec2 strike_pos;
    Vec2 push_dir;
    double approach_heading;
    int reverse;
    Vec2 line_off;
    Vec2 carry_dir;
    int trap_corner;
    int trap_nudge;
    TrapKind trap_kind;
    int unstick;
    double v_strike;
    Vec2 wp[PLAN_MAX_WP];
    int nwp;
    Vec2 aim_point;
    Vec2 bounce_point;
    double t_us;
    double p_intercept;
    double opp_early_s;
    double p_lose_ball;
    double min_opp_clear;
    double cost;
    double launch_v;
    int n_cand, n_feasible;
} Plan;

PlanIn plan_defaults(const World *world);
int plan_shot(const PlanIn *in, Plan *out);

// shortest path round the circles in the way
int plan_path(const Field *field, Vec2 from, Vec2 to, const PlanCircle *obs, int nobs, double wall_margin,
              Vec2 *wp, int max_wp, double *len);

double plan_time(Vec2 pos, double heading, const Vec2 *wp, int nwp, double final_heading, double v, double w);

#endif
