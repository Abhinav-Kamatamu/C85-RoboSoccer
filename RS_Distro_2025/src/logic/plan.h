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
    Vec2 self_pos, self_heading; // unit vector pointing out of our nose
    Vec2 ball_pos;
    int opp_valid;
    Vec2 opp_pos, opp_vel;
    double opp_speed; // how fast we assume they are
    double v_nom, w_nom, ball_launch;
} PlanIn;

#define PLAN_MAX_WP 10
typedef struct {
    PlanKind kind;
    Vec2 strike_pos;         // where the final push starts
    Vec2 push_dir;           // way the ball should leave
    double approach_heading; // heading we want there
    int reverse;
    Vec2 line_off; // offset of our centre line from the ball for wall traps
    Vec2 carry_dir;
    int trap_corner;
    int trap_nudge;
    TrapKind trap_kind;
    int unstick;
    double v_strike;
    Vec2 wp[PLAN_MAX_WP];
    int nwp;            // waypoints ending at the strike spot
    Vec2 aim_point;     // where on their end we aim
    Vec2 bounce_point;  // wall point for bank shots
    double t_us;        // time for us to get there
    double p_intercept; // chance they block it
    double opp_early_s;
    double p_lose_ball;   // chance they reach the ball first
    double min_opp_clear; // closest we pass them
    double cost;
    double launch_v; // ball speed we assumed
    int n_cand, n_feasible;
} Plan;

PlanIn plan_defaults(const World *world);
int plan_shot(const PlanIn *in, Plan *out);

// shortest path round the circles in the way
int plan_path(const Field *field, Vec2 from, Vec2 to, const PlanCircle *obs, int nobs, double wall_margin,
              Vec2 *wp, int max_wp, double *len);

double plan_time(Vec2 pos, double heading, const Vec2 *wp, int nwp, double final_heading, double v, double w);

#endif
