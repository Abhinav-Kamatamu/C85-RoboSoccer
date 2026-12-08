/***************************************************
 CSC C85 RoboSoccer - shot-lane planner (NewPlan)

 "Score from anywhere, go around the defender": given the board, our pose, the ball and the opponent, enumerate candidate shots
 (several aim points across the goal mouth, bank shots off the side walls, forward or reverse approach), and for each one
   * compute the strike pose behind the ball on the shot line,
   * plan a collision-free path to it (visibility graph over the inflated ball / opponent circles, inside the robot-playable box,
     never in a goal protrusion),
   * estimate the time to get there (pivot + drive + final alignment, forward or reverse legs),
   * estimate the probability the opponent intercepts the ball on its way to the goal (worst-case opponent speed),
 and return the cheapest. Pure geometry, no I/O, deterministic -> unit-testable offline (.local/new/tests/test_plan.c).
 All speeds/times use PLACEHOLDER constants from config.h until the calibration run (ident) provides measured values.
***************************************************/
#ifndef LOGIC_PLAN_H
#define LOGIC_PLAN_H

#include "field.h"

typedef enum { PLAN_NONE = 0, PLAN_DIRECT, PLAN_BANK, PLAN_REVERSE_DIRECT, PLAN_WALL_PUSH, PLAN_WALL_TRAP } PlanKind;   // WALL_PUSH: ball hugging a wall, free it along the wall

typedef enum { TRAP_NS = 0, TRAP_EW, TRAP_SCOOP, TRAP_CORNER } TrapKind;

typedef struct { Vec2 c; double r; } PlanCircle;

typedef struct {
    Field f;
    Vec2 self_pos, self_heading;   // heading: unit vector, sign resolved
    Vec2 ball_pos;
    int opp_valid;
    Vec2 opp_pos, opp_vel;
    double opp_speed;              // worst-case opponent speed (cm/s)
    double v_nom, w_nom, ball_launch;
} PlanIn;

#define PLAN_MAX_WP 10
typedef struct {
    PlanKind kind;
    Vec2 strike_pos;               // robot axle position at the start of the final push
    Vec2 push_dir;                 // unit direction the ball should leave in
    double approach_heading;       // robot heading at the strike pose (rad); push_dir angle, or +pi for a reverse strike
    int reverse;
    Vec2 line_off;                 // unstick scoop: the robot's centre line is this vector away from the ball centre (toward the field), so the funnel catches the ball on one prong
    Vec2 carry_dir;                // unstick scoop: after contact steer along this (away from the wall, toward the goal side) while the ball rides in the funnel; (0,0) = none
    int trap_corner;
    int trap_nudge;
    TrapKind trap_kind;
    int unstick; double v_strike;  // unstick strike (ball pinned against a wall): slow glancing push that bounces the ball off the wall; v_strike = its speed (0 = normal strike speed)
    Vec2 wp[PLAN_MAX_WP]; int nwp; // path from self (excluded) to strike_pos (included)
    Vec2 aim_point;                // mouth-line point the ball is aimed at (before reflection for banks: the REAL target)
    Vec2 bounce_point;             // bank only
    double t_us;                   // estimated time to reach the strike pose (s)
    double p_intercept;            // 0..1: opponent reaches the ball's path before the ball does
    double opp_early_s;            // seconds by which the opponent can be at the worst point of the ball's path BEFORE the ball (negative = ball first)
    double p_lose_ball;            // 0..1: opponent reaches the ball before we reach the strike pose
    double min_opp_clear;          // minimum clearance of our path to the opponent (cm), 1e9 if no opponent
    double cost;
    double launch_v;               // ball launch speed the planner assumed for this plan (cm/s)
    int n_cand, n_feasible;
} Plan;

PlanIn plan_defaults(const World *w);                 // fills from World + config.h placeholders (opp_speed from PLAN_OPP_SPEED_CMPS)
int plan_shot(const PlanIn *in, Plan *out);           // 1 = plan found (out->kind != PLAN_NONE), 0 = nothing feasible

// Visibility-graph shortest path inside the robot-playable box avoiding the circles. wp gets waypoints excluding `from`, including `to`.
// Returns the number of waypoints (>0) or 0 if no path. *len = path length.
int plan_path(const Field *f, Vec2 from, Vec2 to, const PlanCircle *obs, int nobs, double wall_margin,
              Vec2 *wp, int max_wp, double *len);

// Estimated time to follow `wp` from (pos, heading) and end with `final_heading`; legs may be driven in reverse (x1.2 time).
double plan_time(Vec2 pos, double heading, const Vec2 *wp, int nwp, double final_heading, double v, double w);

#endif
