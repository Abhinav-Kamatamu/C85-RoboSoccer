/***************************************************
 CSC C85 RoboSoccer - "guard": defence built around the NewPlan notes (2026-12-07)

 Each frame: WHO GETS TO THE BALL FIRST? Only if they do (by a margin that depends on the zone) do we defend; otherwise the attack controller keeps the ball.
 Zones S0..S4 by the ball's distance from our goal (notes): S0 just attack ... S3 stay between ball and goal ... S4 all or nothing, hold the mouth.
   BLOCK     stand on the ball -> our-goal line (further out when the ball is far), driving there continuously, reversing if that is quicker
   KEEPER    ball very close to our goal: slide on a line in front of the mouth (a line beats an arc, TU Delft keeper study)
   INTERCEPT ball running toward our goal: go to the point of its path where we have the most time to spare (CMDragons' max-slack rule)
   CHALLENGE they have it, we are goal side and they face us: drive into the ball (head-on contact only; never their side)
 Adaptive: every goal conceded widens the defensive zones a little; a score difference (env ROBO_SCORE_DIFF, + = we lead) shifts the margins.
 Pure logic.
***************************************************/
#ifndef LOGIC_GUARD_H
#define LOGIC_GUARD_H

#include "world.h"
#include "field.h"

typedef enum { GUARD_OFF = 0, GUARD_BLOCK, GUARD_KEEPER, GUARD_INTERCEPT, GUARD_CHALLENGE } GuardState;

typedef struct {
    int state;
    double since;
    int gear;
    double opp_psi;        // believed opponent heading (sign settled by its motion)
    int opp_psi_ok;
    int conceded;          // goals we saw go into our net
    int ball_in_ours;
    double still_since;    // ball has not moved since (0 = moving)
    Vec2 still_ref;
    double release_until;  // defence waived until then (stale stand-off)
    double t_us, t_them;   // last race estimate (for logs)
    double opp_speed_seen; // fastest we have seen them drive (cm/s)
    Vec2 opp_ref;          // where the opponent was when it last moved
    double opp_ref_t, opp_seen_t;
    double opp_still_s;    // how long they have been parked (s)
    int engaged; double flip_t;   // debounce of defend / do not defend
    double gear_t;         // last forward <-> reverse change
    int care;              // own-goal care rule in charge (with hysteresis)
    double care_since, care_off_until; Vec2 care_ball;
} Guard;

typedef struct {
    Field f;
    double now;
    Vec2 self; double psi; double v;
    int ball_valid; Vec2 ball; Vec2 ball_vel;
    int opp_valid; Vec2 opp; Vec2 opp_vel; Vec2 opp_heading;
    double opp_speed;      // their top speed as the brain currently estimates it (cm/s)
} GuardIn;

void guard_init(Guard *g);
// 1 = defend this frame (*out is the motion), 0 = let the attack logic run.
int guard_step(Guard *g, const GuardIn *in, Motion *out, Vec2 *target);
const char *guard_state_name(int s);

#endif
