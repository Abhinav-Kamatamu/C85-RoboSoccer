/***************************************************
 CSC C85 RoboSoccer - receding-horizon (rollout) approach controller

 Replaces the "go to the strike pose, stop, pivot, strike" sequence by ONE continuous behaviour. Every frame:
   1. predict the pose one command-delay ahead (the commands already sent have not taken effect yet),
   2. roll out a few hundred candidate (speed, turn-rate) pairs for ~1.8 s with the measured plant (lag, speed/turn limits),
   3. score each rollout by the time at which it first reaches the STRIKE-READY state (on the shot line, aligned with it, moving, behind the ball), plus a
      cost-to-go (Dubins / pivot estimate, routed round obstacles through the visibility-graph waypoints) when it does not get there inside the horizon,
      plus penalties for the ball body, the (predicted) opponent and the walls,
   4. send the first command of the cheapest rollout; do it all again next frame.
 No phases, no pivot state: arriving aligned falls out of the optimisation, and an opponent that moves simply changes the scores.
 Pure (no BT, no I/O); .local/new/tests/test_mpc.c checks the Dubins lengths and the rollout machinery.
***************************************************/
#ifndef LOGIC_MPC_H
#define LOGIC_MPC_H

#include "world.h"
#include "field.h"
#include "plan.h"

#define MPC_RING 24

typedef struct {
    int inited;
    double t_prev;                   // time the model was last advanced to
    double v, w;                     // modelled achieved speed / turn rate at time t_prev

    // Ring of commands actually sent (time, motion)
    double cmd_t[MPC_RING];
    Motion cmd[MPC_RING];
    int cmd_count, cmd_next;

    Motion last;                     // previous output of mpc_step (for the anti-chatter term)
    double psi_prev;                 // for the measured turn rate
    int have_psi;
} MpcState;

typedef struct {
    Field f;
    Vec2 self;
    double psi;                      // axle pose
    Vec2 ball, push_dir, strike_pos; // shot geometry from the planner
    Vec2 ball_vel;                   // measured ball velocity (used for the ball-body hazard only; the shot line stays the planned one)
    int opp_valid;
    Vec2 opp_pos, opp_vel;
} MpcIn;

typedef struct {
    int ok;                          // 0 = no usable route
    int ready;                       // currently in the strike-ready state
    double cost;
    double lat_cm, head_rad, along_cm;   // pose relative to the shot line
    Vec2 guide;                      // first route waypoint
    int n_guide;                     // number of route waypoints
    double v_cmd;
} MpcOut;

void mpc_reset(MpcState *s);
// tell the controller what was actually commanded this frame (after every override/safety filter), so the delay model stays right in every phase
void mpc_observe(MpcState *s, double now, Motion executed, Vec2 pos, double psi);
// Returns the command for this frame. out->ok = 0 means "no usable route" (the caller falls back to the waypoint controller).
Motion mpc_step(MpcState *s, const MpcIn *in, double now, MpcOut *out);

// pose after the command delay (measured pose advanced through the commands in flight)
void mpc_predict_pose(const MpcState *s, double now, Vec2 pos, double psi, Vec2 *pos_out, double *psi_out, double *w_out);   // w_out: turn rate when the next command takes effect

// exposed for the unit test: shortest Dubins path length (radius r) between two poses, forward motion only; 1e18 if none
double mpc_dubins_len(double x0, double y0, double th0, double x1, double y1, double th1, double r);

int mpc_dubins_point(double x0, double y0, double th0, double x1, double y1, double th1, double r, double ahead, double *px, double *py, double *pth, double *total);   // point `ahead` cm along the path (unit test: ahead >= length gives the end pose)

#endif
