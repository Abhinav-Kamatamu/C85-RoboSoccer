/***************************************************
 CSC C85 RoboSoccer - "blitz": one continuous attack controller (2026-12-07)

 No plan / phase hand-overs and no turning on the spot: every frame the same law
   not holding the ball : curve into it so we ARRIVE already pointing along the shot (smooth pose law, Park & Kuipers 2011), full speed, slower only for curvature and for the last cm
                          (the funnel teeth need the ball within ~2 cm of centre)
   holding the ball     : steer so the ball's line goes into the goal, drive at speed, correct live; stop short of the goal so the ball rolls in, or fire the swinger when lined up
 Pure logic (no BT, no I/O). Parameters in BlitzParams so they can be optimised in the simulator (.local/new/sim2).
***************************************************/
#ifndef LOGIC_BLITZ_H
#define LOGIC_BLITZ_H

#include "world.h"
#include "field.h"

#define BLITZ_NPARAM 21

typedef struct {
    double k_theta;      // how strongly the approach bends to arrive along the shot direction
    double k_head;       // how quickly the heading follows that curve
    double curve_slow;   // gain of the final steering onto the ball
    double v_max;        // fraction of full wheel power on a straight
    double v_floor;      // never slower than this fraction while driving to the ball
    double v_near;       // speed fraction for the last stretch before contact
    double near_cm;      // ... which starts this far from the ball
    double lat_slow;     // ball this far off-centre at the teeth -> back off (cm)
    double side_cm;      // go round the ball when we are more than this many DEGREES off 'directly behind' it
    double back_cm;      // ... via a point this far behind and beside it
    double hold_k;       // heading gain while carrying
    double hold_turn;    // largest turn command (fraction of full) while carrying
    double v_carry;      // speed fraction while carrying
    double stop_margin;  // brake this many cm earlier than the physics says, before the goal mouth
    double kick_range;   // fire the swinger when the ball is this close to the goal (0 = never)
    double tol_scale;    // how much of the geometric angle into the slot is accepted
    double lead_s;       // how far ahead a moving ball is predicted
    double turn_max;     // largest turn command (fraction of full) while approaching
    double clear_cm;     // going round: pass this far to the side of the ball
    double rev_deg;      // back up round the ball when the spot behind it is more than this many degrees off our nose (181 = never)
    double rev_run;      // ... to a point this far behind the seated-ball position
} BlitzParams;

typedef struct {
    int mode;            // 0 approach, 1 go round, 2 carry, 3 brake (ball released), 4 back off, 5 unstick, 6/7 wall, 8 reversing round
    double mode_t;
    int kick;            // set to 1 on the frame the swinger should fire (caller clears it)
    double last_kick_t;
    int gear;
    double aim_y;        // chosen point of the slot
    int round_side;      // side we are carrying the ball round an opponent
    double stall_t0; Vec2 stall_ref; double stall_psi;
    double release_t;
    int mouth_go;        // lined up square on a ball just in front of their goal
    int wall_busy; double wall_t0, wall_off_until; Vec2 wall_ref;   // wall move watchdog: give up if the ball is not being moved
    BlitzParams p;
    // used only by blitz_step() (stand-alone use, e.g. the simulator)
    Vec2 ball_vel; Vec2 ball_prev; double ball_prev_t;
    double cmd_t[32]; Motion cmd[32]; int cmd_i;
    int init;
} Blitz;

typedef struct {
    Field f;
    double now;
    Vec2 self;           // predicted axle position
    double psi;          // predicted heading
    double v;            // current speed estimate (cm/s)
    int ball_valid; Vec2 ball; Vec2 ball_vel;
    int opp_valid; Vec2 opp; Vec2 opp_vel;
    int swinger;         // may use the swinger
    double opp_still_s;  // how long the opponent has been parked (from the guard; 0 = unknown)
    int seen_ok; Vec2 self_seen; double psi_seen;   // axle pose as measured (not predicted ahead): the swinger is decided on this
} BlitzIn;

void blitz_init(Blitz *z);
void blitz_params_default(BlitzParams *p);
// Core law: one frame. Returns the wanted Motion (in the same units the rest of the brain uses) and may set z->kick.
Motion blitz_control(Blitz *z, const BlitzIn *in);
// Stand-alone wrapper: pose correction, delay prediction and ball-velocity filtering from a raw World.
void blitz_step(Blitz *z, const World *w, Motion *out);
// Wheel-power level building blocks (also used by guard.c). Fractions in [-1,1] of full power.
Motion blitz_motion_from(double v_frac, double turn);
// Battery: how fast the motors are now relative to the voltage motion.cal was fitted at. Blitz asks for POWER fractions; this only scales the speeds it predicts, never the power sent.
void blitz_set_plant_scale(double s);
// Drive curvature k (1/cm) with the faster wheel at `peak`; turn_max caps the differential.
Motion blitz_motion_curve(double k, double peak, double turn_max, int forward);
// Brake before any corner of the robot would cross a goal mouth line (never be inside a goal).
Motion blitz_goal_guard(const Field *f, Vec2 self, double psi, double v_now, Motion m);
// Can this controller handle the ball where it is? (not hard against a wall / beside a goal mouth: those stay with the wall routines)
int blitz_can_take(const Field *f, Vec2 ball, int holding);
// Pressed in our own half: the heading that sends the ball forward off a side wall, and when to prefer that to dribbling
double blitz_clear_heading(const BlitzIn *in, Vec2 ball, double toward);
int blitz_must_clear(const Field *f, const BlitzIn *in, Vec2 ball);
int blitz_wall_enabled(void);   // env ROBO_BLITZ_WALL=0 leaves wall balls to the older routines

#endif
