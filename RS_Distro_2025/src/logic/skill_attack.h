// attack

#ifndef LOGIC_SKILL_ATTACK_H
#define LOGIC_SKILL_ATTACK_H

#include "world.h"
#include "geometry.h"

typedef struct {
    double k_theta;     // how hard the approach bends to arrive along the shot
    double k_head;      // how fast our heading follows that curve
    double curve_slow;  // steering gain onto the ball at the end
    double v_max;       // fraction of full power on a straight
    double v_floor;     // never slower than this on the way to the ball
    double v_near;      // speed for the last stretch
    double near_cm;     // where that last stretch starts
    double lat_slow;    // ball this far off centre at the teeth makes us back off
    double side_cm;     // degrees off from behind the ball before we go round
    double back_cm;     // how far behind and beside we aim when going round
    double hold_k;      // heading gain while carrying
    double hold_turn;   // biggest turn while carrying
    double v_carry;     // speed while carrying
    double stop_margin; // brake this much early before their goal
    double kick_range;  // swing when the goal is this close
    double tol_scale;   // how much of the goal angle we accept
    double lead_s;      // how far ahead we predict a rolling ball
    double turn_max;    // biggest turn while approaching
    double clear_cm;    // how wide we pass the ball when going round
    double rev_deg;     // reverse round when the spot is this far off our nose
    double rev_run;     // how far behind the ball we reverse to
} AttackParams;

typedef struct {
    int mode; // 0 approach, 1 go round, 2 carry, 3 brake, 4 back off, 5 unstick, 8 reverse round
    double mode_t;
    int kick; // set when the swinger should fire
    double last_kick_t;
    int gear;
    double aim_y;   // point of their goal we picked
    int round_side; // which side we are taking the ball round them
    double stall_t0;
    Vec2 stall_ref;
    double stall_heading;
    double release_t; // when we let go of the ball
    int mouth_go;     // lined up square on a ball in front of their goal
    AttackParams params;
} Attack;

typedef struct {
    Field field;
    double now;
    Vec2 self; // predicted axle position
    double heading;
    double v; // how fast we are going
    int ball_valid;
    Vec2 ball;
    Vec2 ball_vel;
    int opp_valid;
    Vec2 opp;
    Vec2 opp_vel;
    int swinger;        // may use the swinger
    double opp_still_s; // how long they have sat still
    int seen_ok;
    Vec2 self_seen; // pose as the camera saw it, used to judge the swing
    double heading_seen;
} AttackIn;

void attack_init(Attack *attack);
void attack_params_default(AttackParams *p);

Motion attack_control(Attack *attack, const AttackIn *in);

Motion attack_motion_from(double v_frac, double turn);

void attack_set_plant_scale(double s);

Motion attack_motion_curve(double k, double peak, double turn_max, int forward);

Motion attack_goal_guard(const Field *field, Vec2 self, double heading, double v_now, Motion motion);

int attack_can_take(const Field *field, Vec2 ball, int holding);

double attack_clear_heading(const AttackIn *in, Vec2 ball, double toward);
int attack_must_clear(const Field *field, const AttackIn *in, Vec2 ball);

#endif
