// attack

#ifndef LOGIC_SKILL_ATTACK_H
#define LOGIC_SKILL_ATTACK_H

#include "world.h"
#include "geometry.h"

typedef struct {
    double k_theta;
    double k_head;
    double curve_slow;
    double v_max;
    double v_floor;
    double v_near;
    double near_cm;
    double lat_slow;
    double side_cm;
    double back_cm;
    double hold_k;
    double hold_turn;
    double v_carry;
    double stop_margin;
    double kick_range;
    double tol_scale;
    double lead_s;
    double turn_max;
    double clear_cm;
    double rev_deg;
    double rev_run;
} AttackParams;

typedef struct {
    int mode;
    double mode_t;
    int kick;
    double last_kick_t;
    int gear;
    double aim_y;
    int round_side;
    double stall_t0;
    Vec2 stall_ref;
    double stall_heading;
    double release_t;
    int mouth_go;
    AttackParams params;
} Attack;

typedef struct {
    Field field;
    double now;
    Vec2 self;
    double heading;
    double v;
    int ball_valid;
    Vec2 ball;
    Vec2 ball_vel;
    int opp_valid;
    Vec2 opp;
    Vec2 opp_vel;
    int swinger;
    double opp_still_s;
    int seen_ok;
    Vec2 self_seen;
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
