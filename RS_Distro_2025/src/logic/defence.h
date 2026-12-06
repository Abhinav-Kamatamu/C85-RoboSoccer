/***************************************************
 CSC C85 RoboSoccer - defence FSM

 Implements the hand-written "Defense Strategy" notes as a small state machine (see fsm.h for the table
 format). Three equal zones across the board: Z3 = ours (at our goal), Z1 = theirs.

   DEF_IDLE        not defending: the normal role / plan logic runs
   DEF_INTERCEPT   run at full speed (no curve) to a point on the opponent->our-goal line, inside Z3,
                   chosen from the speed ratio so we get there first
   DEF_HOLD        on the line: keep the point as the opponent moves, face the ball
   DEF_TAKE_BALL   line is blocked and the ball is a grabbable distance from the opponent:
                   drive along the line of sight and take it
   DEF_RAM         we are in Z1/Z2 and the opponent is in Z3: rush and ram into it
   DEF_SHOT_GUARD  the ball suddenly moves fast toward our goal: get onto its path in front of the mouth

 Transitions (checked every frame; the notes' "check every 0.5 s" was crossed out):
   Master gate G:  ball_to_opp / ball_to_us < ratio(ball zone)          (hysteresis on the way out)
   Aim gate A:     |opp heading - opp->goal| < threshold(opponent zone)
   IDLE  --shot incoming-------------------------------------------> SHOT_GUARD   (no gate needed)
   IDLE  --G and opp in Z3 and we in Z3 and we nearer the goal-----> INTERCEPT    (any opp heading)
   IDLE  --G and opp in Z3 and we in Z1/Z2-------------------------> RAM
   IDLE  --G and A-------------------------------------------------> INTERCEPT
   INTERCEPT --arrived--> HOLD ;  HOLD --blocked and ball grabbable--> TAKE_BALL
   TAKE_BALL --opponent reaches ball--> HOLD ;  TAKE_BALL --ball is ours--> IDLE
   RAM --contact / timeout--> IDLE (cooldown)
   any --gate lost / opponent got past us--> IDLE ;  any --shot incoming--> SHOT_GUARD
 Pure logic, no BT / I/O.
***************************************************/
#ifndef LOGIC_DEFENCE_H
#define LOGIC_DEFENCE_H

#include "field.h"
#include "fsm.h"

typedef enum {
    DEF_IDLE = 0,
    DEF_INTERCEPT,
    DEF_HOLD,
    DEF_TAKE_BALL,
    DEF_RAM,
    DEF_SHOT_GUARD
} DefenceStateId;

typedef struct {
    int state;               // DefenceStateId
    double since;            // time the current state was entered
    int inited;
    int gear;                // steering gear memory (+1 / -1)
    int shot_frames;         // consecutive frames the ball looked like a shot
    double shot_last_t;      // last time a shot was seen
    double ram_cooldown_until;
    double contact_since;    // RAM / TAKE_BALL contact timer (0 = none)
    int have_target;
    Vec2 target;             // smoothed block point
    double block_cooldown_until; // no INTERCEPT/HOLD re-entry before this (after a timeout), so the normal logic gets a turn
    double entry_since;      // when the current IDLE->state candidate first appeared (entry confirm)
    int entry_cand;
    double lost_since;       // when the reason to defend first went away (exit debounce, 0 = not lost)
    int lost_touched;
    Vec2 steer_point;        // point actually steered at this frame (waypoint on the obstacle-avoiding path)
    int pushing;             // 1 in TAKE_BALL / RAM: the caller must not run its ball-avoid / opponent-avoid filters
} DefenceFsm;

void defence_init(DefenceFsm *d);

// World: self.pos / self.heading are the (predicted) axle pose, ball.pos is the ball estimate
// (ballmem), ball.vel the filtered velocity, ball.valid = seen this frame.
// Returns 1 when the FSM owns the motion this frame (*out and *target filled), 0 when IDLE.
int defence_step(DefenceFsm *d, const World *w, const Field *f, double opp_speed, Motion *out, Vec2 *target);

const char *defence_state_name(int id);

#endif
