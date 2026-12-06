/***************************************************
 CSC C85 RoboSoccer - plant identification sequence ("ident")

 Fully automatic measurement run for the real robot. Run any mode with
     ROBO_IDENT=1 ./roboSoccer ...
 (optionally ROBO_IDENT_TACHO=1 to also read the wheel encoders before/after every event).
 It drives a shuffled, fixed-seed list of ~68 events (in-place spins at several powers, straight
 drives forward/reverse at several powers, arcs), each followed by a rest, keeps the robot on the
 board by itself (re-orients / re-centres from the vision position between events) and writes
     <run log dir>/ident_events.csv   exact command/stop times (same clock as world.log's t=)
     <run log dir>/ident_meta.txt     battery voltage start/end, BT call cost stats, read costs
 plus the normal world.log. Analyse with .local/new/scripts/analyze_ident.py.

 This file is a pure state machine (no BT, no I/O) so it can be tested offline with a toy plant.
***************************************************/
#ifndef LOGIC_IDENT_H
#define LOGIC_IDENT_H

#include "world.h"

typedef enum {
    ID_NONE = 0,
    ID_READ_START,   // robot is at rest: caller reads wheel counts (if enabled) -> event's c0
    ID_COMMAND,      // caller issues raw wheel powers (l, r); new_event=1 on the first one of an event
    ID_RESEND,       // same powers again (BT keep-alive, not a new command)
    ID_STOP,         // caller issues drive_raw_stop(brake)
    ID_READ_END,     // rest is over: caller reads wheel counts -> event's c1
    ID_RECORD_END,   // caller writes the event row (status says how it ended)
    ID_PROMPT,       // caller prints o->msg (asking the human to place the ball); once per trial
    ID_SWING,        // caller starts the swinger motor at power o->l (signed)
    ID_SWING_STOP,   // caller stops the swinger motor
    ID_SWING_POLL,   // caller reads the swinger encoder now and logs (event, time, count) to swing_trace.csv (arm angle vs time during a swing)
    ID_FINISHED      // sequence over, robot stopped
} IdentAct;

typedef struct {
    IdentAct act;
    int l, r, brake;
    int new_event;       // with ID_COMMAND: this starts event_id (event_id<0 = a re-home move, not recorded)
    int event_id;
    const char *kind;    // "spin", "drive", "arc", "push" (ball in front), "swing0" (swinger, no ball), "swing" (swinger, ball placed)
    double leg_s;        // commanded on-time of this event
    const char *status;  // with ID_RECORD_END: "ok", "wall_abort", "vision_loss", "skipped_room", "no_ball"
    const char *msg;     // with ID_PROMPT
} IdentOut;

void ident_notify_enter(void);   // the human pressed ENTER in the terminal (modes.c polls stdin): releases a waiting ball swing
void ident_init(void);   // main phase only
// do_push: add the ball-push phase (human places the ball ~40 cm in front of the funnel before each trial).
// swing_power: signed swinger power (0 = no swinger phase); swing_s: swing duration. Both extras run AFTER the main phase.
// skip_main: run ONLY the extras (no spins/drives/arcs).
void ident_init_ex(int do_push, int swing_power, double swing_s, int skip_main);
// Call once per frame, after the World is built. Always returns the action for THIS frame.
void ident_step(const World *w, IdentOut *out);
int ident_event_count(void);
int ident_aborted(void);       // 1 if the run was cut short (robot lost from the camera for 15 s)
int ident_events_done(void);   // index of the event the sequence had reached

#endif
