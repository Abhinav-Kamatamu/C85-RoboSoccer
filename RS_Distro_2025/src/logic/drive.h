/***************************************************
 CSC C85 RoboSoccer drive layer

 The ONLY place that calls BT_*. Skills and states coomunicaate in (v, w)
***************************************************/

#ifndef LOGIC_DRIVE_H
#define LOGIC_DRIVE_H

#include "world.h"

// Motion -> (left, right) motor power, before rate limiting/clamping/dedupe.
//
// w > 0 means "angle_of(heading) increases", or clockwise on
// screen (camera y points down), which is a physical RIGHT turn, so left wheel
// faster (Left on screen != Left irl).
//
// (No stiction-pulse compensation any more - see the .c file.)
void drive_shape_power(Motion m, int use_regulated, double *pl_out, double *pr_out);
void drive_set_min_power(double p);      // raise the floor under the stronger wheel while the robot is not moving (MIN_MOVE_POWER otherwise)
void drive_set_plant_scale(double s);   // the measured plant map (plantmap.h) is for ~7.2 V; s = (speed and yaw gain now) / (gain then): demands are divided by it. Set from the battery at start (modes.c)

// Send a motion command. It is safe to call every frame with the same value.
// it dedupes internally and only communicates with BT_* when something changed.
// Deduping is bonne (we don't want to send the same arguments every frame)
// use_regulated: 0 = open-loop BT_turn (POWER_TO_CMPS/POWER_TO_RADPS,
// voltage-dependent, 1 = regulated BT_turn_speed
// (SPEED_API_TO_CMPS_GAIN/SPEED_API_TO_DEGPS_GAIN, voltage-independent).
// Stick with 0 because while 1 in theory sounds good, we haven't run into many
// issues with 0 yet and 1 is mostly untested
void drive_set(Motion m, int use_regulated);

// Runtime toggle read by the adapters to decide what to pass as drive_set()'s
// use_regulated argument. Defaults to 0.
void drive_set_regulated_speed(int enabled);
int drive_get_regulated_speed(void);

// The wheel powers most recently handed to the motors (including shaping pulses,
// minimum-power floor, per-frame ramp limit, clamping).
void drive_get_last_power(double *left, double *right);

// Halt. brake=1 to hold position, 0 to coast.
void drive_stop(int brake);

// Auxiliary motor (the swinger). power 0 stops it. Queued through the BT thread.
void drive_set_aux_motor(int port, int power);
// Last software intent (aux motor running or not); logged as world.log's
// "top_motor" field, kept under that name so old analysis scripts still parse.
int drive_get_aux_motor_state(void);

// Wheel tacho counts (left/right) and battery voltage, queued through the SAME single BT thread
// (blocks the caller until done). *ms receives the round-trip time of the BT call itself.
// Return 1 on success, 0 on failure (outputs untouched). Used by the ident sequence.
int drive_bt_read_counts(int *left, int *right, double *ms);
// Newest piggybacked sensor reading (ROBO_SENSE=1; see drive.c). t_send/t_recv are maintenant() times around the Bluetooth call; the brick sampled in between.
typedef struct { unsigned seq; double t_send, t_recv; int count_l, count_r, gyro_angle_raw, gyro_rate_raw, has_gyro, valid; } DriveSensors;
int drive_get_sensors(DriveSensors *out);   // 1 if a reading exists
int drive_bt_read_battery(double *volts, double *ms);
int drive_bt_read_port_count(int port_no, int *count, double *ms);   // one motor port (MOTOR_NO_*), e.g. the swinger on port C

// Routes a gyro sensor read through the same single BT thread every other
// real command goes through - gyro.c calls this instead of BT_read_gyro()
// directly. Same signature/semantics as BT_read_gyro(): returns 1 and
// fills *angle/*rate on success, 0 on failure (leaves them alone).
int drive_bt_read_gyro(char port, int reset, int *angle, int *rate);

// Raw wheel power, queued through the same single BT thread as drive_set()
// - for callers that want EXACT wheel powers (not a v/w Motion put through
// drive_shape_power's translate/rotate split). imageCapture.c's keyboard
// manual-override ('i'/'j'/'k'/'l'/'o') used to call BT_drive()/BT_turn()/
// BT_all_stop() directly from the GLUT/main thread - found 2026-12-01 (a
// world.log that just stops mid-frame, mid-test): that's the same "two
// threads on one BT socket" bug as the gyro and top-motor ones from
// earlier the same day, just a third call site nobody had exercised hard
// enough to hit before. Route through these instead.
void drive_raw_turn(int lpower, int rpower);
void drive_raw_turn_reg(int lspeed, int rspeed);   // regulated-speed variant (brick closes the loop on its encoders)
void drive_raw_stop(int brake);
// Blocks until the stop has actually been sent - use only at shutdown
// (e.g. right before exit()), see drive.c's own comment for why.
void drive_raw_stop_sync(int brake);

// BT delivery diagnostics since the previous call (then reset). Number of BT
// calls completed, commands overwritten before being sent, avg/max call time.
void drive_get_bt_stats(unsigned *calls, unsigned *overwritten, double *avg_ms, double *max_ms);

#endif
