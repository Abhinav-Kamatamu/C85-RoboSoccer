/***********************************************************************************************************************
 *
 *      ev3_motor_ext.h - Extended EV3 motor API: regulated speed, tacho/encoder reads, synchronized
 *      step/time moves. Ported from this team's own EV3_Localization.c (CSC C85 Project 2,
 *      ~/Documents/CSCC85/C85-Project2), where it was already written and run against real EV3
 *      hardware. Ports a wrapper (BT_motor_*) over the EV3 firmware's output opcodes
 *      (bytecodes.h) - it does not add any new capability to the brick, just exposes what was
 *      already there and previously unused in this project (regulated speed is also reachable
 *      today via BT_turn_speed(); this adds the pieces BT_turn_speed() doesn't expose - degrees,
 *      tacho/encoder counts, synchronized two-motor moves).
 *
 *      This is the generic, robot-independent half of that source file (protocol framing, no
 *      physical constants). The other half - P_gyro_turn()/sync_spin() and friends - depends on
 *      Project 2's own measured WHEEL_DIAM_MM/TRACK_MM/DRIVE_WHEELS, which are specific to that
 *      robot and were NOT ported: this bot's dimensions, gear ratio (36T:12T, added after those
 *      measurements), and motor port assignment all differ and need their own measurement pass
 *      before a closed-loop turn controller is built on top of this file.
 *
 ***********************************************************************************************************************/
#ifndef EV3_MOTOR_EXT_H
#define EV3_MOTOR_EXT_H

#include "btcomm.h"

// Port NUMBERS of the four motor ports (the existing MOTOR_A..MOTOR_D in btcomm.h are bit masks;
// opOUTPUT_SET_TYPE, opOUTPUT_READ and opOUTPUT_GET_COUNT take a port number instead).
#ifndef MOTOR_NO_A
#define MOTOR_NO_A 0
#define MOTOR_NO_B 1
#define MOTOR_NO_C 2
#define MOTOR_NO_D 3
#endif

int BT_motor_set_type(char port_no, int motor_type);
int BT_motor_reset(char port_ids);
int BT_motor_set_power(char port_ids, int power);
int BT_motor_set_speed(char port_ids, int speed);
int BT_motor_start(char port_ids);
int BT_motor_set_polarity(char port_ids, int polarity);
int BT_motor_get_reading(char port_no, int *speed, int *tacho_count);
int BT_motor_is_busy(char port_ids);
int BT_motor_wait(char port_ids);
int BT_motor_step_power(char port_ids, int power, int ramp_up_degrees,
                        int run_degrees, int ramp_down_degrees, int brake);
int BT_motor_time_power(char port_ids, int power, int ramp_up_ms,
                        int run_ms, int ramp_down_ms, int brake);
int BT_motor_step_speed(char port_ids, int speed, int ramp_up_degrees,
                        int run_degrees, int ramp_down_degrees, int brake);
int BT_motor_time_speed(char port_ids, int speed, int ramp_up_ms,
                        int run_ms, int ramp_down_ms, int brake);
int BT_motor_step_sync(char port_ids, int speed, int turn_ratio, int degrees, int brake);
int BT_motor_time_sync(char port_ids, int speed, int turn_ratio, int time_ms, int brake);
int BT_motor_clear_count(char port_ids);
int BT_motor_get_count(char port_no, int *tacho_count);
int BT_motor_get_count_pair(char port_no_a, char port_no_b, int *count_a, int *count_b);
int BT_motor_get_position(char port_id, int *position);
int BT_motor_program_stop(void);
int BT_turn_read(char lport, int lpower, char rport, int rpower, int count_port_l, int count_port_r, int gyro_port,
                 int *count_l, int *count_r, int *gyro_angle, int *gyro_rate);   // drive + encoders (+gyro) in ONE round trip

#endif
