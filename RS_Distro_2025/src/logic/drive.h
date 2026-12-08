// RoboSoccer drive layer, the only place that talks to the motors

#ifndef LOGIC_DRIVE_H
#define LOGIC_DRIVE_H

#include "world.h"

// Send a motion command, safe to call every frame since repeats are skipped
void drive_set(Motion motion);

// Turn a motion into left and right motor power
void drive_shape_power(Motion motion, double *pl_out, double *pr_out);

// Raise the weakest power we send, used while the robot is not budging
void drive_set_min_power(double p);

// Correct the motor model for the battery voltage
void drive_set_plant_scale(double s);

// The wheel powers last handed to the motors
void drive_get_last_power(double *left, double *right);

// Run the swinger motor, 0 stops it
void drive_set_aux_motor(int port, int power);
int drive_get_aux_motor_state(void);

// Read the battery voltage through the motor thread
int drive_bt_read_battery(double *volts);

// Raw motor power for the keyboard controls and self identification
void drive_raw_turn(int lpower, int rpower);
void drive_raw_stop(int brake);

// Stop and wait until it was really sent, used before exiting
void drive_raw_stop_sync(int brake);

#endif
