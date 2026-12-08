// RoboSoccer core types used by every layer above drive.c

// angles are atan2(dy, dx) in field cm with y down, so positive looks clockwise on screen

#ifndef LOGIC_WORLD_H
#define LOGIC_WORLD_H

typedef struct {
    double x, y;
} Vec2;

typedef struct {
    int valid;       // seen this frame
    int lost_frames; // frames in a row we have not seen it
    Vec2 pos;        // cm
    Vec2 vel;        // cm/s
    Vec2 heading;    // unit vector with sign, robots only
} Agent;

// Everything a skill needs for one frame, built by perception.c
typedef struct {
    Agent self, opp, ball;
    Vec2 field_min, field_max;
    Vec2 own_goal, their_goal;
    double goal_width_cm;
    double now; // seconds
} World;

// What we want the robot to do, only drive.c turns this into motor power
typedef struct {
    double v; // forward speed in cm/s, negative reverses
    double w; // turn rate in rad/s, positive is clockwise
} Motion;

typedef enum { SKILL_RUNNING, SKILL_DONE, SKILL_FAILED } SkillStatus;

#endif
