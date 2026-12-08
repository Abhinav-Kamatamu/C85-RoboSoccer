// the third motor that swings at the ball, shared by all modes

#ifndef LOGIC_SKILL_SWINGER_H
#define LOGIC_SKILL_SWINGER_H

typedef struct {
    int stage; // 0 idle, 1 kicking, 2 pause, 3 returning
    int out;   // power to send to the motor
    int fresh; // set when there is a new power to send
    double t;  // when this stage started
} Swinger;

void swinger_update(Swinger *swinger, double now);
void swinger_fire(Swinger *swinger, double now, int power);

#endif
