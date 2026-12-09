// kick, pause and bring the arm back

#include "skill_swinger.h"
#include "ai_config.h"

// send a new power to the arm
static void swinger_set(Swinger *swinger, int stage, int power, double now) {
    swinger->stage = stage;
    swinger->out = power;
    swinger->fresh = 1;
    swinger->t = now;
}

// always finishes the sequence once started
void swinger_update(Swinger *swinger, double now) {
    if (swinger->stage == 1 && now - swinger->t >= SWING_KICK_S)
        swinger_set(swinger, 2, 0, now);
    else if (swinger->stage == 2 && now - swinger->t >= 0.05)
        swinger_set(swinger, 3, 25, now);
    else if (swinger->stage == 3 && now - swinger->t >= SWING_RETURN_S)
        swinger_set(swinger, 0, 0, now);
}

// start a kick
void swinger_fire(Swinger *swinger, double now, int power) { swinger_set(swinger, 1, -power, now); }
