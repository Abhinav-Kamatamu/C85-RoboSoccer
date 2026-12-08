/***************************************************
 Match settings: each environment variable is read ONCE, the first time settings() is called, and the code then uses the struct.
 Header-only (like abfilter.h), so the build files do not change.
***************************************************/
#ifndef LOGIC_SETTINGS_H
#define LOGIC_SETTINGS_H

#include <stdlib.h>

typedef struct {
    // switches (0 = old behaviour)
    int kickoff;            // ROBO_KICKOFF     straight full-power charge at the ball when play starts
    int clash;              // ROBO_CLASH       against them: no stall back-offs, no backing away from a contested ball (only side hits are avoided)
    int challenge;          // ROBO_CHALLENGE   defence: get onto the shot line, then drive into the ball
    int clear;              // ROBO_CLEAR       holding the ball deep in our half with the way blocked: kick it forward off a side wall
    double kick_gain;       // ROBO_KICK_GAIN   kickoff charge: turn per radian of heading error
    double clear_depth;     // ROBO_CLEAR_DEPTH clearing only with the ball this far (cm) into our half
    double clear_opp_cm;    // ROBO_CLEAR_OPP   ... and them this close to it
    double clear_angle;     // ROBO_CLEAR_ANG   kick direction, radians off straight up-field (toward a side wall)
    double align_turn;      // ROBO_ALIGN_TURN  turning on the spot to line up: share of full power
    int one_defender;       // ROBO_ONE_DEF     1 = only guard.c decides when to wait (faster, slightly worse results in the sim); 0 = the old planner may park us too
    int spin_reg;           // ROBO_SPIN_REG      1 = turns on the spot use the brick's regulated speed (encoder feedback). Not yet run on the current gearing
    double spin_reg_gain;   // ROBO_SPIN_REG_GAIN rad/s of robot turn per 1 % of regulated wheel speed (gear 1.8, wheel 5.6 cm, track 13.8: about 0.15)
    // defence (guard.c)
    double guard_margin;    // GUARD_MARGIN     more negative = defend less readily
    double guard_opp_frac;  // GUARD_OPP_FRAC   share of their top speed they are assumed to use in the race to the ball
    double guard_opp_min;   // GUARD_OPP_MIN    their assumed top speed stays within [min, max] cm/s
    double guard_opp_max;   // GUARD_OPP_MAX
    double guard_shot_v;    // GUARD_SHOT_V     ball faster than this toward our end counts as a shot
    double guard_stall_s;   // GUARD_STALL_S    stop defending against a robot parked this long
    double guard_stall_near_s;  // GUARD_STALL_NEAR_S  ... when the ball is near our goal
    double guard_care_cm;   // GUARD_CARE_CM    own-goal care radius (0 = off)
    double guard_keeper_cm; // GUARD_KEEPER_CM  keeper line in front of our mouth
    double guard_patience;  // GUARD_PATIENCE
    double score_diff;      // ROBO_SCORE_DIFF  + = we lead (more careful)
} Settings;

static inline double settings_env(const char *name, double dflt) {
    const char *e = getenv(name);
    return e && *e ? atof(e) : dflt;
}

static inline const Settings *settings(void) {
    static Settings s;
    static int loaded = 0;
    if (!loaded) {
        loaded = 1;
        s.kickoff = settings_env("ROBO_KICKOFF", 1) != 0;
        s.clash = settings_env("ROBO_CLASH", 1) != 0;
        s.kick_gain = settings_env("ROBO_KICK_GAIN", 1.1);
        s.challenge = settings_env("ROBO_CHALLENGE", 1) != 0;
        s.clear = settings_env("ROBO_CLEAR", 1) != 0;
        s.clear_depth = settings_env("ROBO_CLEAR_DEPTH", 40.0);
        s.clear_opp_cm = settings_env("ROBO_CLEAR_OPP", 40.0);
        s.clear_angle = settings_env("ROBO_CLEAR_ANG", 0.75);
        s.align_turn = settings_env("ROBO_ALIGN_TURN", 0.45);
        s.one_defender = settings_env("ROBO_ONE_DEF", 0) != 0;
        s.spin_reg = settings_env("ROBO_SPIN_REG", 0) != 0;
        s.spin_reg_gain = settings_env("ROBO_SPIN_REG_GAIN", 0.15);
        if (s.spin_reg_gain < 0.05) s.spin_reg_gain = 0.15;
        s.guard_margin = settings_env("GUARD_MARGIN", 0.0);
        s.guard_opp_frac = settings_env("GUARD_OPP_FRAC", 0.75);
        s.guard_opp_min = settings_env("GUARD_OPP_MIN", 25.0);
        s.guard_opp_max = settings_env("GUARD_OPP_MAX", 55.0);
        s.guard_shot_v = settings_env("GUARD_SHOT_V", 35.0);
        s.guard_stall_s = settings_env("GUARD_STALL_S", 2.0);
        s.guard_stall_near_s = settings_env("GUARD_STALL_NEAR_S", 5.0);
        s.guard_care_cm = settings_env("GUARD_CARE_CM", 22.0);
        s.guard_keeper_cm = settings_env("GUARD_KEEPER_CM", 22.0);
        s.guard_patience = settings_env("GUARD_PATIENCE", 999.0);
        s.score_diff = settings_env("ROBO_SCORE_DIFF", 0.0);
    }
    return &s;
}

#endif
