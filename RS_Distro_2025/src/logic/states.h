/***************************************************
 CSC C85 RoboSoccer - state ids (NewPlan)
 Kept numerically identical to the old code so old world.log files and the
 analysis scripts in .local/new/scripts still decode. Add new states in the
 free slots of each mode's range (soccer 1-99, penalty 101-199, chase 201-299).
***************************************************/
#ifndef LOGIC_STATES_H
#define LOGIC_STATES_H

enum SoccerState {
    S_IDENTIFY = 0,   // id_bot() in roboAI.c, do not touch
    S_READY    = 1,
    S_ATTACK   = 10,
    S_DRIBBLE  = 11,  // (old design; reserved)
    S_DEFEND   = 20,
    S_UNSTICK  = 91,
    S_LOST     = 95,
};

enum PenaltyState {
    P_IDENTIFY       = 100, // id_bot() in roboAI.c, do not touch
    P_READY          = 101,
    P_GOTO_STAGING   = 110,
    P_ALIGN          = 120,
    P_STRIKE         = 130,
    P_FOLLOW_THROUGH = 140,
    P_REPOSITION     = 150,
    P_UNSTICK        = 170,
    P_SHOT_DONE      = 190,
    P_LOST           = 195,
};

enum ChaseState {
    C_IDENTIFY = 200,  // id_bot() in roboAI.c, do not touch
    C_READY    = 201,
    C_CHASE    = 210,
    C_UNSTICK  = 270,
    C_LOST     = 295,
};

#endif
