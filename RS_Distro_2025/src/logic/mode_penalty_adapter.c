// RoboSoccer mode 1 adapter

#include "mode_penalty.h"
#include "perception.h"
#include "drive.h"
#include "ai_config.h"
#include "clock.h"
#include "../roboAI.h"
#include <string.h>

extern int sx;
extern int sy;
extern int botCol;
extern int AIMode;

void mode_penalty_step(struct RoboAI *ai, struct blob *blobs) {
    static Soccer soccer;
    static int inited = 0;
    if (!inited) {
        inited = 1;
        soccer_init(&soccer);
        mode_adapter_init_battery();
    }
    // camera to world, run the mode, then send the result to the motors
    track_agents(ai, blobs);
    World world;
    world_from_ai(ai, sx, sy, maintenant(), &world);

    Motion motion = {0, 0};
    SoccerInfo info;
    memset(&info, 0, sizeof info);
    int next_id = mode_penalty_fsm_step(&soccer, &world, ai->st.state, &motion, &info);
    if (soccer.swing_new) {
        soccer.swing_new = 0;
        drive_set_aux_motor(SWINGER_PORT, soccer.swing_out);
    }

    Vec2 zero = {0, 0};
    WORLD_LOG_FRAME(ai, botCol, AIMode, ai->st.state, &world, motion, info.target, zero);
    perception_set_last_cmd_v(motion.v);
    mode_adapter_boost_if_stuck(&world, motion);
    drive_set(motion);
    ai->st.state = next_id;
}
