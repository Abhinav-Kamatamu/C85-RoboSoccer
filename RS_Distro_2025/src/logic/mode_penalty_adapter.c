// RoboSoccer mode 1 adapter

#include "mode_penalty.h"
#include "mode_soccer.h"
#include "perception.h"
#include "drive.h"
#include "ai_config.h"
#include "clock.h"
#include "../roboAI.h"

extern int sx;
extern int sy;
extern int botCol;
extern int AIMode;

// camera in, motors out for penalty
void mode_penalty_step(struct RoboAI *ai, struct blob *blobs) {
    static int inited = 0;
    if (!inited) {
        inited = 1;
        mode_penalty_reset();
        mode_adapter_init_battery();
    }
    // camera to world, run the mode, then send the result to the motors
    track_agents(ai, blobs);
    World world;
    world_from_ai(ai, sx, sy, maintenant(), &world);

    Motion motion = {0, 0};
    int next_id = mode_penalty_fsm_step(&world, ai->st.state, &motion);
    Kick *kick = mode_penalty_kick();
    if (kick->swinger.fresh) {
        kick->swinger.fresh = 0;
        drive_set_aux_motor(SWINGER_PORT, kick->swinger.out);
    }

    Vec2 zero = {0, 0};
    WORLD_LOG_FRAME(ai, botCol, AIMode, ai->st.state, &world, motion, kick->stage_point, zero);
    perception_set_last_cmd_v(motion.v);
    mode_adapter_boost_if_stuck(&world, motion);
    drive_set(motion);
    ai->st.state = next_id;
}
