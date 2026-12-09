// RoboSoccer mode 0 adapter

#include "mode_soccer.h"
#include "perception.h"
#include "drive.h"
#include "ai_config.h"
#include "clock.h"
#include "../roboAI.h"
#include <math.h>
#include <stdio.h>

extern int sx;
extern int sy;
extern int botCol;
extern int AIMode;

// There may or may not be a motor speed chnage of 16% per volt, so we correct for it at the start
void mode_adapter_init_battery(void) {
    static int done = 0;
    if (done)
        return;
    done = 1;
    double volts = NAN;
    if (drive_bt_read_battery(&volts) && volts > 5.0 && volts < 10.0) {
        double scale = clamp(1.0 + 0.16 * (volts - 7.35), 0.85, 1.25);
        fprintf(stderr, "battery %.2f V, motor scale %.3f\n", volts, scale);
        drive_set_plant_scale(scale);
        attack_set_plant_scale(scale);
    }
}

// If you don't move when asked to move, try a bit harder for a while.
void mode_adapter_boost_if_stuck(const World *world, Motion motion) {
    static Vec2 ref;
    static double ref_heading, ref_t, boost_until;
    double heading = atan2(world->self.heading.y, world->self.heading.x);
    int wanted = fabs(motion.v) > 0.5 || fabs(motion.w) > 0.05;
    if (!wanted || !world->self.valid || hypot(world->self.pos.x - ref.x, world->self.pos.y - ref.y) > 1.5 ||
        fabs(atan2(sin(heading - ref_heading), cos(heading - ref_heading))) > 0.1) {
        ref = world->self.pos;
        ref_heading = heading;
        ref_t = world->now;
    } else if (world->now - ref_t > 0.5) {
        boost_until = world->now + 0.4;
    }
    drive_set_min_power(world->now < boost_until ? STUCK_BOOST_POWER : 0.0);
}

// camera in, motors out for soccer
void mode_soccer_step(struct RoboAI *ai, struct blob *blobs) {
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
    soccer_step(&soccer, &world, &motion, &info);

    // the swinger runs its own kick and return sequence
    if (soccer.swinger.fresh) {
        soccer.swinger.fresh = 0;
        drive_set_aux_motor(SWINGER_PORT, soccer.swinger.out);
    }

    Vec2 zero = {0, 0};
    WORLD_LOG_FRAME(ai, botCol, AIMode, ai->st.state, &world, motion, info.target, zero);
    perception_set_last_cmd_v(motion.v);
    mode_adapter_boost_if_stuck(&world, motion);
    drive_set(motion);
    // keep the state number in the log, it stays inside the soccer range
    if (info.state > S_IDENTIFY)
        ai->st.state = info.state;
}
