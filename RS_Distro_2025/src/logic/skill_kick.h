// line up behind the ball, hit it once and leave it, used by penalty and chase

#ifndef LOGIC_SKILL_KICK_H
#define LOGIC_SKILL_KICK_H

#include "geometry.h"
#include "pose.h"
#include "skill_swinger.h"

typedef struct {
    PoseModel pose;
    Swinger swinger;
    Field field;
    double now;
    Vec2 self, self_seen; // predicted, and as the camera saw it
    double heading, heading_seen;
    double self_t, ball_t; // when each was last seen
    Vec2 ball;             // last place we saw it
    int have_ball;
    Vec2 stage_point, ball_at_plan; // where the run up starts
    Vec2 shot_dir;                  // way the ball should leave
    double aim_heading;             // heading that sends it that way
    int aligned_frames, restages;
    int arc_gear;
    double arc_gear_t;
    int touched, kicked;
    double touch_t, kick_t;
    Motion sent;
    Vec2 stall_ref;
    double stall_heading, stall_t;
} Kick;

void kick_init(Kick *kick);
// call first every frame
void kick_sense(Kick *kick, const World *world);
// brake before any corner of us would cross into a goal
Motion kick_goal_guard(const Kick *kick, Motion motion);
// call last with what the motors were given
void kick_sent(Kick *kick, Motion motion);

void kick_plan(Kick *kick);
int kick_ball_moved(const Kick *kick);
int kick_stalled(Kick *kick);
int kick_ball_in_their_goal(const Kick *kick);

SkillStatus kick_stage(Kick *kick, Motion *out);
// failed means we are beside the shot line, turning cannot fix that
SkillStatus kick_align(Kick *kick, Motion *out);
SkillStatus kick_strike(Kick *kick, double t_in_state, Motion *out);
SkillStatus kick_back_off(Kick *kick, double t_in_state, Motion *out);
SkillStatus kick_leave_goal(Kick *kick, Motion *out);

#endif
