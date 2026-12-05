/***************************************************
 CSC C85 RoboSoccer - board model (NewPlan)

 The camera's clicked corners bound the WHOLE field INCLUDING the two goal protrusions, so x=min.x and x=max.x are the BACKS of the
 protrusions; the real end walls sit `depth` cm inward (except across the goal mouth). Rules (user, 2026-12-04):
   * the ROBOT must never intentionally be in a protrusion (being pushed in is not our violation) -> hard no-go for every command
   * the BALL may enter the mouth; a goal is scored when it reaches the back of the protrusion
 So for planning: robot-playable box = [min.x+depth+margin, max.x-depth-margin] x [min.y+margin, max.y-margin] (this automatically
 excludes the protrusion rectangles, inflated by the margin). Pure functions, no I/O.
***************************************************/
#ifndef LOGIC_FIELD_H
#define LOGIC_FIELD_H

#include "world.h"

typedef struct {
    Vec2 min, max;      // clicked bounding box (cm)
    double depth;       // protrusion depth
    double goal_hw;     // half width of the goal mouth
    double mid_y;
    int own_at_low_x;   // 1: our goal is at x = min.x, 0: at x = max.x
} Field;

Field field_from_world(const World *w);                     // depth from config (env ROBOSOCCER_PROTRUSION_CM overrides)
Vec2 field_goal_mouth_centre(const Field *f, int ours);     // centre of the mouth line (x = inner wall), not the back
double field_inner_x(const Field *f, int ours);             // x of the end wall at that goal's side
int field_robot_ok(const Field *f, Vec2 p, double margin);  // robot centre allowed here (inside walls by margin, outside protrusions)
int field_in_protrusion(const Field *f, Vec2 p);            // inside either protrusion rectangle (no inflation)
int field_ball_in_play(const Field *f, Vec2 p, double r);   // ball centre inside the walls, mouth excluded
int field_ball_scored(const Field *f, Vec2 p, int ours);    // ball reached the BACK of that goal's protrusion (ours = our goal conceded)
double field_wall_dist(const Field *f, Vec2 p);             // distance to the nearest wall (end walls inner; mouth ignored)

#endif
