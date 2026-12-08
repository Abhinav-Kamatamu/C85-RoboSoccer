# Match day

## Start
```bash
cd RS_Distro_2025/src
./match.sh /dev/video4 0 0     # camera, colour (0 blue, 1 red), mode (0 soccer, 1 penalty, 2 chase)
```
Click the camera window, press `g`, then `t` on the whistle. Nothing starts by itself.
Our goal is the half the robot starts in. Set `ROBOSOCCER_SIDE=0` (left) or `1` (right) to force it.

## Before kickoff
1. Charge the battery fully.
2. Check the swinger and both drive cables.
3. Redo the field and colour calibration at the venue.
4. Place the robot in our half facing the middle, as close to the ball as the rules allow.

## Keys
| key | does |
|---|---|
| g | load the calibration |
| t | start or pause (pausing stops the motors) |
| o | stop the motors and the AI |
| r | restart: stops the motors, forgets the robots. Press t again, the robot creeps forward to find itself |
| Ctrl+C | quit and stop the motors |

## If something misbehaves
Put one of these in front of the command, no rebuild needed, e.g. `ROBO_CHALLENGE=0 ./match.sh /dev/video4 0 0`

| problem | setting |
|---|---|
| charges wildly at kickoff | `ROBO_KICKOFF=0` |
| shoves the other robot, contact penalties | `ROBO_CLASH=0` |
| defence drives into the other robot | `ROBO_CHALLENGE=0` |
| bounces the ball away when it should keep it | `ROBO_CLEAR=0` |
| defends when it should attack | `GUARD_MARGIN=-1.0` |
| waits around when the ball is by a wall | `ROBO_ONE_DEF=1` |
| lines up too slowly (untested on this gearing, watch it first) | `ROBO_SPIN_REG=1` |
