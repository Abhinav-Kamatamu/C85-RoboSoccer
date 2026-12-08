# Match day

## Start
Same arguments as `roboSoccer`; `match.sh` only sets the match settings first.
```bash
cd RS_Distro_2025/src
./match.sh /dev/video4 0 0        # camera, colour (0 = blue, 1 = red), mode (0 = soccer)
```
Then click the camera window, press `g`, and press `t` on the whistle.
Optional 4th and 5th arguments: colours file (default `colours.dat`) and log items (default `7`).
Our goal is the half the robot starts in; override with `ROBOSOCCER_SIDE=0` (left) or `1` (right).

## Before kickoff
1. Charge the battery fully.
2. Check the swinger and both drive cables.
3. Redo the field calibration and colour calibration at the venue.
4. Place the robot in OUR half, facing the ball, as close to the ball as the rules allow.
   The half it starts in is taken as our goal.

## Faster turning (optional, check at the venue first)
`ROBO_SPIN_REG=1` makes turns on the spot use the brick's regulated speed, which holds each wheel's speed from its
encoder. In the logs, small turns with plain power often barely moved. It has NOT run on the current gearing.

1. Robot on the floor, with room to turn:
   ```bash
   ./bench_test 00:16:53:56:55:D9 turnspeed 10 2
   ```
   Expected: about **half a turn**. Roughly a full turn: also add `ROBO_SPIN_REG_GAIN=0.3`.
   Only a quarter turn: add `ROBO_SPIN_REG_GAIN=0.08`.
2. Play a practice point: `ROBO_SPIN_REG=1 ./match.sh /dev/video4 0 0`
3. Keep it only if turns are quicker, it does not swing back and forth when lining up, and it drives normally after
   turning. Otherwise leave it out.

## Keys (click the camera window first)
| key | does |
|---|---|
| g | load the calibration (once) |
| t | start / pause (pausing now stops the motors) |
| o | stop the motors and the AI |
| r | reset: stops the motors (they coast), turns the AI off and forgets the robots. Press t again; the robot then creeps forward for a moment to find itself, so face it toward the middle |
| Ctrl+C in the terminal | quit and stop the motors |

A pause longer than 1 s followed by `t` with the ball on the centre spot triggers the kickoff charge.

## If something misbehaves
Put one of these in front of `./match.sh ...` (no rebuild needed):

| symptom | setting |
|---|---|
| charges wildly at kickoff | `ROBO_KICKOFF=0` |
| shoves the opponent / gets penalised for contact | `ROBO_CLASH=0` |
| defence drives into the opponent | `ROBO_CHALLENGE=0` |
| kicks the ball sideways when it should keep it | `ROBO_CLEAR=0` |
| defends when it should attack | `GUARD_MARGIN=-1.0` |
| waits around when the ball is by a wall | `ROBO_ONE_DEF=1` (faster; scored slightly worse in the simulator) |
| gets stuck on wall balls | `ROBO_BLITZ_WALL=1` (new attack handles them; better in the simulator, not on the robot) |

Example: `ROBO_CHALLENGE=0 ./match.sh /dev/video4 0 0`

## Last resort: the program that played the 2026-12-07 game
Kept on the team laptop (not in the repository). From `RS_Distro_2025/src`:
```bash
ROBOSOCCER_AUTO_AI=0 ROBO_SWING_REACH=13.0 ROBO_BLITZ_WALL=0 ROBO_FAST=1 \
  ../../.local/new/snapshots/final_base/roboSoccer /dev/video4 0 0 colours.dat 7
```
(`0` = blue, `1` = red. In this old program `t` does NOT stop the motors: use `o`.)
