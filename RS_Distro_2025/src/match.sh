#!/bin/sh
# Same arguments as roboSoccer; this only sets the match settings first (and keeps a copy of the terminal output).
#   ./match.sh /dev/video4 <colour: 0=blue 1=red> <mode: 0=soccer> [colours_file=colours.dat] [logItems=7]
# Anything you set yourself in front of the command wins, e.g.  ROBO_BLITZ_WALL=1 ./match.sh /dev/video4 0 0
cd "$(dirname "$0")" || exit 1
if [ $# -lt 3 ]; then
  echo "usage: $0 /dev/videoN <0=blue|1=red> <mode 0=soccer> [colours_file] [logItems]"
  exit 1
fi
[ $# -lt 4 ] && set -- "$@" colours.dat
[ $# -lt 5 ] && set -- "$@" 7
export ROBO_FAST="${ROBO_FAST:-1}"                      # attack (blitz) + defence (guard) + swinger
export ROBOSOCCER_AUTO_AI="${ROBOSOCCER_AUTO_AI:-0}"    # do NOT start by itself: press g, then t
export ROBO_BLITZ_WALL="${ROBO_BLITZ_WALL:-0}"          # wall balls go to the wall-trap routine (1 = new attack handles them)
export ROBO_SWING_REACH="${ROBO_SWING_REACH:-13.0}"     # how far ahead of the axle (as seen) the swinger fires
./roboSoccer "$@" 2>&1 | tee -i "/tmp/match_$(date +%H%M%S).txt"
