#!/bin/sh
# same arguments as roboSoccer, adds the colour file and log setting if left out
cd "$(dirname "$0")" || exit 1
if [ $# -lt 3 ]; then
  echo "usage: $0 /dev/videoN colour(0 blue, 1 red) mode(0 soccer, 1 penalty, 2 chase) [colours_file] [logItems]"
  exit 1
fi
[ $# -lt 4 ] && set -- "$@" colours.dat
[ $# -lt 5 ] && set -- "$@" 7
# tee keeps a copy of the terminal output for later
./roboSoccer "$@" 2>&1 | tee -i "/tmp/match_$(date +%H%M%S).txt"
