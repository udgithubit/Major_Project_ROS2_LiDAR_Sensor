#!/bin/bash
# Which recordings were made with the sensor in the same place?
# Compares every recording with every empty-room recording and prints the median number of
# foreground points per frame. A small number (below about 500) = same room and same sensor pose.
# A number in the thousands = the room or the sensor moved between the two recordings.
#
# usage (in the folder with the bags):
#   bash compare_poses.sh "bpearl_empty3 bpearl_empty4 bpearl_empty6" "bpearl_me_2m bpearl_me_3m bpearl_me_4m"
set -u
A="$(dirname "$0")/analyse_bag.py"
EMPTIES=${1:?"list of empty bags in quotes"}
OTHERS=${2:?"list of other bags in quotes"}
printf "%-18s" "recording"
for e in $EMPTIES; do printf "%-16s" "vs $e"; done
echo
for b in $OTHERS; do
  printf "%-18s" "$b"
  for e in $EMPTIES; do
    n=$(python3 "$A" --bag "$b" --background "$e" --min-range 1.5 --step 10 2>/dev/null | sed -n 's/^foreground points per frame (median): //p')
    printf "%-16s" "${n:-?}"
  done
  echo
done
