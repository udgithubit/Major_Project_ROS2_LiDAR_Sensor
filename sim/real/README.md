# Real RS-Bpearl recordings: find a person by background subtraction

`analyse_bag.py` reads two rosbag2 recordings of `/rslidar_points` (an empty room and the same room with a person),
removes the static background, groups the remaining points into objects and reports the largest object per frame
(distance, bearing, height range, width). Core logic is numpy only; ROS (`rosbag2_py`) is needed only to read the bags.

Status: the logic passes `python3 test_analyse.py` (synthetic data). The bag reading is **not yet tested on real data**.

## Run (Ubuntu 24.04 + ROS 2 Jazzy, no driver needed)
    source /opt/ros/jazzy/setup.bash
    python3 analyse_bag.py --bag ~/bpearl_data/bpearl_person_2m --background ~/bpearl_data/bpearl_empty --expected 2.0 --png ~/person_2m.png

Options: `--step 3` (every 3rd message), `--max-frames 60`. Thresholds are in `analyse()` (voxel 0.15 m, background if occupied
in at least 30 % of the empty frames, objects need at least 30 points).

## Notes
- The sensor frame has z along the dome axis. With the dome pointing up, x-y is the horizontal plane; for a tilted mount a
  rotation must be added before clustering (not done yet).
- The person must stand where the empty recording was empty, and the sensor must not move between the recordings.
- Recordings of people are personal data: do not commit bags to GitHub.
