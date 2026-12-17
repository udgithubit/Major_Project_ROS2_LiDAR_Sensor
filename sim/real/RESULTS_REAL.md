# First real-data results: RS-Bpearl, LiDAR only (17 Dec 2026)

Setup: RS-Bpearl BP32 on a desk, dome up, `rslidar_sdk` on ROS 2 Jazzy, 10.0 Hz, recorded with rosbag2 (mcap).
Method: `analyse_bag.py` subtracts an empty-room recording (voxel 0.15 m), clusters the foreground in x-y,
ignores everything closer than 1.5 m (laptop and operator).
Person: 160 cm tall, standing still, facing the sensor. Sensor origin about 7.4 cm above the desk.

## Valid recordings (the room and sensor pose match their empty reference)

| Recording | Reference | Foreground without person | Person range (sensor) | Points on the person | z range above sensor |
|---|---|---|---|---|---|
| `bpearl_person_2m` (earlier session) | `bpearl_empty` | n/a | 1.97 m (marked 2.0 m) | about 750 | 0.18 to 1.90 m |
| `bpearl_me_2m` | `bpearl_empty4` | median 51 points | 2.7 m (marked 2.0 m, see note) | about 240 | 0.17 to 0.82 m |
| `bpearl_me_3m` | `bpearl_empty4` | median 166 points | 3.1 to 3.4 m (marked 3.0 m) | 130 to 170 | 0.20 to 0.87 m |
| `bpearl_p4m` (a helper) | `bpearl_empty3` | median 123 points | 4.1 m | about 117 | 0.26 to 0.96 m |

The person is found in every frame in which they stand still (22 of 22 and 27 of 27 consecutive frames at step 5,
about 11 s and 14 s). When they walk back to the laptop the cluster follows (range falls from 3 m to 1.4 m) and then
leaves the 1.5 m minimum range.

Points x range^2 is roughly constant (about 1,400 to 2,000), as expected for a sensor with fixed angular resolution.
Three single recordings only: an observation, not a measurement.

## Not usable (the sensor or the room moved between the recording and its reference)

`bpearl_both_3m` against `empty3`, `bpearl_both_4m` (no matching reference), `bpearl_me_4m`, `bpearl_empty6`.
`compare_poses.sh` shows three pose groups: {empty3, p3m, p4m}, {empty4, both_3m, me_2m, me_3m}, and a third
pose for me_4m and empty6. Background subtraction needs the same sensor pose and the same static room.

## Caveats

- Floor marks were made with a 30 cm ruler. The sensor measured 2.7 m for the "2 m" mark, so the marks are not ground truth.
  The next session needs a tape measure or a laser meter.
- Dome up on a desk, the sensor sees only what is above its own height: torso and head, not legs.
  On a robot the dome should face forward (as in the simulation).
- A low steady object at about 3.9 m, bearing -117 deg (about 50 points, z 0.25 to 0.45 m) appears in the person
  recordings but not in `empty4`; it is not person-like.
- Two-person recording (`bpearl_both_3m` against `empty4`): the people walked around and were never 45 deg apart,
  so it is a moving-people recording, not a static test. Two objects are separated in most frames in which both
  are in view.

## Next

1. One clean session with a fixed sensor (tape on base, tripod feet and cable): empty, person at 2, 3 and 4 m with a
   tape measure, empty again; check both empties with `compare_poses.sh`.
2. Thermal camera (FLIR Lepton 3.5 on PureThermal 3) when it arrives: record together with the LiDAR, calibrate with a heated target.
3. Adapt the fusion pipeline from `sim/step2` to the real topics.
