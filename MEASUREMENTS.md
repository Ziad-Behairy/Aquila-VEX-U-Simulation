# Aquila ZC VEX U robots: 2026 simulation study

MuJoCo models rebuilt from photos in 2026. They are not the original CAD, and none was found. The simulated speeds are not measurements of the real robots.

## Which robot is which

| Model | Event | Photo evidence |
|---|---|---|
| `big` | World Championship, Dallas, May 2025 | three event and pit photos, not published here |
| `small` | World Championship, Dallas, May 2025 | one pit photo, not published here |
| `small2` | none, new 2026 design | none |
| `gearx` | Egypt national event | team slides, pages 4 to 7 |

Lexless, the second robot at the national event, is not modelled.

## Read from the photos

VEX metal has a hole every 0.5 in and VEX gears are 24 pitch, so holes and gears work as a ruler.

| Item | Value | How |
|---|---|---|
| Gear-X base length | about 15 in | about 30 holes on the side rail |
| Gear-X wheelbase | 9.0 in | shaft gaps of 5, 3, 4 and 6 holes |
| Gear-X wheel gears | 84 teeth | those gaps only fit an 84-36-36-60-84 train |
| Gear-X climber gears | 36 to 84 (3:7) | matches the 3:7 on slide 6 |
| Large robot width | about 15.3 in, 18.4 in with red skirts | scaled from the intake wheels, assumed 4 in |
| Large robot height, arm up | about 22.4 in | same scale |
| Small robot width and height | about 13.9 in and 13.8 in | same scale |

The two Worlds sizes fit the VEX U limits of 24 in and 15 in on the inspection checklist.

**Open conflict:** slide 5 gives the Gear-X drive ratio as 3:5. The photo shows 84-tooth wheel gears, which give 3:7 from a 36-tooth motor gear or 5:7 from a 60-tooth one. The motor gear is not visible, so all three were tested.

## Estimates, no evidence found

- Weight. The models use 6.9 kg (large), 4.9 kg (small) and 6.2 kg (Gear-X).
- Length and wheelbase of both Worlds robots, and the width of Gear-X.
- Drive ratio and motor count of the Worlds robots. One motor per side is assumed for all three.
- Ladder footprint, High Stake position, and the starting layout of rings and goals. Wall Stakes are left out because no height was found.
- Friction values.

## Official values used

| Item | Value | Source |
|---|---|---|
| Field | 12 x 12 ft | VEX game video |
| Ring | 7 in outer, 3 in hole, 2 in thick, 0.25 lb, 48 on the field | VEX game video; weight from a search summary of the June 2024 manual update |
| Mobile Goal | 10 in wide, 14.5 in tall, 2 lb | game manual v2.0; weight as above |
| Ladder rung tops | 18.16, 32.16, 46.16 in | game manual v2.0 |
| V5 motor | 2.1 N m stall at 100 rpm, full speed up to 35 % of stall | VEX Library. Halved to 1.05 N m for 200 rpm |

## Drive test in simulation

Empty flat floor, 4 in wheels, one 200 rpm motor per side. Raw numbers: `out/drive_results.json`.

| Robot | Ratio | Top speed | Two tiles (1.22 m) | Turn rate |
|---|---|---|---|---|
| Large | 3:7 / 3:5 / 5:7 | 0.45 / 0.63 / 0.75 m/s | 2.7 / 2.0 / 1.7 s | 169 / 236 / 280 deg/s |
| Small | 3:7 / 3:5 / 5:7 | 0.45 / 0.63 / 0.76 m/s | 2.7 / 2.0 / 1.7 s | 191 / 267 / 317 deg/s |
| Gear-X | 3:7 / 3:5 / 5:7 | 0.45 / 0.64 / 0.76 m/s | 2.7 / 2.0 / 1.7 s | 171 / 229 / 258 deg/s |

Gear-X turns about its rear axle because its rear wheels are plain and its front wheels are omni. Its centre moves up to 23 cm in a spin, against 1 to 2 cm for the two Worlds models, which are assumed to have four omni wheels.

## Ring scoring in simulation

The hooks, the rings and the goal are physical bodies, and a ring counts only when it is really around the stake. Each run has a goal already clamped and six rings in a line, 16 in apart, for 30 seconds. Rings are placed at random up to 2.5 in to the side. The random cases were not used for tuning. "Slow at each ring" means the robot slows down while a ring is in the intake, and backs off if it gets stuck.

| Robot | Driving | Rings scored |
|---|---|---|
| Large, 2025 | Slow at each ring | 233 of 252 (92 %) |
| Large, 2025 | Constant speed | 170 of 252 (67 %) |
| Small, 2026 improvement | Slow at each ring | 232 of 252 (92 %) |
| Small, 2026 improvement | Constant speed | 102 of 252 (40 %) |

Raw numbers: `out/ring_results_big.json` and `out/ring_results_small2.json`. In the field video the large robot scores 6 of 6 and the small one 5 of 6.

The remaining small robot misses that were inspected are mostly the last ring: a hook on its way down catches the fifth ring and stops the chain.

These rates describe the model. They are not a record of how the real robots performed.

## 2026 improvement of the small robot (`small2`)

This is a new design, not the robot that competed. It keeps the drive of `small` and changes:

- A hook conveyor that pivots: 47 degrees folded, 60 degrees when scoring, with its top at 16.2 in against the 14.5 in stake.
- An intake that folds out at the start of the match.
- A folding funnel on the intake arms. Without it a 7 in ring had to enter a 7.4 in gap, and off-centre rings stuck on the guides.
- An open rear pocket for the goal.
- A 1.25 in top roller. This is a custom size.

## Size check

Starting position, from `python check_design.py`.

| Robot | L x W x H (in) | Limit | Result |
|---|---|---|---|
| Large | 18.9 x 18.3 x 23.1 | 24 | fits |
| Small, 2025 | 14.6 x 14.6 x 13.8 | 15 | fits |
| Small, 2026 improvement | 14.9 x 14.9 x 14.9 | 15 | fits, with almost no margin |
| Gear-X | 26.9 x 15.3 x 22.2 | 24 | over in length, with the ring arm out. A folded start position is not modelled |

## Not simulated yet

- The pneumatic clamp. The goal is locked to the robot once it sits in the pocket.
- Climbing, Wall Stakes, opponents and a full match.
- Gear-X scoring, and the Lexless robot.

## Run

```
pip install mujoco numpy pillow imageio imageio-ffmpeg
python build.py      # writes the scene XML files
python drive.py      # drive test
python ringtest.py big 14      # ring scoring test, also: small2
python check_design.py         # size check
python score_both.py # out/both_scoring.mp4
python video.py      # out/worlds_field.mp4
python -m mujoco.viewer --mjcf=field_worlds.xml
```

`meshes.py` recreates the meshes and also needs trimesh and scipy. The mobile goal mesh needs the original STL as an argument.

Mobile Goal mesh: simplified from "High Stakes Mobile Goal" by aj.pell, CC BY 4.0.
