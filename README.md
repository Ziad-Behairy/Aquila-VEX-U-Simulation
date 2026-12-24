# Aquila VEX U robots, rebuilt in simulation

**In simulation, the 2025 large robot and a redesigned small robot each score about 92 % of the rings put in front of them.**

Our team built its VEX U robots directly in metal, with no CAD and no simulation. In December 2026 I rebuilt three of them from photos in MuJoCo, then used the model to redesign the small one. This is a new study, separate from the 2024-2025 competition work.

![Both robots lifting rings onto a goal in simulation](images/both_scoring.gif)

[Full video, 35 s](images/both_scoring.mp4): the large robot scores 6 of 6 rings, the small one 5 of 6.

## The robots

| Model | What it is |
|---|---|
| `big` | Large robot, 2025 World Championship, Dallas |
| `small` | Small robot, 2025 World Championship, Dallas |
| `gearx` | Gear-X, Egypt national event |
| `small2` | New 2026 redesign of the small robot. It was never built and never competed |

![Gear-X: photo on the left, model on the right](images/compare_gearx.png)

VEX metal has a hole every 0.5 in and VEX gears are 24 pitch, so the holes and gears in a photo work as a ruler.

## Results, all in simulation

Hooks, rings and goals are physical bodies. A ring counts only when it is around the stake. Each robot faced 42 random runs of six rings per driving style, on cases not used for tuning.

| Robot | Slows down at each ring | Constant speed |
|---|---|---|
| Large, 2025 | 233 of 252 (92 %) | 170 of 252 (67 %) |
| Small, 2026 redesign | 232 of 252 (92 %) | 102 of 252 (40 %) |

These rates describe the model, not how the real robots performed.

**What the simulation found:** on an earlier version of the redesign, off-centre rings stuck at the intake, because a 7 in ring had to enter a 7.4 in gap. A folding funnel on the intake arms fixed that. The redesign folds to 14.9 in on every side, inside the 15 in limit but with almost no margin.

## Limits

- Weights, friction, drive ratios of the two Dallas robots and several lengths are estimates.
- The pneumatic clamp is simplified: the goal locks to the robot once it sits in the pocket.
- The ring layout is a demo, not the official one. Opponents, climbing and full matches are not simulated.
- The slides give the Gear-X drive ratio as 3:5, but the gears in the photo suggest 3:7 or 5:7. This is unresolved.
- The Gear-X model is 26.9 in long with its ring arm out, over the 24 in starting limit. A folded start is not modelled yet.
- Lexless, the second robot at the national event, is not modelled.

Every measurement and its source is in [MEASUREMENTS.md](MEASUREMENTS.md).

## Run it

```bash
git clone https://github.com/Ziad-Behairy/Aquila-VEX-U-Simulation.git && cd Aquila-VEX-U-Simulation
pip install -r requirements.txt
python build.py                # write the scene files, run this first
python check_design.py         # size limits
python ringtest.py small2 14   # ring scoring test, also: big
python score_both.py           # the video above
python -m mujoco.viewer --mjcf=field_worlds.xml
```

## Credits

- **Simulation and redesign, 2026:** Ziad Aboelkhir (Ziad Behairy), with Claude Code as a coding assistant.
- **Original robots, 2024-2025:** team Aquila ZC, Zewail City. As listed in the team slides: Ziad Behairy (Team Leader), Mohamed A. Ibrahim, Mada Nabil, Aya Makram, Ziad Reda, Mariam Tawfik, Mohamed Morshedy, Amr Ashraf, Yahya Hazem and Nourhan Mohamed.
- **Mobile Goal mesh:** simplified from "2024 - 2025 VEX High Stakes Mobile Goal" by aj.pell, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

Not affiliated with or endorsed by VEX Robotics.

*Original robots: 2024-2025. Simulation: December 2026.*
