# Selected experimental results

## Motor control

The robot was commanded to drive at 0.5 m/s for five seconds. Feedforward alone settled above the target speed. Adding PID feedback kept the measured speed closer to the command. The traces are aligned to the first recorded 0.5 m/s command in each run.

![Forward velocity response with feedforward alone and with PID feedback](../results/velocity-step-response.png)

The first square lap shows the motion controller alternating between straight segments and in-place turns. Feedback comes from the gyrodometry stream.

![Commanded and measured linear and angular velocity during the first square lap](../results/waypoint-velocity-tracking.png)

## Heading and mapping

In the two-turn clockwise test, the final heading estimate was −737.6° from wheel odometry and −725.3° from gyrodometry against a −720° reference. The reference was measured by hand.

Both mapping runs replayed the same `slam_test` recording. For the baseline, recorded gyrodometry placed the LiDAR scans. SLAM refined the pose using LiDAR before inserting each scan into the grid. Repeated wall observations aligned more closely in the SLAM output.

![Maps from the same ROS bag using gyrodometry-based mapping and SLAM](../results/mapping-comparison.png)

## Particle-filter timing

Two runs replayed `maze1.mcap` for localization on a fixed map. The table reports mean and maximum observed time for a particle-filter update.

| Particles | Run 1 mean / max (ms) | Run 2 mean / max (ms) |
| ---: | ---: | ---: |
| 100 | 20.69 / 26.93 | 18.15 / 22.11 |
| 500 | 82.69 / 152.05 | 73.82 / 81.86 |
| 1,000 | 164.54 / 179.60 | 143.62 / 156.47 |

The 10 Hz scan rate leaves 100 ms per update. The slower run's linear fit estimated a mean-rate limit of about 600 particles. Individual updates varied and could exceed the budget even at 500 particles. The timing results describe the checkpoint runs and their hardware.
