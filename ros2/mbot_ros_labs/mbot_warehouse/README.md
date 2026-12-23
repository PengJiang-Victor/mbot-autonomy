# mbot_warehouse: Event 3 (warehouse)

Pick up each green crate and stack it on the red crate with the same tag pair.

| Node | Runs on | What it does |
|---|---|---|
| `fork_node` | robot | Drives the fork servo (XL330, rack and pinion) through `mbot_servo_lib`. `/fork/target_height` in, `/fork/height` out (m above fully down). |
| `crate_recorder` | mapping run | Turns crate tag detections into crate poses and writes the crate file. |
| `crate_map` | mapping run (auto) | Paints the crates found so far into `/map_nav` for the planner. |
| `scan_mask` | mission | Republishes `/scan` as `/scan_masked`, dropping the beams that the rack bars (fork up) and a lifted crate block. |
| `warehouse` | mission | The mission. |

In the simulator, `mbot_sim` stands in for `fork_node`: it provides the same two topics.

## Geometry it relies on (measured)
- **Crate:** a 100 mm box on a 17 mm pallet (117 mm total).
  - Fork slots are 33 mm wide with a 12 mm gap between them, centred on the crate.
  - The slot opening runs from 2.5 to 14.25 mm above the floor.
- **Tags:** big tag N (1–8) is 90 mm, with the small tag 10·N (18 mm) nested in its centre.
  - The odd ID of a pair is on the two forkable faces, the even ID on the other two.
  - The default `mbot_vision` tag config has these sizes. Event 2 uses the same tags, and `tag_config:=tags_event3.yaml` is identical.
- **Fork:**
  - Tines are 14 mm wide at |y| 14–28 mm, 65–164 mm ahead of the axle, and 4–9 mm off the floor when down.
  - That leaves about ±8 mm of side clearance in the slots.
  - Lift: 54.33 counts/mm (16-tooth pinion, 4.712 mm circular pitch).
- **Lidar:** the scan plane is at 184 mm, above the crates, so **the lidar never sees a crate on the floor.**
- **Heights used** (in `common.py`):

  | Setting | Height | What it does |
  |---|---|---|
  | entry | 2 mm | |
  | carry | 15 mm | Crate top stays below the scan plane. |
  | stack | 132 mm | Crate bottom is about 1 cm above a 117 mm crate; the camera can see under it. |
  | release | 118 mm | |

## 1. Mapping run (before the timed run)

Start at START, run SLAM and the crate recorder, drive around, then save the map:

```bash
ros2 launch mbot_vision apriltag.launch.py        # robot
ros2 launch mbot_warehouse survey.launch.py mode:=manual crates_out:=$HOME/crates.yaml
# teleop: let the camera see one face of every crate from <= ~0.8 m, then
ros2 run nav2_map_server map_saver_cli -f $HOME/arena3 --free 0.15
```

`mode:=manual` (teleop) is the recommended mode. `mode:=auto` runs frontier exploration plus the camera coverage sweep, planning around the crates seen so far. However, a crate the camera has not seen yet is invisible to the planner. In the sim the robot bumped into one, and SLAM drifted after that.

**Check the crate file before the timed run.**
- It should have 8 crates, one green and one red per pair.
- `green_if` (default `x < 0.915`, the centre wall when starting at START facing +x) decides the colors.
- Edit `color`, `pair`, `x`, `y` or `yaw_deg` by hand if needed.
- The recorder logs extra crates (ghosts, or a wrong `green_if`) without writing them to the file.

## 2. Mission (timed run)

```bash
ros2 launch mbot_warehouse warehouse.launch.py map:=$HOME/arena3.yaml crates:=$HOME/crates.yaml
```

**Start the fork node with the fork fully down.** The servo loses its multi-turn count at power-up, so the zero is taken at startup.

The launch starts:
- `map_server`
- `scan_mask`
- `localization_node`, on `/scan_masked`
- `navigation_node`, on `/map_nav` (the map plus the crates, from `warehouse`)
- `controller_node`
- `warehouse`
- `fork_node` (pass `fork:=false` in the sim)

**For each pair:**
1. Pick the nearest green crate whose forkable face has a free, reachable standoff with line of sight. A crate blocked by another one becomes reachable once that one is gone.
2. Drive there and face the crate.
3. **Align** with the controller off:
   - Average the tag pose for 1 s while stopped.
   - Make turn-drive-turn corrections onto the tag's normal line.
   - Repeat until the tines are within 3.5 mm of the line and the heading within 2°.
4. **Insert:** with the fork at entry height, drive straight in. Heading is held on odometry; the tag position is tracked in the odometry frame. Stop when the crate face is at the uprights.
5. Lift to carry height and back out.
6. Go to a free side of the red crate and raise to stack height. The camera now sees the red crate's tags under the carried one.
7. Align, insert, lower to release height, back out, and lower the fork.

**Sim results** (arena drawing, `sim_warehouse.launch.py`, map and crates from ground truth):
- 400/400 in about 410 s.
- Also 400/400 with crates jittered ±3 cm / ±10°, while the mission only had the un-jittered crate file.
- The final fork error before lifting was under 1 mm, and every stack was centred within 0.4 cm.

## Things to measure on the robot
- **`fork_node max_height`:** the real rack travel. 132 mm of lift is needed, and the CAD suggests about 140 mm.
- **`fork_node direction`:** whether increasing counts raise the fork.
- **Tag detection at close range:** how close the camera still reads the 18 mm tag. The sim assumes 6 cm.
- **`scan_mask` sectors:** look at `/scan` with the fork up and with a crate lifted, and set the masked sectors to match.
- **Insert speed and `stop_x`:** if the crate is pushed, increase `stop_x`.
