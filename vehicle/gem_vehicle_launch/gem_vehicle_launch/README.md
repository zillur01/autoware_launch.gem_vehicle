# gem_vehicle_launch

Vehicle launch package for the Polaris GEM E4 (PACMod2).

- `launch/vehicle_interface.launch.xml`: what Autoware starts for the vehicle. It runs the PACMod2 driver, `gem_pacmod2_interface` and `raw_vehicle_cmd_converter`.
- `launch/accel_brake_calibration.launch.xml`: accel/brake map calibration by driving with the joystick (see below).
- `data/accel_map.csv`, `data/brake_map.csv`: maps used by `raw_vehicle_cmd_converter` to turn Autoware's target acceleration (m/s²) into PACMod2 pedal commands (0–1). They are calibrated on the GEM (see [Current maps](#current-maps)).
- `scripts/build_accel_brake_maps_from_logs.py`: builds the maps from calibration logs.
- `scripts/check_accel_brake_maps.py`: checks (and repairs) maps before Autoware uses them.

## Accel / brake map calibration

Autoware asks for an acceleration. `raw_vehicle_cmd_converter` turns it into throttle and brake pedal commands (0–1) using `accel_map.csv` and `brake_map.csv`:

- each row is a pedal value: throttle 0–0.5, brake 0–0.8;
- each column is a speed: 0, 1.39, 2.78, … 13.89 m/s;
- each cell is the acceleration (m/s²) the GEM actually gets.

The row and column values come from the starting maps, not from the calibrator. Keep the 0.1 pedal step: a finer grid doubles the driving, the joystick cannot hold a narrower band, and the converter interpolates linearly between rows anyway.

Calibration does **not** need Autoware. You drive with the joystick while Autoware's `autoware_accel_brake_map_calibrator` logs pedal, speed and acceleration. The maps are then **built offline from that log** with `build_accel_brake_maps_from_logs.py`.

### How it works

| Piece | What it does |
|---|---|
| `basic_launch/dbw_joystick.launch.py` (gem_ws) | PACMod2 driver and `pacmod2_game_control`: you drive with the joystick |
| `gem_pacmod2_interface` | Publishes `/vehicle/status/{velocity,steering,actuation}_status` from the PACMod2 reports. It never engages and sends nothing to the car. |
| `accel_brake_map_calibrator` | Filters samples and writes them to `output_dir/log.csv` |
| RViz | Shows which map cells have data |

Pedal values come from the PACMod2 reports (`accel_rpt.output`, `brake_rpt.output`, `accel_brake_value_source: status`).

- **Only joystick driving is recorded.** In manual mode `brake_rpt.output` does **not** follow the driver's brake pedal: manual braking would be logged as "no pedal" while the car decelerates hard. The calibration launch therefore sets `actuation_status_only_when_enabled:=true` on `gem_pacmod2_interface`, which publishes `actuation_status` only while PACMod2 is enabled. The calibrator drops pedal data older than 0.1 s, so manual driving (for example back to the start of the straight) adds nothing. Outside calibration the parameter is `false`.
- **Throttle never goes below 0.21.** `pacmod2_game_control` always adds 0.21 (`ACCEL_OFFSET`). With the trigger released, throttle is 0.21 and lands in row 0.2. That is correct: the GEM does not move below about 0.3, so row 0.2 measures coasting. Rows 0 and 0.1 never get data and are filled by the build script.

### Prerequisites

1. **Joystick patch (one time, in `gem_ws`).** `pacmod2_game_control` adds 0.21 to the throttle even while braking. The calibrator discards every sample where throttle and brake are both above zero, so without this patch no brake data is recorded.

   In `gem_ws/src/hardware_drivers/as_drivers/pacmod2_game_control/src/pacmod_game_control_node.cpp`, in `PublishAccelerator()`, replace the `accelerator_cmd_pub_msg.command = ...` line with:

   ```cpp
   // no throttle while braking (needed for accel/brake map calibration)
   accelerator_cmd_pub_msg.command = (controller_->brake_value() > 0.01) ? 0.0 :
     accel_scale_val_ * controller_->accelerator_value() * ACCEL_SCALE_FACTOR + ACCEL_OFFSET;
   ```

   ```bash
   cd ~/ros_programs/gem_ws && colcon build --packages-select pacmod2_game_control
   ```

2. **Location:** flat ground with a straight. A short straight is fine (see step 3).
   - Slope correction is off (`get_pitch_method: none`) because it needs Autoware localization.
   - Data is ignored when the tire angle is over 0.2 rad.
3. **People:** a safety driver in the seat.
4. **CAN:** brought up the same way as for normal joystick driving.

### Step 1: Launch

Do not start `dbw_joystick.launch.py` separately; this launch already includes it.

**Use a new `output_dir` for every launch.** `log.csv` is emptied each time the launch starts, and while it runs the calibrator keeps rewriting `accel_map.csv` / `brake_map.csv` in that folder.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros_programs/gem_ws/install/setup.bash
source ~/ros_programs/autoware_ws/install/setup.bash
mkdir -p ~/gem_calibration/run1
ros2 launch gem_vehicle_launch accel_brake_calibration.launch.xml output_dir:=$HOME/gem_calibration/run1
```

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `output_dir` | `~/gem_calibration` | Where `log.csv` is written. **Overwritten at every launch.** |
| `base_map_dir` | `gem_vehicle_launch/data` | Maps the calibrator compares against (`current_map_error`, step 7) |
| `accel_scale_val` | `0.5` | Joystick throttle = 0.21 + 0.6 × scale × trigger |
| `brake_scale_val` | `1.0` | Joystick brake = scale × trigger |
| `rviz` | `true` | Start RViz |

### Step 2: Check before driving

Enable the car with the joystick as usual, then run:

```bash
ros2 topic echo /vehicle/status/actuation_status
```

- `accel_status` should be about **0.21** with the right trigger released, and **0** while you hold the left trigger. If it stays at 0.21 while braking, the joystick patch is missing.
- With the car disabled, the topic should stop (manual driving is not recorded).
- `/vehicle/status/velocity_status` should match the real speed.
- `/vehicle/status/steering_status` should be about 0 when driving straight.

### Step 3: Drive

A sample is kept only when all of these hold:

- PACMod2 is **enabled** (joystick driving);
- the pedal is **within ±0.03 of a map row** (0.0, 0.1, 0.2, …);
- the speed is **within ±0.56 m/s of a column**: 0, 1.39, 2.78, 4.17 or 5.56 m/s;
- the speed is above 0.1 m/s;
- the tire angle is under 0.2 rad;
- the pedal is changing slowly.

Trigger positions for each row (with the default scales):

| Row | Right trigger (throttle) | Left trigger (brake) |
|---|---|---|
| 0.2 | released (coasting) | about 20% |
| 0.3 | about 30% | about 30% |
| 0.4 | about 63% | about 40% |
| 0.5 | fully pressed (about 97%) | about 50% |
| 0.6 – 0.8 | – | about 60 – 80% |

The brake trigger value is used directly, so each brake row is only ±3% of trigger travel wide.

Repeat this loop for each row:

1. From a stop, hold **one throttle row steadily** and drive straight.
2. Release the throttle and hold **one brake row steadily** until the car stops.
3. Disable and drive back to the start on the manual pedals if you need to. Nothing is recorded.

Tips:

- Move the triggers slowly; fast pedal changes are discarded.
- **Throttle 0.5 on a short straight:** you only need the low-speed cells. Hold full trigger for 2–3 s from a stop (fills 0 – 2.78 m/s), then brake.
- Stay under about 5.5 m/s. Higher columns get no data, which is fine: `gem_pacmod2_interface` cuts throttle at 5 m/s.
- About 15–20 minutes of driving is enough. Not every cell needs to fill.

#### Reading the RViz grid

- **x axis:** speed columns (0, 1.39, 2.78 m/s, …).
- **y axis:** both maps on one axis, `throttle − brake`. Positive rows (0.1 … 0.5) are the throttle map. Negative rows (−0.1 … −0.8) are the brake map: −0.3 means brake 0.3. Row 0.00 is no pedal. It reaches −0.8 because the brake map has rows up to 0.8.
- **colour:** samples in the cell. Gray none, blue few, red many, **magenta full** (100 samples, `max_data_count`). **Green** is the car's current cell while a sample is being accepted.

Throttle rows 0 and 0.1 always stay gray.

### Step 4: Stop and keep the log

Stop the launch (Ctrl+C). Copy the log somewhere safe before the next launch empties it:

```bash
mkdir -p ~/gem_calibration/logs
cp ~/gem_calibration/run1/log.csv ~/gem_calibration/logs/run1.csv
```

Repeat steps 1–4 with `run2`, `run3`, … if you drive in several sessions. All logs are combined in step 5.

### Step 5: Build the maps from the logs

```bash
ros2 run gem_vehicle_launch build_accel_brake_maps_from_logs.py \
  ~/gem_calibration/logs/*.csv -o ~/gem_calibration/maps
```

For every cell it takes the **median** acceleration of the samples that pass the filters in step 3, if there are at least 10 (`--min-n`). It prints both maps with sample counts. Then it fills the gaps:

- missing speeds: copied from the nearest measured speed in the same row;
- throttle rows 0 and 0.1: just below row 0.2 (step 0.01 m/s², `--step`);
- brake row 0 = throttle row 0, since both mean "no pedal";
- every column is made strictly increasing (throttle) or decreasing (brake).

`raw_vehicle_cmd_converter` **throws an error at runtime** without that last rule. Check the result anyway:

```bash
ros2 run gem_vehicle_launch check_accel_brake_maps.py ~/gem_calibration/maps
```

Both maps must print `OK`. `check_accel_brake_maps.py ... --fix` repairs maps from other sources the same way.

### Step 6: Install the maps

```bash
cp ~/gem_calibration/maps/{accel,brake}_map.csv \
  ~/ros_programs/autoware_ws/src/launcher/autoware_launch/vehicle/gem_vehicle_launch/gem_vehicle_launch/data/
cd ~/ros_programs/autoware_ws && colcon build --packages-select gem_vehicle_launch
```

The old maps stay in git (`git diff` / `git checkout` on `data/`).

### Step 7: Verify

**Map error, joystick only.** Launch again: it now compares against the new maps in `data/`. Use a throwaway `output_dir`, then drive the same loops for 5–10 minutes:

```bash
mkdir -p ~/gem_calibration/check
ros2 launch gem_vehicle_launch accel_brake_calibration.launch.xml output_dir:=$HOME/gem_calibration/check
# second terminal
ros2 topic echo /accel_brake_map_calibrator/current_map_error
ros2 topic echo /accel_brake_map_calibrator/map_error_ratio
```

- `current_map_error` is the **mean squared** error (m/s²)² over the last 3000 samples (about 5 minutes), despite the code calling it `rmse`. Take the square root: **0.02 ≈ 0.14 m/s²**. Aim for below 0.04 (0.2 m/s²). It is computed before the steering, jerk and pedal-speed filters, so pedal changes push it up a little.
- `map_error_ratio` near **1.0** means more driving would not improve the map.

**Autoware.** Drive a short, slow route on flat ground with a safety driver. Compare:

| What | Topic |
|---|---|
| target vs actual speed | `/control/command/control_cmd` `longitudinal.velocity` vs `/vehicle/status/velocity_status` |
| requested vs actual acceleration | `longitudinal.acceleration` vs the rate of change of `velocity_status` |
| pedals chosen from the maps | `/control/command/actuation_cmd` |

The car should hold speed without pumping the throttle and stop smoothly. If it is consistently off at one pedal row or speed, drive more in those cells and rebuild (steps 1–6).

### Current maps

Built 2026-12-22 from about 20 minutes of joystick driving (two sessions, about 4,500 samples). On a drive not used to build them: 0.17 m/s² RMS. Live check (step 7): `current_map_error` 0.019 (0.14 m/s²), `map_error_ratio` 0.998. The Autoware default (Lexus) maps were 1.67 m/s² RMS off.

Measured acceleration (m/s²):

| | 0 m/s | 1.39 | 2.78 | 4.17 | 5.56 |
|---|---|---|---|---|---|
| throttle 0.2 (trigger released) | −0.10 | −0.17 | −0.18 | −0.19 | −0.23 |
| throttle 0.3 | +0.01 | +0.01 | −0.16 | −0.16 | −0.15 |
| throttle 0.4 | +0.21 | +0.36 | +0.35 | +0.37 | +0.23 |
| throttle 0.5 | +0.34 | +0.85 | +0.94 | +0.94 | +0.89 |
| brake 0.1 – 0.5 | −0.19 … −0.23 | −0.19 … −0.23 | −0.21 … −0.25 | −0.22 … −0.28 | −0.26 … −0.30 |
| brake 0.6 | −0.24 | −0.24 | −0.38 | −0.34 | −0.34 |
| brake 0.7 | −0.24 | −0.53 | −0.58 | −0.58 | −0.58 |

> **Brakes are weak below 0.7.** Brake 0.1–0.5 decelerates hardly more than coasting. At `gem_pacmod2_interface`'s `max_brake: 0.8` only about −0.6 m/s² was measured (few samples), which is about 20 m to stop from 5 m/s. A few samples at brake 0.9 reached about −1.5 m/s². Test hard stops with the joystick and review `max_brake` / `emergency_brake` before letting Autoware drive near obstacles.

### Troubleshooting

| Symptom | Likely cause |
|---|---|
| No brake cells fill up | Joystick patch missing: throttle stays at 0.21 while braking |
| Cells change colour while driving on the manual pedals | `actuation_status_only_when_enabled` is not `true`: check the include in the calibration launch |
| Throttle row 0.3 / 0.4 never fills | Trigger not held within ±0.03 of the row, or moving too fast. Watch the green current cell in RViz. |
| Throttle rows 0 and 0.1 stay gray | Expected: the joystick cannot go below 0.21 |
| No cells fill at all | `gem_pacmod2_interface` is not publishing. Check that `/pacmod/*_rpt` topics exist, the `gem_ws` install is sourced and the car is enabled. |
| Earlier data is gone | `log.csv` is emptied at every launch: use a new `output_dir` and copy the log after each run (step 4) |
| Maps in `output_dir` changed by themselves | The calibrator rewrites them while running. Do not use them; build maps from the log (step 5). |
| `raw_vehicle_cmd_converter` crashes with an interpolation error | Maps not strictly ordered: run `check_accel_brake_maps.py` (step 5) |
| Maps look noisy | Ground not flat (no slope correction), or driving with steering input |
