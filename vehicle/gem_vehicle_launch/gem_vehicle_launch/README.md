# gem_vehicle_launch

Vehicle launch package for the Polaris GEM E4 (PACMod2).

- `launch/vehicle_interface.launch.xml`: what Autoware starts for the vehicle. It runs the PACMod2 driver, `gem_pacmod2_interface` and `raw_vehicle_cmd_converter`.
- `launch/accel_brake_calibration.launch.xml`: accel/brake map calibration by driving manually with the joystick (see below).
- `data/accel_map.csv`, `data/brake_map.csv`: maps used by `raw_vehicle_cmd_converter` to turn Autoware's target acceleration (m/s²) into PACMod2 pedal commands (0–1).
- `scripts/check_accel_brake_maps.py`: checks and repairs the maps before Autoware uses them.

## Accel / brake map calibration

Autoware asks for an acceleration. `raw_vehicle_cmd_converter` turns it into throttle and brake pedal commands (0–1) using `accel_map.csv` and `brake_map.csv`:

- each row is a pedal value;
- each column is a speed (m/s);
- each cell is the acceleration the GEM actually gets.

These maps are specific to the vehicle and must be measured on the GEM. Until you calibrate, `data/` holds Autoware's default maps (close to a Lexus).

Calibration does **not** need Autoware. You drive the car by hand with the joystick while Autoware's `autoware_accel_brake_map_calibrator` records pedal, speed and acceleration, then you save the maps.

### Prerequisites

1. **Joystick patch (one time, in `gem_ws`).** `pacmod2_game_control` always adds 0.21 to the throttle (`ACCEL_OFFSET`), even while braking. The calibrator discards every sample where throttle and brake are both above zero, so without this patch no brake data is recorded.

   In `gem_ws/src/hardware_drivers/as_drivers/pacmod2_game_control/src/pacmod_game_control_node.cpp`, in `PublishAccelerator()`, replace the `accelerator_cmd_pub_msg.command = ...` line with:

   ```cpp
   // no throttle while braking (needed for accel/brake map calibration)
   accelerator_cmd_pub_msg.command = (controller_->brake_value() > 0.01) ? 0.0 :
     accel_scale_val_ * controller_->accelerator_value() * ACCEL_SCALE_FACTOR + ACCEL_OFFSET;
   ```

   ```bash
   cd ~/ros_programs/gem_ws && colcon build --packages-select pacmod2_game_control
   ```

2. **Location:** flat ground with a long straight.
   - Slope correction is turned off (`get_pitch_method: none`) because it needs Autoware localization.
   - Data is ignored when the tire angle is over 0.2 rad.
3. **People:** a safety driver in the seat.
4. **CAN:** brought up the same way as for normal joystick driving.
5. **Output folder:** `mkdir -p ~/gem_calibration`

### Step 1: Launch

Do not start `dbw_joystick.launch.py` separately; this launch already includes the PACMod2 driver and the joystick.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros_programs/gem_ws/install/setup.bash
source ~/ros_programs/autoware_ws/install/setup.bash
ros2 launch gem_vehicle_launch accel_brake_calibration.launch.xml
```

This starts:

| Node | Purpose |
|---|---|
| PACMod2 driver + `pacmod2_game_control` | Manual joystick driving (`accel_scale_val:=0.5`) |
| `gem_pacmod2_interface` | Publishes `/vehicle/status/{velocity,steering,actuation}_status`. It never engages and sends nothing to the car. |
| `accel_brake_map_calibrator` | Records data and updates the maps |
| RViz | Shows the map grid and data coverage |

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `output_dir` | `~/gem_calibration` | Where the log is written. Pass the same folder to the save command in step 4. |
| `base_map_dir` | `gem_vehicle_launch/data` | Starting maps that the calibrator corrects |
| `accel_scale_val` | `0.5` | Joystick throttle = 0.21 + 0.6 × scale × trigger |
| `brake_scale_val` | `1.0` | Joystick brake = scale × trigger |
| `rviz` | `true` | Start RViz |

### Step 2: Check before driving

Enable the car with the joystick as usual, then run:

```bash
ros2 topic echo /vehicle/status/actuation_status
```

- `accel_status` should be about **0.21** with the right trigger released, and **0** while you hold the left trigger. If it stays at 0.21 while braking, the joystick patch is missing.
- `/vehicle/status/velocity_status` should match the real speed.
- `/vehicle/status/steering_status` should be about 0 when driving straight.

### Step 3: Drive

The calibrator keeps a sample only when all of these hold:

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

Brake trigger value is used directly, so each brake row is only ±3% of trigger travel wide.

Repeat this loop for each row:

1. From a stop, hold **one throttle row steadily** and drive straight up to about 5.5 m/s.
2. Release the throttle and hold **one brake row steadily** until the car stops.

Tips:

- Move the triggers slowly; fast pedal changes are discarded.
- Stay under about 5.5 m/s. Columns above that get no data, which is fine because Autoware's speed limit is lower.
- In RViz the current cell is shown green while data is being accepted. Map cells change from gray to blue to red as data builds up.
- Keep going until most cells between 0 and 5.56 m/s are red. The most important area is throttle 0.2–0.4 and brake 0.1–0.4 at low speed.

### Step 4: Save the maps

Run this while the launch is still running:

```bash
ros2 service call /accel_brake_map_calibrator/update_map_dir \
  tier4_vehicle_msgs/srv/UpdateAccelBrakeMap "path: '$HOME/gem_calibration'"
```

This writes `~/gem_calibration/accel_map.csv` and `~/gem_calibration/brake_map.csv`.

### Step 5: Check and repair the maps

`raw_vehicle_cmd_converter` **throws an error at runtime** if, in any speed column, acceleration does not strictly increase with throttle or strictly decrease with brake.

Throttle rows 0 and 0.1 never get data, because the joystick cannot send them and they are inside the GEM's throttle dead zone. They keep their default (Lexus) values, which usually breaks that rule. Check and repair the maps:

```bash
cp -r ~/gem_calibration ~/gem_calibration_raw      # keep the original
ros2 run gem_vehicle_launch check_accel_brake_maps.py ~/gem_calibration          # report only
ros2 run gem_vehicle_launch check_accel_brake_maps.py ~/gem_calibration --fix    # repair
```

`--fix` keeps the calibrated rows and does the following:

- sets each row without data to slightly less acceleration than the row above it (step 0.01 m/s², changed with `--step`);
- sets brake row 0 equal to throttle row 0, since both mean "no pedal";
- makes each brake row lower than the one before it.

### Step 6: Use the new maps

```bash
cp ~/gem_calibration/{accel,brake}_map.csv \
  ~/ros_programs/autoware_ws/src/launcher/autoware_launch/vehicle/gem_vehicle_launch/gem_vehicle_launch/data/
cd ~/ros_programs/autoware_ws && colcon build --packages-select gem_vehicle_launch
```

The next calibration run uses these maps as its starting point (`base_map_dir`), so you can repeat steps 1–6 to refine them.

### Troubleshooting

| Symptom | Likely cause |
|---|---|
| No brake cells fill up | Joystick patch missing: throttle stays at 0.21 while braking |
| Throttle row 0.3 / 0.4 never fills | Trigger not held within ±0.03 of the row, or pedal moving too fast. Watch the green/red current cell in RViz. |
| No cells fill at all | `gem_pacmod2_interface` is not publishing. Check that `/pacmod/*_rpt` topics exist and the `gem_ws` install is sourced. |
| `raw_vehicle_cmd_converter` crashes with an interpolation error | Maps not repaired: run step 5 |
| Maps look noisy | Ground not flat (no slope correction), or driving with steering input |
