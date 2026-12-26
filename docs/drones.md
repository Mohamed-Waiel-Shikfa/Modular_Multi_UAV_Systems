# Put your drone in the cage

Every module carries a drone. Which one is a setting: `drone`.

| `drone` | What it is |
|---|---|
| `crazyflie` (default) | Crazyflie 2.x with brushed motors, 27 g |
| `crazyflie_brushless` | Crazyflie 2.1 Brushless with landing legs, 34 g |
| `deepspace_seeker3` | DeepSpace Seeker3, a racer with 3-inch propellers, 245 g |
| `iflight_evoque_f5` | iFlight Evoque F5 V3, a racer with 5-inch propellers, 0.74 kg |
| `geprc_mark4_lr8` | GEPRC Mark4 LR8, for long flights with a camera, 8-inch propellers, 1.1 kg |
| `droneblocks_dexi_5` | DroneBlocks DEXI-5, a teaching drone that runs PX4, 1.3 kg |
| `holybro_x500_v2` | Holybro X500 V2, 1.5 kg and 50 cm across, described from its shop page |
| `holybro_x650` | Holybro X650, a development kit with 15-inch propellers, 3 kg |
| `hglrc_my15` | HGLRC MY15, a camera drone with 15-inch propellers, 4.4 kg |
| `t_drones_m1200` | T-Drones M1200, an industrial drone with 30-inch propellers, 13.5 kg |
| your own | the path of a file ending in `.yaml`. For a file in the folder `my_drones/`, its bare name will do |

```bash
python simulate.py --scenario scenarios/box/pair.yaml --drone holybro_x500_v2     # two of them dock
python simulate.py --task drone --drone holybro_x500_v2                           # every number of it, and where it comes from
```

You need no other setting. Cage, latches and the speed of the controller follow the size of the drone. The weights are those of a drone that is ready to fly, with its battery and without a payload. What nobody publishes about a drone, its file says in the first lines.

A drone is one file. There are three ways to make one, and you can mix them:

1. **What makers publish.** The size, the battery, the maker's test table of motor and propeller, a list of the parts with their weights, and the names of the flight software and its sensor. The simulator works out the rest. This is the way for a drone from a shop, and the next chapter goes through it.
2. **Measured values.** Every number can be written by hand. You need a scale, two strings and a thrust stand: [Measure it yourself](#measure-it-yourself).
3. **The Fly page.** `python simulate.py --task replay` opens it. In its first step you choose parts from a library or type numbers, and it saves the same file. It can be deleted there as well: it then lies in `my_drones/.trash/`.

A number that you write always beats one that the simulator works out.

## From a shop page to a flight

The example is the [Holybro X500 V2](https://holybro.com/products/px4-development-kit-x500-v2). The finished file is `modular_uav/drones/holybro_x500_v2.yaml`.

### 1. Size and battery

Make the folder `my_drones/` at the top of the repository and a file in it, `my_drones/x500.yaml`. Nobody can guess these four numbers, so they must be there:

```yaml
# my_drones/x500: the Holybro X500 V2, from its shop page
name: My X500
kind: workhorse

drone_arm:
  value: 0.25
  unit: m
  source: >-
    Data sheet. Half of the wheelbase of 500 mm, https://holybro.com/products/px4-development-kit-x500-v2
prop_radius:
  value: 0.13
  unit: m
  source: >-
    Data sheet. Half of the 260 mm of the propeller.
battery_cells:
  value: 4
  unit: null
  source: >-
    Data sheet. "4S" means four cells in a row.
battery_capacity_mah:
  value: 5000
  unit: mAh
  source: >-
    Data sheet. The battery that Holybro recommends.
```

| Number | Where it stands on a shop page |
|---|---|
| `drone_arm` | "Wheelbase", "frame size" or "motor to motor", always the diagonal. Take half of it, in metres |
| `prop_radius` | The name of the propeller. A 1045 is 10 inches across with a pitch of 4.5 inches. Half of 10 inches is 0.127 m. If the data sheet gives millimetres, they count: here 260 mm |
| `battery_cells`, `battery_capacity_mah` | "4S 5000 mAh" |

A shop that sells the drone without a battery names a range, such as "4S, 2200 to 3000 mAh". Take the battery with which the maker states the flight time, else the one that most shops recommend with it, and say so in the source. End every source with the address of its page, as the first one here does: in half a year you will want to look again.

`name` and `kind` are for people and may be left out. The Fly page groups the drones by kind: `palm` fits into a hand, `racer` is small and fast, `workhorse` weighs one to a few kilograms, and `heavy` lifts loads.

The first word of a source says how far to trust the number: *Measured*, *Data sheet*, *Firmware*, *Derived* (computed from one of these), *Estimated* (nobody measured it) or *Copied* (from another drone). A number that you guess is an estimate, even though it stands in the file. Say so, and the Fly page counts it as one. The unit must be the one shown here. A weight in grams is refused, so no drone becomes a thousand times too heavy.

### 2. The test table of motor and propeller

This is the most useful thing a maker publishes. Look for "test report", "test data" or "thrust table" on the page of the *motor*, not of the drone. It is often a picture, as [Holybro's](https://cdn.shopify.com/s/files/1/0604/5905/7341/files/X500MotorSpec.png) for the X500. The maker of the motor has the same table on [its own page](https://store.tmotor.com/goods.php?id=1220).

Take the rows for your propeller and your battery voltage, and copy them as they are. **The table has to reach down to hover:** each motor carries a quarter of the weight there. A table that starts far above it, or that was made at another voltage, says nothing about hover. Then no table is better than that one.

```text
The X500 weighs 1.5 kg: 1500 g / 4 = 375 g per motor. The table below begins at 210 g, so it reaches down to hover.
A table that began at 70 % throttle with 814 g would be of no use for this drone.
```


```yaml
bench:
  source: >-
    Data sheet. AIR2216II KV920 with the T1045II propeller at 16 V.
  voltage: 16
  columns: [throttle %, thrust g, torque N m, current A, speed RPM, power W]
  rows:
    - [30, 210, 0.03, 1.44, 4042, 23]
    - [50, 447, 0.06, 3.60, 5780, 58]
    - [70, 814, 0.11, 7.92, 7679, 126]
    - [85, 1087, 0.15, 12.11, 8867, 193]
    - [100, 1332, 0.18, 16.37, 9857, 260]
```

Use all rows; five are shown here. A column is a name and a unit:

| Column | Units | |
|---|---|---|
| `throttle` | `%`, or `1` for a share from 0 to 1 | needed |
| `thrust` | `g`, `kg`, `N` | needed, of one motor |
| `speed` | `RPM`, `rad/s` | needed |
| `voltage` | `V` | needed, as a column or once for the table |
| `power` or `current` | `W`, `A` | one of the two |
| `torque` | `N m`, `mN m` | optional |

Leave out other columns, such as the efficiency. If the voltage falls from row to row, use a column for it.

From this table come the thrust curve, the thrust and torque of the propeller, the power and the most a motor can lift. With the motor's KV from the next step, the motor's delay follows too, and the torque even when the table has no column for it.

No table? Leave `bench` out. Thrust, torque and power are then estimated from the size of the propeller, and the largest thrust from the weight of the drone. If the maker states the largest thrust of the motor, write it as `rotor_max_thrust`. For the Crazyflie Brushless that works within about 10 % ([below](#how-good-is-it)).

### 3. The parts, with weight and place

List what the drone is made of, in grams and millimetres:

```yaml
parts:
  - {part: propeller, at: rotors, at_z_mm: 45, mass_g: 12.5, size_mm: [260, 30, 8], pitch_mm: 114, source: "Data sheet."}
  - {part: motor, at: rotors, at_z_mm: 27, mass_g: 64, size_mm: [27.7, 27.7, 31], kv: 920, source: "Data sheet. With its cable."}
  - {part: arm, at: arms, mass_g: 40, size_mm: [200, 16, 16], source: "Estimated. A share of the frame's 610 g."}
  - {part: plates and electronics, at: [0, 0, 0], mass_g: 594, size_mm: [160, 144, 45], source: "Estimated. The rest of the frame, controllers and cables."}
  - {part: battery, at: [0, 0, -52], mass_g: 436.5, size_mm: [133, 45, 33.5], source: "Data sheet. A usual battery of this size."}
```

- `at` is the place of the part's middle: `[x, y, z]` from the middle of the drone, x forward, y left, z up. `rotors` puts one at each of the four motors, and `arms` one halfway along each arm, with its first size along the arm. `at_z_mm` lifts those.
- `mass_g` is the weight of one piece. `count` says how many there are.
- `size_mm` is the box around the part: length, width, height.
- `kv` belongs to the motor: its turns per minute for each volt, printed on it. If the test table has no torque, add `idle_current_a`, the current without a propeller, from the same data sheet. `resistance_ohm` is needed only when a note says that the speeds of the table do not fit the KV.
- `pitch_mm` belongs to the propeller: 4.5 inches are 114 mm.
- `c_rating` belongs to the battery: the number before the C on its label. Without it, the battery counts as a usual one of 40 C. If your charger shows the resistance of the battery, write the sum of all cells as `resistance_ohm`, which counts more. A pack of round lithium-ion cells has several times the resistance of a lithium-polymer pack: 13 to 16 mΩ for a strong cell of 21 × 70 mm, and more for others.
- `power_w` is what a part takes while it flies: flight controller, radio, GPS, video sender, computer. Without any, 3 W are taken for all of them.

Three words have a meaning: `propeller`, `motor` and `battery`. Call the other parts what you like.

The sum of the parts is the weight of the drone. If you have weighed the drone, write `drone_mass` as well. It then counts, and the missing grams (screws, cables) are spread over the parts.

Where the weights stand: motor and propeller in the data sheet of the motor, often on the same picture as the test table. Flight controller, GPS and radio on their own pages. The frame on the page of the frame kit. Read it closely: the 610 g of the X500 are the frame alone, without motors. For the places, take a side view and a ruler.

A shop often gives one weight for a whole kit. Subtract the parts that you know, such as four motors and four propellers, and write the rest as one part in the middle.

**Leave the landing gear off.** The cage takes its place. The X500's legs are 21 cm long and would not fit inside. Subtract their weight from the frame if you know it. Nobody publishes it for the X500, so our file estimates 110 g.

### 4. Its software and its motion sensor

```yaml
firmware: {name: px4, source: "Data sheet. The kit is a PX4 development kit."}
imu: {name: icm-42688-p, source: "Data sheet. On its flight controller, the Pixhawk 6C."}
imu_gyro_lpf_hz:
  value: 30
  unit: Hz
  source: >-
    Firmware. PX4 sets IMU_GYRO_CUTOFF to 30 in its file for this drone.
```

`firmware` is `px4`, `betaflight`, `ardupilot` or `crazyflie`. It brings the filters of the motion sensor, the steps of the motor command, and whether that command rises as the battery drains, as the software ships. If a setting differs on your drone, write it as a value of its own, as above. `imu` is `icm-42688-p`, `bmi270` or `bmi088`, the motion sensor that the page of the flight controller names. It brings noise, range and tolerances from the sensor's data sheet. Both are lists in `modular_uav/drones/parts/`, where you can add one.

Leave out what you do not know. The simulator then takes the filter of PX4 and the sensor of the Crazyflie.

### 5. What the maker promises

```yaml
claims:
  hover_time: {value: 18, unit: min, source: "Data sheet. Without payload, on 5000 mAh."}
```

A claim is never used to compute anything. It is only put beside our number, to show whether the description makes sense. You can give `hover_time` (min), `hover_current` (A, of the whole drone), `hover_speed` (RPM), `max_thrust` (g or N, of one motor) and `payload` (kg or g). A payload is what the drone may carry on top of its own weight. Beside it stands the load with which it still pushes 1.5 times its weight.

### 6. Look at what came out

```bash
python simulate.py --task drone --drone my_drones/x500.yaml
```

It lists every number, whether you gave it or the simulator computed, estimated or copied it, and what looks odd. For the X500 it says that this drone hovers for 25 minutes and not for 18. That is no mistake: we fly the battery until it is empty and without landing gear. With the gear the drone would hover for 23 minutes, and 18 minutes leave a fifth of the battery, as a pilot does.

A large difference that you cannot explain usually means a wrong weight, or a table for another voltage or propeller.

Then it flies: alone, two that dock, and the same docking again with one uncertain number changed at a time. That takes one to four minutes. For the X500 it ends like this, with seven more lines:

```text
  [PASS] hovers: 6 of 6 flights, 0.6 cm off
  [PASS] two of them dock, hover and land: 6 of 6 flights, 1.63 cm off
         the weight                       x 0.85 3 of 3    x 1.15 3 of 3
         the inertia                      x 0.5  3 of 3    x 2    3 of 3
         the delay of a motor             x 0.5  3 of 3    x 2    3 of 3
         ...
  No uncertain number decides whether two of them dock.
```

For other drones a line may end with *decides*: fewer flights dock when this number is wrong by the factor shown. Such a number is worth a measurement. The others can stay estimates. Of the drones that come with the simulator, only the M1200 has one: when its motors slow down half as fast as computed, two of three pairs dock. `--drone_test none` shows only the numbers, `--drone_test flights` leaves out the changes. Everything is kept in `results/drones/`, and the button *Test it* on the Fly page does the same. For the drones that come with the simulator, the page shows a test that came with it, in `modular_uav/drones/tested.json`. After you change the numbers of such a drone, `python -m modular_uav.tasks.drone NAME` flies it again and writes the result there.

**If a line says FAIL,** the drone is described well enough to fly, and something about it is hard. Look in this order:

1. *Pushes up to ... times its weight.* Below 2 there is little left for docking in a cage, which weighs a tenth to a half of the drone. Without a test table this number is only an estimate, always near 2.2. The maker may state the largest thrust of the motor; write it as `rotor_max_thrust`, in newtons (1 kg is 9.81 N).
2. *Hovers at ... throttle.* Between 25 and 60 % is usual. Far outside, the weight, the KV or the propeller is wrong.
3. *The hover time* beside the maker's. Twice as long or half as long means a wrong battery or a wrong weight.
4. *The notes.* Each one names something that does not fit together.
5. Watch it. `python simulate.py --scenario scenarios/box/pair.yaml --drone my_drones/x500.yaml`, then `--task replay`. A pair that sinks lacks thrust, one that sways is steered too fast (`--att_wn_rp`, `--pos_wn`), and one that never meets is blown apart.

A drone that hovers alone and does not dock may also be right. Not every drone can do it.

### 7. Fly

```bash
python simulate.py --task hover --cage none --drone my_drones/x500.yaml               # alone
python simulate.py --scenario scenarios/box/pair.yaml --drone my_drones/x500.yaml     # two of them dock
python simulate.py --scenario scenarios/box/3x3.yaml --drone my_drones/x500.yaml      # nine of them
```

## What matters most

With two and with nine X500, one number at a time was changed, in cages that bend. Three flights each on MuJoCo with version 2.0.0, with different wind and different modules:

| Changed | Two dock | Nine dock |
|---|---|---|
| inertia: a third, half, double, three times | 3 of 3 each | 3 of 3 each |
| weight 1.3, 1.9 or 2.3 kg instead of 1.5 kg | 3 of 3 each | 3 of 3 each |
| motor delay 50, 70, 150, 200 or 300 ms instead of 100 ms | 3 of 3 each | 3 of 3 each |
| air drag × 3, torque × 2, battery resistance × 2 | 3 of 3 each | 3 of 3 each |
| thrust at the same rotor speed + 30 % | 3 of 3 | 3 of 3 |

So for an X500 estimates are good enough to see whether it docks. A drone with less thrust to spare has less room for a wrong number, and the test of step 6 says which one matters. This holds with the cage and the controller that follow its size. In a cage of your own, or with a faster controller, the margin is smaller, and then **the inertia counts first**: with the controller of the Crazyflie, twice the inertia made four of six dockings of nine X500 fail. Measure it with two strings and a stopwatch, which takes ten minutes ([how](#inertia-with-two-strings)). The weight counts for how long it flies and how much it lifts. Put it on a scale.

Three flights are a hint and not a proof.

## What follows the size of the drone

Around the Crazyflie the cage has certain proportions. A larger drone gets a cage with the same ones, unless you set a value yourself. *Length* is how far the propeller tips reach, *weight* the take-off weight, both compared with the Crazyflie.

| What | Grows with | Crazyflie | X500 V2 (5.5 times as long, 55 times as heavy) |
|---|---|---|---|
| Cage: `box_size`, `tetra_edge`, `triangle_edge`, `hex_edge`, `dodeca_edge`, `tile_edge`, `prism_height` | length | box 12 × 12 × 5 cm | box 66 × 66 × 28 cm |
| Rods and middle plate: `cage_rod_radius`, `strut_plate_radius` | length | rods 2 mm thick | rods 11 mm thick |
| Struts that hold the drone: `strut_radius` | weight to the power ⅓ × length to the power ⅔ | 2 mm thick | 24 mm thick |
| What the rods are: `cage_material`, `rod_wall` | carbon tubes with a wall of 1 mm, from twice the weight on | printed PLA, solid | carbon, 1 mm |
| Gap between drone and cage: `cage_clearance` | length | 5 mm | 28 mm |
| How near modules must be for the latches to catch: `snap_gap` | length | 3 cm | 17 cm |
| Allowed error of a module's place: `check_slot_cm` | length | 0.5 cm | 2.8 cm |
| Pull and twist that break a latch: `bushing_pull_off_force`, `bushing_pull_off_moment` | weight, weight × length | 9.8 N, 0.29 N m | 543 N, 89 N m |
| Stiffness of latches and contacts: `elastic_dock_stiffness`, `elastic_dock_angular_stiffness`, `elastic_contact_stiffness`, `elastic_contact_damping`, `bushing_freq_hz` | weight and length | | |
| Time a latch takes to pull in: `elastic_capture_t`, `bushing_capture_t` | square root of the length | 0.3 s | 0.7 s |
| Speed of the attitude control: `att_wn_rp`, `local_att_wn` | length to the power −0.4 | 20 and 12 rad/s | 10 and 6 rad/s |
| Speed of the position control of a single module: `module_wn` | length to the power −0.2 | 4 rad/s | 2.8 rad/s |
| Speed of the heading control: `att_wn_yaw` | length to the power −0.5 | 8 rad/s | 3.4 rad/s |
| Filter of the heading commands: `yaw_rolloff_hz` | the time for which a rotor that speeds up pushes back, from its inertia | 2 Hz | 0.6 Hz |
| Filter of the commands of a single module: `module_rolloff_hz` | 10 Hz, from twice the weight on | none | 10 Hz |
| Time to rise, to close in, and of a hover: `rise_t`, `close_t`, `hover_duration` | square root of the length | 3, 4 and 10 s | 7, 9.4 and 23 s |
| Height at which it docks, fails and hovers: `meet_z`, `fail_z`, `hover_target` | as much as keeps the lowest cage 30 cm above the ground | 1 m | 1 m, a pyramid of ten 1.35 m |

With these rules the eight larger drones that come with the simulator fly in all five cages. Alone, and docked in twos, threes and fours, all 320 flights passed on MuJoCo and PyBullet with version 2.0.0. So did 110 of 112 flights of six to ten modules, some with a failure or a circle, up to a pyramid of ten M1200, 11 m tall and 200 kg heavy. The other two are nine M1200 on a circle, one on each engine: they stay within 10.1 cm of it, and the check allows 10 cm for a drone of any size (`check_circle_cm`).

The size comes from the drone file only. `--drone_mass 0.031` on the command line is a payload, and no latch gets stronger from it. `--print_config` shows the values that a flight uses.

Why carbon tubes: the author's cages for the Crazyflie are printed and solid. Rods of 11 mm printed solid would weigh more than 1 kg around a drone of 1.5 kg. Printed as tubes they are light, but as long as they are here they sag and swing slowly, and a structure of six or more modules bends too far. Carbon tubes are what larger drones are built of. Such a cage weighs a tenth to a third of its drone as a box, and up to half of it as a pyramid. `--cage_material pla` prints it all the same.

Why the struts are so thick: they carry the drone. With this rule they bend by the same share of their length under any drone. When they only grew with the length, a large drone rocked on them. In a pyramid, whose cage has many times the drone's own inertia, the attitude control fed that until the cage bent too far, even with a drone on its own.

Why the heading is corrected more slowly: large propellers need time to change their speed. And while they do, their own inertia pushes the drone the other way, for 0.3 s around an X500 instead of 0.016 s around a Crazyflie. With the Crazyflie's values two docked X650 twisted back and forth 19 times per second, until their motors could no longer follow and they sank. PX4, the software on many drones of this size, ships with 2.8 rad/s and a filter at 2 Hz.

Why the attitude is corrected more slowly: a docked structure bends, and the larger it is, the slower. A control that is too fast feeds that, and one that is too slow does not hold the modules in place. Nine X500 docked in 6 of 6 flights with anything from 8 to 20 rad/s, and in none with 6 or 24. The rule gives 10. The position of a single module has to be corrected more slowly still, because it relies on the attitude: with the Crazyflie's 4 rad/s beside it, none of 6 flights docked.

Why a mission takes longer: a heavy drone in a large cage tilts slowly. In the 3 s of the Crazyflie, ten X500 tumbled on the way to their places in a pyramid.

Why the latches reach further: nine modules dock when all of them are near enough at the same moment. With the Crazyflie's 3 cm, cages of 66 cm would have to stand almost touching. Nine X500 managed that too, in 6 of 6 flights, but it leaves little room.

## Measure it yourself

Copy `modular_uav/drones/crazyflie.yaml`, change the numbers, and give its path to `--drone`. Or write single values into the file from the shop page. Measure with the propellers and the battery you fly with.

### With a scale and a ruler

| Value | How |
|---|---|
| `drone_mass` | The drone with its battery, without the cage. Decks and markers count. |
| `drone_arm` | Centre of the drone to the axis of a motor: half of the distance between two opposite motors. |
| `prop_radius` | Half of the propeller's diameter. |
| `body_radius`, `body_height` | The smallest upright cylinder around the body. Only contacts use it. |
| `drag_frame_area` | The body's outline from the front, from the side and from above, without propellers. |
| `ground_spacing` | Distance between neighbouring motors, divided by the propeller radius: 1.414 × `drone_arm` / `prop_radius`. |
| `jet_length` | 0.707 × `drone_arm`. |

### Inertia, with two strings

`drone_inertia` is the resistance to turning about the forward, left and upward axis.

1. Hang the drone from two equal strings of length *L*, a distance *D* apart. The axis you want points up, and the centre of mass hangs halfway between the strings.
2. Turn it a little and let go. Time twenty full swings and divide by twenty: *T*.
3. Inertia = m g D² T² / (16 π² L), in kg m² with m in kg, g = 9.81 m/s², lengths in metres and *T* in seconds.

Do it three times: nose up for x, one side up for y, flat for z. For orientation: an X500 with its nose up, on strings of 1 m that are 30 cm apart, needs about 1.3 s for a swing.

### On a thrust stand

A thrust stand is a motor with its propeller on a load cell. It should also read rotor speed, voltage, current and torque. Step the throttle from zero to full, and write the readings into `bench`. The simulator fits the curves. These are the values it fits, if you want to write them yourself:

| Value | What it is |
|---|---|
| `rotor_kf` | Thrust of one motor divided by the square of its speed in RPM (turns per minute), at the thrust that carries a quarter of the weight. |
| `rotor_km` | The same with the torque about the motor's axis. |
| `rotor_max_thrust` | The most the flight controller asks of one motor. Look for a limit in its firmware or for a thrust limit of the propeller; else the thrust at full throttle. |
| `motor_thrust_coeffs` | Thrust = c0 + c1 V + c2 V² + c3 V³, with V = throttle (0 to 1) × battery voltage. It must give nothing at 0 V and rise up to the full battery. |
| `motor_power_coeffs` | Voltage × current = p0 + p1 T + p2 T², with T the thrust of the motor. |
| `motor_tau_rise` | Jump the throttle from below to above hover and record the speed. The time to make 63 % of the jump. |
| `motor_fall_coeff` | The same downwards. With *t* the time for 63 % of the drop and ω the final speed in rad/s: 1 / (2 ω t). |
| `battery_r0` + `battery_r1` | The slope of battery voltage against current. Give two thirds to `battery_r0`, which acts at once. |

No thrust stand? Read the rotor speed in hover from the motor controller, or from the sound of the propellers. Then `rotor_kf` = m g / (4 n²).

The torque follows from the thrust: `rotor_km` = share × diameter × `rotor_kf`. The share depends on the propeller. It is about 0.11 for the thumb-sized ones of the Crazyflies and 0.06 to 0.07 for most larger ones. The X500's has 0.054. Steep propellers, with a pitch as large as their diameter, reach 0.12.

### From data sheets

`battery_cells`, `battery_capacity_mah`, `pwm_v_nominal` (3.7 V per cell), and with the name of the flight software and of the sensor also `pwm_bits`, `pwm_battery_compensation` and the noise, range and filters of the motion sensor (`imu_*`). `battery_idle_current` is the current with the motors off, or the power of all electronics over the voltage. `rotor_inertia_jr` is the propeller's mass × radius² × 0.23, plus the motor's turning part. `motor_slew_max` is the torque of the motor at full voltage and standing still, over `rotor_inertia_jr`.

`imbalance_mue` is how unbalanced a propeller is, in kg × m. Makers do not publish it. An undamaged propeller has about a thousandth of its weight too much at one tip: 0.001 × mass × radius.

### From a flight

`aero_rotor_drag_kd` is the drag of one rotor for each m/s and rad/s. Fly level at a steady speed *v* in still air and read the tilt: 4 × k × ω × v = m g tan(tilt), with ω the rotor speed in rad/s. `fitted_drag` is the same number for the simple air models. `fitted_downwash` starts with a strength that grows with the weight of the drone; the other three numbers are its shape.

## What the simulator works out

It takes the first of these that it finds:

1. **Given**: the value stands in the file, or in the data sheet of its motion sensor or the code of its flight software.
2. **Computed**: it follows from the test table, the parts or other values.
3. **Estimated**: it follows from what other drones have.
4. **The same for every drone**: it is the Crazyflie's, because it does not depend on the size. These are the thrust noise, the differences between units (`spread_*`), blade slope and flapping, the drag coefficient of the frame, the battery's slow recovery, and how the error of the motion sensor drifts. Without `imu` in the file, everything about the sensor is.

`fitted_drag`, `fitted_downwash` and `fitted_ground` act only in the simple air models of `realism: ideal`. They stay estimates and are not counted.

| Value | Given or computed | Else estimated |
|---|---|---|
| Weight | sum of the parts | never: it must be there |
| Inertia | the parts as solid boxes, if they make up three quarters of the weight | the Crazyflie's × weight × arm² |
| Thrust of a propeller | table, at the thrust of hover | the usual propeller of this size and pitch |
| Torque of a propeller | table; without a column for it, KV and the current in the motor, which is the battery's over the throttle | the usual propeller of this size and pitch |
| Largest thrust | last row of the table | 2.25 times the weight for the four |
| Thrust curve | table, a cubic that gives nothing at 0 V and rises to the full battery | the Crazyflie's × weight |
| Power | table | the work of moving the air, and a usual loss in motor and propeller |
| Inertia of a rotor | weight of propeller and motor | the Crazyflie's × propeller radius to the power 4.2 |
| Motor delay | KV, table and inertia of the rotor; if the table does not fit the KV, the motor's resistance | the Crazyflie's 72 ms: measured ones lie between 58 and 72 ms from 27 g to 3.35 kg |
| Fastest change of a motor's speed | its torque at full throttle and standing still, from the last row of the table, over the inertia of the rotor | the Crazyflie's, smaller with the arm |
| Battery resistance | `resistance_ohm`, else C rating and capacity: at the rated current a cell falls from 4.2 to 3.5 V | a usual pack of 40 C |
| Body: radius, height, area against the air | the outline of the parts without propellers, each as a box | the Crazyflie's, larger with the arm |
| Current of the electronics | the sum of `power_w` | 3 W, below 300 g less |
| Battery correction, steps of the motor command, filters | the flight software | none, 2,000 steps, and 40 Hz for the gyro as PX4 ships it, from twice the Crazyflie's weight on |
| Noise, range and tolerances of the motion sensor | its data sheet | the Crazyflie's sensor |
| Drag of a rotor | | 1.5 × speed / speed of the propeller tips of its thrust |
| Imbalance of a rotor | | a thousandth of the propeller's weight at its tip |

`python simulate.py --task drone --drone NAME` shows the reason beside every number. The usual propeller is the median of 250 that the University of Illinois measured ([UIUC propeller database](https://m-selig.ae.illinois.edu/props/propDB.html)). Two in three lie within 17 % of it.

When a file cannot be right, the run stops with one sentence that says what to change: a value in the wrong unit, a row of the table with a number missing, parts that weigh more than the drone, a thrust curve that lifts without voltage, or a drone that is too heavy for its motors.

## How good is it?

Both Crazyflies have been measured, so here is what the simulator works out beside what was measured. The Brushless is described from its shop pages and data sheet alone, without a test table. The Crazyflie 2.x is described with Bitcraze's test table and its parts.

| | Brushless, computed | measured | Crazyflie 2.x, computed | measured |
|---|---|---|---|---|
| Voltage of a motor in hover | 2.00 V | 1.84 V | 2.01 V | 2.00 V |
| Thrust of one motor at 4 V | 30 g | 32 g | 24 g | 24 g |
| Rotor speed in hover | 14,300 RPM | 14,100 RPM | 16,700 RPM | 16,700 RPM in the table, 14,500 with an older propeller |
| Torque of one motor in hover | 0.50 mN m | 0.52 mN m | 0.34 mN m | 0.39 to 0.49 mN m |
| Power of one motor in hover | 1.09 W | 1.17 W | 1.63 W | 1.63 W |
| Motor delay | 72 ms | 58 ms | 68 ms | 72 ms |
| Inertia of a rotor, 10⁻⁸ kg m² | 7.1 | 3.9 and 5.0 | 4.6 | 3.5 |
| Inertia of the drone about x, y, z, 10⁻⁵ kg m² | 2.0, 2.1, 4.0 | 1.8, 2.4, 3.0 and 2.5, 2.8, 4.9 | 1.6, 1.6, 3.1 | 1.2 to 2.4, 1.2 to 2.4, 2.2 to 3.2 |

Thrust, speed, torque and power come out within about 10 %, or 30 % for a torque that is not in the table. These two values deserve doubt:

- **The inertia of a rotor** comes out too high for propellers as small as a thumb: by a third with a known weight, up to twice without one. The rule comes from a propeller of 8 inches.
- **The motor delay** of the Crazyflie 2.x is right by luck. The torque is too low and the inertia of the rotor too high, and the two errors cancel. With the measured torque and inertia the same formula gives 36 ms, half of the 72 ms that were measured. So a real delay can be twice the computed one. The X500 docks with the double too.

Four more rules were checked on other drones:

- **The torque from the current.** Six motors have a maker's table with a torque and a published KV. For them the torque that follows from the current lies between 8 % below and 8 % above the measured one ([the test](../tests/test_drones.py)).
- **The drag of a rotor.** A rotor that flies sideways loses a share of its thrust that grows with its speed over the speed of its tips. Five drones were flown to measure the factor: 0.7 for a Crazyflie 2.0 (Förster 2015), 1.3 for a drone of 275 g ([Wälti and Martinoli 2024](https://infoscience.epfl.ch/record/310310/files/LW_ICRA24.pdf)), 1.5 for one of 0.55 to 1.07 kg ([Hattenberger, Bronz and Condomines 2022](https://www.imavs.org/papers/2022/4.pdf)), 2.1 for the Hummingbird of 500 g ([RotorPy](https://github.com/spencerfolk/rotorpy/blob/main/rotorpy/vehicles/hummingbird_params.py)) and 2.3 for the Crazyflie Brushless (Crazyflow 2026). We take the middle, so it can be off by a factor of two. The tip speeds of the second and the third follow from their weight and propeller.
- **The imbalance.** [Ghalamchi, Jia and Mueller 2020](https://hiperlab.berkeley.edu/wp-content/uploads/2019/10/2019-Real-time-vibration-based-propeller-fault-diagnosis-for-multicopters.pdf) worked out the imbalance of propellers from the shaking of three drones in flight. Undamaged ones had 0.4 mg at a tip of 32 mm and about 10 mg at one of 100 mm, half and one and a half thousandths of what such propellers weigh. It can be off by a factor of three. A vendor of balancing machines names the grade G 6.3 as [usual for drones](https://www.tytorobotics.com/blogs/articles/drone-propeller-balancing-standards). That would be ten times less, and hold for propellers that somebody has balanced.
- **The resistance of a battery.** For the five drones here whose pack is known, the C rating gives 2 to 10 mΩ for each cell. [A guide for pilots](https://blog.uavmodel.com/lipo-battery-internal-resistance-testing-ir-meters-cell-health-and-when-to-retire-packs-2026-guide/) lists 3 to 6 mΩ as good for a pack of 1500 mAh, where the rule gives 3, and 8 to 15 mΩ for one of 720 mAh, where it gives 10.

## What a drone file cannot say

- **Four rotors on a square, all pointing up.** Motor 1 is front right and the others follow clockwise seen from above: back right, back left, front left. Motors 1 and 3 turn counter-clockwise. Six rotors, or two on one arm, are not possible.
- **Air jets of large drones are a guess.** The jet below a drone (`jet_*`) was measured under a Crazyflie and is scaled for any other. Where one drone flies in the wake of another, do not trust the numbers for a drone of 2 kg.
- **The carbon cages are calculated.** Nobody has built one for these drones. How such a cage bends follows from the data of the tubes, but how quickly it stops ringing is an estimate, and that decides much of whether a large drone stays calm in it.
- **The cage is a frame of tubes** and nothing else. The latches, the magnets and what holds them weigh nothing, unless you set `cage_mass`.
- **Thrust and torque grow with the square of the rotor speed.** Real propellers differ a little. The value is right at hover.
- **The flight controller is ours.** It is not the maker's. It takes over the filters and the motor command of the software that you name, but not its control loops. PX4, Betaflight and ArduPilot do not raise the motor command as the battery drains unless you set it. If you did, write `pwm_battery_compensation` as true. `hover_controller: stock` is the Crazyflie's own controller and flies only that.
- **The picture is a Crazyflie's**, scaled so that the propeller tips reach as far as yours. The check that a drone fits its cage uses this picture.

## Compare it with the real drone

First fly a hover: `--task hover --cage none`. Its replay shows the rotor speeds and the battery voltage. Compare them with a real hover. Then compare the simulator with recorded flights, as [real-flights.md](dev/realism/real-flights.md) does for the Crazyflie Brushless.

The drone file does not touch the scorecard's reference values. Those were measured on the Crazyflie 2.x, so `task: scorecard` says nothing about another drone.

A value in a scenario file beats the drone file, and a flag beats both. So a payload is one more flag: `--drone_mass 0.031`. Saved results know the drone: another number is another result. `--drone_scale 2` makes any drone twice as long, with everything else in proportion, and needs no second file.
