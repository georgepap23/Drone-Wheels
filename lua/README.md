# Evo-Borne Lua: transformation + ground autonomy

`evoborne.lua` runs inside ArduCopter and turns it into the hybrid vehicle:

- one RC switch folds/unfolds the legs (DRIVE / FLY), with safety interlocks;
- in DRIVE the normal flight modes become **ground modes**, like ArduRover:
  manual tank drive, AUTO missions, GUIDED "go to here", RTL and HOLD;
- one AUTO mission can **drive, fly and drive again**
  (`WP … TAKEOFF … LAND … WP`).

The same file runs in SITL/Gazebo and on the real MicoAir743v2
(`APM/scripts/` on the SD card). No firmware change and no companion computer
is needed: ArduCopter flies, the script drives.

## Transformation and safety

| Feature | Behaviour |
|---|---|
| Switch (RC7, `RC7_OPTION 300`) | low/mid = DRIVE, high = FLY |
| Transformation | all 4 hips move together over 2 s |
| ARM interlock | ARM refused (`EVO: not in FLY position`) unless legs are fully in FLY and 2 s have passed |
| Armed | switch changes ignored (`EVO: DISARM first!`), legs never move |
| Wheels | only in full DRIVE and disarmed |
| RC failsafe | wheels stop (manual and autonomous) |
| No GPS position | autonomous ground modes stop |
| Boot | waits for the switch in DRIVE before doing anything |
| Pilot override | moving the switch always cancels what the script decided by itself |

## Ground modes (in DRIVE, disarmed)

Select them exactly as you select flight modes (transmitter mode switch,
QGroundControl or MAVProxy `mode …`).

| Copter mode | Ground behaviour (ArduRover equivalent) |
|---|---|
| any manual mode (Stabilize, AltHold, Acro…) | **MANUAL**: pitch stick = forward/back, roll stick = turn |
| Loiter, Brake, PosHold | **HOLD**: stop and stay, sticks ignored |
| Auto | **AUTO**: drive the mission waypoints up to the first TAKEOFF |
| Guided | **GUIDED**: drive to the point you click ("Go to location" in QGC, `guided LAT LON 0` in MAVProxy) |
| RTL, Smart RTL | **RTL**: drive straight back to home |

Progress messages appear in the GCS: `EVO: ground AUTO`,
`EVO: AUTO: item 3, 2.5 m`, `EVO: AUTO: reached item 3`,
`EVO: GUIDED: reached`, … The active mission item is also shown in QGC as
usual.

### Mission items understood on the ground

| Item | Ground behaviour |
|---|---|
| Waypoint | drive there; *Hold* (param1) = wait that many seconds |
| Loiter (time) | drive there and wait *Time* seconds |
| Loiter (unlimited) | drive there and stay |
| Return to launch | drive home, mission ends |
| Change speed | new ground speed (m/s) for the rest of the ground leg |
| **Takeoff** | **end of the ground leg** (see below) |
| other commands | skipped (navigation ones with a warning) |

Altitude of ground waypoints is ignored (use 0).

### Drive → fly → drive in one mission

Example in QGroundControl: `WP1, WP2` (ground), `Takeoff 5 m`, `WP3`
(air), `Land`, `WP4` (ground).

1. DRIVE, mode **Auto**: drives WP1, WP2 and stops at Takeoff
   (`EVO: ground leg done: switch FLY, then ARM`).
2. Switch to **FLY**: legs unfold, `ready to ARM`.
3. **ARM** (still in Auto): takes off and flies the mission
   (`AUTO_OPTIONS 3` allows arming in Auto without raising the throttle).
4. After Land it disarms. Switch to **DRIVE**: legs fold, it continues
   with WP4 (`EVO: AUTO: continue at item …`).

With `EVO_AUTO_FLY = 1` steps 2–4 happen by themselves: at Takeoff the script
unfolds the legs, waits until ready, counts 3 s and arms; after the landing it
folds the legs and drives on. If ArduPilot's own pre-arm checks refuse at
first (in Gazebo `Accels inconsistent` for ~10–25 s while the body settles on
the unfolded legs), it retries every 2 s for up to 60 s
(`EVO: auto ARM: waiting for PreArm checks`). Moving the switch at any time cancels this and
gives control back to the pilot. Keep it at 0 until the manual sequence works
reliably on the real vehicle.

## Parameters

They appear in the GCS parameter list as `EVO_*` once the script runs
(refresh the list). Values are saved like any other parameter.

| Parameter | Default | Meaning |
|---|---|---|
| `EVO_SPD_MAX` | 0.14 | ground speed (m/s) at full wheel command. **Measure it** (below) |
| `EVO_SPEED` | 0.12 | cruise speed in AUTO/GUIDED/RTL (like `WP_SPEED`) |
| `EVO_WP_RADIUS` | 1.5 | waypoint reached radius (m). GPS error is 1–2 m, keep ≥ 1.5 |
| `EVO_TURN_P` | 1.2 | steering gain (turn command per rad of heading error) |
| `EVO_TURN_MAX` | 0.8 | max turn command (0–1) |
| `EVO_LOOKAHEAD` | 2.0 | path following look-ahead (m): larger = smoother, cuts corners more |
| `EVO_SPD_P` | 0.5 | speed controller gain |
| `EVO_AUTO_FLY` | 0 | 1 = transform, arm and take off by itself at Takeoff; fold and drive on after Land |

`params/evo_borne_hybrid.parm` also sets `AUTO_OPTIONS 3` (arm in Auto, no
throttle needed for the take-off).

### Tuning on the vehicle (or in Gazebo)

1. **`EVO_SPD_MAX`**: in manual DRIVE push the pitch stick fully forward on a
   straight line for 10 s and read the ground speed in the GCS. Set
   `EVO_SPD_MAX` to that value, and `EVO_SPEED` a bit lower.
2. **Steering**: GUIDED to a point 10 m away, at an angle. If it weaves
   left-right, lower `EVO_TURN_P` (or raise `EVO_LOOKAHEAD`); if it turns too
   slowly and overshoots, raise `EVO_TURN_P`.
3. **Mission**: a square of 4 waypoints 10 m apart, then RTL.

## Install (once)

SITL looks for Lua scripts in `scripts/` next to where it runs. Link the file
there, so edits in `lua/` are picked up without copying (from the repo root):

```bash
mkdir -p external/ardupilot/ArduCopter/scripts
ln -sf ../../../../lua/evoborne.lua external/ardupilot/ArduCopter/scripts/evoborne.lua
```

Only this script may be in that folder (an older `transform.lua` would fight
over the same servos).

## Run in Gazebo

Terminal 1 and 3 as in the main README (Gazebo server, then GUI). Terminal 2:

```bash
cd external/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map \
    --add-param-file=../../../params/evo_borne_copter.parm \
    --add-param-file=../../../params/evo_borne_hybrid.parm
```

Wait for `EVO: loaded` and `EVO: ready (DRIVE)`.

`--add-param-file` only sets *defaults*: values already saved in SITL's
`eeprom.bin` win. After updating the parameter files, start once with `-w` to
wipe the saved values, or run `param load ../../../params/evo_borne_hybrid.parm`
in MAVProxy and then `reboot` (`SCR_ENABLE` only takes effect after a reboot).

## Manual test (MAVProxy, one command at a time)

| Command | Expected |
|---|---|
| `rc 2 1300` | drives forward |
| `rc 1 1700` | turns right |
| `rc 1 1500` then `rc 2 1500` | stops |
| `mode guided` then `guided -35.36318 149.16524 0` (a point ~10 m north of the runway home) | `EVO: ground GUIDED`, drives there, `EVO: GUIDED: reached` |
| `mode rtl` | drives back home |
| `mode loiter` | HOLD: stops |
| `arm throttle` (in DRIVE) | refused: `EVO: not in FLY position` |
| `rc 7 1900` | legs unfold in 2 s, then `ready to ARM` |
| `mode guided`, `arm throttle`, `takeoff 5` | climbs to 5 m |
| `rc 7 1100` (in the air) | `EVO: DISARM first! request ignored`, legs stay open |
| `mode land` | lands and disarms, then folds to DRIVE (switch is already at DRIVE) |

On the MAVProxy map you can also right-click → *Fly to* for GUIDED, and
load/draw a mission with `wp load` / the mission editor; in QGroundControl use
the Plan view.

## Automated tests

With SITL running in Gazebo, from the repo root (spare port 5763; close
QGroundControl's virtual joystick first, it sends its own RC overrides):

```bash
python3 tests/test_evoborne_lua.py        # transformation + interlocks, 23 checks, ~2 min
python3 tests/test_ground_autonomy.py     # ground modes + drive/fly/drive mission, ~10-15 min
```

Restart SITL between the two tests. Both wait for the script's messages
rather than fixed delays, so a slow Gazebo (real-time factor < 1) is fine.
`test_ground_autonomy.py` needs a simulator in which the wheels move the
vehicle (Gazebo with the Evo-Borne model), and uploads its own small mission
(4 m legs) around home.

## Limits compared with ArduRover

- RTL drives straight home (no Smart RTL breadcrumbs), no obstacle avoidance,
  no pivot turns.
- Needs a GPS position: outdoors, or another position source.
- Steering and speed control are simple (pure pursuit + P speed loop); tune
  with the `EVO_*` parameters above.

## Reference: scripts, function numbers and ports

### The scripts

| Script | What it does | Runs on | On the SD card |
|---|---|---|---|
| `evoborne.lua` | Decides what the robot does: DRIVE/FLY, ground modes, take-off. Writes commands to function numbers 94-99. | SITL and real FC | Yes |
| `evo_hw.lua` | Turns those commands into real outputs: bus packets to the servos, PWM to the MDD3A, the solenoid output. Blocks ARM when something is wrong. | Real FC only | Yes |
| `evo_test.lua` | Bench test of single actuators, started from MAVProxy. Blocks ARM. | Real FC, bench only | Only while testing, never with the two above |
| `evo_land.lua` | Experimental landing and fold helper. Requested through `ELD_FOLD`. | SITL | Not used on the real FC yet |
| `evo_avoid.lua` | Obstacle avoidance hooks, exchanged through `EAV_*` values. | SITL | Not used on the real FC yet |

`evoborne.lua` and `evo_hw.lua` must be on the card together. `evo_test.lua` replaces them while testing.

### What a function number is

A function number tells ArduPilot what a pad or a virtual channel is for. You set it with `SERVOn_FUNCTION`. The scripts use the function number, not the channel or pad, so moving a wire to another pad only changes the parameter.

- **Functions 33-36 (Motor1-4)** are used by ArduCopter itself.
- **Functions 94-109 (Script1-16)** are for scripts. Only 94-105 are used here.

| Function | Name | Written by | Read by | Channel | Pad |
|---|---|---|---|---|---|
| 33-36 | Motor1-4 | ArduCopter | ESC | SERVO1-4 | M1-M4 |
| 94 | Script1 | evoborne: hip FL | evo_hw | SERVO12 | none (virtual) |
| 95 | Script2 | evoborne: hip FR | evo_hw | SERVO13 | none (virtual) |
| 96 | Script3 | evoborne: hip RL | evo_hw | SERVO14 | none (virtual) |
| 97 | Script4 | evoborne: hip RR | evo_hw | SERVO15 | none (virtual) |
| 98 | Script5 | evoborne: left wheels | evo_hw | SERVO16 | none (virtual) |
| 99 | Script6 | evoborne: right wheels | evo_hw | SERVO11 | M11 (signal unconnected) |
| 100 | Script7 | evo_hw: MDD3A left A | MDD3A | SERVO5 | M5 |
| 101 | Script8 | evo_hw: MDD3A left B | MDD3A | SERVO6 | M6 |
| 102 | Script9 | evo_hw: MDD3A right A | MDD3A | SERVO7 | M7 |
| 103 | Script10 | evo_hw: MDD3A right B | MDD3A | SERVO8 | M8 |
| 104 | Script11 | evo_hw: left solenoids (FL, RL) | MOSFET gate | SERVO9 | M9 |
| 105 | Script12 | evo_hw: right solenoids (FR, RR) | MOSFET gate | SERVO10 | M10 |

### Physical and virtual ports

**Pads (PWM outputs)**

| Pad | Channel | Connected to |
|---|---|---|
| M1-M4 | SERVO1-4 | 4-in-1 ESC (DShot600), one motor per pad |
| M5 | SERVO5 | MDD3A left, input A |
| M6 | SERVO6 | MDD3A left, input B |
| M7 | SERVO7 | MDD3A right, input A |
| M8 | SERVO8 | MDD3A right, input B |
| M9 | SERVO9 | MOSFET gate, left solenoids (FL, RL) |
| M10 | SERVO10 | MOSFET gate, right solenoids (FR, RR) |
| M11 | SERVO11 | right-wheel command (function 99). The signal pin is not connected; the pad's 5 V and GND feed the MDD3A logic. Check the pinout before wiring. |

**Virtual channels** (SERVO12-16) have no pad. Nothing comes out of them. They pass values from `evoborne.lua` to `evo_hw.lua` inside ArduPilot. The firmware has only 16 servo channels, so SERVO17 and SERVO18 do not exist.

**Serial ports**

| Port | Protocol | Use |
|---|---|---|
| UART5 (`SERIAL5`) | 28 (Scripting), 1 Mbit/s | Waveshare Bus Servo Adapter (A) to the four ST3020 servos |
| USART3 (`SERIAL3`) | 5 (GPS) | MG-903 GPS |
| USART6 (`SERIAL6`) | 23 (RCIN, CRSF) | ELRS receiver |

Protocol 28 gives the port to scripts. ArduPilot passes raw bytes to `evo_hw.lua`, which builds the bus packets. Protocol 11 would be the Lidar360 driver used for the LD06 later.

**Example: one hip command, from the script to the servo**

```
evoborne.lua writes 1000-2000 us to function 94 (SERVO12, virtual)
evo_hw.lua reads it back, converts it to a goal position for servo ID 1 (FL)
evo_hw.lua sends the packet on UART5 (SERIAL5, protocol 28)
Waveshare adapter -> bus -> ST3020 with ID 1
```

**Example: one wheel command**

```
evoborne.lua writes 1500-2000 us to function 98 (SERVO16, virtual)
evo_hw.lua turns it into a duty cycle on functions 100 (M5) and 101 (M6)
the MDD3A drives the left pair of motors
```

## Real vehicle (MicoAir743v2)

On the real FC a second script, `evo_hw.lua`, sits between `evoborne.lua` and
the parts. `evoborne.lua` is the same file as in SITL/Gazebo; it still writes
hip and wheel commands, but to channels SERVO12-16 and SERVO11 (the firmware has
only 16 channels, so SERVO17/18 do not exist; see params/evo_borne_fc.params).
`evo_hw.lua` reads them back and drives the real hardware:

| evoborne.lua writes | real part | evo_hw.lua sends |
|---|---|---|
| hips, Script1-4 (94-97) on SERVO12-15 | 4x Waveshare ST3020 (serial bus servo) | Feetech STS packets on UART5 through the Waveshare Bus Servo Adapter (A) |
| left wheels, Script5 (98) on SERVO16; right wheels, Script6 (99) on SERVO11 (M11, signal unconnected) | 2x Cytron MDD3A | A/B duty-cycle PWM on M5-M8 (Script7-10), 400 Hz |
| (legs moving) | 4x JF-0530B solenoid locks, two per MOSFET | MOSFET gate on M9 (Script11, left legs) and M10 (Script12, right legs) |

What `evo_hw.lua` adds on top of `evoborne.lua`:

- **Locks.** Before the legs move it energises the solenoids and waits
  `EVH_UNLOCK_MS`. It releases them once every servo has been within `EVH_TOL`
  of the end position for `EVH_LOCK_MS`. It assumes that a spring pushes the
  pin in, i.e. energised = unlocked. If the mechanism is the other way round,
  invert it in hardware.
- **ARM only on measured position.** ARM is blocked unless all 4 servos answer
  on the bus, report their FLY position and the locks are engaged.
  `evoborne.lua` only knows what it commanded; this checks what actually
  happened. A lost servo, a stuck leg or locks still open all block ARM, with
  the reason in the PreArm message.
- **Wheels only in measured DRIVE.** The MDD3A get no duty unless every servo
  reports DRIVE, the locks are engaged and the vehicle is disarmed.
- **Watchdog.** The outputs are refreshed with a 200 ms timeout and fall back
  to `SERVOx_TRIM = 0` (no pulse). If the scripts stop, the MDD3A inputs go low
  (brake) and the solenoids switch off. ARM is blocked if a TRIM is not 0.
- **Log.** A log message `EVHW` records the state, the 4 measured positions and
  the lock output at 10 Hz.

### Setting up the FC

1. Flash ArduCopter 4.6.x for MicoAir743v2 and load **only**
   `params/evo_borne_fc.parm`, then reboot. Do not load `evo_borne_copter.parm`:
   it is a SITL dump (simulated sensors, EKF tuned on simulated noise).
2. Copy `evoborne.lua` and `evo_hw.lua` to `APM/scripts/` on the SD card.
3. Bus IDs: connect **one servo at a time** to the Waveshare adapter and set the
   IDs to 1 (FL), 2 (FR), 3 (RL), 4 (RR) with the Waveshare/Feetech tool. All
   ST3020 ship with ID 1.
4. Wiring: UART5 TX/RX/GND to the adapter (no 5 V from the FC). The servo
   12 V comes from BEC #2. M5/M6 go to the left MDD3A (M1A+M2A / M1B+M2B), M7/M8
   to the right one. M9 drives the left solenoid MOSFET and M10 the right one (with pull-down and a flyback
   diode on each solenoid).

### Calibration (props OFF)

Until `EVH_D_xx` and `EVH_F_xx` differ, the script moves nothing and keeps the
servo torque OFF. Every 3 s it prints the raw positions, e.g.
`EVH: pos FL 2048 FR 2051 RL 2040 RR 2049`.

1. Move each leg by hand to DRIVE and write the 4 values into `EVH_D_FL..RR`.
2. Move each leg by hand to FLY and write the 4 values into `EVH_F_FL..RR`.
   Mirrored legs simply get a smaller number.
3. Once both are set, the script switches torque on, holding the legs where
   they are, so nothing jumps. Then it follows the switch.
4. Test the switch several times with the vehicle on a stand. Measure the
   12 V servo current: the power budget says ~4.1-4.6 A for 4 servos, close to
   the 5 A of the BEC. If it is too high, lower `EVH_SPEED`/`EVH_ACC`.
5. Wheels: with the stick forward, both sides must turn forward. If a side runs
   backwards, swap its A/B wires (or its motor wires). In GUIDED check that it
   turns *towards* the target.

The hip PWM values in `HIPS` inside `evoborne.lua` must stay 1000 (DRIVE) and
2000 (FLY). With the bus servos all calibration lives in the `EVH_` parameters.

| Parameter | Default | Meaning |
|---|---|---|
| `EVH_ENABLE` | 1 | 0 = driver off: outputs 0, ARM blocked |
| `EVH_BAUD` | 1000000 | bus baud rate (ST3020 default 1 Mbit/s) |
| `EVH_ID_FL..RR` | 1..4 | bus ID of each leg |
| `EVH_D_FL..RR` | 2048 | raw servo position in DRIVE (0..4095 = 0..360 deg) |
| `EVH_F_FL..RR` | 2048 | raw servo position in FLY |
| `EVH_SPEED` | 1500 | servo speed limit, steps/s |
| `EVH_ACC` | 50 | servo acceleration, x100 steps/s^2 |
| `EVH_TOL` | 40 | position tolerance, steps (40 = 3.5 deg) |
| `EVH_UNLOCK_MS` | 300 | solenoid pull-in time before the legs move |
| `EVH_LOCK_MS` | 300 | time in position before the solenoids are released |
| `EVH_WHEELS` | 1 | 1 = drive the MDD3A, 0 = leave the wheel outputs alone |
| `EVH_SOL_MAX_MS` | 8000 | warning if the solenoids stay on longer |
| `EVH_LEGMASK` | 15 | bench masks: bit0 FL, bit1 FR, bit2 RL, bit3 RR. 15 = all four legs. Legs not in the mask are not used at all |
| `EVH_WHEELMASK` | 3 | bit0 left MDD3A, bit1 right MDD3A. 3 = both sides. A side not in the mask is braked |

### Test of the driver (SITL, no Gazebo)

`tests/test_evo_hw.py` runs SITL with `evo_borne_fc.parm` and plays 4 fake
ST3020 servos on the SITL serial port, including the echo of a half-duplex
adapter. The start commands are at the top of the file.

### Other checks before the first flight

- Remove the propellers for every bench test, including all ground-mode tests.
- Motor Test: check order and direction (`FRAME_TYPE 12`, BetaFlight X).
- Calibrate the compass with the wheel motors running if they are close to it:
  ground navigation steers by the compass heading.
- RC loss stops the wheels only if ArduPilot sees the failsafe. With ELRS over
  CRSF this works by default; never set the receiver to "hold last position".
- Measure the real ground speed and set `EVO_SPD_MAX`. With the N20 150:1 and
  the 12T/160T ring it is about 0.14 m/s.
- Keep `EVO_AUTO_FLY = 0` until the manual drive → fly sequence is reliable.
