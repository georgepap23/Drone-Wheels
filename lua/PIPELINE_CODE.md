# Pipeline code: evoborne.lua + evo_hw.lua

This document describes the real-robot pipeline: the two scripts that run together on the MicoAir743v2 and drive the legs, the wheels and the solenoids. It also explains the masks, which let us test one side of the robot with the parts we have.

For the test commands, see `EVO_TEST_GUIDE.md`. That guide is for `evo_test.lua`, the bench script for single actuators. The commands for the side test are in section 7 below.

## 1. What runs where

| Script | Role | On the SD card |
|---|---|---|
| `evoborne.lua` | Decides what the robot should do: DRIVE or FLY, ground driving, take-off. Writes commands to virtual channels (functions 94 to 99). | Yes |
| `evo_hw.lua` | Turns those commands into real outputs: bus packets to the servos, PWM to the MDD3A drivers, and the solenoid output. Checks the hardware and blocks ARM when something is wrong. | Yes |
| `evo_test.lua` | Bench test of single actuators, started from MAVProxy. | Only when testing. Never together with the two above. |

The two scripts must be on the card together. Both are in `APM/scripts/`.

## 2. The signal path

```
evoborne.lua
  Script1-4 (94-97) hip PWM   1000 us = DRIVE, 2000 us = FLY
  Script5   (98)    left wheels, 1500 us = stop
  Script6   (99)    right wheels, 1500 us = stop
        |
        v   (virtual channels SERVO12-16, no pad; function 99 is on SERVO11 = pad M11,
             whose signal pin is not connected)
evo_hw.lua
  bus packets (UART5, SERIAL5_PROTOCOL 28, 1 Mbit/s) -> ST3020 servos (IDs 1-4)
  Script7 (100) M5 -> MDD3A left   A input   \
  Script8 (101) M6 -> MDD3A left   B input    } PWM, 400 Hz, 100 % = full on
  Script9 (102) M7 -> MDD3A right  A input   /
  Script10 (103) M8 -> MDD3A right B input
  Script11 (104) M9  -> MOSFET gate -> left solenoids (FL, RL)
  Script12 (105) M10 -> MOSFET gate -> right solenoids (FR, RR)
```

The function numbers are what the scripts use. The pads come from `SERVOn_FUNCTION` in `params/evo_borne_fc.params`. Moving a wire to another pad means changing that parameter, not the scripts.

## 3. Leg states (`evo_hw.lua`)

| State | What it means | Solenoid | Servo torque |
|---|---|---|---|
| PROBE | Waiting for the active servos to answer. If the calibration values are not set, torque is off so the legs can be moved by hand. | off | off until all active legs answer |
| LOCKED | Legs hold their position. A new goal from evoborne starts a move. | off | on |
| UNLOCKING | Solenoids pulled in, waiting `EVH_UNLOCK_MS` (300 ms). | on | on |
| MOVING | Legs travel to the goal from evoborne. | on | on |
| FAULT | Something unsafe happened. Legs hold where they stopped, wheels stop. | off | on (holds) |
| OFF | `EVH_ENABLE` is 0. Outputs off, nothing sent. | off | unchanged |

Transitions:
- PROBE to LOCKED: every active leg answers and reports a position. Torque on at the current position, so nothing jumps.
- LOCKED to UNLOCKING: the goal differs from the held position by more than `EVH_TOL`, and the vehicle is disarmed.
- UNLOCKING to MOVING: after `EVH_UNLOCK_MS`.
- MOVING to LOCKED: every active leg is within `EVH_TOL` of the goal, and the goal is DRIVE or FLY, for `EVH_LOCK_MS` (300 ms). The solenoid goes off.
- Any state to FAULT: see section 5.

**Solenoid assumption:** energised = pin pulled = unlocked. The spring holds the leg locked when the coil is off. Confirm on the mechanism before the first real move.

## 4. Wheels

The wheels move only when all of these are true:
- The leg state is LOCKED.
- Every active leg is at DRIVE.
- The vehicle is disarmed.
- The side is in `EVH_WHEELMASK`.

A side that is not allowed to move is braked (both MDD3A inputs low), even if evoborne sends a command.

## 5. Safeties

ARM is blocked (the auth check fails with a message in the GCS) when any of these is true:
- No SERIAL protocol 28 port, or `EVH_ENABLE` is 0.
- The masks are invalid (`EVH_LEGMASK` outside 1..15, or `EVH_WHEELMASK` outside 0..3, or two active legs share a bus ID).
- `SERVO5-9_TRIM` is not 0.
- An active servo does not answer.
- The state is not LOCKED.
- An active leg is not at FLY.
- The state is FAULT.

Legs and solenoids:
- Legs never start a move while ARMED. A move that starts while armed is refused, and an ARM during a move is a FAULT.
- If a leg does not reach its goal within `EVH_SOL_MAX_MS` (8 s), the solenoid goes off and the driver faults.
- If an active leg reports a servo error flag, a warning is sent.
- A changed `EVH_LEGMASK` while running is a FAULT. The current positions of the active legs become the hold targets, so no leg moves.

Outputs:
- Every script output is refreshed with a 200 ms timeout. If the script stops, the outputs fall back to 0 (SERVOn_TRIM = 0). Wheels brake and solenoids switch off.
- `EVH_ENABLE` 0 turns everything off and clears the bus queue.
- Lua errors are caught. Outputs go off, and the script retries after 1 s.

Bus:
- The servo bus is half-duplex, and each servo answers every request. Only one packet is sent per 20 ms loop, from a queue, so a reply can never collide with the next request.
- Position reads run only when the queue is empty, so they never delay a goal or torque command.
- The queue holds 30 packets. If it is full, the oldest is dropped and a warning is sent. Goals are resent every 250 ms anyway.

## 6. Masks

Two parameters select what is used. The defaults are the full robot, so the masks do nothing unless changed.

| Parameter | Default | Meaning |
|---|---|---|
| `EVH_LEGMASK` | 15 | Bit 0 = FL (1), bit 1 = FR (2), bit 2 = RL (4), bit 3 = RR (8). 15 = all four. |
| `EVH_WHEELMASK` | 3 | Bit 0 = left MDD3A (M5/M6), bit 1 = right MDD3A (M7/M8). 3 = both. |

What a mask changes:
- A leg not in the mask is never probed, never gets torque, is never sent a goal, and is not checked for "at FLY" or "at DRIVE". Its bus ID is not checked either.
- A side not in the mask is braked.
- evoborne.lua is not changed. It still sends all four hip commands and both wheel commands. The masked-out ones are simply ignored, so the code path is the same as on the full robot.

Bench values for testing the left side (FL and RL):
- `EVH_LEGMASK 5` (FL + RL)
- `EVH_WHEELMASK 1` (left side only)
- `EVH_ID_RL 2`, so the RL servo answers on ID 2. This is the ID of the second servo on the bench bus. Set it back to 3 for the full robot.

Note on the solenoids: the two solenoids of each side share one MOSFET. Left legs (FL, RL) are on M9, right legs (FR, RR) on M10. A MOSFET switches only while an active leg of its side is locking, so a side that is not in the mask stays off. On the side test, only M9 switches.

## 7. Side test: commands

Start with the bench in this state:
- Battery disconnected.
- BEC 1 (12 V) feeds the servo adapter. Adapter jumper on A.
- BEC 2 (12 V) feeds the MDD3A, the two DC motors of the left side and the left solenoid MOSFET (M9). Keep the right side (M10 and its solenoids) disconnected.
- Props off on every motor. The BLDC motors are connected but not driven from Lua (see section 8).
- Accelerometer calibrated and ELRS bound, so ARM can be checked.

Set the parameters in MAVProxy (see `EVO_TEST_GUIDE.md` section 2 for starting it):

```
param set EVH_LEGMASK 5
param set EVH_WHEELMASK 1
param set EVH_ID_RL 2
```

Calibrate FL and RL by hand (torque is off in PROBE until the calibration is set):
1. Power on, then read the positions printed as `EVH: pos FL ... RL ...`.
2. Move each leg by hand to its DRIVE position and note the raw number. Do the same for FLY.
3. Set them:
   ```
   param set EVH_D_FL <drive number>
   param set EVH_F_FL <fly number>
   param set EVH_D_RL <drive number>
   param set EVH_F_RL <fly number>
   ```
4. Reboot, or toggle `EVH_ENABLE` 0 then 1.

Run the side test:
1. The probe should say `legs in mask found, torque on`. The FR and RR servos are not touched.
2. Switch to DRIVE on the RC switch (low or mid). The hips go to DRIVE. Wheels can run only when both active legs are at DRIVE and the vehicle is disarmed.
3. In MANUAL mode, centre the sticks (the car waits for centre before it drives), then push forward and back to check the left wheels in both directions. The right side stays braked.
4. Switch to FLY. The legs move, the solenoids are on during the move and off after the lock.
5. Check ARM. It should be allowed only when FL and RL are at FLY.
6. Switch back to DRIVE and check the legs return and lock.

Failures to try on purpose:
- Set `EVH_LEGMASK 15` while the legs are locked. The driver goes to FAULT and holds. Recover with `param set EVH_ENABLE 0`, then `param set EVH_ENABLE 1`, after setting the mask back to 5.
- Block one leg by hand during a move. After 8 s the solenoid goes off and the driver faults.

## 8. BLDC motors (not in Lua)

The Lua scripts cannot drive the motor functions. The BLDC test uses ArduPilot's own motor test, run from MAVProxy with the props off. It goes through the same outputs and ESCs the flight code would use.

Run the motors one at a time at 3 % for 2 s, for the three connected ones (1, 2 and 3):

```
motortest 1 0 3 2 1
motortest 2 0 3 2 1
motortest 3 0 3 2 1
```

Format: `motortest <motor number> <type 0 = percent> <value %> <timeout s> <count>`. Motor 4 is not connected yet. For the direction of each motor, see the motor-direction notes in `EVO_TEST_GUIDE.md`.

## 9. Not tested by this setup

- **Timing on the real bus.** The logic harness (see section 10) checks the decisions, not the timing. Check the timing with a scope on UART5.
- **Solenoid circuit.** Until the fixed circuit is in place, leave the solenoid out. Without it, the state logic runs, but there is no mechanical lock.
- **Flight.** With three motors and no frame, do not test hover or the DRIVE to FLY take-off with the motors.
- **Right side and the other two legs.** Test them with the same procedure, changing the masks and the IDs.
- **Position logic.** Indoors there is no GPS. Ground-driving checks that depend on position do not apply.

## 10. Logic test

The driver was checked with a stub harness that loads the real `evo_hw.lua` and simulates the bus servos, the outputs and the arming flag. It runs seven scenarios (full robot, left side, mask change, bad masks, a stuck leg, ARM during a move, no port). It also checks that no two bus packets are sent in one loop.

Result: 37 checks passed. Breaking the mask logic on purpose made 8 checks fail, so the checks do catch errors.

The harness is not in the repo yet. It is at `/private/tmp/claude-502/s/332117900199/scratchpad/harness.lua`, a temporary folder. It can be moved into `lua/tests/` if we want to keep it.
