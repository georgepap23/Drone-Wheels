# evo_test.lua: bench test guide (MAVProxy)

`evo_test.lua` tests the actuators one group at a time, using parameters from MAVProxy. It blocks ARM and moves nothing unless you ask it to. It replaces `evoborne.lua` and `evo_hw.lua` on the SD card while testing, so the three never run together.

The pipeline test of one side of the robot (the real `evoborne.lua` and `evo_hw.lua`) is in `PIPELINE_CODE.md`, section 7.

## 1. Put the test script on the SD card

1. Power off the battery and the BECs.
2. Remove the microSD card from the FC and put it in the card reader.
3. Open the card, then `APM/scripts/`.
4. Move `evoborne.lua` and `evo_hw.lua` out of that folder into a folder on your Desktop. Do not delete them.
5. Copy `lua/evo_test.lua` from the repo into `APM/scripts/`.
6. Eject the card in Finder, put it back in the FC, then power on.
7. Check the messages. You should see `EVT: loaded: ARM blocked. Set EVT_TEST, then EVT_GO = 1`. You should not see any `EVO:` or `EVH:` lines.

A script change takes effect only after a power cycle. A parameter change takes effect at once.

To go back to the real scripts, power off, remove the card, delete `evo_test.lua` from `APM/scripts/`, copy `evoborne.lua` and `evo_hw.lua` back from the Desktop folder (or the repo), power on, and check for `EVO: loaded` and `EVH: loaded`.

## 2. Start MAVProxy

1. Close QGroundControl and Mission Planner. Only one program can use the USB port at a time.
2. Plug the FC into the Mac with USB.
3. Find the port:
   ```
   ls /dev/cu.usb*
   ```
   The FC shows up as `/dev/cu.usbmodemXXXX`. The number can change, so check each time.
4. Go to the project folder and start MAVProxy from the project's `.venv` (the global `mavproxy.py` is not on your PATH):
   ```
   cd /Users/constantinepapakonstantinou/MEKKA/ardupilot-gazebo-sitl-setup
   .venv/bin/mavproxy.py --master=/dev/cu.usbmodem101 --baudrate 115200
   ```
   Replace `101` with the number from step 3.
5. Wait until the prompt appears, then check that the test parameters exist:
   ```
   param show EVT_TEST
   ```
   If `param show EVT_*` does not list them, show each one by name. The `EVT_` parameters appear only while `evo_test.lua` is on the card.
6. To leave MAVProxy later: type `exit`.

## 3. Test parameters

| Parameter | Default | Meaning |
|---|---|---|
| `EVT_TEST` | 0 | Which test: 0 none, 1 servo ping, 2 one servo move, 3 wheel pair, 4 solenoid, 5 all servos together |
| `EVT_GO` | 0 | 1 starts the selected test. Timed tests set it back to 0 when they end. |
| `EVT_RCREQ` | 1 | 1 = motion needs a valid RC link and the RC switch low. 0 = bench only, no transmitter needed. |
| `EVT_SERVO` | 1 | Servo ID for test 2 (1 to 4) |
| `EVT_POS` | 2048 | Target position for tests 2 and 5 (0 to 4095) |
| `EVT_WHEEL` | 1 | Wheel pair for test 3: 1 = left (M5/M6), 2 = right (M7/M8) |
| `EVT_DIR` | 1 | Direction for test 3: 1 = forward, 0 = reverse |
| `EVT_DUTY` | 10 | Duty cycle % for test 3 (capped at 30) |
| `EVT_TIME` | 2 | Seconds for tests 2, 3, 4 and 5 (capped at 5) |
| `EVT_SOL` | 1 | Solenoid side for test 4: 1 = left (M9, FL and RL), 2 = right (M10, FR and RR) |

Motion is limited to short times. Setting `EVT_GO` to 0 stops everything at once.

On the bench, with no transmitter, set `param set EVT_RCREQ 0` before the motion tests. Turn it back to 1 when the transmitter is bound.

## 4. Before each test

- The props are off, on every motor.
- The battery is connected only when the test needs it. The BLDC tests need the 6S battery. The servo and DC tests use the BECs.
- Only one power group is energised at a time, unless the test calls for both (see the pipeline guide).
- The legs are free to move, or the horns are off the servos.
- The solenoid test is skipped until the solenoid circuit is fixed.

## 5. The tests

Run them in this order.

### Test 1: ping the servos (servos on BEC 1 at 12 V, adapter jumper on A)

```
param set EVT_TEST 1
param set EVT_GO 1
```

Expected output, one line per servo:
```
EVT: servo 1 answers, position 3828
EVT: servo 2 answers, position 2100
EVT: servo 3 no answer
EVT: servo 4 no answer
EVT: ping done
```
Servos 3 and 4 do not answer until they are connected. The positions may differ between runs by a few steps. The ping sends one request every 60 ms, so the test takes about 0.3 s.

If a servo does not answer, check its ID, its cable and the adapter power before anything else.

### Test 2: move one servo

```
param set EVT_TEST 2
param set EVT_SERVO 1
param set EVT_POS 2600
param set EVT_TIME 2
param set EVT_GO 1
```

The servo turns to 2600 for 2 s, then returns to its start position. Check the direction. Then repeat for servo 2 with `param set EVT_SERVO 2`.

### Test 5: move all servos together

Run test 1 first, so both servos have a position.

```
param set EVT_TEST 5
param set EVT_POS 2600
param set EVT_TIME 2
param set EVT_GO 1
```

Both servos move at the same time. The result line shows each servo's final position, for example `sync done, positions 1:2601 2:2598`. Two numbers close to each other show that the sync write works.

If the message says `need 2 servos with a position`, run test 1 again and wait a few seconds.

### Test 3: one wheel pair (BEC 2 on, MDD3A powered, wheels off the ground)

Left side first:
```
param set EVT_TEST 3
param set EVT_WHEEL 1
param set EVT_DIR 1
param set EVT_DUTY 10
param set EVT_TIME 2
param set EVT_GO 1
```

The two left motors turn forward for 2 s. Then reverse:
```
param set EVT_DIR 0
param set EVT_GO 1
```

Right side:
```
param set EVT_WHEEL 2
param set EVT_DIR 1
param set EVT_GO 1
```

Both motors on a side must turn together. If one turns the wrong way, swap two of its three wires with the battery off. If a whole side turns the wrong way, swap the MDD3A A and B wires for that side.

### Test 4: solenoids (only after the circuit is fixed)

Left solenoids (M9):
```
param set EVT_TEST 4
param set EVT_SOL 1
param set EVT_TIME 2
param set EVT_GO 1
```

Right solenoids (M10):
```
param set EVT_SOL 2
param set EVT_GO 1
```

The solenoid pair on that side is on for 2 s, then off. Check it is off afterwards. If the coil gets warm, stop and let it cool.

### BLDC motors (MAVProxy motortest, props off)

The BLDC motors are not in `evo_test.lua`. Use ArduPilot's motor test, one motor at a time, at 3 % for 2 s:

```
motortest 1 0 3 2 1
motortest 2 0 3 2 1
motortest 3 0 3 2 1
```

Format: `motortest <motor number> <type 0 = percent> <value %> <timeout s> <count>`.

Check each motor turns, and note which way. If it turns the wrong way, swap any two of its three wires with the battery off.

## 6. Changing actuators

1. Stop any running test: `param set EVT_GO 0`.
2. Power off the battery and the BECs.
3. Move the wires to the next actuator.
4. Power on. The `EVT_` values are kept, so set only what changes.

## 7. If something goes wrong

- **Motion you did not ask for:** `param set EVT_GO 0`. If it still moves, power off the BECs first, then the battery.
- **`set EVT_TEST to 1-5 first`:** the card has an older copy of the script. Copy the current `evo_test.lua` to the card and power cycle.
- **`not started: no RC link`:** set `param set EVT_RCREQ 0` for the bench.
- **`no bus port`:** the script cannot find a port set to protocol 28. Check `SERIAL5_PROTOCOL` is 28 and that the bus is wired to UART5.
- **`servo N gives no position`:** run test 1 first.
- **`PreArm: EVT: test script, ARM blocked`:** expected. The test script blocks ARM on purpose.

## 8. What to note for each test

Write down, for each test: the date, the parameter values used, what moved, the messages from MAVProxy, and anything unexpected. This is the record the report needs.
