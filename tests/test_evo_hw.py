"""SITL test for lua/evo_hw.lua (the real-vehicle hardware driver).

No Gazebo needed. SITL runs with params/evo_borne_fc.parm (the real FC output
map) and its SERIAL5 on a TCP port. This test plays two roles:
  - 4 fake Waveshare ST3020 servos on that "UART" (Feetech STS protocol,
    including the echo of a half-duplex bus adapter);
  - the pilot, over MAVLink (RC override, arm, params).

Checks: no movement before calibration, torque on without a jump, MDD3A
A/B duty from the sticks, unlock -> move -> lock sequence, ARM only when the
servos REPORT the FLY position, lost servo / stuck leg block ARM, wheels off
while the legs are not in DRIVE, outputs drop to 0 when the driver stops.

Start SITL (from the repo root, ArduPilot built in external/ardupilot):
  mkdir -p /tmp/evohw/scripts && cd /tmp/evohw
  ln -sf $REPO/lua/evoborne.lua $REPO/lua/evo_hw.lua scripts/
  $REPO/external/ardupilot/build/sitl/bin/arducopter -w --model quad \
     --home -35.363262,149.165237,584,0 --serial5=tcp:5765 --defaults \
     $REPO/external/ardupilot/Tools/autotest/default_params/copter.parm,$REPO/params/evo_borne_fc.parm,$REPO/tests/evo_hw_sitl.parm
then in a second terminal:
  python3 tests/test_evo_hw.py tcp:127.0.0.1:5760 127.0.0.1:5765
"""
import socket
import sys
import threading
import time

from pymavlink import mavutil

CONN = sys.argv[1] if len(sys.argv) > 1 else "tcp:127.0.0.1:5760"
BUS = sys.argv[2] if len(sys.argv) > 2 else "127.0.0.1:5765"

LEGS = ["FL", "FR", "RL", "RR"]
D = [2048, 2048, 2048, 2048]          # calibration used by this test
F = [3072, 1024, 1024, 3072]          # FR / RL mirrored
FULL = 2500                           # 100 % duty at SERVO_RATE 400


# ============================ fake ST3020 bus ================================
class FakeServo:
    def __init__(self, sid, pos):
        self.id = sid
        self.pos = float(pos)
        self.goal = float(pos)
        self.speed = 0
        self.torque = 0
        self.mute = False
        self.stuck_at = None          # (lo, hi) limits a blocked leg
        self.goal_changes = []        # wall time of every goal change


class FakeBus(threading.Thread):
    def __init__(self, addr):
        super().__init__(daemon=True)
        host, port = addr.split(":")
        self.addr = (host, int(port))
        self.servos = {i + 1: FakeServo(i + 1, D[i]) for i in range(4)}
        self.torque_writes = []
        self.reads = 0
        self.sock = None
        self.lock = threading.Lock()

    def connect(self):
        for _ in range(100):
            try:
                self.sock = socket.create_connection(self.addr, timeout=1)
                self.sock.settimeout(0.01)
                return True
            except OSError:
                time.sleep(0.3)
        return False

    @staticmethod
    def packet(sid, payload):
        body = [sid, len(payload) + 1] + payload
        return bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])

    def handle(self, sid, inst, params):
        if inst == 0x83:                                   # SYNC WRITE
            start, n = params[0], params[1]
            data = params[2:]
            for k in range(0, len(data), n + 1):
                s = self.servos.get(data[k])
                if s and start == 41 and n == 7:
                    v = data[k + 1:k + 1 + n]
                    g = v[1] | (v[2] << 8)
                    if g != s.goal:
                        s.goal_changes.append((time.time(), g))
                    s.goal = float(g)
                    s.speed = v[5] | (v[6] << 8)
            return None
        s = self.servos.get(sid)
        if not s or s.mute:
            return None
        if inst == 0x03:                                   # WRITE
            if params[0] == 40:
                s.torque = params[1]
                self.torque_writes.append((sid, params[1]))
            return self.packet(sid, [0])
        if inst == 0x02 and params[0] == 56:               # READ present pos..
            self.reads += 1
            p = int(round(s.pos)) & 0xFFFF
            return self.packet(sid, [0, p & 0xFF, p >> 8, 0, 0, 50, 0])
        return None

    def move(self, dt):
        for s in self.servos.values():
            if not s.torque:
                continue
            step = max(s.speed, 1) * dt
            d = s.goal - s.pos
            s.pos += max(-step, min(step, d))
            if s.stuck_at:
                s.pos = max(s.stuck_at[0], min(s.stuck_at[1], s.pos))

    def run(self):
        buf = bytearray()
        t_last = time.time()
        while True:
            try:
                data = self.sock.recv(512)
                if not data:
                    return
                self.sock.sendall(data)                      # adapter echo
                buf += data
            except socket.timeout:
                pass
            except OSError:
                return
            with self.lock:
                while True:
                    i = buf.find(b"\xff\xff")
                    if i < 0 or len(buf) < i + 4:
                        break
                    sid, ln = buf[i + 2], buf[i + 3]
                    if len(buf) < i + 4 + ln:
                        break
                    pkt = buf[i:i + 4 + ln]
                    del buf[:i + 4 + ln]
                    body = list(pkt[2:-1])
                    if ((~sum(body)) & 0xFF) != pkt[-1]:
                        continue
                    reply = self.handle(sid, pkt[4], list(pkt[5:-1]))
                    if reply:
                        self.sock.sendall(reply)
                t = time.time()
                self.move(t - t_last)
                t_last = t


# ============================== pilot ========================================
rc = [1500, 1500, 1000, 1500, 0, 1500, 1000, 1500]   # ch7 low = DRIVE
texts, last, results = [], {}, []

m = mavutil.mavlink_connection(CONN, source_system=255)
m.wait_heartbeat(timeout=60)
m.mav.request_data_stream_send(m.target_system, m.target_component,
                               mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

# SITL opens its serial ports after the MAVLink connection
bus = FakeBus(BUS)
if not bus.connect():
    print("FAIL could not connect to the SITL serial port", BUS)
    sys.exit(1)
bus.start()


def pump(sec):
    end = time.time() + sec
    while time.time() < end:
        m.mav.rc_channels_override_send(m.target_system, m.target_component, *rc)
        msg = m.recv_match(blocking=True, timeout=0.05)
        if msg is None:
            continue
        t = msg.get_type()
        if t == "STATUSTEXT":
            texts.append(msg.text)
            print("   [txt]", msg.text)
        elif t == "NAMED_VALUE_FLOAT":
            last[msg.name] = msg.value
            continue
        elif t == "SERVO_OUTPUT_RAW" and getattr(msg, "port", 0) != 0:
            continue
        last[t] = msg


def seen(sub):
    return any(sub in x for x in texts)


def wait_until(cond, timeout):
    end = time.time() + timeout
    while not cond() and time.time() < end:
        pump(0.1)
    return cond()


def wait_text(sub, timeout):
    return wait_until(lambda: seen(sub), timeout)


def out():
    s = last["SERVO_OUTPUT_RAW"]
    return {"LA": s.servo5_raw, "LB": s.servo6_raw, "RA": s.servo7_raw,
            "RB": s.servo8_raw, "LOCK": s.servo9_raw}


def wheels_off():
    o = out()
    return o["LA"] == o["LB"] == o["RA"] == o["RB"] == 0


def state():
    return last.get("EVH")


def positions():
    return [round(bus.servos[i + 1].pos) for i in range(4)]


def check(name, ok, detail=""):
    ok = bool(ok)
    results.append((name, ok))
    print(("PASS " if ok else "FAIL ") + name, detail)


def set_param(name, value):
    for _ in range(5):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(),
                             float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        end = time.time() + 2
        while time.time() < end:
            pump(0.1)
            p = last.get("PARAM_VALUE")
            if p is not None and p.param_id == name and abs(p.param_value - value) < 1e-3:
                return True
    return False


def try_arm():
    texts.clear()
    m.arducopter_arm()
    wait_until(lambda: bool(m.motors_armed()), 4)
    return bool(m.motors_armed())


def disarm():
    m.arducopter_disarm()
    wait_until(lambda: not m.motors_armed(), 5)


def to_mode(target_state, legs, timeout=20):
    """Wait for the driver to report LOCKED with the servos at `legs`."""
    tgt = F if legs == "F" else D
    return wait_until(lambda: state() == 1 and
                      all(abs(p - g) <= 40 for p, g in zip(positions(), tgt)) and
                      out()["LOCK"] == 0, timeout)


# ---- boot, not calibrated ----------------------------------------------------
check("driver running", wait_until(lambda: state() is not None, 90))
check("waits for calibration (EVH = 0)", wait_until(lambda: seen("calibrate EVH_D_"), 20) and state() == 0)
check("calibration: torque OFF so legs move by hand", any(t == 0 for _, t in bus.torque_writes))
check("calibration: positions reported", wait_text("pos FL 2048 FR 2048", 10))
rc[1] = 1300; pump(2)
check("uncalibrated: wheels stay off with stick forward", wheels_off(), out())
rc[1] = 1500
check("uncalibrated: servos never told to move",
      all(not s.goal_changes for s in bus.servos.values()))

# ---- calibrate ----------------------------------------------------------------
ok = True
for i, n in enumerate(LEGS):
    ok = set_param(f"EVH_D_{n}", D[i]) and ok
    ok = set_param(f"EVH_F_{n}", F[i]) and ok
check("calibration params set", ok)
check("4 servos found, torque on", wait_text("4 servos found, torque on", 10))
check("torque on for all 4", all(s.torque == 1 for s in bus.servos.values()))
check("no jump at torque on (goal = present)",
      all(abs(s.goal - D[s.id - 1]) < 1 for s in bus.servos.values()), positions())
check("LOCKED in DRIVE, solenoid off", to_mode(1, "D", 5), out())

# ---- wheels: MDD3A A/B duty -----------------------------------------------------
rc[1] = 1300; pump(1.5)               # pitch forward -> evoborne wheels 1700 = +0.4
o = out()
check("forward: A = 40 % duty, B = 0", o["LA"] == o["RA"] == round(0.4 * FULL) and o["LB"] == o["RB"] == 0, o)
rc[1] = 1700; pump(1.5)
o = out()
check("reverse: B = 40 % duty, A = 0", o["LB"] == o["RB"] == round(0.4 * FULL) and o["LA"] == o["RA"] == 0, o)
rc[1] = 1300; rc[0] = 1700; pump(1.5)
o = out()
check("turn right: left side faster", o["LA"] > o["RA"], o)
rc[0] = 1500; rc[1] = 1500; pump(1)
check("sticks centred: all inputs low (brake)", wheels_off(), out())

# ---- DRIVE -> FLY: unlock, move, lock ------------------------------------------------
m.set_mode("STABILIZE")
rc[1] = 1300                           # stick still forward during the transition
rc[6] = 2000
t_sw = time.time()
check("solenoid ON after switch", wait_until(lambda: out()["LOCK"] == FULL, 3), out())
t_lock = time.time()
first = min(s.goal_changes[0][0] for s in bus.servos.values() if s.goal_changes) \
    if wait_until(lambda: any(s.goal_changes for s in bus.servos.values()), 5) else None
check("legs start moving only after the solenoid pulled in",
      first is not None and first - t_lock > 0.1, f"{(first or 0) - t_lock:.2f} s after LOCK seen")
check("wheels off while legs move (stick forward)", wheels_off(), out())
check("locked in FLY", wait_text("legs locked in FLY", 15) and to_mode(1, "F", 5), positions())
check("servos at FLY calibration", all(abs(p - f) <= 40 for p, f in zip(positions(), F)), positions())
check("wheels off in FLY", wheels_off(), out())
rc[1] = 1500

ekf_ok = lambda: "EKF_STATUS_REPORT" in last and last["EKF_STATUS_REPORT"].flags & \
    mavutil.mavlink.EKF_POS_HORIZ_ABS
wait_until(ekf_ok, 120)
check("ARM allowed: servos report FLY and locks engaged", wait_until(try_arm, 30))
disarm()

# ---- lost servo -------------------------------------------------------------------
bus.servos[3].mute = True
pump(1.5)
check("lost servo RL: ARM refused", not try_arm())
check("message names the servo", wait_text("servo RL not answering", 3))
bus.servos[3].mute = False
pump(1.5)
check("servo back: ARM allowed", try_arm())
disarm()

# ---- FLY -> DRIVE --------------------------------------------------------------------
rc[6] = 1000
check("folds and locks in DRIVE", wait_text("legs locked in DRIVE", 20) and to_mode(1, "D", 5), positions())
rc[1] = 1300; pump(1.5)
check("wheels drive again in DRIVE", out()["LA"] == round(0.4 * FULL), out())
rc[1] = 1500; pump(0.5)

# ---- stuck leg ---------------------------------------------------------------------------
bus.servos[2].stuck_at = (1500, 2048)  # FR cannot get past 1500 (FLY = 1024)
texts.clear()
rc[6] = 2000
check("stuck leg: evoborne thinks FLY is reached", wait_text("FLY position reached", 15))
check("stuck leg: evoborne settle done", wait_text("ready to ARM", 10))
check("stuck leg: solenoid stays ON (not locked)", out()["LOCK"] == FULL and state() == 3, out())
check("stuck leg: ARM refused", not try_arm())
check("stuck leg: reason", wait_text("legs not locked", 3))
check("stuck leg: warning after EVH_SOL_MAX_MS", wait_text("leg FR not in place", 12))
bus.servos[2].stuck_at = None
check("leg freed: locks in FLY", wait_text("legs locked in FLY", 10))
rc[6] = 1000
check("back to DRIVE", wait_text("legs locked in DRIVE", 20) and to_mode(1, "D", 5))

# ---- watchdog: driver stops -> outputs drop to 0 ----------------------------------------
rc[1] = 1300; pump(1.5)
check("wheels running before stop", out()["LA"] > 0, out())
set_param("EVH_ENABLE", 0)
pump(1)
check("driver off: MDD3A inputs and solenoid at 0", wheels_off() and out()["LOCK"] == 0, out())
rc[1] = 1500
set_param("EVH_ENABLE", 1)
check("driver back: locked in DRIVE again", wait_until(lambda: state() == 1, 10))

# ---- watchdog: scripting stopped (like a hung/killed script) ---------------------------
rc[1] = 1300; pump(1.5)
check("wheels running before scripting stop", out()["LA"] > 0, out())
m.mav.command_long_send(m.target_system, m.target_component,
                        mavutil.mavlink.MAV_CMD_SCRIPTING, 0,
                        mavutil.mavlink.SCRIPTING_CMD_STOP, 0, 0, 0, 0, 0, 0)
pump(1.5)
check("scripts stopped: outputs fall back to 0 by themselves",
      wheels_off() and out()["LOCK"] == 0, out())
rc[1] = 1500
last.pop("EVH", None)
texts.clear()
m.mav.command_long_send(m.target_system, m.target_component,
                        mavutil.mavlink.MAV_CMD_SCRIPTING, 0,
                        mavutil.mavlink.SCRIPTING_CMD_STOP_AND_RESTART, 0, 0, 0, 0, 0, 0)
check("scripts restarted: driver locked in DRIVE", wait_until(lambda: state() == 1, 20))

n_ok = sum(ok for _, ok in results)
print(f"\n{n_ok}/{len(results)} passed")
sys.exit(0 if n_ok == len(results) else 1)
