# Generates the IMU sensor + LiftDrag (thrust) + ArduPilotPlugin XML.
# Executed from build_final_sdf.py; uses CORNERS/_T/_rot/np from there.
# Corner keys in CORNERS are the OLD names; the output is renamed afterwards
# (see the rename block at the end of build_final_sdf.py), so map
# final-name -> CORNERS key here and write the XML with OLD names too
# (the final rename fixes them consistently).
NEW2OLD = {"front_left": "front_left", "front_right": "rear_right",
           "rear_left": "front_right", "rear_right": "rear_left"}

# ---------------- IMU: MicoAir743 v2 primary IMU = Bosch BMI088 ----------------
# BMI088 datasheet noise density: gyro 0.014 deg/s/sqrt(Hz), accel 175 ug/sqrt(Hz)
# -> sigma at 1 kHz sample rate (500 Hz bandwidth): gyro ~0.0055 rad/s, accel ~0.038 m/s^2
# Sensor frame = ArduPilot body frame (X forward, Y right, Z down); our model
# has forward = -Y, left = +X, up = +Z  ->  roll 180, yaw -90.
def _noise(sd, bias):
    return (f"<noise type=\"gaussian\"><mean>0</mean><stddev>{sd}</stddev>"
            f"<bias_mean>{bias}</bias_mean><bias_stddev>{bias/10}</bias_stddev></noise>")
IMU_XML = f"""      <sensor name="imu_sensor" type="imu">
        <pose degrees="true">0 0 0 180 0 -90</pose>
        <always_on>1</always_on>
        <update_rate>1000</update_rate>
        <imu>
          <angular_velocity>
            <x>{_noise(0.0055, 0.0001)}</x><y>{_noise(0.0055, 0.0001)}</y><z>{_noise(0.0055, 0.0001)}</z>
          </angular_velocity>
          <linear_acceleration>
            <x>{_noise(0.038, 0.002)}</x><y>{_noise(0.038, 0.002)}</y><z>{_noise(0.038, 0.002)}</z>
          </linear_acceleration>
        </imu>
      </sensor>"""

# ---------------- LiDAR: LDROBOT LD06 (360 deg, DTOF) ----------------
# Datasheet (LDROBOT LD06): range 0.02-12 m (70 % target), scan 10 Hz typical (5-13),
# 4500 Hz sampling -> 450 points/rev, angular resolution 1 deg (typ), ranging accuracy
# 30 mm typ / 45 mm max, 905 nm, 42 g, 38.6 x 38.6 x 33.3 mm, UART 230400 8N1.
# (The real one numbers its angle clockwise from the front; Gazebo scans counter-
#  clockwise. Only the direction of the array differs, not what it sees.)
#
# Two kinds of sensor, both on the chassis, scanning a horizontal plane:
#  1. "ld06"   full 360 deg scan, 450 samples, 10 Hz  -> Gazebo topic /evo/ld06/scan
#              (what the real sensor sends; look at it with: gz topic -e -t /evo/ld06/scan)
#  2. "sector" six 45 deg sectors for ArduPilot. The ArduPilot plugin only reads the MINIMUM
#              of each scan message and sends up to 6 of them (rng_1..6), which ArduPilot sees
#              as rangefinders RNGFND1..6. With PRX1_TYPE 4 it builds its proximity map from
#              them: 45 deg sectors, the same 8-sector map the real LD06 driver builds.
#              Sectors: front, front-right, right, back, left, front-left (the two rear
#              diagonals are missing: the plugin has only 6 range slots).
# Mount: top of the chassis, centred. The chassis mesh top is at z = +34.6 mm; the beam
# plane is put 22 mm above it (about 2/3 of the 33 mm height of the sensor).
# Model forward = -Y, left = +X. Clockwise (seen from above) is negative yaw, so a sector
# that looks theta deg clockwise from the front has sensor yaw = -90 - theta.
import math as _math
LIDAR_Z = 0.0346 + 0.022
LIDAR_ON = True
SECTOR_ORIENT = [0, 1, 2, 4, 6, 7]        # ArduPilot ROTATION_YAW_* of RNGFND1..6 (x45 deg)

def _lidar_sensor(name, topic, yaw_deg, fov_deg, samples, visualize=False):
    half = _math.radians(fov_deg) / 2
    return f"""      <sensor name="{name}" type="gpu_lidar">
        <pose degrees="true">0 0 {LIDAR_Z:.4f} 0 0 {yaw_deg}</pose>
        <topic>{topic}</topic>
        <update_rate>10</update_rate>
        <always_on>1</always_on>
        <visualize>{"true" if visualize else "false"}</visualize>
        <lidar>
          <scan>
            <horizontal><samples>{samples}</samples><resolution>1</resolution><min_angle>{-half:.5f}</min_angle><max_angle>{half:.5f}</max_angle></horizontal>
            <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
          </scan>
          <range><min>0.02</min><max>12.0</max><resolution>0.015</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.03</stddev></noise>
        </lidar>
      </sensor>"""

if LIDAR_ON:
    LIDAR_XML = _lidar_sensor("ld06", "/evo/ld06/scan", -90, 360, 450, True) + "\n" + "\n".join(
        _lidar_sensor(f"ld06_sector{i + 1}", f"/evo/ld06/sector{i + 1}", -90 - o * 45, 45, 12)
        for i, o in enumerate(SECTOR_ORIENT))
    RANGE_PLUGIN_XML = "\n".join(
        f"""      <sensor><type>lidar</type><index>{i + 1}</index><topic>/evo/ld06/sector{i + 1}</topic></sensor>"""
        for i in range(len(SECTOR_ORIENT)))
else:
    LIDAR_XML = ""
    RANGE_PLUGIN_XML = ""

# ---------------- Propeller thrust: EMAX ECO II 2207 1900KV + Gemfan 51466 (5.1", 3-blade) ----
# Calibration targets (ESTIMATES - replace with a thrust-stand table):
#   max thrust 2020 g per motor (vendor, 6S), at ~29,000 rpm (3037 rad/s)
#   -> kT = 19.8 N / 3037^2 = 2.15e-6 N/(rad/s)^2
#   max shaft torque ~0.2 N*m (~650 W mechanical at 3037 rad/s)
# LiftDrag per blade (3 per rotor), centre of pressure at 70% radius (0.7*64.8mm):
#   T = 3 * 0.5*rho*(w*r)^2 * A * cla*a0  -> A = 4.53e-4 m^2 with a0=0.3, cla=4.25
#   blade drag tuned (cda) so drag torque ~0.2 N*m at max speed
# EMAX ECO II 2207-1900KV datasheet, GF 5045-3 @25.2V (closest listed prop to Gemfan 51466):
#   300 g @ 14,900 rpm, 500 g @ 19,200 rpm, 700 g @ 22,800 rpm, max 1,890 g @ 37.2 A
#   -> kT = 1.21e-6 N/(rad/s)^2 (all three points agree within 1%)
#   -> max 1,890 g reached at ~3,914 rad/s (37,400 rpm)
#   torque from power (motor eff ~0.8): kQ ~ 1.48e-8 N*m/(rad/s)^2  (kQ/kT ~ 0.012 m)
# per-blade LiftDrag (3 blades, cp at 70% of 64.8 mm radius):
#   kT = 1.5*rho*r^2*A*cla*a0 -> A = 2.55e-4 m^2 ;  kQ = 1.5*rho*r^3*A*cda*a0 -> cda = 1.15
W_MAX = 3914.0
R_CP = 0.0454
BLADE = dict(a0=0.3, cla=4.25, cda=1.15, area=2.55e-4)

# ArduPilot Quad-X motor order & spin seen from above:
#   M1 front-right CCW, M2 rear-left CCW, M3 front-left CW, M4 rear-right CW
# Link names match the real position (same side in car and flight mode).
MOTORS = [("front_right", +1), ("rear_left", +1), ("front_left", -1), ("rear_right", -1)]

def _flight_axes(c):
    """Rotor joint axis & link +Z, expressed in chassis, with the leg unfolded (hip = 90 deg)."""
    P = np.array([float(x) for x in c['hip_pivot'].split()])
    A = np.array([float(x) for x in c['hip_axis'].split()])
    hp, hR = _T(c['hip']); _, rR = _T(c['rotor'])
    Rt = _rot(A, np.pi / 2)
    ax_link = np.array([0, 0, float(c['rotor_axis'].split()[2])])
    return (Rt @ hR @ rR @ ax_link), (Rt @ hR @ rR @ np.array([0, 0, 1.0]))

lift_xml, ctrl_xml = [], []
for ch, (newname, ccw) in enumerate(MOTORS):
    old = NEW2OLD[newname]; c = CORNERS[old]
    joint_up, linkz_up = _flight_axes(c)
    mult_sign = int(ccw * np.sign(joint_up[2]))          # +joint speed -> which way about world up
    # spin of the rotor link about its own +Z (for the blade velocity direction)
    w_sign = mult_sign * int(np.sign(float(c['rotor_axis'].split()[2])))
    up = "0 0 1" if linkz_up[2] > 0 else "0 0 -1"
    for k in range(3):
        th = 2 * np.pi * k / 3
        cp = (R_CP * np.cos(th), R_CP * np.sin(th))
        fwd = (w_sign * -np.sin(th), w_sign * np.cos(th))
        lift_xml.append(f"""    <plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">
      <link_name>{old}_rotor</link_name>
      <a0>{BLADE['a0']}</a0><cla>{BLADE['cla']}</cla><cda>{BLADE['cda']}</cda><cma>0</cma>
      <alpha_stall>1.4</alpha_stall><cla_stall>-0.025</cla_stall><cda_stall>0</cda_stall><cma_stall>0</cma_stall>
      <area>{BLADE['area']}</area><air_density>1.2041</air_density>
      <cp>{cp[0]:.4f} {cp[1]:.4f} 0</cp>
      <forward>{fwd[0]:.4f} {fwd[1]:.4f} 0</forward>
      <upward>{up}</upward>
    </plugin>""")
    # servo range = ArduPilot MOT_PWM_MIN/MAX (1000-2000), so the top of the throttle range is not clipped
    # Motor lag: rotor speed follows the command like a real motor+ESC, time constant ~30 ms
    # (typical 2207 + 5" prop; replace with a bench measurement). PI on rotor speed, output = torque:
    #   p = I_rotor / tau = 5.31e-6 / 0.03 = 1.77e-4   -> 30 ms response
    #   i = b / tau, b = 2*kQ*w_hover (prop drag slope at hover) -> cancels the drag pole and removes
    #       the steady speed error from prop drag (P alone leaves the rotor 10-20 % slow)
    #   i_max 0.35 N*m >= max prop drag torque (~0.23 N*m). Checked offline: 29-35 ms, <2 % error.
    ctrl_xml.append(f"""      <!-- SERVO{ch+1} = Motor {ch+1}: {old} ({'CCW' if ccw>0 else 'CW'}) -->
      <control channel="{ch}">
        <jointName>{old}_rotor_joint</jointName>
        <useForce>1</useForce>
        <type>VELOCITY</type>
        <multiplier>{mult_sign*W_MAX:.0f}</multiplier>
        <offset>0</offset>
        <servo_min>1000</servo_min><servo_max>2000</servo_max>
        <p_gain>0.000177</p_gain><i_gain>0.00116</i_gain><d_gain>0</d_gain><i_max>0.35</i_max><i_min>-0.35</i_min>
        <cmd_max>0.35</cmd_max><cmd_min>-0.35</cmd_min>
        <controlVelocitySlowdownSim>1</controlVelocitySlowdownSim>
      </control>""")

# ---------------- Hip servos: Waveshare ST3020 ----------------
# 25 kg*cm stall (2.45 N*m) @12V, 0.167 s/60deg (6.28 rad/s). PWM 1000-2000 -> 0..90 deg.
for i, newname in enumerate(["front_left", "front_right", "rear_left", "rear_right"]):
    old = NEW2OLD[newname]
    ctrl_xml.append(f"""      <!-- SERVO{5+i}: {old} hip (ST3020), 1000us = legs down, 2000us = unfolded 90 deg -->
      <control channel="{4+i}">
        <jointName>{old}_hip_joint</jointName>
        <useForce>1</useForce>
        <type>POSITION</type>
        <multiplier>1.5708</multiplier>
        <offset>0</offset>
        <servo_min>1000</servo_min><servo_max>2000</servo_max>
        <p_gain>20</p_gain><i_gain>10</i_gain><d_gain>0.3</d_gain><i_max>2.45</i_max><i_min>-2.45</i_min>
        <cmd_max>2.45</cmd_max><cmd_min>-2.45</cmd_min>
      </control>""")

# ---------------- Wheels: Pololu N20 HPCB 12V 150:1 -> 12T pinion -> 160T ring (13.33:1) ----------------
# motor: 220 rpm no-load, 1.8 kg*cm stall @12V
# wheel: 220/13.33 = 16.5 rpm = 1.728 rad/s  (~0.14 m/s on the 164 mm wheel)
#        1.8*13.33 = 24 kg*cm = 2.35 N*m stall, x0.9 spur-gear efficiency -> 2.12 N*m
# PWM 1000..1500..2000 -> -1.728..0..+1.728 rad/s (positive = forward on all 4).
for i, newname in enumerate(["front_left", "front_right", "rear_left", "rear_right"]):
    old = NEW2OLD[newname]
    ctrl_xml.append(f"""      <!-- SERVO{9+i}: {old} wheel (N20), 1500us = stop -->
      <control channel="{8+i}">
        <jointName>{old}_wheel_joint</jointName>
        <useForce>1</useForce>
        <type>VELOCITY</type>
        <multiplier>3.456</multiplier>
        <offset>-0.5</offset>
        <servo_min>1000</servo_min><servo_max>2000</servo_max>
        <p_gain>0.2</p_gain><i_gain>2</i_gain><d_gain>0</d_gain><i_max>2.12</i_max><i_min>-2.12</i_min>
        <cmd_max>2.12</cmd_max><cmd_min>-2.12</cmd_min>
        <controlVelocitySlowdownSim>1</controlVelocitySlowdownSim>
      </control>""")

PLUGINS_XML = "\n    <!-- ===== propeller thrust: 3 LiftDrag blades per rotor ===== -->\n" + "\n".join(lift_xml) + f"""

    <!-- ===== air drag on the vehicle body (chassis frame: X/Y horizontal, Z up) =====
         Gazebo has no air, so without this a moving drone never slows down by itself.
         The Hydrodynamics system is a generic per-axis drag model; here the "fluid" is air.
         Force on each axis = xU*u + xUabsU*u*|u|, u = velocity relative to the air
         (default_current = wind, world frame; can be changed live on /ocean_current).
         Quadratic (body drag) = -0.5*rho*Cd*A: areas from the CAD (chassis 96/61/209 cm^2
         seen along X/Y/Z) plus ~40 cm^2 side / ~100 cm^2 top for legs, servos, motors;
         Cd 1.0 sides, 1.2 top, rho 1.2.
         Linear X/Y (rotor drag: blade flapping + induced drag, the main horizontal drag of a
         small quad at low speed, not captured by LiftDrag) ~0.3 1/s * 1.66 kg = 0.5 N/(m/s),
         minus ~0.05 already produced by the LiftDrag blades. ESTIMATES: refine from flight data
         (coast-down test: tilt to speed, level, measure the deceleration). -->
    <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">
      <link_name>chassis</link_name>
      <disable_added_mass>true</disable_added_mass>
      <disable_coriolis>true</disable_coriolis>
      <default_current>0 0 0</default_current>
      <xU>-0.45</xU><yV>-0.45</yV><zW>0</zW>
      <xUabsU>-0.0082</xUabsU><yVabsV>-0.0061</yVabsV><zWabsW>-0.0223</zWabsW>
      <kP>0</kP><mQ>0</mQ><nR>0</nR>
    </plugin>

    <!-- ===== joint states: makes Gazebo track joint position/velocity, which the
         ArduPilot plugin's PID controllers read (without it, no joint moves) ===== -->
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>

    <!-- ===== ArduPilot SITL bridge ===== -->
    <plugin name="ArduPilotPlugin" filename="ArduPilotPlugin">
      <fdm_addr>127.0.0.1</fdm_addr>
      <fdm_port_in>9002</fdm_port_in>
      <connectionTimeoutMaxCount>5</connectionTimeoutMaxCount>
      <lock_step>1</lock_step>
      <no_time_sync>1</no_time_sync>
      <have_32_channels>0</have_32_channels>
      <!-- model: forward=-Y, left=+X, up=+Z  ->  ArduPilot body X fwd, Y right, Z down -->
      <modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 -90</modelXYZToAirplaneXForwardZDown>
      <gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>
      <imuName>imu_sensor</imuName>
{RANGE_PLUGIN_XML}
""" + "\n".join(ctrl_xml) + """
    </plugin>"""
