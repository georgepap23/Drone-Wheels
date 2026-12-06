"""Record the drone's true position and orientation from Gazebo during a run.

SITL's own SIM messages do not give true north and east in this setup (their latitude
and longitude stay fixed), so the truth comes from Gazebo's pose topic instead.

The topic is published by the world's scene broadcaster. Gazebo uses an east-north-up
(ENU) frame by default: x is east, y is north, z is up. The frame is checked against the
EKF in the analysis, not assumed here.

The recorder runs `gz topic -e` in the background and parses its text output. It never
stops a run: if Gazebo is not reachable, it records an error and the run continues.
"""

import os
import subprocess
import threading
import time
from pathlib import Path

WORLD = "evo_borne_runway"
MODEL = "evo_borne"
TOPIC = f"/world/{WORLD}/dynamic_pose/info"
GZ_IP = "127.0.0.1"  # keep Gazebo transport on localhost, as the main README says

CSV_FIELDS = ["t_s", "sim_sec", "sim_nsec", "x_east", "y_north", "z_up",
              "qx", "qy", "qz", "qw"]


class TruthRecorder:
    def __init__(self, out_csv):
        self.out_csv = Path(out_csv)
        self.rows = []
        self.error = None
        self._proc = None
        self._thread = None
        self._t0 = None

    def start(self):
        """Start listening to the pose topic. Errors are stored in self.error."""
        env = dict(os.environ, GZ_IP=GZ_IP)
        try:
            self._proc = subprocess.Popen(
                ["gz", "topic", "-e", "-t", TOPIC],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
        except OSError as exc:
            self.error = f"could not start 'gz topic': {exc}"
            return
        self._t0 = time.time()
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def stop(self):
        """Stop listening and write the CSV. Safe to call even if start failed."""
        if self._proc is not None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        if self._thread is not None:
            self._thread.join(timeout=5)
        if self._proc is not None and self._proc.stderr is not None and not self.rows:
            err = self._proc.stderr.read().strip()
            if err:
                self.error = err.splitlines()[-1]
        self._write()
        return len(self.rows)

    def _add(self, pose, stamp):
        self.rows.append({
            "t_s": round(time.time() - self._t0, 4),
            "sim_sec": stamp.get("sec", ""),
            "sim_nsec": stamp.get("nsec", ""),
            "x_east": pose["px"], "y_north": pose["py"], "z_up": pose["pz"],
            "qx": pose["qx"], "qy": pose["qy"], "qz": pose["qz"], "qw": pose["qw"],
        })

    def _read(self):
        """Parse the protobuf text printed by `gz topic -e`.

        Layout (indentation matters):
          header {            (column 0)
            stamp {           (2 spaces)
              sec: N          (4 spaces)
          }
          pose {              (column 0)
            name: "..."       (2 spaces)
            position {        (2 spaces)
              x: ...          (4 spaces)
            }                 (2 spaces)
          }                   (column 0)
        """
        pose = None
        sub = None
        stamp = {}
        in_header = False
        try:
            for raw in self._proc.stdout:
                line = raw.rstrip("\n")
                s = line.strip()
                if line == "header {":
                    in_header = True
                    stamp = {}
                    continue
                if line == "}" and in_header:
                    in_header = False
                    continue
                if in_header:
                    if s.startswith("sec:"):
                        stamp["sec"] = s.split(":", 1)[1].strip()
                    elif s.startswith("nsec:"):
                        stamp["nsec"] = s.split(":", 1)[1].strip()
                    continue
                if line == "pose {":
                    pose, sub = {}, None
                    continue
                if pose is None:
                    continue
                if line == "}":  # end of this pose entry
                    if pose.get("name") == MODEL and "px" in pose and "qw" in pose:
                        self._add(pose, stamp)
                    pose, sub = None, None
                    continue
                if line == "  }":  # end of a position or orientation block
                    sub = None
                    continue
                if line.startswith("  ") and not line.startswith("   ") and s.endswith("{"):
                    sub = s[:-1].strip()  # "position" or "orientation"
                    continue
                if sub is None and s.startswith("name:"):
                    pose["name"] = s.split(":", 1)[1].strip().strip('"')
                elif sub == "position" and ":" in s:
                    key, val = s.split(":", 1)
                    pose["p" + key.strip()] = float(val)
                elif sub == "orientation" and ":" in s:
                    key, val = s.split(":", 1)
                    pose["q" + key.strip()] = float(val)
        except (ValueError, KeyError) as exc:
            self.error = f"could not parse pose message: {exc}"

    def _write(self):
        import csv
        self.out_csv.parent.mkdir(parents=True, exist_ok=True)
        with self.out_csv.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(self.rows)
