"""Summarise the real-data calibration results written by run_demo.sh (Python 2/3).

result_<name>.txt (written by CameraLaserCalibration::calibrate):
    <time shift [s]>
    <blank>
    4x4 laser-in-camera transform
    <blank>
    <rmse> <good edges> <total edges>
Paper (RA-L 2020, Sec. V-A, VLP-16 + stereo): dt_left = 3.99 ms, dt_right = 3.77 ms.
"""
import glob
import math
import os
import sys

import numpy as np

PAPER_DT_MS = {"left": 3.99, "right": 3.77}


def read(path):
    rows = [l.split() for l in open(path).read().strip().splitlines()]
    rows = [r for r in rows if r]
    dt = float(rows[0][0])
    T = np.array([[float(x) for x in r] for r in rows[1:5]])
    stats = rows[5] if len(rows) > 5 else []
    return dt, T, stats


def main(log_dir):
    files = sorted(glob.glob(os.path.join(log_dir, "result_*.txt")))
    if not files:
        print("[demo] real: no result files")
        return 1
    ok = True
    for f in files:
        name = os.path.basename(f)[len("result_"):-4]
        dt, T, stats = read(f)
        R = T[:3, :3]
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
        t = T[:3, 3]
        # Also express it as camera-in-LiDAR (where the camera sits w.r.t. the VLP-16)
        Tinv = np.linalg.inv(T)
        base = name.split("_")[0]
        ref = PAPER_DT_MS.get(base)
        good = np.isfinite(T).all() and abs(dt) < 0.020 and np.linalg.norm(t) < 1.0
        ok = ok and good
        print("[demo] real %s: time offset %.3f ms (paper %s ms), |t| = %.4f m, rot angle %.2f deg, "
              "rmse/good/total = %s -> %s" % (name, dt * 1000.0, ref, np.linalg.norm(t), ang,
                                              "/".join(stats), "OK" if good else "BAD"))
        print("[demo]   laser-in-camera t = [%.4f %.4f %.4f] m; camera-in-laser t = [%.4f %.4f %.4f] m"
              % (tuple(t) + tuple(Tinv[:3, 3])))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
