"""Score synthetic IMU poses with one origin alignment. Read stamp x y z qx qy qz qw."""

import argparse
import json
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("truth")
parser.add_argument("poses")
args = parser.parse_args()
truth = np.load(args.truth)
measurements = np.loadtxt(args.poses, ndmin=2)
if measurements.shape[1] != 8 or not np.isfinite(measurements).all():
    raise ValueError("Expected eight finite columns")
t = measurements[:, 0] - 1000
if not np.all(np.diff(t) > 0):
    raise ValueError("Stale pose")
take = (t >= 2) & (t < 19.5)
t = t[take]
if len(t) < 2 or t[0] > 2.11 or t[-1] < 19.39 or np.diff(t).max() > 0.101:
    raise ValueError("Incomplete trajectory")
p = measurements[take, 1:4]
q = Rotation.from_quat(measurements[take, 4:])
r0 = Slerp(truth["times"], Rotation.from_quat(truth["q"]))(t)
p0 = np.column_stack([np.interp(t, truth["times"], v) for v in truth["xyz"].T])
align = r0[0] * q[0].inv()
err = np.linalg.norm(align.apply(p - p[0]) - p0, axis=1)
angles = np.rad2deg(((align * q).inv() * r0).magnitude())
print(
    json.dumps(
        dict(
            count=len(t),
            first=t[0],
            last=t[-1],
            max_gap_s=np.max(np.diff(t)),
            rmse_mm=1000 * np.sqrt(np.mean(err**2)),
            max_mm=1000 * err.max(),
            end_mm=1000 * err[-1],
            max_deg=angles.max(),
            end_deg=angles[-1],
        ),
        indent=2,
    )
)
