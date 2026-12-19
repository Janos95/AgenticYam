"""Read-only observation and FK/IK in the YAM base frame. No motor commands."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np
from i2rt.robots.get_robot import combine_arm_and_gripper_xml
from i2rt.robots.utils import _load_arm_config
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .camera import still
from .diagnostics import ARM, HAND, check_idle
from .transport import MacBus

HW = _load_arm_config(ARM)
GMAX = np.array([1.0, 10.0, 9.0, 3.0, 2.0, 1.0])
TMAX = np.array([4.0, 13.0, 12.0, 4.0, 3.5, 2.5])


# The base is mounted 180° from the model's J1 zero, so folded J1 reads near −4°.
# Shifting the model reference keeps the work area in the same base frame. The bus
# and joint limits always use raw encoder coordinates, including at startup.
BASE_OFFSET = -np.pi


class Cell:
    def __init__(self):
        self.m = mj.MjModel.from_xml_path(combine_arm_and_gripper_xml(ARM, HAND))
        self.m.qpos0[0] += BASE_OFFSET
        self.d = mj.MjData(self.m)
        self.limits = self.m.jnt_range[:6].copy()

    def pose(self, q, width=0.0):
        self.d.qpos[:6] = q
        self.d.qpos[6:] = width / 2
        mj.mj_forward(self.m, self.d)
        site = self.d.site("grasp_site")
        return site.xpos.copy(), site.xmat.copy().reshape(3, 3)

    def gravity(self):
        """Gravity compensation in Nm for the last pose, using the live controller gains."""
        return self.d.qfrc_bias[:6] * HW.gravity_comp_factor

    def ik(self, start, p, R):
        def err(q):
            x, A = self.pose(q)
            return np.r_[x - p, Rotation.from_matrix(A @ R.T).as_rotvec() * 0.1]

        lower, upper = self.limits.T
        q = least_squares(
            err, np.clip(start, lower, upper), bounds=(lower, upper), gtol=1.0e-10, max_nfev=200
        ).x
        if np.linalg.norm(err(q)) <= 0.00015:
            return q

        # Diagnostic only. This second solution must never become a motion target.
        message = f"IK failed at {np.round(np.asarray(p) * 1000, 1).tolist()} mm"
        estimate = least_squares(err, q, max_nfev=50).x
        if np.linalg.norm(err(estimate)) <= 0.00015:
            for i, (angle, (lo, hi)) in enumerate(zip(estimate, self.limits), 1):
                if not lo <= angle <= hi:
                    limit = lo if angle < lo else hi
                    message += f", J{i} estimated {np.degrees(angle):.2f}° vs limit {np.degrees(limit):.2f}°"
        raise ValueError(message)


def observe():
    with MacBus() as bus:
        s = check_idle(bus, quiet=True)
    q = np.array([s[i].position for i in range(1, 7)])
    p, R = Cell().pose(q)
    root = Path("captures")
    still(root / "observer.jpg")
    data = dict(q=q.tolist(), gripper_motor=s[7].position, tip_m=p.tolist(), tip_R=R.tolist())
    (root / "observer.json").write_text(json.dumps(data, indent=2))
    print(data)


if __name__ == "__main__":
    observe()
