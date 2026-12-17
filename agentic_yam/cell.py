"""Read-only observation and FK/IK in the YAM base frame. No motor commands."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np
from i2rt.robots.get_robot import combine_arm_and_gripper_xml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .camera import still
from .diagnostics import ARM, HAND, check_idle
from .transport import MacBus


class Cell:
    def __init__(self):
        self.m = mj.MjModel.from_xml_path(combine_arm_and_gripper_xml(ARM, HAND))
        self.d = mj.MjData(self.m)
        self.limits = self.m.jnt_range[:6].copy()

    def pose(self, q, width=0.0):
        self.d.qpos[:6] = q
        self.d.qpos[6:] = width / 2
        mj.mj_forward(self.m, self.d)
        site = self.d.site("grasp_site")
        return site.xpos.copy(), site.xmat.copy().reshape(3, 3)

    def ik(self, start, p, R):
        def err(q):
            x, A = self.pose(q)
            return np.r_[x - p, Rotation.from_matrix(A @ R.T).as_rotvec() * 0.1]

        lower, upper = self.limits.T
        q = least_squares(
            err, np.clip(start, lower, upper), bounds=(lower, upper), gtol=1.0e-10, max_nfev=200
        ).x
        return q, err(q)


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
