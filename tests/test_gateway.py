import numpy as np
import pytest

from agentic_yam.gateway import DROP, START, decode, prepare, retreat, route
from agentic_yam.path import REST


def test_cartesian_guards():
    def check(cmd, pos=START, grasp=None, trial=False, clear=False):
        return decode(cmd.split(), pos, grasp is not None, grasp, trial, clear)

    pinch = np.array([-0.46, 0.074, 0.212])
    for cmd in (
        "move nan 74 215",
        "move -445 74 213",
        "delta 0 0 111",
        "park now",
        "move -400 74 120",
        "open 0",
    ):
        with pytest.raises(ValueError):
            check(cmd)
    assert np.allclose(check("delta 0 0 10", pinch, pinch), pinch + [0, 0, 0.01])
    for cmd in ("delta 0 0 20", "delta 10 0 3", "delta 0 0 -2"):
        with pytest.raises(ValueError):
            check(cmd, pinch, pinch)
    with pytest.raises(ValueError):
        check("delta 14 0 4", pinch, pinch, True)
    with pytest.raises(ValueError):
        check("delta 0 0 -55", np.array([-0.41, 0.074, 0.46]), pinch, True, True)


def test_candidates_and_park():
    nominal = prepare()[-1].q
    stages = [
        [-0.394, 0.070, 0.218],
        [-0.461, 0.07, 0.215],
        [-0.461, 0.07, 0.225],
        [-0.461, 0.07, 0.305],
        [-0.461, 0.07, 0.385],
        [-0.461, 0.07, 0.46],
        [-0.38, 0.05, 0.46],
        [-0.292, 0.029, 0.46],
        DROP,
    ]
    for j, point in enumerate(stages):
        nominal = route(nominal, [point], slow=j < 3)[-1].q
        if j in (1, 5, 8):
            home = route(nominal, retreat(point), rest=True)
            assert np.allclose(home[-1].q, REST)
