"""Check that the Python, C++, MATLAB and Simulink implementations agree.

Every implementation runs the same closed loops around 1 / (s^2 + 10 s + 16)
with a reference step at 2 s:

    standard      second-order ADRC tuned with Tsettle and kob
    cascaded      second-order ADRC with two observers
    constrained   tracking differentiator, input delay and active saturation
    first_order   first-order ADRC

The C++ runner is built by CMake (target adrc_cross_language). Set
ADRC_CPP_COMPARISON_EXE to use a runner from another folder; the C++ test then
fails instead of being skipped if the runner is missing. The MATLAB and Simulink
tests run when `matlab` is on the PATH.
"""
import os
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from scipy.linalg import expm

from adrc import ADRC

ROOT = Path(__file__).resolve().parents[2]
LOOPS = ["standard", "cascaded", "constrained", "first_order"]
COLUMNS = [f"y_{name}" for name in LOOPS] + [f"fest_{name}" for name in LOOPS]
DT = 0.001
STEPS = 4001


@pytest.fixture(scope="module")
def python_data():
    discrete = expm(np.array([[0.0, 1.0, 0.0], [-16.0, -10.0, 1.0], [0.0, 0.0, 0.0]]) * DT)
    Ad, Bd = discrete[:2, :2], discrete[:2, 2]

    standard, cascaded, constrained, first_order = ADRC(2), ADRC(2), ADRC(2), ADRC(1)
    standard.initialize(Tsettle=0.5, kob=10, b0=1, dt=DT)
    cascaded.initialize(omega_c=12, omega_o=[120, 240], b0=1, dt=DT,
                        numObservers=2, estimateLayers=[2, 2])
    constrained.initialize(omega_c=8, omega_o=80, b0=1, dt=DT, uMin=-5, uMax=18,
                           inputDelay=0.005, TD_method="euler", TD_params=[0.99])
    first_order.initialize(omega_c=4, omega_o=40, b0=0.125, dt=DT)
    controllers = [standard, cascaded, constrained, first_order]

    states = [np.zeros(2) for _ in controllers]
    controls = np.zeros((STEPS, len(controllers)))
    rows = []
    for k in range(STEPS):
        reference = float(k >= 2000)
        outputs = [state[0] for state in states]
        controls[k] = [c.step(reference, y) for c, y in zip(controllers, outputs)]
        rows.append([k * DT, *outputs, *(c.get_estimated_disturbance() for c in controllers)])
        states = [Ad @ state + Bd * u for state, u in zip(states, controls[k])]

    # The scenario is only useful if the limit is really reached.
    assert controls[:, 2].max() == 18
    return np.asarray(rows)


@pytest.fixture(scope="module")
def matlab_output(tmp_path_factory):
    matlab = shutil.which("matlab")
    if matlab is None:
        pytest.skip("MATLAB is not available")
    folder = tmp_path_factory.mktemp("matlab")

    def quote(path):
        return "'" + path.as_posix().replace("'", "''") + "'"

    tests = ROOT / "matlab" / "tests"
    subprocess.run([matlab, "-batch",
                    f"addpath({quote(tests)}); cross_language_reference({quote(folder)})"],
                   check=True)
    return folder


def _find_cpp_runner():
    configured = os.environ.get("ADRC_CPP_COMPARISON_EXE")
    if configured:
        return Path(configured).resolve()
    build = ROOT / "cpp" / "adrc" / "build"
    candidates = [build / "Release" / "adrc_cross_language.exe",
                  build / "adrc_cross_language.exe",
                  build / "adrc_cross_language"]
    return next((path for path in candidates if path.exists()), None)


def _assert_matches(actual, expected):
    assert actual.shape == expected.shape, "Runner is out of date; rebuild it"
    np.testing.assert_allclose(actual[:, 0], expected[:, 0], atol=1e-12, err_msg="time")
    for index, name in enumerate(COLUMNS, start=1):
        np.testing.assert_allclose(actual[:, index], expected[:, index],
                                   rtol=2e-7, atol=2e-9, err_msg=name)


def test_cpp_matches_python(python_data, tmp_path):
    runner = _find_cpp_runner()
    if runner is None:
        pytest.skip("Build the CMake target adrc_cross_language to run this comparison")
    output = tmp_path / "cpp.csv"
    subprocess.run([str(runner), str(output)], check=True)
    _assert_matches(np.loadtxt(output, delimiter=",", skiprows=1), python_data)


def test_matlab_matches_python(python_data, matlab_output):
    _assert_matches(np.loadtxt(matlab_output / "matlab.csv", delimiter=","), python_data)


def test_simulink_matches_python(python_data, matlab_output):
    path = matlab_output / "simulink.csv"
    if not path.exists():
        pytest.skip("Simulink is not available")
    # The model is continuous, so it only agrees up to the sampling error.
    np.testing.assert_allclose(np.loadtxt(path, delimiter=","), python_data[:, :3],
                               rtol=0.05, atol=0.005)
