"""Verification tests for the SysML model in ../model.

Each test implements one verification case from model/verification.sysml. The
tests do not re-implement the physics: they execute the scripts of
github.com/eslam-elashry/satellite-attitude-simulator and check the histories
those scripts leave behind, so a requirement is verified against the code that
actually runs.

The simulator is expected next to this repository:

    workspace/
        satellite-attitude-simulator/          <- the code under verification
        satellite-attitude-simulator-sysml/    <- this repository

Point SIMULATOR_PATH at it if it lives somewhere else.

Run:
    python -m unittest discover -s verification -v
"""

import importlib.util
import itertools
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path

import numpy as np

os.environ.setdefault("MPLBACKEND", "Agg")   # no display needed for plt.show()

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import acceptance as acc                   # noqa: E402

SIM_DIR = Path(
    os.environ.get("SIMULATOR_PATH", HERE.parent.parent / "satellite-attitude-simulator")
).resolve()

_ids = itertools.count()
_cache = {}


def run_script(name):
    """Execute one simulator script in a scratch directory and return the module.

    The scripts are written to run top to bottom, so importing one is running
    it: the module globals afterwards hold the histories it recorded.
    """
    path = SIM_DIR / (name + ".py")
    if not path.exists():
        raise unittest.SkipTest(
            "simulator not found at %s; set SIMULATOR_PATH" % SIM_DIR
        )
    spec = importlib.util.spec_from_file_location("sim_%s_%d" % (name, next(_ids)), path)
    module = importlib.util.module_from_spec(spec)
    workdir = tempfile.mkdtemp(prefix="simrun_")
    here = os.getcwd()
    os.chdir(workdir)
    try:
        spec.loader.exec_module(module)
    finally:
        os.chdir(here)
    module.workdir = workdir
    return module


def sim(name):
    """Cached run: the scripts are deterministic, so one run per script is enough."""
    if name not in _cache:
        _cache[name] = run_script(name)
    return _cache[name]


def attitude_deg(module):
    """Attitude history in degrees, absolute value, shape (samples, 3)."""
    return np.degrees(np.abs(np.array(module.hist_theta)))


class REQ001PlantAndDynamics(unittest.TestCase):
    """VC-001: the plant is the stated rigid body and its dynamics are Euler's."""

    def test_req001_plant_and_dynamics(self):
        module = sim("step1_free_drift")

        # The inertia tensor the code integrates is the one the model states.
        np.testing.assert_allclose(np.diag(module.I), acc.INERTIA, rtol=1e-12)

        omega = np.array(module.hist_omega)

        # With no torque the angular momentum I*omega must be conserved, which is
        # only true if the cross-product term omega x (I*omega) is in the equation.
        momentum = np.array([module.I @ w for w in omega])
        norm = np.linalg.norm(momentum, axis=1)
        drift = abs(norm[-1] - norm[0]) / norm[0]
        self.assertLess(drift, 5e-3, "angular momentum drifted %.4f%%" % (100 * drift))

        # A torque-free rigid body still changes its body rates. If the rates were
        # constant the coupling term would be missing.
        self.assertGreater(np.max(np.abs(omega[-1] - omega[0])), 5e-3)


class REQ002FreeDrift(unittest.TestCase):
    """VC-002: uncontrolled, the attitude walks out of a 90 deg cone."""

    def test_req002_free_drift_leaves_cone(self):
        module = sim("step1_free_drift")
        attitude = np.degrees(np.abs(np.array(module.hist_theta)))
        self.assertGreater(attitude.max(), acc.DRIFT_THRESHOLD)
        # The run has to last the full drift duration to be the documented case.
        self.assertAlmostEqual(module.t[-1] + acc.STEP_SIZE, acc.DRIFT_DURATION, places=6)


class REQ003ControlLaw(unittest.TestCase):
    """VC-003: the PD gains in the loop are the stated ones."""

    def test_req003_gains_and_control_law(self):
        ideal = sim("step2_pd_control")
        noisy = sim("step3_gyro_noise")

        np.testing.assert_allclose(np.diag(ideal.Kp), acc.KP, rtol=1e-12)
        np.testing.assert_allclose(np.diag(ideal.Kd), acc.KD, rtol=1e-12)

        # The gyro-model script must use the same controller, otherwise the
        # comparison between the two runs would not isolate the sensor.
        np.testing.assert_allclose(np.diag(noisy.Kp), acc.KP, rtol=1e-12)
        np.testing.assert_allclose(np.diag(noisy.Kd), acc.KD, rtol=1e-12)

        # A stable loop with these gains: the error must shrink, not grow.
        error = attitude_deg(ideal)
        self.assertLess(error[-1].max(), error[0].max())


class REQ004TorqueSaturation(unittest.TestCase):
    """VC-004: the commanded torque is clipped at the wheel limit."""

    def test_req004_torque_saturation(self):
        module = sim("step2_pd_control")
        torque = np.array(module.hist_tau)

        self.assertLessEqual(np.abs(torque).max(), acc.TORQUE_LIMIT + 1e-12)

        # The limit has to be reached, otherwise the saturation path is untested.
        at_limit = np.isclose(np.abs(torque), acc.TORQUE_LIMIT, atol=1e-12)
        self.assertGreater(int(at_limit.sum()), 0, "torque never reached the limit")


class REQ005Settling(unittest.TestCase):
    """VC-005: with an ideal sensor the loop settles and stays settled."""

    def test_req005_settling(self):
        module = sim("step2_pd_control")
        error = attitude_deg(module)
        time = module.t

        inside = np.all(error < acc.SETTLING_BAND, axis=1)
        self.assertTrue(inside.any(), "attitude never entered the settling band")
        first_entry = time[np.argmax(inside)]
        self.assertLessEqual(first_entry, acc.SETTLING_DEADLINE)

        late = time >= acc.OVERSHOOT_FROM
        self.assertLessEqual(error[late].max(), acc.OVERSHOOT_LIMIT)

        self.assertLessEqual(error[-1].max(), acc.FINAL_ERROR_LIMIT)


class REQ006MeasuredRateInLoop(unittest.TestCase):
    """VC-006: the loop closes on the measured rate, not the true rate."""

    def test_req006_measured_rate_in_loop(self):
        ideal = attitude_deg(sim("step2_pd_control"))[-1].max()
        noisy = attitude_deg(sim("step3_gyro_noise"))[-1].max()

        # If the controller used the true rate, the gyro error could not reach
        # the attitude at all and the two runs would end in the same place.
        self.assertGreater(noisy / ideal, 100.0)


class REQ007GyroErrorModel(unittest.TestCase):
    """VC-007: the gyro model is a constant bias plus zero-mean noise."""

    def test_req007_gyro_error_model(self):
        module = sim("step3_gyro_noise")

        np.testing.assert_allclose(module.gyro_bias, acc.GYRO_BIAS, rtol=1e-12)
        self.assertAlmostEqual(module.gyro_noise_std, acc.GYRO_NOISE_STD, places=12)

        measured = np.array(module.hist_meas)
        tail = measured[int(0.75 * len(measured)):]

        # Once the loop has settled the true rate is ~0, so the mean measured
        # rate is the bias and the spread about it is the noise.
        np.testing.assert_allclose(tail.mean(axis=0), acc.GYRO_BIAS, atol=1e-3)
        np.testing.assert_allclose(tail.std(axis=0), acc.GYRO_NOISE_STD, rtol=0.25)


class REQ008PointingError(unittest.TestCase):
    """VC-008: the gyro leaves a residual pointing error."""

    def test_req008_pointing_error_with_gyro(self):
        error = attitude_deg(sim("step3_gyro_noise"))[-1]

        self.assertTrue(np.all(error > acc.MIN_POINTING_ERROR), error)
        self.assertTrue(np.all(error < acc.MAX_POINTING_ERROR), error)

        # The residual is not an arbitrary number. The loop stops where the
        # derivative term cancels the proportional one, Kp*theta = -Kd*bias, so
        # each axis settles at theta = -(Kd/Kp)*bias. The simulation has to
        # agree with that closed form.
        expected = np.degrees(
            np.array(acc.KD) / np.array(acc.KP) * np.array(acc.GYRO_BIAS)
        )
        np.testing.assert_allclose(error, np.abs(expected), rtol=0.1)


class REQ009Reproducibility(unittest.TestCase):
    """VC-009: the same seed gives the same run."""

    def test_req009_reproducible(self):
        first = np.array(run_script("step3_gyro_noise").hist_theta)
        second = np.array(run_script("step3_gyro_noise").hist_theta)
        np.testing.assert_array_equal(first, second)


class REQ010RunOutputs(unittest.TestCase):
    """VC-010: a run writes its figure and prints the final error."""

    def test_req010_figure_and_report(self):
        buffer = StringIO()
        with redirect_stdout(buffer):
            module = run_script("step2_pd_control")

        figure = Path(module.workdir) / "pd_control.png"
        self.assertTrue(figure.exists(), "no figure written")
        self.assertGreater(figure.stat().st_size, 1000)
        self.assertIn("final attitude error", buffer.getvalue())


if __name__ == "__main__":
    unittest.main()
