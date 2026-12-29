# Satellite attitude simulator: SysML v2 model

A model-based systems engineering (MBSE) description of
[satellite-attitude-simulator](https://github.com/eslam-elashry/satellite-attitude-simulator),
written in the **SysML v2 textual notation**.

The model states what the simulator is supposed to do, how it is put together,
what its interfaces are, and how each requirement is verified. The verification
cases are not paperwork: every test named in the model runs the real Python
code and checks the histories it produces. A second script compares the numbers
in the model with the numbers in the code, so the model cannot drift away from
the implementation without the check failing.

It exists because the simulator was written as a script, and a script explains
what it does only to someone who reads it. The model explains it to a systems
engineer: requirements traced to architecture, architecture traced to
verification, and a matrix that shows the tracing.

![Architecture of the closed loop](docs/architecture.png)


## What is in the model

| File | Contents |
| --- | --- |
| `model/parameters.sysml` | Every number the simulation uses: inertia, initial state, gains, torque limit, step size, gyro error, acceptance thresholds |
| `model/architecture.sysml` | Functional decomposition (one integration step), logical parts with ports and connections, three configurations (the three scripts), and the mapping to Python |
| `model/requirements.sysml` | 11 requirements with ids, text, rationale and verification method |
| `model/verification.sysml` | 11 verification cases, each naming the test that implements it |
| `model/attitude_simulator.sysml` | Root package that imports the four above |
| `docs/verification-matrix.md` | Generated traceability matrix: requirement, satisfier, case, method, test |
| `verification/test_attitude_sim.py` | The tests, executed against the simulator code |
| `scripts/check_model.py` | Model checker: model against itself, against the code, and against the acceptance thresholds |

## How the model relates to the code

The repository under verification is three scripts that build on each other.
They are not three systems, so the model describes **one architecture** and three
**configurations** of it:

| Configuration | Script | What it adds |
| --- | --- | --- |
| `FreeDriftSimulation` | `step1_free_drift.py` | Plant and recorder only, zero torque |
| `IdealSensorSimulation` | `step2_pd_control.py` | Adds controller and actuator; the controller is given the true rate |
| `NoisyGyroSimulation` | `step3_gyro_noise.py` | Replaces the ideal sensor with the gyro error model |

Every part and action carries an `implementation` attribute naming the file and
the symbols that implement it, for example:

```sysml
part def ReactionWheelActuator {
    attribute torqueLimit : Real = 0.02;
    port torqueIn : TorquePort;
    port torqueOut : TorquePort;
    attribute implementation : String = "step2_pd_control.py:tau_max,np.clip";
    satisfy req004;
}
```

`scripts/check_model.py` resolves each of those references and fails if the
symbol is no longer in the file.

One thing the model makes visible that is easy to miss when reading the code:
the attitude goes into the controller **unmeasured**. `tau = -Kp @ theta - Kd @
omega_meas` uses the true attitude and the measured rate, so only the rate
carries a sensor error.

That explains the residual pointing error exactly. The loop stops where the
derivative term cancels the proportional term, `Kp*theta = -Kd*omega_meas`, and
`omega_meas` has settled at the bias, so the attitude settles at

```
theta = -(Kd / Kp) * bias
```

Per axis with the values in the model: roll `0.12/0.20 * 0.010 rad = 0.34 deg`,
pitch `0.14/0.25 * 0.008 rad = 0.26 deg`, yaw `0.16/0.30 * 0.012 rad = 0.37 deg`.
The third script reports 0.34, 0.28 and 0.38 deg. `VC-008` checks that
agreement, so the pointing error in the simulation is tied to the gain ratio
rather than just recorded as a number.

## Reading the model

The core of `model/architecture.sysml` is the composition of the full loop:

```sysml
part def NoisyGyroSimulation {
    part scenario : SimulationScenario;
    part plant : RigidBodyPlant;
    part gyro : GyroModel;
    part controller : PDController;
    part actuator : ReactionWheelActuator;
    part recorder : Recorder;
    connection rateToController connect gyro.rateOut to controller.rateIn;
    connection attitudeToController connect plant.attitudeOut to controller.attitudeIn;
    connection commandToActuator connect controller.torqueOut to actuator.torqueIn;
    connection appliedToPlant connect actuator.torqueOut to plant.torqueIn;
    connection stateToRecorder connect plant.stateOut to recorder.stateIn;
}
```

The functions of a single integration step are a separate layer:

```sysml
action def RunSimulationStep {
    action sense : SenseBodyRate;
    action control : ComputeControlTorque;
    action limit : LimitTorque;
    action propagate : PropagateAttitude;
    action record : RecordState;
    flow from sense.measuredRate to control.measuredRate;
    flow from control.commandedTorque to limit.commanded;
    ...
}
```

The functional layer of one step, with the data that flows between the
actions:

![One integration step](docs/functional-flow.png)

Read the files in this order: `parameters.sysml`, `architecture.sysml`,
`requirements.sysml`, `verification.sysml`. The two diagrams are generated from
`docs/architecture.dot` and `docs/functional-flow.dot` with
`dot -Tpng -Gdpi=150 <file>.dot -o <file>.png`.

## Verification

11 requirements, 11 verification cases, 10 executable tests, one inspection.

| Id | Requirement, shortened | Case | How |
| --- | --- | --- | --- |
| REQ-001 | Euler's equation with the stated inertia | VC-001 | Test: inertia values, angular momentum conserved, rates change |
| REQ-002 | Free drift leaves a 90 deg cone | VC-002 | Test: attitude reaches 209 deg |
| REQ-003 | PD law with the stated gains | VC-003 | Test: gains in both scripts, loop stable |
| REQ-004 | Torque clipped at 0.02 N.m | VC-004 | Test: never above the limit, limit actually reached |
| REQ-005 | Settles within 5 s, ends below 0.01 deg | VC-005 | Test: first entry at 1.5 s, final error 4e-6 deg |
| REQ-006 | Loop closes on the measured rate | VC-006 | Test: gyro run ends 1e5 times further from zero |
| REQ-007 | Bias plus zero-mean noise | VC-007 | Test: values, and the settled measured mean equals the bias |
| REQ-008 | Residual pointing error under 2 deg | VC-008 | Test: 0.28 to 0.38 deg per axis, and equal to (Kd/Kp) x bias |
| REQ-009 | Same seed, same run | VC-009 | Test: two runs compared sample by sample |
| REQ-010 | Figure written, error printed | VC-010 | Test: file exists, output contains the error |
| REQ-011 | No absolute attitude sensor | VC-011 | Inspection: nothing named star tracker, sun sensor or estimator |

The full matrix is in [`docs/verification-matrix.md`](docs/verification-matrix.md).

Run the tests:

```bash
pip install numpy matplotlib
python -m unittest discover -s verification -v
```

The tests expect the simulator next to this repository:

```
workspace/
    satellite-attitude-simulator/          # the code under verification
    satellite-attitude-simulator-sysml/    # this repository
```

Set `SIMULATOR_PATH` if it lives somewhere else.

## Checking the model

```bash
python scripts/check_model.py
```

It enforces seven things and exits non-zero if any fails:

1. every parameter in the model equals the value in the Python source
2. every acceptance threshold equals the constant in `verification/acceptance.py`
3. every `implementation` reference names a file and symbols that exist
4. every requirement has a unique id, a text, a satisfier and a verification case
5. every verification case names a test function that exists
6. every connection joins two declared ports of the same type
7. nothing named star tracker, sun sensor or estimator exists in the model or the code

It also regenerates `docs/verification-matrix.md`.

The checker is a reader for the subset of the SysML v2 textual notation used
here. It is not a conforming SysML tool, and it does not replace one: it checks
consistency, not syntax. `docs/validation.md` records what was checked with
which tool.

## Limitations of the model

- It describes a **simulation**, not a flight ADCS. Nothing here claims flight
  heritage, and the requirements are about the behaviour of the scripts.
- The three configurations are written out explicitly instead of using SysML
  variations. Three explicit compositions are easier to read and to check than
  redefinitions, at the cost of some repetition.
- Units are in comments (`kg.m^2`, `N.m`, `rad/s`) rather than in the model, so
  the model stays readable without the quantities-and-units library loaded. A
  follow-up would type the attributes with `SI` and `Quantities`.
- There are no analysis cases: the model does not re-derive the settling time or
  the pointing error, it points at the tests that measure them.
- The code is written as scripts, so the "parts" are regions of a script, not
  classes. The model is a description of the design, not a map of the code's
  structure.

## License

MIT, see `LICENSE`.
