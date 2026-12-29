"""Acceptance thresholds and scenario values used by the verification tests.

These mirror the parameters in model/parameters.sysml. scripts/check_model.py
compares the two, so a threshold cannot be changed in the tests without being
changed in the model.
"""

# Rigid body, kg.m^2
INERTIA = (0.08, 0.10, 0.12)

# Initial state, rad and rad/s
INITIAL_ATTITUDE = (0.15, -0.10, 0.05)
INITIAL_RATE = (0.02, -0.01, 0.03)

# Controller gains, N.m/rad and N.m.s/rad
KP = (0.20, 0.25, 0.30)
KD = (0.12, 0.14, 0.16)

# Actuator, N.m
TORQUE_LIMIT = 0.02

# Integration
STEP_SIZE = 0.05
DRIFT_DURATION = 120.0
CONTROL_DURATION = 20.0
CONTROL_STEPS = 400
DRIFT_STEPS = 2400

# Gyro error model, rad/s
GYRO_BIAS = (0.010, -0.008, 0.012)
GYRO_NOISE_STD = 0.002
RANDOM_SEED = 42

# Acceptance thresholds
SETTLING_BAND = 0.5          # deg
SETTLING_DEADLINE = 5.0      # s
OVERSHOOT_LIMIT = 2.0        # deg, from OVERSHOOT_FROM onwards
OVERSHOOT_FROM = 2.0         # s
FINAL_ERROR_LIMIT = 0.01     # deg at the end of the 20 s run
DRIFT_THRESHOLD = 90.0       # deg, how far the free drift must walk away
MAX_POINTING_ERROR = 2.0     # deg, with the gyro model
MIN_POINTING_ERROR = 0.05    # deg, with the gyro model: it must be non-zero
