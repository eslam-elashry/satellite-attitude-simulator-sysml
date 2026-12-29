// Numerical parameters of the attitude simulation.
//
// Every value below is copied from the Python source of
// github.com/eslam-elashry/satellite-attitude-simulator and is re-checked
// against that source by scripts/check_model.py. If the code changes and the
// model does not, the check fails.

package AttitudeSimulatorParameters {
    import ScalarValues::*;

    // --- Rigid body: diagonal inertia tensor, kg.m^2
    attribute inertiaRoll : Real = 0.08;
    attribute inertiaPitch : Real = 0.10;
    attribute inertiaYaw : Real = 0.12;

    // --- Initial state of the scenario, rad and rad/s
    attribute attitude0Roll : Real = 0.15;
    attribute attitude0Pitch : Real = -0.10;
    attribute attitude0Yaw : Real = 0.05;
    attribute rate0Roll : Real = 0.02;
    attribute rate0Pitch : Real = -0.01;
    attribute rate0Yaw : Real = 0.03;

    // --- Controller gains, N.m/rad and N.m.s/rad
    attribute kpRoll : Real = 0.20;
    attribute kpPitch : Real = 0.25;
    attribute kpYaw : Real = 0.30;
    attribute kdRoll : Real = 0.12;
    attribute kdPitch : Real = 0.14;
    attribute kdYaw : Real = 0.16;

    // --- Reaction wheel torque limit per axis, N.m
    attribute torqueLimit : Real = 0.02;

    // --- Integration
    attribute stepSize : Real = 0.05;
    attribute driftDuration : Real = 120.0;
    attribute controlDuration : Real = 20.0;
    attribute controlSteps : Integer = 400;
    attribute driftSteps : Integer = 2400;

    // --- Gyro error model, rad/s
    attribute gyroBiasRoll : Real = 0.010;
    attribute gyroBiasPitch : Real = -0.008;
    attribute gyroBiasYaw : Real = 0.012;
    attribute gyroNoiseStd : Real = 0.002;
    attribute randomSeed : Integer = 42;

    // --- Acceptance thresholds used by the verification cases, deg and s
    attribute settlingBand : Real = 0.5;
    attribute settlingDeadline : Real = 5.0;
    attribute overshootLimit : Real = 2.0;
    attribute overshootFrom : Real = 2.0;
    attribute finalErrorLimit : Real = 0.01;
    attribute driftThreshold : Real = 90.0;
    attribute minPointingError : Real = 0.05;
    attribute maxPointingError : Real = 2.0;
}
