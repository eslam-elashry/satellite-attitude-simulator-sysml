// Verification cases.
//
// One case per requirement. A case names the method and, when the method is a
// test, the test function that implements it in
// verification/test_attitude_sim.py. scripts/check_model.py fails if a case
// points at a test function that does not exist, or if a requirement has no
// case at all.

package AttitudeSimulatorVerification {
    import ScalarValues::*;
    import AttitudeSimulatorRequirements::*;
    import AttitudeSimulatorArchitecture::*;

    verification def InertiaAndDynamicsCheck {
        doc /* Load the free-drift module and confirm the inertia tensor it uses is the one the model states, and that a torque-free run conserves angular momentum while the body rates change. */
        subject sim : FreeDriftSimulation;
        attribute caseId : String = "VC-001";
        attribute method : String = "Test";
        attribute test : String = "test_req001_plant_and_dynamics";
        objective {
            verify req001;
        }
    }

    verification def FreeDriftCheck {
        doc /* Run the free-drift script for its full 120 s and confirm the attitude leaves the 90 deg cone. */
        subject sim : FreeDriftSimulation;
        attribute caseId : String = "VC-002";
        attribute method : String = "Test";
        attribute test : String = "test_req002_free_drift_leaves_cone";
        objective {
            verify req002;
        }
    }

    verification def ControlLawCheck {
        doc /* Confirm the gains in the closed-loop scripts are the values the model states, and that the closed loop is stable with them. */
        subject sim : IdealSensorSimulation;
        attribute caseId : String = "VC-003";
        attribute method : String = "Test";
        attribute test : String = "test_req003_gains_and_control_law";
        objective {
            verify req003;
        }
    }

    verification def SaturationCheck {
        doc /* Confirm that no applied torque component exceeds the wheel limit and that the limit is actually reached, that is, that the saturation path is exercised. */
        subject sim : IdealSensorSimulation;
        attribute caseId : String = "VC-004";
        attribute method : String = "Test";
        attribute test : String = "test_req004_torque_saturation";
        objective {
            verify req004;
        }
    }

    verification def SettlingCheck {
        doc /* Confirm every axis is inside the settling band within the deadline and stays there. */
        subject sim : IdealSensorSimulation;
        attribute caseId : String = "VC-005";
        attribute method : String = "Test";
        attribute test : String = "test_req005_settling";
        objective {
            verify req005;
        }
    }

    verification def MeasuredRateCheck {
        doc /* Confirm the controller reacts to the sensor error: with the gyro model in the loop the residual error is orders of magnitude larger than with the ideal sensor. */
        subject sim : NoisyGyroSimulation;
        attribute caseId : String = "VC-006";
        attribute method : String = "Test";
        attribute test : String = "test_req006_measured_rate_in_loop";
        objective {
            verify req006;
        }
    }

    verification def GyroErrorModelCheck {
        doc /* Confirm the bias and noise values in the gyro model are the stated ones, that the noise is zero-mean, and that the settled measured rate sits at the bias. */
        subject sim : NoisyGyroSimulation;
        attribute caseId : String = "VC-007";
        attribute method : String = "Test";
        attribute test : String = "test_req007_gyro_error_model";
        objective {
            verify req007;
        }
    }

    verification def PointingErrorCheck {
        doc /* Confirm the steady-state pointing error with the gyro model is non-zero, bounded by the stated limit, and larger than the ideal-sensor error. */
        subject sim : NoisyGyroSimulation;
        attribute caseId : String = "VC-008";
        attribute method : String = "Test";
        attribute test : String = "test_req008_pointing_error_with_gyro";
        objective {
            verify req008;
        }
    }

    verification def ReproducibilityCheck {
        doc /* Run the gyro-model script twice and compare the attitude histories sample by sample. */
        subject sim : NoisyGyroSimulation;
        attribute caseId : String = "VC-009";
        attribute method : String = "Test";
        attribute test : String = "test_req009_reproducible";
        objective {
            verify req009;
        }
    }

    verification def RunOutputsCheck {
        doc /* Run a script in an empty directory and confirm the figure file appears and the final error is printed. */
        subject sim : IdealSensorSimulation;
        attribute caseId : String = "VC-010";
        attribute method : String = "Test";
        attribute test : String = "test_req010_figure_and_report";
        objective {
            verify req010;
        }
    }

    verification def NoAbsoluteSensorCheck {
        doc /* Search the model and the source for a star tracker, sun sensor or attitude estimator. The requirement is met by their absence, so the method is inspection and there is no test function. */
        subject sim : NoisyGyroSimulation;
        attribute caseId : String = "VC-011";
        attribute method : String = "Inspection";
        attribute test : String = "";
        objective {
            verify req011;
        }
    }
}
