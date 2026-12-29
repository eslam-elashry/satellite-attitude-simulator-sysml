// Requirements on the attitude simulation.
//
// Each requirement is defined once (requirement def) and then used once
// (requirement usage) so that architecture and verification can point at it.
// The wording is limited to what the code actually does; requirements the code
// does not meet are not written here, they are listed as limitations in the
// README.

package AttitudeSimulatorRequirements {
    import ScalarValues::*;

    requirement def AttitudePropagation {
        doc /* The simulation shall propagate rigid-body attitude dynamics by integrating Euler's rotational equation I*domega/dt = tau - omega x (I*omega), with a diagonal inertia tensor of 0.08, 0.10 and 0.12 kg.m^2. */
        attribute reqId : String = "REQ-001";
        attribute rationale : String = "The cross-product term couples the three axes. Without it the motion would be three independent linear systems and the tumbling that the controller has to arrest would not appear.";
        attribute verificationMethod : String = "Test";
    }

    requirement def FreeDrift {
        doc /* With zero control torque, the simulation shall run for 120 s from the initial state and record the attitude, and the attitude shall leave a 90 deg cone about its initial value during the run. */
        attribute reqId : String = "REQ-002";
        attribute rationale : String = "This is the problem statement of the whole exercise: an uncontrolled satellite does not stay pointed.";
        attribute verificationMethod : String = "Test";
    }

    requirement def ControlLaw {
        doc /* The controller shall command torque tau = -Kp*theta - Kd*omegaMeas, with Kp = diag(0.20, 0.25, 0.30) N.m/rad and Kd = diag(0.12, 0.14, 0.16) N.m.s/rad. */
        attribute reqId : String = "REQ-003";
        attribute rationale : String = "The proportional term drives the attitude error to zero and the derivative term damps the approach.";
        attribute verificationMethod : String = "Test";
    }

    requirement def TorqueSaturation {
        doc /* The commanded torque shall be limited to plus or minus 0.02 N.m on each axis before it is applied to the body. */
        attribute reqId : String = "REQ-004";
        attribute rationale : String = "A reaction wheel produces bounded torque, so an unlimited controller would demand torque the spacecraft cannot deliver.";
        attribute verificationMethod : String = "Test";
    }

    requirement def Settling {
        doc /* With an ideal rate measurement, the closed loop shall bring every axis within 0.5 deg of zero within 5 s of the start of the run, shall stay inside 2 deg from 2 s onwards, and shall end the 20 s run below 0.01 deg. The measured behaviour is a first entry into the band at 1.5 s, an overshoot to about 1.5 deg, and a final error of about 0.000004 deg. */
        attribute reqId : String = "REQ-005";
        attribute rationale : String = "Settling time and residual error are the two numbers that say whether a controller is usable.";
        attribute verificationMethod : String = "Test";
    }

    requirement def MeasuredRateInLoop {
        doc /* The controller shall close the loop on the measured body rate rather than the true body rate, so that any gyro error appears directly in the pointing error. */
        attribute reqId : String = "REQ-006";
        attribute rationale : String = "This is what separates a textbook controller from one that has to live with a real sensor.";
        attribute verificationMethod : String = "Test";
    }

    requirement def GyroErrorModel {
        doc /* The gyro model shall add a constant bias of 0.010, -0.008 and 0.012 rad/s and zero-mean Gaussian noise with a standard deviation of 0.002 rad/s to the true body rate. */
        attribute reqId : String = "REQ-007";
        attribute rationale : String = "A bias and a noise term are the two error sources that a real rate gyro always has, and both are cheap to model.";
        attribute verificationMethod : String = "Test";
    }

    requirement def PointingErrorWithGyro {
        doc /* With the gyro error model active, the steady-state pointing error on each axis shall be non-zero, no greater than 2 deg, and larger than the error reached with an ideal rate measurement. */
        attribute reqId : String = "REQ-008";
        attribute rationale : String = "The point of the third step is to show a residual error that only a second, absolute sensor can remove. The error is predictable: the loop settles where the derivative term cancels the proportional term, so each axis ends at theta = -(Kd/Kp)*bias, which is 0.34, 0.26 and 0.37 deg for the gains and biases in the model.";
        attribute verificationMethod : String = "Test";
    }

    requirement def Reproducibility {
        doc /* Two runs with the gyro error model and the same random seed shall produce identical attitude histories. */
        attribute reqId : String = "REQ-009";
        attribute rationale : String = "A result that cannot be reproduced cannot be checked, and the figures in the README would drift from run to run.";
        attribute verificationMethod : String = "Test";
    }

    requirement def RunOutputs {
        doc /* Each run shall write one figure of the attitude history next to the script and print the final attitude error to standard output. */
        attribute reqId : String = "REQ-010";
        attribute rationale : String = "The figures are the evidence that the behaviour described in the README actually happens.";
        attribute verificationMethod : String = "Test";
    }

    requirement def NoAbsoluteSensor {
        doc /* The simulation shall not model an absolute attitude sensor such as a star tracker or a sun sensor, and the resulting gyro-only pointing error shall be reported as the limitation that motivates a second sensor. */
        attribute reqId : String = "REQ-011";
        attribute rationale : String = "Naming the missing sensor keeps the scope honest: this is the control side of the problem, not the determination side.";
        attribute verificationMethod : String = "Inspection";
    }

    requirement req001 : AttitudePropagation;
    requirement req002 : FreeDrift;
    requirement req003 : ControlLaw;
    requirement req004 : TorqueSaturation;
    requirement req005 : Settling;
    requirement req006 : MeasuredRateInLoop;
    requirement req007 : GyroErrorModel;
    requirement req008 : PointingErrorWithGyro;
    requirement req009 : Reproducibility;
    requirement req010 : RunOutputs;
    requirement req011 : NoAbsoluteSensor;
}
