// Architecture of the attitude simulation.
//
// Three layers, in the order Arcadia uses them:
//   * behaviour  - the functions one integration step is made of (action defs)
//   * logical    - the parts that own those functions, with ports and connections
//   * physical   - the same parts mapped to the Python that implements them
//
// The three scripts of the repository are three configurations of this one
// architecture, so they are modelled as three compositions at the bottom of the
// package rather than as three separate models.

package AttitudeSimulatorArchitecture {
    import ScalarValues::*;
    import AttitudeSimulatorParameters::*;
    import AttitudeSimulatorRequirements::*;

    // ---------- Interface definitions ----------

    port def AttitudeStatePort {
        doc /* True attitude and true body rate of the rigid body, rad and rad/s. */
        out attitude : Real[3];
        out trueRate : Real[3];
    }

    port def AttitudePort {
        doc /* Attitude only. The controller is given the true attitude and does not estimate it. */
        out attitude : Real[3];
    }

    port def RateMeasurementPort {
        doc /* Body rate as the controller sees it: ideal in steps 1 and 2, biased and noisy in step 3. */
        out measuredRate : Real[3];
    }

    port def TorquePort {
        doc /* Control torque, N.m, one component per body axis. */
        out torque : Real[3];
    }

    // ---------- Behaviour ----------

    action def SenseBodyRate {
        doc /* Read the body rate. With the ideal sensor the measurement is the true rate; with the gyro model it is the true rate plus bias plus noise. */
        in trueRate : Real[3];
        out measuredRate : Real[3];
        attribute implementation : String = "step3_gyro_noise.py:omega_meas,gyro_bias,gyro_noise_std";
    }

    action def ComputeControlTorque {
        doc /* PD control law: tau = -Kp*attitude - Kd*measuredRate. Note that the attitude used here is the true attitude; only the rate is measured. */
        in attitude : Real[3];
        in measuredRate : Real[3];
        out commandedTorque : Real[3];
        attribute implementation : String = "step2_pd_control.py:Kp,Kd;step3_gyro_noise.py:omega_meas";
    }

    action def LimitTorque {
        doc /* Clip each commanded component to the wheel limit before it reaches the body. */
        in commanded : Real[3];
        out applied : Real[3];
        attribute implementation : String = "step2_pd_control.py:np.clip,tau_max";
    }

    action def PropagateAttitude {
        doc /* Solve Euler's equation for the angular acceleration, then advance rate and attitude by one explicit Euler step. */
        in appliedTorque : Real[3];
        inout attitude : Real[3];
        inout trueRate : Real[3];
        attribute implementation : String = "step1_free_drift.py:np.linalg.solve,np.cross;step2_pd_control.py:omega = omega + domega * dt";
    }

    action def RecordState {
        doc /* Append the state to the history arrays that are plotted at the end of the run. */
        in attitude : Real[3];
        in trueRate : Real[3];
        attribute implementation : String = "step2_pd_control.py:hist_theta,hist_tau";
    }

    action def RunSimulationStep {
        doc /* One integration step: sense, control, limit, propagate, record. Executed 400 times for the 20 s runs and 2400 times for the 120 s drift run. */
        action sense : SenseBodyRate;
        action control : ComputeControlTorque;
        action limit : LimitTorque;
        action propagate : PropagateAttitude;
        action record : RecordState;
        flow from sense.measuredRate to control.measuredRate;
        flow from control.commandedTorque to limit.commanded;
        flow from limit.applied to propagate.appliedTorque;
        flow from propagate.attitude to control.attitude;
        flow from propagate.attitude to record.attitude;
        flow from propagate.trueRate to record.trueRate;
        flow from propagate.trueRate to sense.trueRate;
        attribute implementation : String = "step2_pd_control.py:for k in range(n)";
    }

    // ---------- Logical and physical parts ----------

    part def SimulationScenario {
        doc /* Scenario data: integration step, run durations, initial attitude and rate, random seed. */
        attribute stepSize : Real = AttitudeSimulatorParameters::stepSize;
        attribute driftDuration : Real = AttitudeSimulatorParameters::driftDuration;
        attribute controlDuration : Real = AttitudeSimulatorParameters::controlDuration;
        attribute randomSeed : Integer = AttitudeSimulatorParameters::randomSeed;
        attribute implementation : String = "step2_pd_control.py:dt,t_end,theta,omega;step3_gyro_noise.py:default_rng";
    }

    part def RigidBodyPlant {
        doc /* Rigid body with a constant diagonal inertia tensor and no disturbance torque. Euler's equation is solved for the angular acceleration at every step. */
        attribute inertiaRoll : Real = AttitudeSimulatorParameters::inertiaRoll;
        attribute inertiaPitch : Real = AttitudeSimulatorParameters::inertiaPitch;
        attribute inertiaYaw : Real = AttitudeSimulatorParameters::inertiaYaw;
        port torqueIn : TorquePort;
        port stateOut : AttitudeStatePort;
        port attitudeOut : AttitudePort;
        attribute implementation : String = "step1_free_drift.py:I,np.linalg.solve,np.cross";
        satisfy req001;
    }

    part def IdealRateSensor {
        doc /* Step 1 and step 2 sensor: the controller is given the true body rate. This is the simplification the third script removes. */
        port rateOut : RateMeasurementPort;
        attribute implementation : String = "step2_pd_control.py:tau = -Kp @ theta - Kd @ omega";
    }

    part def GyroModel {
        doc /* Step 3 sensor: constant bias plus zero-mean Gaussian noise, drawn from a seeded generator. */
        attribute biasRoll : Real = AttitudeSimulatorParameters::gyroBiasRoll;
        attribute biasPitch : Real = AttitudeSimulatorParameters::gyroBiasPitch;
        attribute biasYaw : Real = AttitudeSimulatorParameters::gyroBiasYaw;
        attribute noiseStd : Real = AttitudeSimulatorParameters::gyroNoiseStd;
        port rateOut : RateMeasurementPort;
        attribute implementation : String = "step3_gyro_noise.py:gyro_bias,gyro_noise_std,rng.normal";
        satisfy req007;
    }

    part def PDController {
        doc /* Proportional-derivative controller on attitude error and measured rate. The gains are fixed by hand; they are not scheduled or adapted. */
        attribute kpRoll : Real = AttitudeSimulatorParameters::kpRoll;
        attribute kpPitch : Real = AttitudeSimulatorParameters::kpPitch;
        attribute kpYaw : Real = AttitudeSimulatorParameters::kpYaw;
        attribute kdRoll : Real = AttitudeSimulatorParameters::kdRoll;
        attribute kdPitch : Real = AttitudeSimulatorParameters::kdPitch;
        attribute kdYaw : Real = AttitudeSimulatorParameters::kdYaw;
        port attitudeIn : AttitudePort;
        port rateIn : RateMeasurementPort;
        port torqueOut : TorquePort;
        attribute implementation : String = "step2_pd_control.py:Kp,Kd";
        satisfy req003;
        satisfy req006;
    }

    part def ReactionWheelActuator {
        doc /* Ideal reaction wheel: a pure torque limit of 0.02 N.m per axis, with no wheel speed limit, no friction and no momentum dumping. */
        attribute torqueLimit : Real = AttitudeSimulatorParameters::torqueLimit;
        port torqueIn : TorquePort;
        port torqueOut : TorquePort;
        attribute implementation : String = "step2_pd_control.py:tau_max,np.clip";
        satisfy req004;
    }

    part def Recorder {
        doc /* State history and the figures written at the end of the run. */
        port stateIn : AttitudeStatePort;
        attribute implementation : String = "step2_pd_control.py:hist_theta,plt.savefig,print";
        satisfy req010;
    }

    // ---------- Configurations: the three scripts ----------

    part def FreeDriftSimulation {
        doc /* Step 1, step1_free_drift.py: plant and recorder only. No sensor, no controller, no actuator; the torque is identically zero. */
        part scenario : SimulationScenario;
        part plant : RigidBodyPlant;
        part recorder : Recorder;
        connection stateToRecorder connect plant.stateOut to recorder.stateIn;
        attribute implementation : String = "step1_free_drift.py:tau = np.zeros(3)";
        satisfy req002;
        satisfy req011;
    }

    part def IdealSensorSimulation {
        doc /* Step 2, step2_pd_control.py: the full loop with the true body rate fed to the controller. */
        part scenario : SimulationScenario;
        part plant : RigidBodyPlant;
        part sensor : IdealRateSensor;
        part controller : PDController;
        part actuator : ReactionWheelActuator;
        part recorder : Recorder;
        connection rateToController connect sensor.rateOut to controller.rateIn;
        connection attitudeToController connect plant.attitudeOut to controller.attitudeIn;
        connection commandToActuator connect controller.torqueOut to actuator.torqueIn;
        connection appliedToPlant connect actuator.torqueOut to plant.torqueIn;
        connection stateToRecorder connect plant.stateOut to recorder.stateIn;
        attribute implementation : String = "step2_pd_control.py";
        satisfy req005;
        satisfy req009;
        satisfy req011;
    }

    part def NoisyGyroSimulation {
        doc /* Step 3, step3_gyro_noise.py: the same loop with the gyro error model in place of the ideal sensor. */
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
        attribute implementation : String = "step3_gyro_noise.py";
        satisfy req008;
        satisfy req009;
        satisfy req011;
    }
}
