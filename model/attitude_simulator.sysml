// Root package: the whole model in one namespace.
//
// Open the files in this order to read the model:
//   1. parameters.sysml    - the numbers, copied from the code
//   2. architecture.sysml  - behaviour, logical parts, interfaces, three configurations
//   3. requirements.sysml  - what the system shall do
//   4. verification.sysml  - how each requirement is checked

package AttitudeSimulator {
    import AttitudeSimulatorParameters::*;
    import AttitudeSimulatorArchitecture::*;
    import AttitudeSimulatorRequirements::*;
    import AttitudeSimulatorVerification::*;
}
