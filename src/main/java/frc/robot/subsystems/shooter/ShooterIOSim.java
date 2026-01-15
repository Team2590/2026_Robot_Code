package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class ShooterIOSim implements ShooterIO {
  private final DCMotorSim flywheelSim;
  private final DCMotorSim feederSim;
  
  private double flywheelAppliedVoltage = 0.0;
  private double feederAppliedVoltage = 0.0;
  
  private int shotCounter = 0;
  private boolean wasFeeding = false;

  /**
   * Creates a new ShooterIOSim for simulation.
   */
  public ShooterIOSim() {
    // Flywheel: 2x NEO motors, 1.5:1 reduction, higher inertia for momentum
    flywheelSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            DCMotor.getNEO(2), // 2 NEO motors for flywheel
            0.01,              // High moment of inertia (kg*m^2) - heavy flywheel
            1.5),              // 1.5:1 gear reduction
        DCMotor.getNEO(2));
    
    // Feeder: 1x NEO 550, 3:1 reduction, lower inertia
    feederSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            DCMotor.getNeo550(1), // 1 NEO 550 for feeder
            0.001,                 // Low moment of inertia (kg*m^2)
            3.0),                  // 3:1 gear reduction
        DCMotor.getNeo550(1));
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    // Update simulations with 20ms period
    flywheelSim.update(0.02);
    feederSim.update(0.02);
    
    // Flywheel inputs
    inputs.flywheelConnected = true;
    inputs.flywheelPositionRads = flywheelSim.getAngularPositionRad();
    inputs.flywheelVelocityRadsPerSec = flywheelSim.getAngularVelocityRadPerSec();
    inputs.flywheelAppliedVoltage = flywheelAppliedVoltage;
    inputs.flywheelSupplyCurrentAmps = flywheelSim.getCurrentDrawAmps();
    inputs.flywheelTorqueCurrentAmps = inputs.flywheelSupplyCurrentAmps * 0.8; // Approximate
    inputs.flywheelTempCelsius = 25.0 + (inputs.flywheelSupplyCurrentAmps * 0.5);
    
    // Feeder inputs
    inputs.feederConnected = true;
    inputs.feederPositionRads = feederSim.getAngularPositionRad();
    inputs.feederVelocityRadsPerSec = feederSim.getAngularVelocityRadPerSec();
    inputs.feederAppliedVoltage = feederAppliedVoltage;
    inputs.feederSupplyCurrentAmps = feederSim.getCurrentDrawAmps();
    inputs.feederTorqueCurrentAmps = inputs.feederSupplyCurrentAmps * 0.8; // Approximate
    inputs.feederTempCelsius = 25.0 + (inputs.feederSupplyCurrentAmps * 0.5);
    
    // Simulate algae detection based on feeder activity
    boolean isFeeding = Math.abs(inputs.feederVelocityRadsPerSec) > 1.0;
    inputs.algaeInHopper = isFeeding;
    
    // Simulate shot detection: feeder running + flywheel at speed
    boolean flywheelAtSpeed = Math.abs(inputs.flywheelVelocityRadsPerSec) > 100.0;
    
    // Detect shot when feeder starts feeding into a spinning flywheel
    if (isFeeding && !wasFeeding && flywheelAtSpeed) {
      shotCounter++;
      // Simulate flywheel slowdown from shooting
      flywheelSim.setState(
          inputs.flywheelPositionRads,
          inputs.flywheelVelocityRadsPerSec * 0.85); // 15% velocity drop per shot
    }
    
    wasFeeding = isFeeding;
    inputs.shotsFired = shotCounter;
  }

  @Override
  public void setFlywheelVoltage(double voltage) {
    flywheelAppliedVoltage = MathUtil.clamp(voltage, -12.0, 12.0);
    flywheelSim.setInputVoltage(flywheelAppliedVoltage);
  }

  @Override
  public void setFeederVoltage(double voltage) {
    feederAppliedVoltage = MathUtil.clamp(voltage, -12.0, 12.0);
    feederSim.setInputVoltage(feederAppliedVoltage);
  }

  @Override
  public void stop() {
    flywheelAppliedVoltage = 0.0;
    feederAppliedVoltage = 0.0;
    flywheelSim.setInputVoltage(0.0);
    feederSim.setInputVoltage(0.0);
  }

  @Override
  public void resetShotCounter() {
    shotCounter = 0;
  }
}
