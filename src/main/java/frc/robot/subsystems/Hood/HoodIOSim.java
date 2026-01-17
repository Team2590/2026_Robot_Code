package frc.robot.subsystems.hood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class HoodIOSim implements HoodIO {
  private final DCMotorSim sim;
  private double appliedVoltage = 0;

  public HoodIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction), motorModel);
  }

  // @Override
  // public void setVoltage(double volts) {
  //   appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
  //   sim.setInputVoltage(appliedVoltage);
  // }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    inputs.connected = true;
    sim.update(0.25);
    inputs.positionRads = sim.getAngularPositionRad();
    inputs.velocityRadsPerSec = sim.getAngularVelocityRadPerSec();
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
  }

  public void setInitPosition() {}

  public void resetRotationCount() {
    sim.setAngle(0);
  }

  public void stop() {
    sim.setInputVoltage(0);
  }

  @Override
  public void setPositionDegrees(double degrees) {
      sim.setState(Units.rotationsToDegrees(degrees), 0);
  }

  // @Override
  // public void setVelocity(double speed) {
  //     sim.setAngularVelocity(Units.rotationsPerMinuteToRadiansPerSecond(speed));
  // }

  @Override
  public double getPositionDegrees(){
      return sim.getAngularPositionRad();
  }
}