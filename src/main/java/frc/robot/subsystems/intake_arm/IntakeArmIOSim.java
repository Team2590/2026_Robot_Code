package frc.robot.subsystems.intake_arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class IntakeArmIOSim implements IntakeArmIO {
  private final DCMotorSim sim;
  private double appliedVoltage = 0;

  public IntakeArmIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction), motorModel);
  }

  @Override
  public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void updateInputs(IntakeArmIOInputs inputs) {
    inputs.connected = true;
    sim.update(0.25);
    inputs.positionRads = sim.getAngularPositionRad();
    inputs.velocityRadsPerSec = sim.getAngularVelocityRadPerSec();
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    inputs.rotationCount = sim.getAngularPositionRotations();
  }

  public void setInitPosition() {}

  public void resetRotationCount() {
    sim.setAngle(0);
  }

  public void stop() {
    sim.setInputVoltage(0);
  }

  @Override
  public void setPosition(double positionRotations) {
      sim.setState(Units.rotationsToRadians(positionRotations), 0);
  }
}
