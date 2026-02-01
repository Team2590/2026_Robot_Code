package frc.robot.subsystems.turret;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class TurretIOSim implements TurretIO {
  private final DCMotorSim sim;
  private double appliedVoltage = 0;
  private double targetDegrees = 0;

  public TurretIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction), motorModel);
  }

  @Override
  public void stop() {
    sim.setInputVoltage(0);
  }

  @Override
  public void setPositionDegrees(double positionDegrees) {
    sim.setState(Units.degreesToRadians(positionDegrees), 0);
    this.targetDegrees = positionDegrees;
  }

  @Override
  public double getPositionDegrees() {
    return Units.radiansToDegrees(sim.getAngularPositionRad());
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    inputs.positionDegrees = Units.radiansToDegrees(sim.getAngularPositionRad());
    inputs.velocityDegreesPerSec = Units.radiansToDegrees(sim.getAngularVelocityRadPerSec());
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    inputs.torqueCurrentAmps = sim.getCurrentDrawAmps();
    inputs.tempCelsius = 25.0; // assume room temp for simulation
    inputs.targetDegrees = this.targetDegrees;
  }

  @Override
  public void resetRotationCount() {
    sim.setAngle(0);
  }
}
