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
  public void updateInputs(HoodIOInputs inputs) {
    sim.update(SubsystemConstants.SIM_UPDATE_PERIOD);
    inputs.connected = true;
    inputs.positionDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.velocityDegreesPerSec = Units.radiansToDegrees(sim.getVelocityRadPerSec());
    inputs.targetDegrees = this.targetDegrees;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    if (closedLoop) {
      double pidVolts = pid.calculate(
          inputs.positionDegrees, targetDegrees);
      appliedVoltage = MathUtil.clamp(pidVolts, -12, 12);
    }
    sim.setInputVoltage(appliedVoltage);
    inputs.appliedVoltage = appliedVoltage;
  }

  public void resetRotationCount() {
    sim.setState(0, 0);
  }

  @Override
  public void resetRotationCount() {
    sim.setAngle(0);
  }
}
