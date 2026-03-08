package frc.robot.subsystems.turret;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.SubsystemConstants;


public class TurretIOSim implements TurretIO {
  private final DCMotorSim sim;
  private boolean closedLoop = false;
  private double appliedVoltage = 0;
  private double targetDegrees = 0;
  private PIDController pid = new PIDController(.1, 0.00005, 0.0);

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
    closedLoop = true;
    this.targetDegrees = positionDegrees;
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    sim.update(SubsystemConstants.SIM_UPDATE_PERIOD);
    inputs.connected = true;
    inputs.positionDegrees = Units.radiansToDegrees(sim.getAngularPositionRad());
    inputs.velocityDegreesPerSec = Units.radiansToDegrees(sim.getAngularVelocityRadPerSec());
    inputs.targetDegrees = this.targetDegrees;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    inputs.torqueCurrentAmps = sim.getCurrentDrawAmps();
    if (closedLoop) {
      double pidVolts = pid.calculate(
          inputs.positionDegrees, targetDegrees);
      appliedVoltage = MathUtil.clamp(pidVolts, -12, 12);
    }
    sim.setInputVoltage(appliedVoltage);
    inputs.appliedVoltage = appliedVoltage;
    inputs.tempCelsius = 25.0;

    inputs.potentiometerConnected = true;
    inputs.potentiometerPositionDegrees = inputs.positionDegrees;
  }

  @Override
  public void resetRotationCount() {
    sim.setAngle(0);
  }

  @Override
  public void resetPositionDegreesAbsolute(double positionDegrees) {
    sim.setAngle(Units.degreesToRadians(positionDegrees));
  }

  @Override
  public void setPositionDegreesTuning() {
      
  }

  @Override
  public void setVoltage(double voltage) {
      // TODO Auto-generated method stub
      
  }
}
