package frc.robot.subsystems.hood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.SubsystemConstants;
import frc.robot.PhysicalConstants;

public class HoodIOSim implements HoodIO {
  private final SingleJointedArmSim sim;
  private double appliedVoltage = 0;
  private boolean closedLoop = false;
  private PIDController pid = new PIDController(1.0, 0.05, 0.0);
  private double targetDegrees = 0.0;

  public HoodIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim = new SingleJointedArmSim(
        motorModel,
        reduction,
        inertia,
        0.05, // armLengthMeters
        Units.degreesToRadians(PhysicalConstants.HOOD_MIN), // minAngleRads
        Units.degreesToRadians(PhysicalConstants.HOOD_MAX), // maxAngleRads
        true, // simulateGravity
        Units.degreesToRadians(PhysicalConstants.HOOD_MIN)); // startingAngleRads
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

  public void stop() {
    closedLoop = false;
    appliedVoltage = 0;
  }

  @Override
  public void setPositionDegrees(double degrees) {
    closedLoop = true;
    this.targetDegrees = degrees;
  }

  @Override
  public void setPositionDegreesTuning() {
      
  }

  @Override
  public void setVoltage(double volts) {
      // TODO Auto-generated method stub
      
  }
}
