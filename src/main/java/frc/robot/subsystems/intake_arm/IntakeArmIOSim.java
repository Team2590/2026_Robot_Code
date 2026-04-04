package frc.robot.subsystems.intake_arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.SubsystemConstants;

public class IntakeArmIOSim implements IntakeArmIO {
  private final SingleJointedArmSim sim;
  private double targetDegrees = 0.0;
  private boolean closedLoop = false;
  private PIDController pid = new PIDController(0.1, 0.2, 0.0);
  private double appliedVoltage = 0;
  // Gravity feedforward constant (volts per degree from horizontal)
  private static final double kG = 0.35;

  public IntakeArmIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim = new SingleJointedArmSim(
          motorModel,
          reduction,
          inertia,
          0.1, // armLengthMeters
          Units.degreesToRadians(0.0), // minAngleRads
          Units.degreesToRadians(45.0), // maxAngleRads
          true, // simulateGravity
          Units.degreesToRadians(0.0)); // startingAngleRads;
  }

  @Override
  public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void updateInputs(IntakeArmIOInputs inputs) {
    inputs.connected = true;
    sim.update(SubsystemConstants.SIM_UPDATE_PERIOD);
    inputs.positionDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.targetDegrees = this.targetDegrees;
    inputs.velocityDegreesPerSec = Units.radiansToDegrees(sim.getVelocityRadPerSec());
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    if (closedLoop) {
      double pidVolts = pid.calculate(
          inputs.positionDegrees, targetDegrees);
      double gravityFF = kG * Math.sin(Units.degreesToRadians(inputs.positionDegrees));
      appliedVoltage = MathUtil.clamp(pidVolts + gravityFF, -12, 12);
    }
    sim.setInputVoltage(appliedVoltage);
    inputs.appliedVoltage = appliedVoltage;
  }

  public void resetRotationCount() {
    sim.setState(0,0);
  }

  public void stop() {
    closedLoop = false;
    appliedVoltage = 0;
  }

  @Override
  public void setPosition(double positionDegrees) {
    closedLoop = true;
    this.targetDegrees = positionDegrees;
  }

  @Override
  public void setPositionWithFF(double positionDegrees) {
    closedLoop = true;
    this.targetDegrees = positionDegrees;
  }
}
