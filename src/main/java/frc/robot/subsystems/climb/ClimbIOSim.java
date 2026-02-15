package frc.robot.subsystems.climb;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.SubsystemConstants;

public class ClimbIOSim implements ClimbIO {
  private final SingleJointedArmSim sim;
  private final PIDController pid = new PIDController(1.0, 0.05, 0.0);

  private double appliedVoltage = 0.0;
  private boolean closedLoop = false;

  private double targetDegrees = 0.0;

  private final double minAngleDeg;
  private final double maxAngleDeg;
  private final double reduction;

  public ClimbIOSim(DCMotor motorModelSingle, double reduction, double inertia) {
    this(motorModelSingle, reduction, inertia, 0.0, 180.0, 0.05, true, 0.0);
  }

  public ClimbIOSim(
      DCMotor motorModelSingle,
      double reduction,
      double inertia,
      double minAngleDeg,
      double maxAngleDeg,
      double armLengthMeters,
      boolean simulateGravity,
      double startingAngleDeg) {

    this.reduction = reduction;
    this.minAngleDeg = minAngleDeg;
    this.maxAngleDeg = maxAngleDeg;

    DCMotor twoMotorModel = DCMotor.getFalcon500(2);

    sim = new SingleJointedArmSim(
        twoMotorModel,
        reduction,
        inertia,
        armLengthMeters,
        Units.degreesToRadians(minAngleDeg),
        Units.degreesToRadians(maxAngleDeg),
        simulateGravity,
        Units.degreesToRadians(startingAngleDeg));
  }

  @Override
  public void updateInputs(ClimbIOInputs inputs) {
    sim.update(SubsystemConstants.SIM_UPDATE_PERIOD);

    double posDeg = Units.radiansToDegrees(sim.getAngleRads());
    double velDegPerSec = Units.radiansToDegrees(sim.getVelocityRadPerSec());

    inputs.connectedLeader = true;
    inputs.connectedFollower = true;

    inputs.positionDegrees = posDeg;
    inputs.velocityDegreesPerSec = velDegPerSec;
    inputs.targetDegrees = targetDegrees;

    double mechanismRotations = Units.degreesToRotations(posDeg);
    double motorRotations = mechanismRotations * reduction;

    inputs.rotationCountLeader = motorRotations;
    inputs.rotationCountFollower = motorRotations;

    double totalAmps = sim.getCurrentDrawAmps();
    double perMotorAmps = totalAmps / 2.0;

    if (closedLoop) {
      double pidVolts = pid.calculate(inputs.positionDegrees, targetDegrees);
      appliedVoltage = MathUtil.clamp(pidVolts, -12.0, 12.0);
    }

    sim.setInputVoltage(appliedVoltage);

    inputs.appliedVoltageLeader = appliedVoltage;
    inputs.supplyCurrentAmpsLeader = perMotorAmps;
    inputs.torqueCurrentAmpsLeader = perMotorAmps;
    inputs.statorCurrentAmpsLeader = perMotorAmps;
    inputs.tempCelsiusLeader = 0.0;

    inputs.appliedVoltageFollower = appliedVoltage;
    inputs.supplyCurrentAmpsFollower = perMotorAmps;
    inputs.torqueCurrentAmpsFollower = perMotorAmps;
    inputs.statorCurrentAmpsFollower = perMotorAmps;
    inputs.tempCelsiusFollower = 0.0;
  }

  @Override
  public void setVoltage(double voltage) {
    closedLoop = false;
    appliedVoltage = MathUtil.clamp(voltage, -12.0, 12.0);
  }

  @Override
  public void setPositionDegrees(double degrees) {
    closedLoop = true;
    targetDegrees = MathUtil.clamp(degrees, minAngleDeg, maxAngleDeg);
  }

  @Override
  public void stop() {
    closedLoop = false;
    appliedVoltage = 0.0;
  }

  @Override
  public void resetRotationCount() {
    sim.setState(0.0, 0.0);
    targetDegrees = 0.0;
    pid.reset();
  }
}
