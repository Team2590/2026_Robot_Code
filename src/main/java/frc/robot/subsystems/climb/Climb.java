package frc.robot.subsystems.climb;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Climb extends SubsystemBase {
  private final ClimbIO io;
  private final ClimbIOInputsAutoLogged inputs = new ClimbIOInputsAutoLogged();

  private static final double kTargetToleranceDeg = 0.5;

  public Climb(ClimbIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Climb", inputs);
  }

  public void setVoltage(double volts) {
    io.setVoltage(volts);
  }

  public void setPositionDegrees(double degrees) {
    io.setPositionDegrees(degrees);
  }

  public void stop() {
    io.stop();
  }

  public void resetRotationCount() {
    io.resetRotationCount();
  }

  public double getRotationCountLeader() {
    return inputs.rotationCountLeader;
  }

  public double getPositionDegrees() {
    return inputs.positionDegrees;
  }

  public double getTargetDegrees() {
    return inputs.targetDegrees;
  }

  public boolean atTarget() {
    return Math.abs(inputs.positionDegrees - inputs.targetDegrees) <= kTargetToleranceDeg;
  }
}